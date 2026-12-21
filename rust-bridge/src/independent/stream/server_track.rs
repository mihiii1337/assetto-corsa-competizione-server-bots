//! Resolve a checked server ID to one local set of measured files.
use super::{pits, positions, track_outline, ClosedCourse};
use server_bots_sim::{gearing::Calibration, race::PitLane};
use std::{ffi::OsStr, fs::File, io, path::Path};

// Use only constant file names. Never interpret a server string as a path.
// A variant with a different layout needs its own entry and measurements.
pub(super) const CIRCUITS: [(&str, &str); 25] = [
    ("barcelona", "catalunya"),
    ("brands_hatch", "brands-hatch"),
    ("cota", "austin"),
    ("donington", "donington"),
    ("hungaroring", "budapest"),
    ("imola", "imola"),
    ("indianapolis", "indianapolis"),
    ("kyalami", "kyalami"),
    ("laguna_seca", "laguna-seca"),
    ("misano", "misano"),
    ("monza", "monza"),
    ("mount_panorama", "mount-panorama"),
    ("nurburgring", "nurburgring"),
    ("nurburgring_24h", "nordschleife"),
    ("oulton_park", "oulton-park"),
    ("paul_ricard", "paul-ricard"),
    ("red_bull_ring", "spielberg"),
    ("silverstone", "silverstone"),
    ("snetterton", "snetterton"),
    ("spa", "spa"),
    ("suzuka", "suzuka"),
    ("valencia", "valencia"),
    ("watkins_glen", "watkins-glen"),
    ("zandvoort", "zandvoort"),
    ("zolder", "zolder"),
];

pub(super) fn load(id: &OsStr, folder: &Path, gates: Option<[f64; 3]>) -> io::Result<ClosedCourse> {
    load_with_gearing(id, folder, gates, None)
}

pub(super) fn load_with_gearing(
    id: &OsStr,
    folder: &Path,
    gates: Option<[f64; 3]>,
    gearing: Option<server_bots_sim::gearing::Calibration>,
) -> io::Result<ClosedCourse> {
    let (course, _, lane) = components(id, folder, gates)?;
    with_lane(course, lane, gearing)
}

pub(super) fn with_lane(
    course: ClosedCourse,
    lane: PitLane,
    gearing: Option<Calibration>,
) -> io::Result<ClosedCourse> {
    let course = match gearing {
        Some(calibration) => course.with_gearing(calibration).map_err(io::Error::other)?,
        None => course,
    };
    course.with_pit_lane(lane).map_err(io::Error::other)
}

pub(super) fn components(
    id: &OsStr,
    folder: &Path,
    gates: Option<[f64; 3]>,
) -> io::Result<(ClosedCourse, Option<[f64; 2]>, PitLane)> {
    let (_, stem) = CIRCUITS
        .iter()
        .find(|(track, _)| id == *track)
        .ok_or_else(|| io::Error::other("Unknown track ID. Use the exact server ID."))?;
    let path = |suffix: &str| folder.join(format!("{stem}{suffix}"));
    let (course, timing) = track_outline::open_with_sectors(&path("-raceline.csv"), gates, true)
        .map_err(|error| io::Error::other(format!("Check {stem}-raceline.csv. {error}")))?;
    let lane = path(".private.lane.json");
    let drive = path("-drive.csv");
    let markers = path("-markers.json");
    let layout = match (lane.try_exists()?, drive.try_exists()?, markers.try_exists()?) {
        (true, false, false) => pits::lane(File::open(lane)?)?,
        (false, true, true) => pits::drive(File::open(markers)?, &positions(drive.as_os_str())?)?,
        _ => return Err(io::Error::other(format!(
            "Supply only {stem}.private.lane.json or the pair {stem}-drive.csv and {stem}-markers.json."
        ))),
    };
    Ok((course, timing, layout))
}

#[test]
fn each_circuit_has_one_distinct_id_and_file_name() {
    for (i, (id, stem)) in CIRCUITS.iter().enumerate() {
        assert!(!CIRCUITS[..i]
            .iter()
            .any(|(key, name)| id == key || stem == name));
        assert!(stem.bytes().all(|b| b.is_ascii_lowercase() || b == b'-'));
    }
}

/// Check the local measurements with the same practice field as the driver.
/// This test has no game or server connection.
#[test]
#[ignore = "requires local circuit files in BOT_TEST_LAYOUTS"]
fn drive_from_24_pits_on_each_circuit() {
    use super::{Entry, Pits};
    use server_bots_sim::dynamics::HZ;
    use std::collections::BTreeSet;

    let folder = std::env::var_os("BOT_TEST_LAYOUTS")
        .filter(|p| !p.is_empty())
        .expect("Set BOT_TEST_LAYOUTS to the circuit folder.");
    let gearing = std::env::var_os("BOT_TEST_GEARING").map(|file| {
        let bytes = std::fs::read(file).expect("Check BOT_TEST_GEARING.");
        server_bots_sim::gearing::Calibration::read_ld(&bytes)
            .unwrap()
            .1
    });
    for (id, stem) in CIRCUITS {
        let folder = Path::new(&folder);
        // An estimated fallback can hide a missing set of sector lines.
        let file = folder.join(format!("{stem}-segments.json"));
        assert!(
            matches!(track_outline::read_sectors(&file), Ok(Some(_))),
            "{id}: supply two sector positions"
        );
        let course = load_with_gearing(OsStr::new(id), folder, None, gearing)
            .unwrap_or_else(|e| panic!("{id}: {e}"));
        let entries = (1..=24)
            .map(|slot| Entry {
                number: 100 + u16::from(slot),
                slot,
            })
            .collect();
        let mut pits = Pits::new(&course, entries, 1, 0, 0).unwrap_or_else(|e| panic!("{id}: {e}"));
        let mut complete = BTreeSet::new();
        let seconds = if id == "nurburgring_24h" { 1800 } else { 600 };
        for second in 1..=seconds {
            pits.advance_with_traffic(1, HZ, None)
                .unwrap_or_else(|e| panic!("{id} at {second} s: {e}"));
            for lap in &pits.session.finishes {
                assert!((1..=24).contains(&lap.slot), "{id}: {lap:?}");
                assert_eq!(lap.number, 100 + u16::from(lap.slot), "{id}");
                if lap.valid {
                    assert!(!lap.sectors_ms.contains(&0), "{id}: {lap:?}");
                    assert_eq!(lap.elapsed_ms, lap.sectors_ms.iter().sum::<u64>(), "{id}");
                    complete.insert(lap.slot);
                }
            }
            if complete.len() == 24 {
                println!("{id}: 24 cars have a valid lap after {second} s.");
                break;
            }
        }
        let missing: Vec<_> = (1..=24).filter(|s| !complete.contains(s)).collect();
        assert!(
            missing.is_empty(),
            "{id}: no valid lap for slots {missing:?}"
        );
    }
}
