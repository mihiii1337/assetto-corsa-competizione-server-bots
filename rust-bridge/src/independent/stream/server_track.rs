//! Resolve a checked server ID to one local set of measured files.
use super::{pits, positions, track_outline, ClosedCourse};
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
    let (_, stem) = CIRCUITS
        .iter()
        .find(|(track, _)| id == *track)
        .ok_or_else(|| io::Error::other("Unknown track ID. Use the exact server ID."))?;
    let path = |suffix: &str| folder.join(format!("{stem}{suffix}"));
    let course = track_outline::open_map(&path("-raceline.csv"), gates, true)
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
    course.with_pit_lane(layout).map_err(io::Error::other)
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
