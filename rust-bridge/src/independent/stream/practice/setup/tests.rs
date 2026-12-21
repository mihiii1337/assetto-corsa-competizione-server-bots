use super::super::super::{pits, server_track, track_outline};
use super::super::{Frame, Practice, Update};
use super::*;
use server_bots_sim::{driver::CircuitLine, mixed_course::mixed_loop};
use std::{ffi::OsStr, fmt::Write as _, fs};

fn drive(line: &CircuitLine) -> (Practice, Frame, String) {
    field(line, &[(42, 150), (77, 125), (5, 100)])
}
fn field(line: &CircuitLine, cars: &[(i32, i32)]) -> (Practice, Frame, String) {
    let mut practice = Practice::default();
    let mut log = String::from("[0]LogKsPhysics: Selected Track : barcelona\n");
    let mut first = None;
    let (sin, cos) = line.heading(0.).sin_cos();
    let lap = line.length_m().round() as i32;
    // One sample each 40 ms. Drive at 13.6 m/s in the lane, then 1 m per sample.
    for tick in 0..=lap + 600 {
        let ms = tick * 40;
        let mut frame = Frame {
            player: 77,
            remaining_ms: 300_000. - f64::from(ms),
            cars: Default::default(),
        };
        for &(id, exit) in cars {
            let after_exit = tick - exit;
            let s = f64::from(after_exit) * if after_exit < 0 { 13.6 * 0.04 } else { 1. };
            let [x, z] = line.point(s.rem_euclid(line.length_m()));
            // Leave the box in one second. Join the start straight from 60 to 160 m.
            let u = ((s - 60.) / 100.).clamp(0., 1.);
            let offset =
                (12. + 6. * (1. - f64::from(ms) / 1000.).max(0.)) * (1. - u * u * (3. - 2. * u));
            frame
                .cars
                .insert(id, [x - offset * sin, 7., z + offset * cos]);
            for (k, split) in [lap * 3 / 10, lap * 13 / 20, lap].into_iter().enumerate() {
                if after_exit == split {
                    writeln!(
                        log,
                        "[1970.01.01-00.{:02}.{:02}:{:03}][ 12]LogKsPhysics: CarID {id} : new split on sector {k} (0)",
                        ms / 60000, ms / 1000 % 60, ms % 1000
                    )
                    .unwrap();
                }
            }
        }
        if tick == 0 {
            first = Some(frame.clone());
        }
        assert!(matches!(practice.observe(frame), Update::Added));
        practice.utc_ms.push(ms as u64);
    }
    (practice, first.unwrap(), log)
}

#[test]
fn save_one_practice_and_create_only_missing_files_on_retry() {
    let folder = std::env::temp_dir().join(format!("practice-setup-{}", std::process::id()));
    fs::create_dir(&folder).unwrap();
    // Use a known file name and its distinct game ID with the synthetic Mixed loop.
    let map = folder.join("catalunya-raceline.csv");
    let height = folder.join("catalunya-positions.csv");
    let sectors = folder.join("catalunya-segments.json");
    let lane = folder.join("catalunya.private.lane.json");
    let points = mixed_loop();
    let (practice, first, log) = drive(&CircuitLine::new(&points).unwrap());
    let mut csv = String::from("x,z\n");
    for [x, z] in points {
        writeln!(csv, "{x},{z}").unwrap();
    }
    fs::write(&map, csv).unwrap();
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let job = Setup::new(&map).unwrap();
        let retry = job.trial().unwrap();
        for stage in [&job, &retry] {
            for path in [stage.folder.clone(), stage.path(LINE)] {
                assert_eq!(fs::metadata(path).unwrap().permissions().mode() & 0o077, 0);
            }
        }
    }

    let files = [&height, &sectors, &lane];
    let other = log.replace("barcelona", "monza");
    assert!(save(&map, &practice, Some(&first), Some(&other)).is_err());
    assert!(files.iter().all(|path| !path.exists()));

    // Stop before capture or after measurement. Neither action must
    // write a result to the user's circuit folder.
    let stopped = AtomicBool::new(true);
    #[cfg(windows)]
    {
        let error = record_missing(&map, 300, &stopped, |_, _| unreachable!()).unwrap_err();
        assert_eq!(error.kind(), std::io::ErrorKind::Interrupted);
    }
    let mut job = Setup::new(&map).unwrap();
    assert_eq!(job.folder.parent(), Some(folder.as_path()));
    job.measure(
        &practice,
        Some(&first),
        Some(Events::Log(&log)),
        &AtomicBool::new(false),
    )
    .unwrap();
    assert_eq!(
        job.publish(&map, &stopped).unwrap_err().kind(),
        std::io::ErrorKind::Interrupted
    );
    assert!(files.iter().all(|path| !path.exists()));
    // A file can appear while the user drives.
    fs::write(&lane, b"keep").unwrap();
    assert!(job.publish(&map, &AtomicBool::new(false)).is_err());
    assert_eq!(fs::read(&lane).unwrap(), b"keep");
    assert!(!height.exists() && !sectors.exists());
    drop(job);
    fs::remove_file(&lane).unwrap();
    let message = save(&map, &practice, Some(&first), Some(&log)).unwrap();
    assert!(!message.is_empty());
    let course = server_track::load(OsStr::new("barcelona"), &folder, None).unwrap();
    assert!((course.green_y_m() - 7.).abs() < 1e-6);
    let [a, b] = track_outline::read_sectors(&sectors).unwrap().unwrap();
    assert!((a - 0.30).abs() < 0.001 && (b - 0.65).abs() < 0.001);
    let layout = pits::lane(&fs::read(&lane).unwrap()[..]).unwrap();
    assert_eq!(layout.boxes, [(1, first.cars[&5]), (2, first.cars[&42])]);

    // Mark each valid file so that a second write of the same data is detectable.
    let mut marked = files.map(|path| fs::read_to_string(path).unwrap());
    marked[0].insert(0, '\u{feff}');
    marked[1].push('\n');
    marked[2].push('\n');
    for (path, data) in files.into_iter().zip(&marked) {
        fs::write(path, data).unwrap();
    }
    assert!(save(&map, &practice, Some(&first), Some(&log)).is_err());
    for (i, missing) in files.into_iter().enumerate() {
        let parked = (missing == &lane).then_some(&first);
        let events = (missing == &sectors).then_some(log.as_str());
        assert!(fs::read_to_string(missing).unwrap() == marked[i]);
        fs::remove_file(missing).unwrap();
        save(&map, &practice, parked, events).unwrap();
        for (path, data) in files.into_iter().zip(&marked) {
            if path != missing {
                assert!(&fs::read_to_string(path).unwrap() == data, "{path:?}");
            }
        }
        server_track::load(OsStr::new("barcelona"), &folder, None).unwrap();
        fs::write(missing, &marked[i]).unwrap();
    }
    for path in [&map, &height, &sectors, &lane] {
        fs::remove_file(path).unwrap();
    }
    fs::remove_dir(folder).unwrap();
}

#[test]
fn a_compiled_layout_needs_no_source_after_setup() {
    use super::super::super::{compile_layout, layout_course, layout_outline, validate_layout};

    let folder = std::env::temp_dir().join(format!("compiled-layout-{}", std::process::id()));
    fs::create_dir(&folder).unwrap();
    let map = folder.join("catalunya-raceline.csv");
    let points = mixed_loop();
    let (practice, first, log) = drive(&CircuitLine::new(&points).unwrap());
    let mut csv = String::from("x,z\n");
    for [x, z] in points {
        writeln!(csv, "{x},{z}").unwrap();
    }
    fs::write(&map, csv).unwrap();
    save(&map, &practice, Some(&first), Some(&log)).unwrap();
    let id = "barcelona";
    let course = server_track::load(OsStr::new(id), &folder, None).unwrap();
    let mut data = compile_layout(id, &folder).unwrap();
    for tail in [LINE, SECTORS, HEIGHT, LANE] {
        fs::remove_file(folder.join(format!("catalunya{tail}"))).unwrap();
    }
    fs::remove_dir(folder).unwrap();
    assert_eq!(layout_outline(id, &data).unwrap(), course.outline());
    let loaded = layout_course(id, &data, None).unwrap();
    assert_eq!(loaded.relative_heights(), course.relative_heights());
    assert_eq!(loaded.green_y_m(), course.green_y_m());
    assert!(validate_layout("misano", &data).is_err());
    assert!(validate_layout(id, &data[..3]).is_err());
    assert!(validate_layout(id, &data[..data.len() - 1]).is_err());
    data.push(0);
    assert!(validate_layout(id, &data).is_err());
    data.pop();
    data[3] += 1;
    assert!(validate_layout(id, &data).is_err());
    data[3] -= 1;
    let end = data.len();
    data[end - 8..].copy_from_slice(&f64::NAN.to_le_bytes());
    assert!(validate_layout(id, &data).is_err());
}

#[test]
fn record_all_four_files_in_an_empty_circuit_folder() {
    let folder = std::env::temp_dir().join(format!("empty-layout-test-{}", std::process::id()));
    fs::create_dir(&folder).unwrap();
    let map = folder.join("catalunya-raceline.csv");
    let line = CircuitLine::new(&mixed_loop()).unwrap();
    let (practice, first, log) = field(
        &line,
        &[
            (42, 150),
            (77, 125),
            (5, 100),
            (6, 175),
            (7, 200),
            (8, 225),
            (9, 250),
        ],
    );
    let height = folder.join("catalunya-positions.csv");
    fs::write(&height, "previous").unwrap();
    assert!(Setup::new(&map).is_err());
    assert_eq!(fs::read_to_string(&height).unwrap(), "previous");
    fs::remove_file(&height).unwrap();
    assert!(save(&map, &practice, Some(&first), Some("")).is_err());
    assert_eq!(fs::read_dir(&folder).unwrap().count(), 0);
    let result = save(&map, &practice, Some(&first), Some(&log)).unwrap();
    assert!(result.contains("Estimated racing line"));
    assert_eq!(fs::read_dir(&folder).unwrap().count(), 4);
    server_track::load(OsStr::new("barcelona"), &folder, None).unwrap();
    for tail in [LINE, SECTORS, HEIGHT, LANE] {
        fs::remove_file(folder.join(format!("catalunya{tail}"))).unwrap();
    }
    fs::remove_dir(folder).unwrap();
}

#[test]
fn check_the_next_batch_without_reusing_files_from_a_failed_lap() {
    let folder = std::env::temp_dir().join(format!("later-line-{}", std::process::id()));
    fs::create_dir(&folder).unwrap();
    let map = folder.join("catalunya-raceline.csv");
    let line = CircuitLine::new(&mixed_loop()).unwrap();
    let cars = [
        (42, 150),
        (77, 125),
        (5, 100),
        (6, 175),
        (7, 200),
        (8, 225),
        (9, 250),
    ];
    let (practice, first, log) = field(&line, &cars);
    let mut lines = vec![b"x,z\n".to_vec(); sectors::LINE_BATCH];
    let valid = sectors::estimate_lines(&practice, Events::Log(&log), "barcelona").unwrap();
    lines.extend(valid);
    let mut setup = Setup::new(&map).unwrap();
    let measure = |setup: &mut Setup, stop| {
        setup.measure_lines(
            &practice,
            Some(&first),
            Events::Log(&log),
            &lines,
            &AtomicBool::new(stop),
        )
    };
    assert_eq!(
        measure(&mut setup, true).unwrap_err().kind(),
        io::ErrorKind::Interrupted
    );
    measure(&mut setup, false).unwrap();
    let csv = fs::read(setup.path(LINE)).unwrap();
    assert!(lines[sectors::LINE_BATCH..].contains(&csv));
    server_track::load(OsStr::new("barcelona"), &setup.folder, None).unwrap();
    drop(setup);
    assert_eq!(fs::read_dir(&folder).unwrap().count(), 0);
    fs::remove_dir(folder).unwrap();
}

#[test]
fn retain_only_the_first_fallback_and_prefer_a_measured_merge() {
    let folder = std::env::temp_dir().join(format!("merge-choice-{}", std::process::id()));
    fs::create_dir(&folder).unwrap();
    let trial = |mode, marker| {
        let mut trial = Setup::new(&folder.join("catalunya-raceline.csv")).unwrap();
        trial.exit = mode;
        for suffix in [LINE, SECTORS, HEIGHT, LANE] {
            fs::write(trial.path(suffix), [marker]).unwrap();
        }
        trial
    };
    let mut fallback = None;
    for id in [1_u8, 2] {
        let attempt = trial(layout::Estimate::Offset, id);
        let path = attempt.folder.clone();
        assert!(attempt.select(&mut fallback).is_none());
        assert_eq!(path.exists(), id == 1);
    }
    let best = trial(layout::Estimate::OffsetWithMeasuredMerge, 3)
        .select(&mut fallback)
        .unwrap();
    for suffix in [LINE, SECTORS, HEIGHT, LANE] {
        assert_eq!(
            fs::read(fallback.as_ref().unwrap().path(suffix)).unwrap(),
            [1]
        );
        assert_eq!(fs::read(best.path(suffix)).unwrap(), [3]);
    }
    drop(best);
    drop(fallback);
    fs::remove_dir(folder).unwrap();
}

#[test]
fn a_narrow_straight_needs_the_second_pass() {
    let folder = std::env::temp_dir().join(format!("straight-test-{}", std::process::id()));
    fs::create_dir(&folder).unwrap();
    let map = folder.join("catalunya-raceline.csv");
    let line = CircuitLine::new(&mixed_loop()).unwrap();
    let cars = [
        (42, 150),
        (77, 125),
        (5, 100),
        (6, 175),
        (7, 200),
        (8, 225),
        (9, 250),
    ];
    let (mut practice, mut first, log) = field(&line, &cars);
    let (sin, cos) = line.heading(0.).sin_cos();
    // Move the whole pit row closer to the track. On the next lap
    // each car moves slightly towards the boxes on this straight.
    for (id, exit) in cars {
        let samples = practice.drives.get_mut(&id).unwrap();
        for (tick, (_, p)) in samples.iter_mut().enumerate() {
            let t = tick as i32 - exit;
            let shift = if t <= 160 {
                let u = ((f64::from(t) - 60.) / 100.).clamp(0., 1.);
                -(3.6 + 1.5 * (1. - tick as f64 / 25.).max(0.)) * (1. - u * u * (3. - 2. * u))
            } else {
                let d = f64::from(t) - line.length_m() + 95.;
                1.65 * (1. - (d / 62.).powi(2)).max(0.).powi(2)
            };
            p[0] -= shift * sin;
            p[2] += shift * cos;
        }
        first.cars.insert(id, samples[0].1);
    }
    // An inconsistent height must still fail. Keep both errors and
    // leave the destination empty even after the second pass.
    let mut bad_height = first.clone();
    for p in bad_height.cars.values_mut() {
        p[1] += 3.;
    }
    let error = save(&map, &practice, Some(&bad_height), Some(&log))
        .unwrap_err()
        .to_string();
    let (original, retry) = error
        .split_once("Last attempt with a straight section.")
        .unwrap();
    for message in [original, retry] {
        assert!(
            message.contains("No pit exit passed all checks."),
            "{message}"
        );
        assert!(
            message.contains("Pit box ") && message.contains("departure grade"),
            "{message}"
        );
    }
    assert_eq!(fs::read_dir(&folder).unwrap().count(), 0);
    let result = save(&map, &practice, Some(&first), Some(&log)).unwrap();
    assert!(result.contains("straightened"), "{result}");
    assert_eq!(fs::read_dir(&folder).unwrap().count(), 4);
    server_track::load(OsStr::new("barcelona"), &folder, None).unwrap();
    let bytes = fs::read(folder.join("catalunya.private.lane.json")).unwrap();
    let layout = pits::lane(&bytes[..]).unwrap();
    assert_eq!(layout.boxes.len(), 6);
    for (&id, position) in &first.cars {
        if id != first.player {
            assert!(layout.boxes.iter().any(|(_, p)| p == position));
        }
    }
    for tail in [LINE, SECTORS, HEIGHT, LANE] {
        fs::remove_file(folder.join(format!("catalunya{tail}"))).unwrap();
    }
    fs::remove_dir(folder).unwrap();
}
