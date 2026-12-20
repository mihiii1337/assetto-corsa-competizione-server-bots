//! All input positions and split times come from the synthetic Mixed loop.
use serde_json::{json, Value};
use server_bots_sim::{driver::CircuitLine, mixed_course::mixed_loop};
use std::{fmt::Write, fs, path::PathBuf, process::Command};

const WALLS: &str = "walls.private.json";
const MAP: &str = "catalunya-raceline.csv";
const HEIGHT: &str = "catalunya-positions.csv";
const SECTORS: &str = "catalunya-segments.json";
const LANE: &str = "catalunya.private.lane.json";
const INPUT: &str = "local session.private.jsonl";
const HEADER: &str = r#"{"track":"barcelona","player":77}"#;

struct Folder(PathBuf);
impl Folder {
    fn new(tag: &str) -> Self {
        let path =
            std::env::temp_dir().join(format!("Practice import {} {tag}", std::process::id()));
        fs::create_dir(&path).unwrap();
        Self(path)
    }

    fn run(&self, input: &str, ok: bool) -> String {
        fs::write(self.0.join(INPUT), input).unwrap();
        let output = Command::new(env!("CARGO_BIN_EXE_driver"))
            .current_dir(&self.0)
            .args(["--import-practice", MAP, INPUT])
            .env_remove("LOCALAPPDATA")
            .output()
            .unwrap();
        let error = String::from_utf8(output.stderr).unwrap();
        assert_eq!(output.status.success(), ok, "{error}");
        assert_eq!(error.is_empty(), ok);
        assert_eq!(
            String::from_utf8(output.stdout).unwrap().lines().count(),
            usize::from(ok)
        );
        error
    }

    fn text(&self, name: &str) -> String {
        fs::read_to_string(self.0.join(name)).unwrap()
    }
}

impl Drop for Folder {
    fn drop(&mut self) {
        for name in [INPUT, MAP, HEIGHT, SECTORS, LANE, WALLS] {
            let _ = fs::remove_file(self.0.join(name));
        }
        let _ = fs::remove_dir(&self.0);
    }
}

fn session() -> String {
    let line = CircuitLine::new(&mixed_loop()).unwrap();
    let (sin, cos) = line.heading(0.).sin_cos();
    let lap = line.length_m().round() as i32;
    let mut output = format!("{HEADER}\n");
    // Park for 600 ms. Drive at 13.6 m/s in the lane and 25 m/s on track.
    for tick in -15..=lap + 600 {
        let ms = (tick + 15) * 40;
        let mut cars = Vec::new();
        let mut splits = Vec::new();
        for (id, exit) in [
            (42, 150),
            (77, 125),
            (5, 100),
            (6, 175),
            (7, 200),
            (8, 225),
            (9, 250),
        ] {
            let after = tick.max(0) - exit;
            let s = f64::from(after) * if after < 0 { 13.6 * 0.04 } else { 1. };
            let [x, z] = line.point(s.rem_euclid(line.length_m()));
            let u = ((s - 60.) / 100.).clamp(0., 1.);
            let offset = (12. + 6. * (1. - f64::from(tick.max(0)) / 25.).max(0.))
                * (1. - u * u * (3. - 2. * u));
            cars.push((id, x - offset * sin, 7., z + offset * cos));
            for (k, at) in [lap * 3 / 10, lap * 13 / 20, lap].into_iter().enumerate() {
                if after == at {
                    // Cross between samples to exercise interpolation.
                    splits.push((id, k + 1, ms - 8));
                }
            }
        }
        if tick % 2 == 0 {
            cars.reverse();
        }
        let mut row = json!({"ms":ms,"cars":cars});
        if !splits.is_empty() {
            row["splits"] = json!(splits);
        }
        writeln!(output, "{row}").unwrap();
    }
    output
}

#[test]
fn make_a_complete_circuit_and_replace_only_a_missing_file() {
    let dir = Folder::new("complete");
    let stop = std::sync::atomic::AtomicBool::new(true);
    let err = misano_bridge::independent::import_measurements(
        &dir.0.join(MAP),
        &dir.0.join(INPUT),
        &stop,
    )
    .unwrap_err();
    assert_eq!(err.kind(), std::io::ErrorKind::Interrupted);
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 0);
    let source = session();
    // A partial session must leave no results even if some cars have left the pits.
    let short = source.lines().take(500).collect::<Vec<_>>().join("\n");
    assert!(dir.run(&short, false).contains("finish"));
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 1);
    dir.run(&source, true);
    assert_eq!(dir.text(INPUT), source);
    #[cfg(unix)]
    for name in [MAP, HEIGHT, SECTORS, LANE] {
        use std::os::unix::fs::PermissionsExt;
        let permissions = fs::metadata(dir.0.join(name)).unwrap().permissions();
        assert_eq!(permissions.mode() & 0o077, 0, "{name}");
    }
    assert!(dir.text(MAP).starts_with("x,z\n"));
    let positions = server_bots_sim::trajectory::positions(&dir.text(HEIGHT)).unwrap();
    assert!(positions.len() > 1000 && positions.iter().all(|p| p[1] == 7.));
    let [a, b] = misano_bridge::independent::read_sectors(&dir.0.join(SECTORS))
        .unwrap()
        .unwrap();
    assert!((a - 0.30).abs() < 0.001 && (b - 0.65).abs() < 0.001);
    let layout: Value = serde_json::from_str(&dir.text(LANE)).unwrap();
    let boxes = layout["boxes"].as_array().unwrap();
    assert_eq!(boxes.len(), 6);
    let first: Value = serde_json::from_str(source.lines().nth(1).unwrap()).unwrap();
    // Number boxes back from the pit exit. Exclude the player.
    for (index, id) in [5, 42, 6, 7, 8, 9].into_iter().enumerate() {
        let parked = first["cars"]
            .as_array()
            .unwrap()
            .iter()
            .find(|c| c[0] == id)
            .unwrap();
        assert_eq!(boxes[index]["slot"], index + 1);
        assert_eq!(
            boxes[index]["position"],
            json!([parked[1], parked[2], parked[3]])
        );
    }
    assert!(dir.run(&source, false).contains("All circuit files exist"));
    let marked = dir.text(SECTORS) + "\n";
    fs::write(dir.0.join(SECTORS), &marked).unwrap();
    fs::remove_file(dir.0.join(HEIGHT)).unwrap();
    // A late lane check must not report a save or publish a temporary height file.
    let saved_lane = fs::read(dir.0.join(LANE)).unwrap();
    fs::write(dir.0.join(LANE), b"invalid").unwrap();
    dir.run(&source, false);
    assert!(!dir.0.join(HEIGHT).exists());
    assert_eq!(dir.text(LANE), "invalid");
    fs::write(dir.0.join(LANE), saved_lane).unwrap();
    let no_events = source
        .lines()
        .map(|line| {
            let mut row: Value = serde_json::from_str(line).unwrap();
            row.as_object_mut().unwrap().remove("splits");
            row.to_string()
        })
        .collect::<Vec<_>>()
        .join("\n");
    dir.run(&no_events, true);
    assert_eq!(dir.text(SECTORS), marked);
    assert!(dir.0.join(HEIGHT).is_file());
}

#[test]
fn reject_a_different_track_bad_frames_and_stale_events_before_publication() {
    let dir = Folder::new("invalid");
    let header = format!("{HEADER}\n");
    let first = r#"{"ms":0,"cars":[[77,0,0,0],[5,10,0,0]]}"#;
    let next = r#"{"ms":40,"cars":[[77,0,0,0],[5,10,0,0]]}"#;
    let prefix = format!("{header}{first}\n");
    for (input, expected) in [
        (header.replace("barcelona", "monza"), "circuit ID"),
        (header.clone() + next, "Start at 0"),
        (prefix.clone() + first, "Start at 0"),
        (prefix.clone() + &next.replace("40", "101"), "Start at 0"),
        (prefix.clone() + &next.replace("[5,", "[77,"), "distinct"),
        (prefix.clone() + &next.replace("[5,", "[6,"), "cars changed"),
        (prefix.clone() + &next.replace("[77,", "[9,"), "player"),
        (prefix.clone() + &next.replace("10,", "100001,"), "100 km"),
        (
            prefix.clone() + r#"{"ms":40,"cars":[],"cars":[]}"#,
            "duplicate",
        ),
        (prefix.clone() + "[]", "JSON object"),
        (prefix.clone() + &" ".repeat(16385), "16 KiB"),
    ] {
        let err = dir.run(&input, false);
        assert!(err.contains(expected), "{err}");
    }
    let mut moved = prefix.clone();
    for ms in (100..=600).step_by(100) {
        writeln!(moved, r#"{{"ms":{ms},"cars":[[77,0,0,0],[5,{ms},0,0]]}}"#).unwrap();
    }
    assert!(dir.run(&moved, false).contains("parked"));
    for splits in [
        "[5,1,0]",
        "[5,1,41]",
        "[5,0,40]",
        "[9,2,40]",
        "[5,1,40],[5,2,40]",
    ] {
        let input = format!(
            r#"{prefix}{},"splits":[{splits}]}}"#,
            next.trim_end_matches('}')
        );
        assert!(dir.run(&input, false).contains("one split"));
    }
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 1);
}

#[test]
fn check_all_boxes_and_report_a_wall_through_the_first_box() {
    let dir = Folder::new("walls");
    dir.run(&session(), true);
    let lane = dir.text(LANE);
    let layout: Value = serde_json::from_str(&lane).unwrap();
    let check = |walls: Value| {
        fs::write(dir.0.join(WALLS), walls.to_string()).unwrap();
        Command::new(env!("CARGO_BIN_EXE_driver"))
            .current_dir(&dir.0)
            .args(["--check-pit-walls", "barcelona", ".", WALLS])
            .env_remove("LOCALAPPDATA")
            .output()
            .unwrap()
    };
    for walls in [
        json!({"track":"monza","segments":[[[0,0],[0,1]]]}),
        json!({"track":"barcelona","segments":[]}),
        json!({"track":"barcelona","segments":[[[1,2],[1,2]]]}),
        json!({"track":"barcelona","segments":[[[1,2],[3,4,5]]]}),
    ] {
        let output = check(walls);
        assert!(!output.status.success() && output.stdout.is_empty());
    }
    let output = check(json!({"track":"barcelona","segments":[[[9000,0],[9000,10]]]}));
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let report: Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(report["hz"], 400);
    let cars = report["cars"].as_array().unwrap();
    assert_eq!(cars.len(), 6);
    for (i, r) in cars.iter().enumerate() {
        assert_eq!(r["slot"], i + 1);
        let join = r["joinTick"].as_u64().unwrap();
        assert!(join > 0 && r["tick"].as_u64().unwrap() <= join);
        assert!((1..=join).contains(&r["boundEndTick"].as_u64().unwrap()));
        let bound = r["lowerBoundM"].as_f64().unwrap();
        assert!(bound > 0. && bound <= r["sampleGapM"].as_f64().unwrap());
    }
    let p = &layout["boxes"][0]["position"];
    let x = p[0].as_f64().unwrap();
    let z = p[2].as_f64().unwrap();
    let output =
        check(json!({"track":"barcelona","segments":[[[9000,0],[9000,10]],[[x,z],[x+1.,z]]]}));
    assert!(!output.status.success());
    let hit: Value = serde_json::from_slice(&output.stdout).unwrap();
    let first = &hit["cars"][0];
    assert_eq!(first["segment"], 1);
    assert_eq!(first["tick"], 0);
    assert_eq!(first["sampleGapM"], 0.);
    assert_eq!(first["lowerBoundM"], 0.);
    for (a, b) in cars.iter().zip(hit["cars"].as_array().unwrap()) {
        assert_eq!(a["joinTick"], b["joinTick"]);
    }
    // The turn out of the box must also pass the check after release.
    let end = layout["limitEnd"].as_u64().unwrap() as usize;
    let x = layout["lane"][end][0].as_f64().unwrap();
    let z = layout["lane"][end][2].as_f64().unwrap();
    let crossing = check(json!({"track":"barcelona","segments":[
        [[x-2.,z],[x+2.,z]],[[x,z-2.],[x,z+2.]]
    ]}));
    assert!(!crossing.status.success());
    let crossed: Value = serde_json::from_slice(&crossing.stdout).unwrap();
    let rows = crossed["cars"].as_array().unwrap();
    assert_eq!(rows.len(), cars.len());
    for row in rows {
        assert_eq!(row["sampleGapM"], 0.);
        let tick = row["tick"].as_u64().unwrap();
        assert!(tick > 0 && tick < row["joinTick"].as_u64().unwrap());
    }
    assert_eq!(dir.text(LANE), lane);
}
