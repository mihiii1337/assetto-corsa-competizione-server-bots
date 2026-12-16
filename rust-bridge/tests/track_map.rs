//! Pass a synthetic map to the offline driver. No local map data is necessary.
mod common;
use serde_json::json;
use std::{
    fs::{self, File},
    path::PathBuf,
    process::Command,
};

struct Map(PathBuf);
impl Drop for Map {
    fn drop(&mut self) {
        let _ = fs::remove_file(&self.0);
    }
}

#[test]
fn a_racing_line_uses_its_own_sector_file_or_keeps_local_timing() {
    use std::io::Write;
    let path = |suffix: &str| {
        std::env::temp_dir().join(format!("local lap {}{suffix}", std::process::id()))
    };
    let line = path("-raceline.csv");
    let mut csv = File::create_new(&line).unwrap();
    let line = Map(line);
    let points = server_bots_sim::mixed_course::mixed_loop();
    writeln!(csv, "x,z").unwrap();
    for [x, z] in &points {
        writeln!(csv, "{x},{z}").unwrap();
    }
    drop(csv);
    let json_path = path(".json");
    let json_file = File::create_new(&json_path).unwrap();
    let outline = Map(json_path);
    serde_json::to_writer(json_file, &json!({"points":points})).unwrap();
    let mut commands = vec![json!({"op":"grid","epoch":1,"releaseMs":0,"greenMs":3000,
        "cars":[{"number":6,"slot":1}]})
    .to_string()];
    commands.extend(vec![
        json!({"op":"advance","epoch":1,"ticks":400})
            .to_string();
        180
    ]);
    let drive = |map: &Map| {
        common::run_with(
            &commands,
            &["--map", map.0.to_str().unwrap(), "--timing", "default"],
        )
    };
    let default = drive(&outline);
    assert_eq!(drive(&line), default);
    let segments = path("-segments.json");
    let file = File::create_new(&segments).unwrap();
    let sectors = Map(segments);
    serde_json::to_writer(file, &json!({"segments":[]})).unwrap();
    assert_eq!(drive(&line), default);
    fs::write(&sectors.0, r#"{"sectors":{"s1End":0.26,"s2End":0.71}}"#).unwrap();
    fs::write(
        &outline.0,
        json!({"points":points,"timingFromFirstPoint":[0.26,0.71]}).to_string(),
    )
    .unwrap();
    let timed = drive(&line);
    assert!(timed.iter().all(|r| r["ok"] == true));
    assert!(timed.iter().any(|r| r["laps"][0]["valid"] == true));
    assert!(timed != default);
    assert_eq!(timed, drive(&outline));
    for args in [vec!["--timing", "100", "800", "1415"], vec![]] {
        if args.is_empty() {
            fs::write(&sectors.0, r#"{"sectors":{"s1End":0.88,"s2End":0.71}}"#).unwrap();
        }
        let result = Command::new(env!("CARGO_BIN_EXE_driver"))
            .args(["--field", "--map"])
            .arg(&line.0)
            .args(args)
            .output()
            .unwrap();
        assert!(!result.status.success());
        assert!(result.stdout.is_empty());
    }
}

#[test]
fn add_height_to_a_timed_map_from_a_separate_drive() {
    use std::io::{BufWriter, Write};
    let create = |suffix: &str| {
        let path = std::env::temp_dir().join(format!("hill {}{suffix}", std::process::id()));
        let file = File::create_new(&path).unwrap();
        (Map(path), BufWriter::new(file))
    };
    let (map, mut line) = create("-raceline.csv");
    let points = server_bots_sim::mixed_course::mixed_loop();
    writeln!(line, "x,z").unwrap();
    for [x, z] in &points {
        writeln!(line, "{x},{z}").unwrap();
    }
    drop(line);
    let (_timing, file) = create("-segments.json");
    serde_json::to_writer(file, &json!({"sectors":{"s1End":0.26,"s2End":0.71}})).unwrap();
    let args = [
        "--map",
        map.0.to_str().unwrap(),
        "--timing",
        "default",
        "--motion",
        "400",
    ];
    let mut commands = vec![json!({"op":"grid","epoch":1,"releaseMs":0,"greenMs":3000,
        "cars":[{"number":6,"slot":1}]})
    .to_string()];
    commands.extend(vec![
        json!({"op":"advance","epoch":1,"ticks":400})
            .to_string();
        180
    ]);
    let flat = common::run_with(&commands, &args);
    let (recording, mut file) = create("-positions.csv");
    writeln!(file, "tick,x_m,y_m,z_m").unwrap();
    let path = server_bots_sim::driver::CircuitLine::new(&points).unwrap();
    for tick in 0..((path.length_m() + 60.) * 5.) as usize {
        let [x, z] = path.point((42. + tick as f64 / 5.).rem_euclid(path.length_m()));
        writeln!(file, "{tick},{x},{},{z}", 200. + 0.02 * x).unwrap();
    }
    drop(file);
    let hill = common::run_with(&commands, &args);
    assert_eq!(hill[0]["cars"][0]["xM"], flat[0]["cars"][0]["xM"]);
    assert_eq!(hill[0]["cars"][0]["zM"], flat[0]["cars"][0]["zM"]);
    assert!(hill.iter().any(|r| r["laps"][0]["valid"] == true));
    assert!(hill
        .iter()
        .any(|r| r["cars"][0]["grade"].as_f64().unwrap().abs() > 0.01));
    for row in &hill[1..] {
        let car = &row["motion"][0]["cars"][0];
        let y = car["yM"].as_f64().unwrap();
        let x = car["xM"].as_f64().unwrap();
        assert!((y - 200. - 0.02 * x).abs() < 0.15);
    }
    fs::write(&recording.0, "tick,x_m,y_m,z_m\n0,0,0,0\n1,0,0,0\n").unwrap();
    let failure = Command::new(env!("CARGO_BIN_EXE_driver"))
        .arg("--field")
        .args(args)
        .output()
        .unwrap();
    assert!(!failure.status.success());
    assert!(String::from_utf8_lossy(&failure.stderr).contains("-positions.csv"));
    assert!(failure.stdout.is_empty());
}

#[test]
fn a_local_outline_sets_the_grid_and_accepts_timing_and_motion() {
    let path = std::env::temp_dir().join(format!("local outline {}.json", std::process::id()));
    let file = File::create_new(&path).unwrap();
    let map = Map(path);
    let mut points = server_bots_sim::mixed_course::mixed_loop();
    for p in &mut points {
        p[0] += 10_000.;
    }
    serde_json::to_writer(file, &json!({"points":points})).unwrap();
    let mut commands = vec![
        json!({"op":"grid","epoch":1,"releaseMs":1000,"greenMs":15000,
               "cars":[{"number":720,"slot":1}]})
        .to_string(),
    ];
    commands.extend(vec![
        json!({"op":"advance","epoch":1,"ticks":400})
            .to_string();
        120
    ]);
    let path = map.0.to_str().unwrap();
    let grid = common::run(&commands[..1]);
    assert!(grid[0]["cars"][0]["xM"].as_f64().unwrap() < 5000.);
    let results = common::run_with(
        &commands,
        &[
            "--motion", "400", "--map", path, "--timing", "100", "800", "1415",
        ],
    );
    for row in &results {
        assert_eq!(row["ok"], true, "{row}");
        assert!(row["cars"][0]["xM"].as_f64().unwrap() > 5000.);
    }
    let last = results.last().unwrap();
    assert_eq!(last["phase"], "green");
    assert_eq!(last["motion"].as_array().unwrap().len(), 1);
    assert!(last["cars"][0]["completed"].as_u64().unwrap() >= 1);
    assert!(results
        .iter()
        .any(|r| !r["crossings"].as_array().unwrap().is_empty()));
    for args in [
        &["--map", path, "--timing", "100", "800", "40000"][..],
        &["--map", path, "--map", path],
        &["--map", path, "640"],
    ] {
        let output = Command::new(env!("CARGO_BIN_EXE_driver"))
            .arg("--field")
            .args(args)
            .output()
            .unwrap();
        assert!(!output.status.success());
        assert!(output.stdout.is_empty());
    }
}
