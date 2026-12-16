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
