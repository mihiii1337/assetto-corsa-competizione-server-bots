//! Run the offline driver with the example pit layout on two circuits.
use serde_json::{json, Value};
use server_bots_sim::{mixed_course::mixed_loop, test_course::course_with_laps, trajectory};
use std::{
    fs::{self, File},
    io::{BufRead, BufReader, Write},
    path::{Path, PathBuf},
    process::{Child, ChildStdout, Command, Stdio},
};

const LAYOUT: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/examples/mixed-pits.json");

struct Input(PathBuf);

impl Input {
    fn new(name: &str, bytes: &[u8]) -> Self {
        let path = std::env::temp_dir().join(format!("pit layout {} {name}", std::process::id()));
        let mut file = File::create_new(&path).unwrap();
        let input = Self(path);
        file.write_all(bytes).unwrap();
        input
    }
}

impl Drop for Input {
    fn drop(&mut self) {
        let _ = fs::remove_file(&self.0);
    }
}

fn driver() -> Command {
    let mut command = Command::new(env!("CARGO_BIN_EXE_driver"));
    command.arg("--field");
    command
}

#[test]
fn reject_a_missing_file_or_an_invalid_box_before_the_first_command() {
    let mut layout: Value = serde_json::from_str(&fs::read_to_string(LAYOUT).unwrap()).unwrap();
    layout["speedLimitKmh"] = json!(55);
    let limit = Input::new("limit.json", &serde_json::to_vec(&layout).unwrap());
    layout.as_object_mut().unwrap().remove("speedLimitKmh");
    layout["boxes"][2]["points"] = json!([]);
    let invalid = Input::new("invalid.json", &serde_json::to_vec(&layout).unwrap());
    let malformed = Input::new("malformed.json", b"{");
    let missing = invalid.0.with_extension("missing");
    for path in [&invalid.0, &malformed.0, &missing, &limit.0] {
        let output = driver().arg("--pits").arg(path).output().unwrap();
        assert!(!output.status.success(), "accepted {path:?}");
        assert!(output.stdout.is_empty());
        assert!(!output.stderr.is_empty());
    }
}

struct Driver {
    child: Child,
    replies: BufReader<ChildStdout>,
}

impl Driver {
    fn start(recording: Option<&Path>) -> Self {
        Self::with_layout(recording, Path::new(LAYOUT))
    }

    fn with_layout(recording: Option<&Path>, layout: &Path) -> Self {
        let mut command = driver();
        if let Some(path) = recording {
            command.arg(path).arg("140");
        }
        let mut child = command
            .arg("--pits")
            .arg(layout)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .unwrap();
        let replies = BufReader::new(child.stdout.take().unwrap());
        Self { child, replies }
    }

    fn send(&mut self, command: Value) -> Value {
        writeln!(self.child.stdin.as_mut().unwrap(), "{command}").unwrap();
        let mut line = String::new();
        assert!(self.replies.read_line(&mut line).unwrap() > 0, "{command}");
        serde_json::from_str(&line).unwrap()
    }

    fn run(&mut self, command: Value) -> Value {
        let reply = self.send(command);
        assert_eq!(reply["ok"], true, "{reply}");
        reply
    }

    fn advance(&mut self, epoch: u32) -> Value {
        self.run(json!({"op":"advance","epoch":epoch,"ticks":400}))
    }

    fn finish(mut self) {
        self.child.stdin.take();
        assert!(self.child.wait().unwrap().success());
    }
}

fn pits(session: &str, epoch: u32, slot: u8) -> Value {
    json!({"op":"pits","session":session,"epoch":epoch,"releaseMs":2000,
        "cars":[{"number":71,"slot":slot}]})
}

#[test]
fn use_the_configured_limit_for_assigned_boxes_and_late_arrivals() {
    let mut layout: Value = serde_json::from_str(&fs::read_to_string(LAYOUT).unwrap()).unwrap();
    layout["speedLimitKmh"] = json!(50);
    let file = Input::new("50.json", &serde_json::to_vec(&layout).unwrap());
    let mut field = Driver::with_layout(None, &file.0);
    field.run(pits("qualifying", 1, 2));
    field.run(json!({"op":"assign","epoch":1,"cars":[{"number":71,"slot":24}]}));
    let mut peaks = [0_f64; 2];
    for second in 1..=35 {
        if second == 8 {
            field.run(json!({"op":"join","epoch":1,"car":{"number":72,"slot":7}}));
        }
        let reply = field.advance(1);
        for (index, car) in reply["cars"].as_array().unwrap().iter().enumerate() {
            if car["stage"] == "pit" {
                peaks[index] = peaks[index].max(car["speedKmh"].as_f64().unwrap());
            }
        }
    }
    assert!(peaks.iter().all(|v| (49.6..50.).contains(v)), "{peaks:?}");
    field.finish();
}

#[test]
fn setting_60_kmh_preserves_the_default_run() {
    let mut layout: Value = serde_json::from_str(&fs::read_to_string(LAYOUT).unwrap()).unwrap();
    layout["speedLimitKmh"] = json!(60);
    let file = Input::new("60.json", &serde_json::to_vec(&layout).unwrap());
    let mut default = Driver::start(None);
    let mut explicit = Driver::with_layout(None, &file.0);
    let command = pits("practice", 1, 24);
    assert_eq!(default.run(command.clone()), explicit.run(command));
    for _ in 0..20 {
        assert_eq!(default.advance(1), explicit.advance(1));
    }
    default.finish();
    explicit.finish();
}

#[test]
fn a_missing_route_preserves_the_session_and_does_not_restrict_the_race_grid() {
    let mut field = Driver::start(None);
    let start = field.run(pits("practice", 1, 24));
    let car = &start["cars"][0];
    assert_eq!(car["stationM"], -89.);
    let line = mixed_loop();
    let [x, z] = line[0];
    let (sin, cos) = (line[1][1] - z).atan2(line[1][0] - x).sin_cos();
    let offset = (car["zM"].as_f64().unwrap() - z) * cos - (car["xM"].as_f64().unwrap() - x) * sin;
    assert!((offset - 16.).abs() < 1e-6);
    let held = field.advance(1);
    let invalid = field.send(json!({"op":"assign","epoch":1,
        "cars":[{"number":71,"slot":2},{"number":92,"slot":9}]}));
    assert_eq!(invalid["ok"], false);
    let next = field.advance(1);
    assert_eq!(next["cars"], held["cars"]);
    assert_eq!(next["tick"], 800);

    let moving = field.advance(1);
    assert_eq!(moving["phase"], "open");
    assert!(moving["cars"][0]["speedKmh"].as_f64().unwrap() > 0.);
    assert_eq!(field.send(pits("qualifying", 2, 9))["ok"], false);
    let join = |slot| json!({"op":"join","epoch":1,"car":{"number":92,"slot":slot}});
    assert_eq!(field.send(join(9))["ok"], false);
    let joined = field.run(join(7));
    assert_eq!(joined["session"], "practice");
    assert_eq!(joined["tick"], moving["tick"]);
    assert_eq!(joined["cars"][0], moving["cars"][0]);
    assert_eq!(joined["cars"][1]["stationM"], -46.25);

    let reset = field.run(pits("qualifying", 2, 7));
    assert_eq!(reset["session"], "qualifying");
    let assigned = field.run(json!({"op":"assign","epoch":2,"cars":[{"number":71,"slot":2}]}));
    assert_eq!(assigned["cars"][0]["stationM"], -12.3);
    let grid = field.run(
        json!({"op":"grid","epoch":3,"releaseMs":1000,"greenMs":7000,
        "cars":[{"number":71,"slot":9}]}),
    );
    assert_eq!(grid["session"], "race");
    assert_eq!(grid["cars"][0]["slot"], 9);
    let race = field.run(json!({"op":"assign","epoch":3,"cars":[{"number":71,"slot":1}]}));
    assert_eq!(race["cars"][0]["slot"], 1);
    assert!(race["cars"][0].get("stage").is_none());
    assert_eq!(field.advance(3)["cars"][0]["slot"], 1);
    field.finish();
}

fn check_lap(recording: Option<&Path>, session: &str) {
    let mut field = Driver::start(recording);
    let start = field.run(pits(session, 1, 2));
    let car = &start["cars"][0];
    assert_eq!(car["stationM"], -12.3);
    assert_eq!(
        car["grade"].as_f64().unwrap().abs() > 0.005,
        recording.is_some()
    );
    let mut out_lap = false;
    for _ in 0..160 {
        let reply = field.advance(1);
        let car = &reply["cars"][0];
        let station = car["stationM"].as_f64().unwrap();
        assert_eq!(car["stage"] == "pit", station < 24.75);
        if station < 24.75 {
            assert!(car["speedKmh"].as_f64().unwrap() <= 60.);
        }
        out_lap |= car["stage"] == "outLap" && station > 185.;
        if let Some(lap) = reply["laps"].as_array().unwrap().first() {
            assert!(out_lap);
            assert_eq!(car["stage"], "timed");
            assert_eq!(lap["slot"], 2);
            assert_eq!(lap["number"], 71);
            assert_eq!(lap["valid"], true);
            assert_eq!(car["completed"], 1);
            assert_eq!(car["bestMs"], lap["elapsedMs"]);
            field.finish();
            return;
        }
    }
    panic!("No timed lap in {session}.");
}

#[test]
fn complete_a_practice_lap_on_mixed() {
    check_lap(None, "practice");
}

#[test]
fn complete_a_qualifying_lap_on_a_recorded_oval() {
    // Sample the oval every 0.2 m. A 1% slope identifies the recorded road.
    let mut csv = Vec::new();
    writeln!(csv, "{}", trajectory::HEADER).unwrap();
    for (i, pair) in course_with_laps(1., 1).windows(2).enumerate() {
        for j in 0..5 {
            let t = j as f64 / 5.;
            let [x, z] = [0, 1].map(|k| pair[0][k] + t * (pair[1][k] - pair[0][k]));
            writeln!(csv, "{},{x},{},{z}", 5 * i + j, 100. + 0.01 * x).unwrap();
        }
    }
    let recording = Input::new("oval.csv", &csv);
    check_lap(Some(&recording.0), "qualifying");
}
