//! Check the optional timing reports from the standalone driver.
use serde_json::{json, Value};
use server_bots_sim::{test_course::course_with_laps, trajectory};
use std::{
    fs::{self, File},
    io::{BufRead, BufReader, Write},
    path::PathBuf,
    process::{Command, Stdio},
};

const LAYOUT: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/examples/mixed-pits.json");

fn run(args: &[&str], commands: &[Value]) -> Vec<Value> {
    let mut child = Command::new(env!("CARGO_BIN_EXE_driver"))
        .arg("--field")
        .args(args)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let mut lines = BufReader::new(child.stdout.take().unwrap()).lines();
    let mut replies = Vec::new();
    for command in commands {
        writeln!(child.stdin.as_mut().unwrap(), "{command}").unwrap();
        let reply: Value = serde_json::from_str(&lines.next().unwrap().unwrap()).unwrap();
        assert_eq!(reply["ok"], true, "{reply}");
        replies.push(reply);
    }
    child.stdin.take();
    assert!(lines.next().is_none());
    assert!(child.wait().unwrap().success());
    replies
}

fn advance(epoch: u32, ticks: u32) -> Value {
    json!({"op":"advance","epoch":epoch,"ticks":ticks})
}

// Recalculate each split from successive crossings. The finish also
// starts the next lap, so there must be only one sector 0 per entrant.
fn check(replies: &[Value], number: u16, slot: u8, origin: u32) -> Vec<u64> {
    let mut times = Vec::new();
    let mut start = 0;
    let mut splits = [0; 3];
    let mut previous = 0;
    for reply in replies {
        let tick = reply["tick"].as_u64().unwrap();
        let mut laps = reply["laps"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|l| l["number"] == number);
        for event in reply["crossings"].as_array().unwrap() {
            if event["number"] != number {
                continue;
            }
            let time = event["timeMs"].as_u64().unwrap();
            assert!(tick > previous && (previous * 5 / 2..=(tick * 5).div_ceil(2)).contains(&time));
            let sector = if let Some(&last) = times.last() {
                assert!(time > last);
                let i = (times.len() - 1) % 3;
                splits[i] = time - last;
                i + 1
            } else {
                start = time;
                0
            };
            assert_eq!(
                *event,
                json!({
                    "number":number, "slot":slot, "sector":sector, "valid":true,
                    "startMs":start, "timeMs":time, "stampMs":origin.wrapping_add(time as u32),
                    "splitsMs":splits, "invalid":null
                })
            );
            if sector == 3 {
                let lap = laps.next().unwrap();
                assert_eq!(lap["slot"], slot);
                assert_eq!(lap["finishMs"], time);
                assert_eq!(lap["sectorsMs"], json!(splits));
                assert_eq!(lap["elapsedMs"], time - start);
                assert_eq!(lap["valid"], event["valid"]);
                start = time;
                splits = [0; 3];
            }
            times.push(time);
        }
        assert!(laps.next().is_none());
        previous = tick;
    }
    assert!(times.len() >= 4, "No complete lap for car {number}.");
    times
}

#[test]
fn reports_follow_the_assigned_cars_across_clock_wrap_and_stop_on_a_new_grid() {
    let origin = u32::MAX - 44_999;
    let mut commands = vec![
        json!({"op":"grid","epoch":1,"startMs":origin,"releaseMs":3000,"greenMs":7000,
            "cars":[{"number":6,"slot":1}]}),
        advance(1, 173),
        json!({"op":"assign","epoch":1,"cars":[{"number":720,"slot":24},{"number":6,"slot":3}]}),
        advance(1, 227),
    ];
    commands.extend(vec![advance(1, 400); 159]);
    let reset = commands.len();
    commands.push(
        json!({"op":"grid","epoch":2,"releaseMs":1000,"greenMs":40000,
        "cars":[{"number":720,"slot":1}]}),
    );
    commands.extend(vec![advance(2, 400); 25]);
    let mut default = run(&["--timing", "default"], &commands);
    let moved = run(&["--timing", "130", "690", "1570"], &commands);
    for (number, slot) in [(720, 24), (6, 3)] {
        let a = check(&default[..reset], number, slot, origin);
        let b = check(&moved[..reset], number, slot, origin);
        assert!(a[0] < 45_000 && a[3] > 45_000 && a.len() >= 7);
        // The new start and second sector line are farther along the road.
        assert!(b[0] > a[0] && b[1] < a[1] && b[2] > a[2] && b[3] > a[3]);
    }
    for replies in [&default, &moved] {
        let last = replies.last().unwrap();
        assert_eq!(last["phase"], "formation");
        assert!(last["cars"][0]["stationM"].as_f64().unwrap() > 130.);
        assert!(replies[reset..].iter().all(|r| r["crossings"] == json!([])));
    }
    for reply in &mut default {
        reply.as_object_mut().unwrap().remove("crossings");
    }
    for (timed, plain) in default.iter().zip(run(&[], &commands)) {
        assert_eq!(*timed, plain);
    }
}

#[test]
fn a_late_pit_entry_gets_a_fresh_clock_and_skips_the_line_during_merge() {
    let mut commands = vec![json!({"op":"pits","session":"practice","epoch":1,
        "releaseMs":0,"cars":[{"number":71,"slot":2}]})];
    commands.extend(vec![advance(1, 400); 100]);
    let leave = commands.len();
    commands.push(json!({"op":"leave","epoch":1,"number":71}));
    commands.push(json!({"op":"join","epoch":1,"car":{"number":92,"slot":2}}));
    commands.extend(vec![advance(1, 400); 160]);
    let replies = run(&["--timing", "default", "--pits", LAYOUT], &commands);
    assert!(replies[..leave]
        .iter()
        .any(|r| r["crossings"][0]["sector"] == 0));
    assert_eq!(replies[leave]["crossings"], json!([]));
    for reply in &replies[leave + 1..] {
        let car = &reply["cars"][0];
        for event in reply["crossings"].as_array().unwrap() {
            assert_eq!(event["number"], 92);
        }
        if car["stationM"].as_f64().unwrap() < 2100. {
            assert_eq!(reply["crossings"], json!([]));
        }
    }
    check(&replies[leave + 1..], 92, 2, 0);
}

struct Recording(PathBuf);

impl Drop for Recording {
    fn drop(&mut self) {
        let _ = fs::remove_file(&self.0);
    }
}

fn oval() -> Recording {
    let mut csv = Vec::new();
    writeln!(csv, "{}", trajectory::HEADER).unwrap();
    for (i, pair) in course_with_laps(1., 1).windows(2).enumerate() {
        for j in 0..4 {
            let t = j as f64 / 4.;
            let [x, z] = [0, 1].map(|k| pair[0][k] + t * (pair[1][k] - pair[0][k]));
            writeln!(csv, "{},{x},{},{z}", 4 * i + j, x * 0.01).unwrap();
        }
    }
    let path = std::env::temp_dir().join(format!("sector reports {}.csv", std::process::id()));
    let mut file = File::create_new(&path).unwrap();
    let recording = Recording(path);
    file.write_all(&csv).unwrap();
    recording
}

#[test]
fn one_batch_keeps_all_three_lines_near_the_exit_on_a_recorded_oval() {
    let recording = oval();
    let mut commands = vec![json!({"op":"pits","session":"qualifying","epoch":1,
        "releaseMs":0,"cars":[{"number":71,"slot":2}]})];
    commands.extend(vec![advance(1, 400); 90]);
    let args = [
        recording.0.to_str().unwrap(),
        "140",
        "--pits",
        LAYOUT,
        "--timing",
        "210",
        "211",
        "212",
    ];
    let replies = run(&args, &commands);
    assert!(replies[0]["cars"][0]["grade"].as_f64().unwrap().abs() > 0.005);
    let times = check(&replies, 71, 2, 0);
    assert!(times[0] < 30_000);
    let first = replies
        .iter()
        .position(|r| r["crossings"][0]["sector"] == 0)
        .unwrap();
    let batch = &replies[first]["crossings"];
    assert_eq!(batch.as_array().unwrap().len(), 3);

    // Repeat the same second one step at a time.
    commands.truncate(first);
    commands.extend(vec![advance(1, 1); 400]);
    let steps = run(&args, &commands);
    let mut events = Vec::new();
    for pair in steps[first - 1..].windows(2) {
        for crossing in pair[1]["crossings"].as_array().unwrap() {
            let line = 210. + events.len() as f64;
            assert!(pair[0]["cars"][0]["stationM"].as_f64().unwrap() < line);
            assert!(pair[1]["cars"][0]["stationM"].as_f64().unwrap() >= line);
            events.push(crossing);
        }
    }
    assert_eq!(*batch, json!(events));
}
