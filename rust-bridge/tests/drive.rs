//! A drive returns one flushed line per interval on the existing field pipe.
use serde_json::{json, Value};
use std::{
    io::{BufRead, BufReader, Write},
    process::{Command, Stdio},
};

fn run(commands: &[Value]) -> Vec<Vec<Value>> {
    let mut child = Command::new(env!("CARGO_BIN_EXE_driver"))
        .args(["--field", "--motion", "7", "--timing", "default"])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let mut lines = BufReader::new(child.stdout.take().unwrap()).lines();
    let mut replies = Vec::new();
    for command in commands {
        writeln!(child.stdin.as_mut().unwrap(), "{command}").unwrap();
        let mut stream = Vec::new();
        loop {
            let reply: Value = serde_json::from_str(&lines.next().unwrap().unwrap()).unwrap();
            let more = reply["ok"] == true && reply["driveEnd"] == false;
            stream.push(reply);
            if !more {
                break;
            }
        }
        replies.push(stream);
    }
    child.stdin.take();
    assert!(lines.next().is_none());
    assert!(child.wait().unwrap().success());
    replies
}

fn grid() -> Value {
    json!({"op":"grid","epoch":1,"releaseMs":30,"greenMs":1500,
           "cars":[{"number":6,"slot":3}]})
}

fn drive(ticks: u32) -> Value {
    json!({"op":"drive","epoch":1,"ticks":ticks})
}

#[test]
fn a_short_last_reply_preserves_the_sampling_clock_on_the_next_command() {
    let replies = run(&[
        grid(),
        drive(25),
        drive(12),
        json!({"op":"advance","epoch":1,"ticks":1}),
    ]);
    let status: Vec<_> = replies[1..3]
        .iter()
        .flatten()
        .map(|r| {
            assert_eq!(r["ok"], true);
            (
                r["tick"].as_u64().unwrap(),
                r["driveEnd"].as_bool().unwrap(),
            )
        })
        .collect();
    assert_eq!(status, [(12, false), (24, false), (25, true), (37, true)]);
    let samples: Vec<_> = replies[1..3]
        .iter()
        .flatten()
        .flat_map(|r| r["motion"].as_array().unwrap())
        .map(|s| s["tick"].as_u64().unwrap())
        .collect();
    assert_eq!(samples, [7, 14, 21, 28, 35]);
    assert_eq!(replies[3][0]["tick"], 38);
    assert!(replies[3][0].get("driveEnd").is_none());
}

#[test]
fn stop_at_the_first_tick_on_or_after_the_pit_session_end() {
    for (name, end, final_tick) in [("practice", 60, 24), ("qualifying", 61, 25)] {
        let replies = run(&[
            json!({"op":"pits","epoch":1,"session":name,"releaseMs":0,
                   "flagMs":30,"endMs":end,"cars":[{"number":6,"slot":2}]}),
            drive(60),
            drive(1),
        ]);
        assert_eq!(replies[1].len(), if end == 60 { 2 } else { 3 });
        let last = replies[1].last().unwrap();
        assert_eq!(last["phase"], "ended");
        assert_eq!(last["tick"], final_tick);
        assert_eq!(last["driveEnd"], true);
        assert_eq!(last["results"][0]["slot"], 2);
        assert_eq!(replies[2][0]["ok"], false);
    }
}

#[test]
fn stop_on_the_race_deadline_and_accept_the_next_grid() {
    let mut race = grid();
    race["flagMs"] = json!(1501);
    race["endMs"] = json!(1531);
    let mut next = grid();
    next["epoch"] = json!(2);
    let replies = run(&[
        race,
        json!({"op":"advance","epoch":1,"ticks":400}),
        json!({"op":"advance","epoch":1,"ticks":200}),
        drive(24_000),
        next,
        json!({"op":"drive","epoch":2,"ticks":1}),
    ]);
    assert_eq!(replies[3].len(), 2);
    assert_eq!(replies[3][0]["tick"], 612);
    assert_eq!(replies[3][0]["driveEnd"], false);
    assert_eq!(replies[3][1]["tick"], 613);
    assert_eq!(replies[3][1]["phase"], "ended");
    assert_eq!(replies[3][1]["driveEnd"], true);
    assert_eq!(replies[4][0]["tick"], 0);
    assert_eq!(replies[5][0]["tick"], 1);
    assert_eq!(replies[5][0]["driveEnd"], true);
}

#[test]
fn reject_bad_durations_epochs_and_traffic_without_moving() {
    let replies = run(&[
        drive(1),
        grid(),
        drive(0),
        drive(24_001),
        json!({"op":"drive","epoch":1,"ticks":1.5}),
        json!({"op":"drive","epoch":2,"ticks":1}),
        json!({"op":"drive","epoch":1,"ticks":1,"traffic":{"tick":0,"cars":[]}}),
        json!({"op":"advance","epoch":1,"ticks":1,"traffic":{"tick":0,"cars":[
            {"number":9,"xM":10000.,"zM":20000.,"vxMps":0.,"vzMps":0.,"yawRad":0.}
        ]}}),
        drive(12),
        json!({"op":"advance","epoch":1,"ticks":1,"traffic":{"tick":1,"cars":[]}}),
        drive(1),
    ]);
    for index in [0, 2, 3, 4, 5, 6, 8] {
        assert_eq!(replies[index].len(), 1);
        assert_eq!(replies[index][0]["ok"], false, "{index}");
    }
    assert_eq!(replies[7][0]["tick"], 1);
    assert_eq!(replies[9][0]["tick"], 2);
    assert_eq!(replies[10][0]["tick"], 3);
    assert_eq!(replies[10][0]["driveEnd"], true);
}
