//! Check session limits against the same cars on an unrestricted run.
use serde_json::{json, Value};
use std::{
    io::{BufRead, BufReader, Write},
    process::{Command, Stdio},
};

fn run(commands: &[Value]) -> Vec<Value> {
    // Place two sectors close to the line. An unwanted new lap can
    // otherwise go undetected in the batch that includes the finish.
    let mut child = Command::new(env!("CARGO_BIN_EXE_driver"))
        .args(["--field", "--timing", "140", "141", "142"])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let mut lines = BufReader::new(child.stdout.take().unwrap()).lines();
    let mut replies = Vec::new();
    for command in commands {
        writeln!(child.stdin.as_mut().unwrap(), "{command}").unwrap();
        replies.push(serde_json::from_str(&lines.next().unwrap().unwrap()).unwrap());
    }
    child.stdin.take();
    assert!(lines.next().is_none());
    assert!(child.wait().unwrap().success());
    replies
}

fn grid() -> Value {
    json!({"op":"grid","epoch":1,"releaseMs":3000,"greenMs":7000,
        "startMs":u32::MAX - 44_999,
        "cars":[{"number":6,"slot":24},{"number":720,"slot":3}]})
}

fn pits() -> Value {
    json!({"op":"pits","session":"qualifying","epoch":1,"releaseMs":0,
        "cars":[{"number":6,"slot":24},{"number":901,"slot":7},{"number":720,"slot":3}]})
}

fn advance(ticks: u32) -> Value {
    json!({"op":"advance","epoch":1,"ticks":ticks})
}

fn limited(mut start: Value, flag: u64, end: u64) -> Value {
    start["flagMs"] = flag.into();
    start["endMs"] = end.into();
    start
}

fn drive(start: Value, seconds: usize) -> Vec<Value> {
    let mut commands = vec![start];
    commands.extend(vec![advance(400); seconds]);
    let replies = run(&commands);
    for reply in &replies {
        assert_eq!(reply["ok"], true, "{reply}");
    }
    replies
}

fn events<'a>(replies: &'a [Value], field: &str) -> Vec<&'a Value> {
    replies
        .iter()
        .flat_map(|r| r[field].as_array().unwrap())
        .collect()
}

#[test]
fn only_the_leader_can_end_the_race_and_each_driver_finishes_once() {
    let reference = drive(grid(), 171);
    let laps = events(&reference, "laps");
    assert_eq!(laps.len(), 6);
    // The rear car crosses after the flag but before the leader returns.
    let flag = laps[0]["finishMs"].as_u64().unwrap() + 1;
    assert!(flag < laps[1]["finishMs"].as_u64().unwrap());
    assert_eq!(laps[0]["number"], 720);
    assert_eq!(laps[1]["number"], 6);
    let replies = drive(limited(grid(), flag, 170_001), 171);
    assert_eq!(replies[45]["stampMs"], 0.0);
    assert_eq!(events(&replies, "laps"), &laps[..4]);
    let expected: Vec<_> = events(&reference, "crossings")
        .into_iter()
        .filter(|c| {
            let last = if c["number"] == 720 { laps[2] } else { laps[3] };
            c["timeMs"].as_u64().unwrap() <= last["finishMs"].as_u64().unwrap()
        })
        .collect();
    assert_eq!(events(&replies, "crossings"), expected);
    let (end, before) = replies.split_last().unwrap();
    assert!(before.iter().all(|r| r["results"] == json!([])));
    assert_eq!(end["phase"], "ended");
    assert_eq!(end["tick"], 68_001);
    let mut results = Vec::new();
    for (i, number, slot, first_lap, lap) in
        [(1, 720, 3, laps[0], laps[2]), (0, 6, 24, laps[1], laps[3])]
    {
        let finish = lap["finishMs"].as_u64().unwrap();
        let best = first_lap["elapsedMs"]
            .as_u64()
            .unwrap()
            .min(lap["elapsedMs"].as_u64().unwrap());
        let first = reference
            .iter()
            .position(|batch| batch["laps"].as_array().unwrap().contains(lap))
            .unwrap();
        assert_eq!(
            replies[first - 1]["cars"][i].get("finishMs"),
            Some(&Value::Null)
        );
        for reply in &replies[first..] {
            let car = &reply["cars"][i];
            assert_eq!(car["finishMs"], finish);
            assert_eq!(car["completed"], 2);
            assert_eq!(car["bestMs"], best);
        }
        assert!(
            end["cars"][i]["stationM"].as_f64().unwrap()
                > replies[first]["cars"][i]["stationM"].as_f64().unwrap() + 1000.
        );
        results.push(json!({"number":number,"slot":slot,"completed":2,
            "bestMs":best,"finishMs":finish}));
    }
    assert_eq!(end["results"], json!(results));
}

#[test]
fn the_flag_includes_a_finish_and_the_end_excludes_one_in_a_partial_batch() {
    let reference = drive(grid(), 66);
    let laps = events(&reference, "laps");
    let flag = laps[0]["finishMs"].as_u64().unwrap();
    let end = laps[1]["finishMs"].as_u64().unwrap();
    let start = limited(grid(), flag, end);
    let seconds = end.div_ceil(1000) as usize;
    let replies = drive(start.clone(), seconds);
    assert_eq!(events(&replies, "laps"), &laps[..1]);
    assert!(events(&replies, "crossings")
        .iter()
        .all(|c| c["timeMs"].as_u64().unwrap() < end));
    let last = replies.last().unwrap();
    assert_eq!(last["tick"], (end * 2).div_ceil(5));
    assert_eq!(last["phase"], "ended");
    assert_eq!(
        last["results"],
        json!([
            {"number":720,"slot":3,"completed":1,"bestMs":laps[0]["elapsedMs"],"finishMs":flag},
            {"number":6,"slot":24,"completed":0,"bestMs":null,"finishMs":null}
        ])
    );
    // Repeat the second that contains the flag in 400 single steps.
    let second = flag.div_ceil(1000) as usize;
    let mut commands = vec![start];
    commands.extend(vec![advance(400); second - 1]);
    commands.extend(vec![advance(1); 400]);
    commands.extend(vec![advance(400); seconds - second]);
    let steps = run(&commands);
    for step in &steps[second..second + 400] {
        let phase = if step["tick"].as_u64().unwrap() * 5 >= flag * 2 {
            "flag"
        } else {
            "green"
        };
        assert_eq!(step["phase"], phase);
    }
    for field in ["laps", "crossings"] {
        assert_eq!(events(&steps, field), events(&replies, field));
    }
    assert_eq!(steps.last(), Some(last));
}

#[test]
fn qualifying_allows_running_laps_but_no_start_at_the_flag() {
    let reference = drive(pits(), 136);
    let crossings = events(&reference, "crossings");
    let third = crossings.iter().find(|c| c["number"] == 6).unwrap();
    assert_eq!(third["sector"], 0);
    let flag = third["timeMs"].as_u64().unwrap();
    let laps = events(&reference, "laps");
    assert_eq!(laps.len(), 6);
    let replies = drive(limited(pits(), flag, 135_003), 136);
    assert_eq!(events(&replies, "laps"), &laps[..2]);
    let expected: Vec<_> = crossings
        .into_iter()
        .filter(|c| c["startMs"].as_u64().unwrap() < flag)
        .collect();
    assert_eq!(events(&replies, "crossings"), expected);
    let last = replies.last().unwrap();
    assert_eq!(last["phase"], "ended");
    assert_eq!(
        last["results"],
        json!([
            {"number":720,"slot":3,"completed":1,"bestMs":laps[0]["elapsedMs"],"finishMs":laps[0]["finishMs"]},
            {"number":901,"slot":7,"completed":1,"bestMs":laps[1]["elapsedMs"],"finishMs":laps[1]["finishMs"]},
            {"number":6,"slot":24,"completed":0,"bestMs":null,"finishMs":null}
        ])
    );
    assert_eq!(last["cars"][0]["completed"], 0);
    assert_eq!(last["cars"][0].get("finishMs"), Some(&Value::Null));
    for (i, lap) in [(2, laps[0]), (1, laps[1])] {
        assert_eq!(last["cars"][i]["completed"], 1);
        assert_eq!(last["cars"][i]["bestMs"], lap["elapsedMs"]);
        assert_eq!(last["cars"][i]["finishMs"], lap["finishMs"]);
    }
}

#[test]
fn a_replacement_driver_starts_with_no_results_and_can_set_a_new_time() {
    let mut commands = vec![limited(pits(), 90_000, 150_000)];
    commands.extend(vec![advance(400); 75]);
    commands.extend([
        json!({"op":"leave","epoch":1,"number":720}),
        json!({"op":"join","epoch":1,"car":{"number":84,"slot":3}}),
    ]);
    commands.extend(vec![advance(400); 75]);
    let replies = run(&commands);
    assert_eq!(replies[75]["cars"][2]["completed"], 1);
    let replacement = &replies[77]["cars"][2];
    assert_eq!(replacement["number"], 84);
    assert_eq!(replacement["completed"], 0);
    assert_eq!(replacement.get("bestMs"), Some(&Value::Null));
    let results = replies.last().unwrap()["results"].as_array().unwrap();
    assert_eq!(results.len(), 3);
    // The two drivers with the same best time precede the slower driver
    // in the lowest slot. Neither the input order nor car number decides.
    assert_eq!(results[0]["bestMs"], results[1]["bestMs"]);
    assert!(results[1]["bestMs"].as_u64().unwrap() < results[2]["bestMs"].as_u64().unwrap());
    for (row, number, completed) in [
        (&results[0], 901, 2),
        (&results[1], 6, 2),
        (&results[2], 84, 1),
    ] {
        assert_eq!(row["number"], number);
        assert_eq!(row["completed"], completed);
        assert!(row["finishMs"].is_u64());
    }
}

#[test]
fn the_last_traffic_report_does_not_require_another_sample_after_the_end() {
    let other = json!({"number":99,"xM":900.,"zM":900.,"vxMps":0.,"vzMps":0.,"yawRad":0.});
    let mut last = advance(40);
    last["traffic"] = json!({"tick":0,"cars":[other]});
    let mut too_long = last.clone();
    too_long["ticks"] = 41.into();
    let replies = run(&[limited(pits(), 81, 91), too_long, last, advance(1)]);
    assert_eq!(replies[1]["ok"], false);
    assert_eq!(replies[2]["tick"], 37);
    assert_eq!(replies[2]["phase"], "ended");
    assert_eq!(replies[3]["ok"], false);
    assert!(replies[3]["error"]
        .as_str()
        .unwrap()
        .contains("new session"));
}

#[test]
fn invalid_limits_leave_the_current_session_and_clock_unchanged() {
    let mut practice = limited(pits(), 1251, 1502);
    practice["session"] = "practice".into();
    let mut commands = vec![practice.clone(), advance(400)];
    for mut start in [grid(), pits()] {
        start["epoch"] = 2.into();
        start["releaseMs"] = 500.into();
        let open = start["greenMs"].as_u64().unwrap_or(500);
        let mut nulls = start.clone();
        nulls["flagMs"] = Value::Null;
        nulls["endMs"] = Value::Null;
        commands.push(nulls);
        for key in ["flagMs", "endMs"] {
            let mut invalid = limited(start.clone(), 8000, 9000);
            invalid.as_object_mut().unwrap().remove(key);
            commands.push(invalid);
            for value in [
                Value::Null,
                json!(-1),
                json!(8100.5),
                json!(4_294_967_296_u64),
            ] {
                let mut invalid = limited(start.clone(), 8000, 9000);
                invalid[key] = value;
                commands.push(invalid);
            }
        }
        for (flag, end) in [(open - 1, 9000), (open, 9000), (8000, 8000), (8000, 7999)] {
            commands.push(limited(start.clone(), flag, end));
        }
    }
    let next = commands.len();
    let mut reset = grid();
    reset["epoch"] = 2.into();
    commands.extend([
        advance(100),
        advance(1),
        json!({"op":"join","epoch":1,"car":{"number":44,"slot":11}}),
        json!({"op":"leave","epoch":1,"number":6}),
        advance(400),
        advance(1),
        practice,
        reset,
        advance(1),
        json!({"op":"advance","epoch":2,"ticks":1}),
    ]);
    let replies = run(&commands);
    assert!(replies[2..next].iter().all(|r| r["ok"] == false));
    let r = &replies[next..];
    assert_eq!(r[0]["tick"], 500);
    assert_eq!(r[0]["phase"], "open");
    assert_eq!(r[1]["tick"], 501);
    assert_eq!(r[1]["phase"], "flag");
    for i in [2, 3, 5, 6, 8] {
        assert_eq!(r[i]["ok"], false);
    }
    assert_eq!(r[4]["tick"], 601);
    assert_eq!(r[4]["phase"], "ended");
    assert_eq!(r[4]["results"].as_array().unwrap().len(), 3);
    assert_eq!(r[7]["tick"], 0);
    assert_eq!(r[7]["phase"], "hold");
    assert_eq!(r[7]["epoch"], 2);
    assert!(r[7].get("results").is_none());
    assert!(r[7]["cars"][0].get("finishMs").is_none());
    assert_eq!(r[9]["tick"], 1);
}
