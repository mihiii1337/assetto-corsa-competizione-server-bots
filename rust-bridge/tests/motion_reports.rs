//! Check the motion samples and traffic from the standalone driver on Mixed.
use serde_json::{json, Value};
use std::{
    io::{BufRead, BufReader, Write},
    process::{Command, Stdio},
};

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
        if args.contains(&"--motion") && reply["ok"] == true {
            let cars: Vec<_> = reply["cars"]
                .as_array()
                .unwrap()
                .iter()
                .map(|c| {
                    json!({
                        "number":c["number"], "xM":c["xM"], "zM":c["zM"],
                        "yawRad":c["yawRad"], "vxMps":c["vxMps"], "vzMps":c["vzMps"],
                        "yawRateRps":c["yawRateRps"]
                    })
                })
                .collect();
            assert_eq!(reply["traffic"], json!({"tick":reply["tick"], "cars":cars}));
        } else {
            assert!(reply.get("motion").is_none() && reply.get("traffic").is_none());
        }
        replies.push(reply);
    }
    child.stdin.take();
    assert!(lines.next().is_none());
    assert!(child.wait().unwrap().success());
    replies
}

fn grid() -> Value {
    json!({"op":"grid","epoch":1,"startMs":u32::MAX - 49,"releaseMs":100,"greenMs":1100,
        "cars":[{"number":720,"slot":24},{"number":6,"slot":3}]})
}

fn advance(ticks: u32) -> Value {
    json!({"op":"advance","epoch":1,"ticks":ticks})
}

// On Mixed the height at the green signal is zero. The motion sample
// contains the full pose and inputs, without lap results or pit status.
fn frame(reply: &Value) -> Value {
    assert_eq!(reply["ok"], true, "{reply}");
    let mut cars = reply["cars"].clone();
    for car in cars.as_array_mut().unwrap() {
        for key in ["completed", "bestMs", "stage", "finishMs"] {
            car.as_object_mut().unwrap().remove(key);
        }
        car["yM"] = car["heightM"].clone();
    }
    json!({"epoch":reply["epoch"], "tick":reply["tick"], "stampMs":reply["stampMs"], "cars":cars})
}

#[test]
fn every_step_matches_a_separate_command_across_wrap_and_release() {
    let replies = run(&["--motion", "1"], &[grid(), advance(400)]);
    assert_eq!(replies[0]["motion"], json!([]));
    let samples = replies[1]["motion"].as_array().unwrap();
    assert_eq!(samples.len(), 400);
    let mut commands = vec![grid()];
    commands.extend(vec![advance(1); 400]);
    let reference = run(&[], &commands);
    for (sample, step) in samples.iter().zip(&reference[1..]) {
        assert_eq!(*sample, frame(step));
    }
    assert_eq!(samples[18]["stampMs"], f64::from(u32::MAX) - 1.5);
    assert_eq!(samples[19]["stampMs"], 0.);
    assert_eq!(samples[20]["stampMs"], 2.5);
    assert_eq!(samples[39]["cars"][0]["wheelRad"], json!([0., 0., 0., 0.]));
    assert!(samples[399]["cars"][0]["speedKmh"].as_f64().unwrap() > 0.);
}

#[test]
fn intervals_follow_the_session_clock_through_braking_and_turns() {
    let mut commands = vec![grid(), advance(13)];
    commands.extend(vec![advance(400); 20]);
    let mut replies = run(&["--motion", "37", "--timing", "default"], &commands);
    let mut steps = vec![grid()];
    steps.extend(vec![advance(37); 8013 / 37]);
    let reference = run(&[], &steps);
    let mut count = 0;
    let mut braked = false;
    let mut turned = false;
    for (reply, plain) in replies
        .iter_mut()
        .zip(run(&["--timing", "default"], &commands))
    {
        assert_eq!(reply["ok"], true, "{reply}");
        for sample in reply["motion"].as_array().unwrap() {
            count += 1;
            assert_eq!(*sample, frame(&reference[count]));
            let car = &sample["cars"][1];
            braked |=
                car["speedKmh"].as_f64().unwrap() > 30. && car["brake"].as_f64().unwrap() > 0.;
            turned |= car["yawRateRps"].as_f64().unwrap().abs() > 0.1;
        }
        assert_eq!(count as u64, reply["tick"].as_u64().unwrap() / 37);
        reply.as_object_mut().unwrap().remove("motion");
        reply.as_object_mut().unwrap().remove("traffic");
        assert_eq!(*reply, plain);
    }
    assert!(braked && turned);
}

#[test]
fn a_full_replacement_grid_keeps_the_clock_and_fits_one_traffic_command() {
    let cars: Vec<_> = (1..=24)
        .rev()
        .map(|slot| json!({"slot":slot, "number":900 + slot}))
        .collect();
    let commands = [
        grid(),
        advance(20),
        json!({"op":"assign","epoch":1,"cars":cars}),
        advance(14),
        advance(400),
    ];
    let replies = run(&["--motion", "17"], &commands);
    assert_eq!(replies[1]["motion"][0]["tick"], 17);
    assert_eq!(replies[2]["motion"], json!([]));
    assert_eq!(replies[2]["traffic"]["tick"], 20);
    assert_eq!(replies[3]["motion"], json!([frame(&replies[3])]));
    let roster = replies[3]["motion"][0]["cars"].as_array().unwrap();
    assert_eq!(roster.len(), 24);
    for (car, assigned) in roster.iter().zip(cars) {
        assert_eq!(car["number"], assigned["number"]);
        assert_eq!(car["slot"], assigned["slot"]);
    }
    let traffic = &replies[4]["traffic"];
    assert_eq!(traffic["cars"].as_array().unwrap().len(), 24);
    let command = json!({"op":"advance","epoch":1,"ticks":40,"traffic":traffic});
    assert!(format!("{command}\r\n").len() <= 8192);
}

#[test]
fn an_empty_pit_session_keeps_sampling_and_a_new_occupant_starts_at_rest() {
    let commands = [
        json!({"op":"pits","session":"practice","epoch":1,"releaseMs":0,
            "cars":[{"number":71,"slot":3}]}),
        advance(400),
        json!({"op":"leave","epoch":1,"number":71}),
        advance(399),
        json!({"op":"join","epoch":1,"car":{"number":72,"slot":3}}),
        advance(1),
    ];
    let replies = run(&["--motion", "200"], &commands);
    for i in [0, 2, 4] {
        assert_eq!(replies[i]["motion"], json!([]));
    }
    assert_eq!(replies[1]["motion"][1], frame(&replies[1]));
    assert!(replies[1]["cars"][0]["speedKmh"].as_f64().unwrap() > 0.);
    assert_eq!(
        replies[3]["motion"],
        json!([{"epoch":1,"tick":600,"stampMs":1500.0,"cars":[]}])
    );
    assert_eq!(replies[4]["cars"][0]["wheelRad"], json!([0., 0., 0., 0.]));
    assert_eq!(replies[5]["motion"], json!([frame(&replies[5])]));
    assert_eq!(replies[5]["motion"][0]["cars"][0]["number"], 72);
}

#[test]
fn the_last_tick_supplies_traffic_even_between_samples() {
    let source = run(&["--motion", "400"], &[grid(), advance(399), advance(1)]);
    assert_eq!(source[1]["motion"], json!([]));
    assert_eq!(source[2]["motion"], json!([frame(&source[2])]));
    let mut local = grid();
    local["cars"] = json!([{"number":42,"slot":1}]);
    let commands = [
        local,
        advance(399),
        json!({"op":"advance","epoch":1,"ticks":1,"traffic":source[0]["traffic"]}),
        json!({"op":"advance","epoch":1,"ticks":1,"traffic":source[2]["traffic"]}),
        json!({"op":"advance","epoch":1,"ticks":1,"traffic":source[1]["traffic"]}),
    ];
    let replies = run(&["--motion", "400"], &commands);
    assert_eq!(replies[2]["ok"], false);
    assert_eq!(replies[3]["ok"], false);
    assert_eq!(replies[4]["motion"], json!([frame(&replies[4])]));
    assert_eq!(replies[4]["traffic"]["cars"].as_array().unwrap().len(), 1);
    assert_eq!(replies[4]["traffic"]["cars"][0]["number"], 42);
}

#[test]
fn a_short_final_batch_stops_sampling_and_a_new_epoch_resets_the_interval() {
    let mut limited = grid();
    limited["flagMs"] = 1200.into();
    limited["endMs"] = 1251.into();
    let commands = [
        limited,
        advance(400),
        advance(400),
        advance(1),
        json!({"op":"pits","session":"qualifying","epoch":2,"releaseMs":0,
            "cars":[{"number":20,"slot":1}]}),
        json!({"op":"advance","epoch":2,"ticks":100}),
    ];
    let replies = run(&["--timing", "default", "--motion", "100"], &commands);
    assert_eq!(replies[2]["phase"], "ended");
    assert_eq!(replies[2]["tick"], 501);
    assert_eq!(replies[2]["motion"].as_array().unwrap().len(), 1);
    assert_eq!(replies[2]["motion"][0]["tick"], 500);
    assert_eq!(replies[3]["ok"], false);
    assert_eq!(replies[4]["motion"], json!([]));
    assert_eq!(replies[5]["motion"], json!([frame(&replies[5])]));
}
