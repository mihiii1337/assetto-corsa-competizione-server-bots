//! Exercise the offline driver through its JSON lines interface.
use serde_json::{json, Value};
use std::{
    io::{Read, Write},
    process::{Command, Stdio},
    thread,
    time::{Duration, Instant},
};

fn run(commands: &[String]) -> Vec<Value> {
    let mut child = Command::new(env!("CARGO_BIN_EXE_driver"))
        .arg("--field")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let mut input = child.stdin.take().unwrap();
    let mut output = child.stdout.take().unwrap().take(2 * 1024 * 1024);
    // Drain replies while the command stream can still fill the input pipe.
    let text = thread::scope(|scope| {
        scope.spawn(move || {
            for command in commands {
                writeln!(input, "{command}").unwrap();
            }
        });
        let reader = scope.spawn(move || {
            let mut text = String::new();
            output.read_to_string(&mut text).unwrap();
            text
        });
        let start = Instant::now();
        loop {
            if let Some(status) = child.try_wait().unwrap() {
                assert!(status.success(), "driver exited with {status}");
                break;
            }
            if start.elapsed() > Duration::from_secs(20) {
                let _ = child.kill();
                let _ = child.wait();
                panic!("driver did not finish");
            }
            thread::sleep(Duration::from_millis(10));
        }
        reader.join().unwrap()
    });
    assert!(text.ends_with('\n'));
    let replies: Vec<_> = text
        .lines()
        .map(|s| serde_json::from_str(s).unwrap())
        .collect();
    assert_eq!(replies.len(), commands.len());
    replies
}

fn grid(epoch: u32, start_ms: Option<u32>) -> String {
    scheduled_grid(epoch, start_ms, 15000)
}

fn scheduled_grid(epoch: u32, start_ms: Option<u32>, green_ms: u32) -> String {
    let mut command = json!({
        "op": "grid", "epoch": epoch, "releaseMs": 3000, "greenMs": green_ms,
        "cars": [{"number": 720, "slot": 24}, {"number": 6, "slot": 3}]
    });
    if let Some(ms) = start_ms {
        command["startMs"] = ms.into();
    }
    command.to_string()
}

fn advance(ticks: u32) -> String {
    json!({"op": "advance", "epoch": 1, "ticks": ticks}).to_string()
}

fn cars(reply: &Value) -> &[Value] {
    let cars = reply["cars"].as_array().unwrap();
    assert_eq!(cars.len(), 2);
    cars
}

fn frame(reply: &Value, epoch: u32, tick: u32, phase: &str) {
    assert_eq!(reply["ok"], true, "{reply}");
    assert_eq!(reply["epoch"], epoch);
    assert_eq!(reply["tick"], tick);
    assert_eq!(reply["phase"], phase);
}

fn distance(a: &Value, b: &Value) -> f64 {
    let delta = |key: &str| a[key].as_f64().unwrap() - b[key].as_f64().unwrap();
    delta("xM").hypot(delta("zM"))
}

#[test]
fn hold_preserves_slot_gaps_and_accepts_a_new_assignment() {
    let replies = run(&[
        grid(1, Some(4_294_967_200)),
        advance(399),
        json!({"op": "assign", "epoch": 1,
            "cars": [{"number": 720, "slot": 3}, {"number": 6, "slot": 4}]})
        .to_string(),
        advance(400),
        advance(400),
        advance(1),
        advance(1),
    ]);
    let before = cars(&replies[0]);
    let after = cars(&replies[2]);
    for (index, tick) in [0, 399, 399, 799, 1199, 1200].into_iter().enumerate() {
        let reply = &replies[index];
        frame(reply, 1, tick, "hold");
        assert_eq!(reply["laps"], json!([]));
        let assigned = if index < 2 { before } else { after };
        for (car, start) in cars(reply).iter().zip(assigned) {
            assert_eq!(car["number"], start["number"]);
            assert_eq!(car["slot"], start["slot"]);
            assert_eq!(distance(car, start), 0.0);
            assert_eq!(car["speedKmh"].as_f64(), Some(0.0));
            assert_eq!(car["wheelRad"], json!([0.0, 0.0, 0.0, 0.0]));
            assert_eq!(car["completed"], 0);
            assert_eq!(car.get("bestMs"), Some(&Value::Null));
        }
    }
    assert_eq!(replies[1]["stampMs"], 901.5);
    assert_eq!(replies[2]["stampMs"], replies[1]["stampMs"]);
    assert!((distance(&before[0], &before[1]) - 90.0_f64.hypot(3.5)).abs() < 0.01);
    assert!((distance(&after[0], &after[1]) - 3.5).abs() < 0.01);
    assert_eq!(distance(&before[1], &after[0]), 0.0);
    assert_eq!(after[0]["number"], 720);
    assert_eq!(after[0]["slot"], 3);
    assert_eq!(after[1]["number"], 6);
    assert_eq!(after[1]["slot"], 4);
    frame(&replies[6], 1, 1201, "formation");
}

#[test]
fn invalid_requests_do_not_change_the_field_or_clock() {
    let mut commands = vec![grid(1, None), advance(400)];
    commands.extend([
        "{".to_owned(),
        grid(1, Some(100)),
        advance(0),
        advance(401),
        r#" ["advance",1,400]"#.to_owned(),
        r#"["assign",1,[{"number":7,"slot":3}]]"#.to_owned(),
        r#"["grid",2,[{"number":8,"slot":4}],0,3000,7000]"#.to_owned(),
        r#"{"op":"advance","epoch":2,"ticks":2}"#.to_owned(),
        r#"{"op":"assign","epoch":1,"cars":[[23,5]]}"#.to_owned(),
        r#"{"op":"grid","epoch":2,"cars":[[23,5]],"releaseMs":0,"greenMs":2000}"#.to_owned(),
        r#"{"op":"assign","epoch":1,"cars":[{"number":5,"number":23,"slot":3}]}"#.to_owned(),
        r#"{"op":"assign","epoch":1,"cars":[{"number":6,"slot":1},{"number":6,"slot":2}]}"#
            .to_owned(),
        r#"{"op":"assign","epoch":1,"cars":[{"number":6,"slot":1},{"number":720,"slot":1}]}"#
            .to_owned(),
        r#"{"op":"grid","epoch":2,"cars":[{"number":6,"slot":25}],"releaseMs":0,"greenMs":1000}"#
            .to_owned(),
        r#"{"op":"grid","epoch":2,"cars":[{"number":6,"slot":1}],"releaseMs":500,"greenMs":1000}"#
            .to_owned(),
    ]);
    let hold = commands.len();
    commands.extend([format!(" \t{}", advance(400)), advance(400), advance(1)]);
    commands.push(r#"{"op":"assign","epoch":1,"cars":[{"number":6,"slot":1}]}"#.to_owned());
    commands.push(advance(400));
    let replies = run(&commands);
    let clean = run(&[
        grid(1, None),
        advance(400),
        advance(400),
        advance(400),
        advance(1),
        advance(400),
    ]);
    for i in (2..hold).chain([hold + 3]) {
        assert_eq!(replies[i]["ok"], false, "accepted {}", commands[i]);
        assert!(!replies[i]["error"].as_str().unwrap().is_empty());
    }
    assert_eq!(replies[hold..hold + 3], clean[2..5]);
    assert_eq!(replies[hold + 4], clean[5]);
}

#[test]
fn release_and_green_use_the_clock_before_each_step() {
    let mut commands = vec![
        grid(1, Some(4_294_967_200)),
        advance(400),
        advance(400),
        advance(400),
        advance(1),
    ];
    commands.extend(vec![advance(400); 11]);
    commands.extend([advance(399), advance(1)]);
    let replies = run(&commands);
    frame(&replies[3], 1, 1200, "hold");
    frame(&replies[4], 1, 1201, "formation");
    frame(&replies[16], 1, 6000, "formation");
    frame(&replies[17], 1, 6001, "green");
    for (car, start) in cars(&replies[16]).iter().zip(cars(&replies[0])) {
        assert!(distance(car, start) > 1.0);
        assert!((69.8..=70.0).contains(&car["speedKmh"].as_f64().unwrap()));
        let wheels = car["wheelRad"].as_array().unwrap();
        assert_eq!(wheels.len(), 4);
        for (j, wheel) in wheels.iter().enumerate() {
            assert_ne!(
                wheel.as_f64().unwrap(),
                start["wheelRad"][j].as_f64().unwrap()
            );
        }
    }
}

#[test]
fn a_late_grid_keeps_the_same_passing_decisions_and_lap_times() {
    let cars = json!([{"number":101,"slot":1},{"number":103,"slot":3},{"number":109,"slot":9}]);
    let grid = json!({"op":"grid","epoch":1,"releaseMs":3000,"greenMs":43000,"cars":cars});
    let mut commands = vec![grid.to_string(), advance(17), advance(383)];
    commands.extend(vec![advance(400); 131]);
    let direct = run(&commands);
    assert!(direct.last().unwrap()["cars"]
        .as_array()
        .unwrap()
        .iter()
        .all(|car| car["completed"] == 1));
    commands.insert(2, json!({"op":"assign","epoch":1,"cars":cars}).to_string());
    let reassigned = run(&commands);
    for (a, b) in direct[2..].iter().zip(&reassigned[3..]) {
        assert_eq!(a, b, "different controls or times at tick {}", a["tick"]);
    }
}

#[test]
fn timed_laps_cross_the_clock_wrap_and_a_new_grid_resets_timing() {
    // Give green before either car reaches the 100 m timing line.
    let mut commands = vec![scheduled_grid(1, None, 7000)];
    commands.extend(vec![advance(400); 95]);
    let reset = commands.len();
    commands.extend([
        grid(2, None),
        advance(1),
        grid(1, None),
        r#"{"op":"advance","epoch":2,"ticks":1}"#.to_owned(),
    ]);
    let reference = run(&commands);
    commands[0] = scheduled_grid(1, Some(u32::MAX - 44_999), 7000);
    let replies = run(&commands);
    assert_eq!(replies[45]["stampMs"].as_f64(), Some(0.0));
    let mut completed = [0; 2];
    for (second, reply) in replies[..reset].iter().enumerate() {
        assert_eq!(reply["ok"], true, "{reply}");
        assert_eq!(reply["laps"], reference[second]["laps"]);
        for lap in reply["laps"].as_array().unwrap() {
            let i = match lap["number"].as_u64().unwrap() {
                720 => 0,
                6 => 1,
                n => panic!("unexpected car {n}"),
            };
            let car = &reply["cars"][i];
            assert_eq!(car["number"], lap["number"]);
            assert_eq!(car["slot"], [24, 3][i]);
            assert_eq!(car["slot"], lap["slot"]);
            let sectors = lap["sectorsMs"].as_array().unwrap();
            assert_eq!(sectors.len(), 3);
            let times: Vec<_> = sectors.iter().map(|n| n.as_u64().unwrap()).collect();
            assert!(times.iter().all(|t| *t > 0));
            let elapsed = times.iter().sum::<u64>();
            assert_eq!(lap["elapsedMs"], elapsed);
            assert_eq!(lap["valid"], true);
            completed[i] += 1;
            assert_eq!(car["completed"], completed[i]);
            assert_eq!(car["bestMs"], lap["elapsedMs"]);
            let finish = lap["finishMs"].as_u64().unwrap();
            let end = second as u64 * 1000;
            assert!((end - 1000..=end).contains(&finish));
            assert!(finish > 45_000 && (7000..45_000).contains(&(finish - elapsed)));
        }
    }
    assert_eq!(completed, [1, 1]);
    frame(&replies[reset], 2, 0, "hold");
    assert_eq!(replies[reset]["cars"], replies[0]["cars"]);
    assert_eq!(replies[reset]["laps"], json!([]));
    assert_eq!(replies[reset + 1]["ok"], false);
    assert_eq!(replies[reset + 2]["ok"], false);
    frame(&replies[reset + 3], 2, 1, "hold");
}
