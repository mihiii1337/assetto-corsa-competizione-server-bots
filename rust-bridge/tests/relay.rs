//! Exercise the complete relay input with synthetic server messages.
mod common;

use common::run;
use serde_json::{json, Value};

fn row(id: u16, stamp: u32, x: f32, z: f32) -> Vec<u8> {
    let mut bytes = Vec::from(id.to_le_bytes());
    bytes.push(188);
    bytes.extend(stamp.to_le_bytes());
    bytes.extend(123_u16.to_le_bytes());
    for value in [
        x,
        8.,
        z,
        0.37 - std::f32::consts::FRAC_PI_2,
        0.1,
        -0.3,
        0.,
        0.1,
        0.,
    ] {
        bytes.extend(value.to_le_bytes());
    }
    bytes.extend([255; 18]);
    bytes
}

fn single(row: Vec<u8>) -> Vec<u8> {
    [vec![30], row].concat()
}

fn report(tick: u64, ticks: u32, packets: Vec<Vec<u8>>) -> Value {
    json!({"op":"advance","epoch":1,"ticks":ticks,"relay":{"tick":tick,
        "observed":[{"carId":260,"number":987}],"packets":packets}})
}

fn grid() -> Value {
    json!({"op":"grid","epoch":1,"releaseMs":0,"greenMs":15000,
        "cars":[{"number":720,"slot":1}]})
}

#[test]
fn wait_for_a_clear_lane_in_the_pits_and_on_the_grid() {
    let pits = json!({"op":"pits","session":"practice","epoch":1,"releaseMs":0,
        "cars":[{"number":720,"slot":1}]});
    for (start, station, offset) in [(grid(), 5.5, 1.75), (pits, -5., -10.)] {
        let (s, c) = 0.37_f32.sin_cos();
        let x = 140. + station * c - offset * s;
        let z = -230. + station * s + offset * c;
        let mut commands = vec![start.to_string()];
        for n in 0..10 {
            let blocked = row(260, n * 100, x, z);
            let far = row(4, n * 100, 900., 900.);
            let packets = if n % 2 == 0 {
                vec![single(far), single(blocked)]
            } else {
                vec![[vec![57, 2], blocked, far].concat()]
            };
            let mut step = report(u64::from(n) * 40, 40, packets);
            step["relay"]["observed"]
                .as_array_mut()
                .unwrap()
                .push(json!({"carId":4,"number":986}));
            commands.push(step.to_string());
        }
        commands.push(
            json!({"op":"advance","epoch":1,"ticks":400,
            "traffic":{"tick":400,"cars":[]}})
            .to_string(),
        );
        let replies = run(&commands);
        for reply in &replies[1..=10] {
            assert_eq!(reply["ok"], true, "{reply}");
            assert_eq!(reply["cars"].as_array().unwrap().len(), 1);
            assert_eq!(reply["cars"][0]["speedKmh"], 0.);
            assert_eq!(
                reply["cars"][0]["stationM"],
                replies[0]["cars"][0]["stationM"]
            );
        }
        assert_eq!(replies[11]["tick"], 800);
        assert!(replies[11]["cars"][0]["speedKmh"].as_f64().unwrap() > 0.);
    }
}

#[test]
fn reject_invalid_reports_without_clearing_the_previous_observation() {
    let valid = single(row(260, 100, 0., 0.));
    let good = report(40, 40, vec![valid.clone()]);
    let mut commands = vec![
        grid().to_string(),
        report(0, 40, vec![single(row(260, 0, 0., 0.))]).to_string(),
    ];
    let mut trailing = valid.clone();
    trailing.push(0);
    for bytes in [
        vec![],
        valid[..63].to_owned(),
        trailing,
        [vec![57, 2], valid[1..].to_vec()].concat(),
        vec![57, 0],
        single(row(4, 100, 0., 0.)),
        single(row(260, 101, 0., 0.)),
        single(row(260, 99, 0., 0.)),
        single(row(260, 100, f32::NAN, 0.)),
        single(row(260, 100, 0., f32::INFINITY)),
    ] {
        commands.push(report(40, 40, vec![bytes]).to_string());
    }
    for roster in [
        json!([]),
        json!([[260, 987]]),
        json!([{"carId":260,"number":720}]),
        json!([{"carId":260,"number":986},{"carId":260,"number":987}]),
        json!([{"carId":260,"number":986},{"carId":4,"number":987}]),
    ] {
        let mut bad = good.clone();
        bad["relay"]["observed"] = roster;
        commands.push(bad.to_string());
        bad["relay"]["packets"]
            .as_array_mut()
            .unwrap()
            .push(json!(valid));
        commands.push(bad.to_string());
    }
    let mut both = good.clone();
    both["traffic"] = json!({"tick":40,"cars":[]});
    commands.push(both.to_string());
    commands.push(report(41, 1, vec![valid]).to_string());
    commands.push(json!({"op":"advance","epoch":1,"ticks":1}).to_string());
    commands.push(good.to_string());
    let replies = run(&commands);
    assert_eq!(replies[1]["tick"], 40);
    for reply in &replies[2..replies.len() - 1] {
        assert_eq!(reply["ok"], false, "{reply}");
    }
    assert_eq!(replies.last().unwrap()["tick"], 80);
}

#[test]
fn use_the_half_millisecond_after_rollover() {
    let mut start = grid();
    start["startMs"] = json!(u32::MAX - 1);
    // Tick 1 is at 0.5 ms. A further 39 steps use 97.5 ms.
    let step = |stamp| report(1, 39, vec![single(row(260, stamp, 0., 0.))]).to_string();
    let replies = run(&[
        start.to_string(),
        json!({"op":"advance","epoch":1,"ticks":1}).to_string(),
        step(1),
        step(u32::MAX - 2),
        step(u32::MAX - 1),
    ]);
    assert_eq!(replies[1]["stampMs"], 0.5);
    assert_eq!(replies[2]["ok"], false);
    assert_eq!(replies[3]["ok"], false);
    assert_eq!(replies[4]["tick"], 40);
}

#[test]
fn read_all_24_observations_within_the_command_limit() {
    let roster: Vec<_> = (1..=24).map(|i| json!({"carId":i,"number":i})).collect();
    let packets: Vec<_> = (1..=24).map(|i| single(row(i, 0, 999., 999.))).collect();
    let mut step = report(0, 40, packets);
    step["relay"]["observed"] = json!(roster);
    let replies = run(&[grid().to_string(), step.to_string()]);
    assert_eq!(replies[1]["tick"], 40);
}
