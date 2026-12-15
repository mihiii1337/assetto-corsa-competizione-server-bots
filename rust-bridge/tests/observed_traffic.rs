//! Check traffic snapshots through the offline driver's JSON lines interface.
mod common;

use common::run;
use serde_json::{json, Value};
use std::f64::consts::TAU;

const MIXED_YAW: f64 = 0.37;

fn grid(epoch: u64) -> String {
    json!({"op":"grid", "epoch":epoch, "releaseMs":0, "greenMs":15000,
        "cars":[{"number":720,"slot":1}]})
    .to_string()
}

fn advance(epoch: u64, ticks: u32) -> String {
    json!({"op":"advance", "epoch":epoch, "ticks":ticks}).to_string()
}

fn observe(tick: u64, ticks: u32, cars: Vec<Value>) -> String {
    json!({"op":"advance", "epoch":1, "ticks":ticks, "traffic":{"tick":tick,"cars":cars}})
        .to_string()
}

fn parked(number: u16) -> Value {
    json!({"number":number, "xM":10. * f64::from(number), "zM":0.,
        "yawRad":0., "vxMps":0., "vzMps":0.})
}

// On the Mixed straight, measure the station from the green signal
// and the lateral offset from the centre line. Positive is left.
fn on_straight(station: f64, offset: f64, speed: f64) -> Value {
    let (sin, cos) = MIXED_YAW.sin_cos();
    json!({"number":987, "xM":140. + station * cos - offset * sin,
        "zM":-230. + station * sin + offset * cos, "yawRad":MIXED_YAW,
        "vxMps":speed * cos, "vzMps":speed * sin})
}

fn local_car(reply: &Value, tick: u64) -> &Value {
    assert_eq!(reply["ok"], true, "{reply}");
    assert_eq!(reply["tick"], tick);
    assert_eq!(reply["laps"], json!([]));
    let cars = reply["cars"].as_array().unwrap();
    assert_eq!(cars.len(), 1);
    assert_eq!(cars[0]["number"], 720);
    let vx = cars[0]["vxMps"].as_f64().unwrap();
    let vz = cars[0]["vzMps"].as_f64().unwrap();
    assert!((3.6 * vx.hypot(vz) - cars[0]["speedKmh"].as_f64().unwrap()).abs() < 1e-8);
    &cars[0]
}

fn rejected(reply: &Value, command: &str) {
    assert_eq!(reply["ok"], false, "accepted {command}");
    assert!(!reply["error"].as_str().unwrap().is_empty());
}

#[test]
fn a_parked_car_blocks_formation_and_pit_release_until_the_lane_is_clear() {
    let pits = json!({"op":"pits", "session":"practice", "epoch":1, "releaseMs":0,
        "cars":[{"number":720,"slot":1}]})
    .to_string();
    // Place the other car 5.5 m ahead of pole or at the exit from box 1.
    for (start, phase, station, offset) in
        [(grid(1), "formation", 5.5, 1.75), (pits, "open", -5., -10.)]
    {
        let mut blocker = on_straight(station, offset, 0.);
        // A controller can report accumulated yaw after several laps.
        blocker["yawRad"] = (MIXED_YAW + 3. * TAU).into();
        let mut commands = vec![start];
        for tick in (0..400).step_by(40) {
            commands.push(observe(tick, 40, vec![blocker.clone()]));
        }
        commands.extend([observe(400, 400, vec![]), advance(1, 1), advance(1, 400)]);
        let replies = run(&commands);
        let initial = local_car(&replies[0], 0);
        for (step, reply) in replies[1..=10].iter().enumerate() {
            let car = local_car(reply, 40 * (step as u64 + 1));
            assert_eq!(reply["phase"], phase);
            assert_eq!(car["stationM"], initial["stationM"]);
            assert_eq!(car["speedKmh"], 0.);
            assert_eq!(car["throttle"], 0.);
        }
        let moving = local_car(&replies[11], 800);
        assert!(moving["speedKmh"].as_f64().unwrap() > 0.);
        // The mean world velocity must match the displacement over one
        // tick, including while the car turns out of the pit box.
        let next = local_car(&replies[12], 801);
        for (position, velocity) in [("xM", "vxMps"), ("zM", "vzMps")] {
            let delta = next[position].as_f64().unwrap() - moving[position].as_f64().unwrap();
            let mean = (next[velocity].as_f64().unwrap() + moving[velocity].as_f64().unwrap()) / 2.;
            assert!((400. * delta - mean).abs() < 1e-8, "{phase} {velocity}");
        }
        let later = local_car(&replies[13], 1201);
        assert!(later["stationM"].as_f64().unwrap() > moving["stationM"].as_f64().unwrap());
    }
}

#[test]
fn a_moving_leader_opens_the_same_gap_in_one_batch_as_in_single_steps() {
    // The leader starts too close for release. It travels 30 cm in 100 ms.
    let leader = |tick: u32| on_straight(5.2 + 3. * f64::from(tick) / 400., 1.75, 3.);
    let batch = run(&[grid(1), observe(0, 40, vec![leader(0)])]);
    let mut commands = vec![grid(1)];
    for tick in 0..40 {
        commands.push(observe(u64::from(tick), 1, vec![leader(tick)]));
    }
    let steps = run(&commands);
    assert_eq!(local_car(&steps[1], 1)["brake"], 1.);
    let expected = local_car(&steps[40], 40);
    let actual = local_car(&batch[1], 40);
    assert!(actual["speedKmh"].as_f64().unwrap() > 0.);
    for key in ["stationM", "speedKmh"] {
        let error = actual[key].as_f64().unwrap() - expected[key].as_f64().unwrap();
        assert!(error.abs() < 1e-8, "{key} differs by {error}");
    }
}

#[test]
fn a_car_that_moves_diagonally_into_the_lane_causes_early_braking() {
    let mut commands = vec![grid(1)];
    let (sin, cos) = MIXED_YAW.sin_cos();
    for step in 0..80 {
        let t = step as f64 / 10.;
        let mut car = on_straight(0.8 + 16. * t, -13.75 + 2.5 * t, 16.);
        car["yawRad"] = (MIXED_YAW + 2.5_f64.atan2(16.)).into();
        car["vxMps"] = (16. * cos - 2.5 * sin).into();
        car["vzMps"] = (16. * sin + 2.5 * cos).into();
        commands.push(observe(step * 40, 40, vec![car]));
    }
    let mut slowed = false;
    for (step, reply) in run(&commands).iter().enumerate() {
        let car = local_car(reply, step as u64 * 40);
        let t = step as f64 / 10.;
        if t <= 5. {
            slowed |= car["speedKmh"].as_f64().unwrap() < 65. && t >= 4.;
        }
        // In the shared lane the two car centres must stay at least
        // the combined length of the vehicles apart.
        if (-15.5 + 2.5 * t).abs() < 2.5 {
            assert!(0.8 + 16. * t - car["stationM"].as_f64().unwrap() > 4.8);
        }
    }
    assert!(slowed);
}

#[test]
fn only_a_fresh_snapshot_or_a_new_epoch_can_replace_active_traffic() {
    let mut cars: Vec<_> = (1..=23).map(parked).collect();
    cars.push(json!({"number":999, "xM":1e6, "zM":-1e6, "yawRad":-1e6,
        "vxMps":90., "vzMps":-120., "yawRateRps":-20.}));
    let snapshot = observe(0, 40, cars);
    let commands = [
        grid(1),
        snapshot.clone(),
        advance(1, 1),
        snapshot.clone(),
        observe(39, 1, vec![]),
        observe(40, 0, vec![]),
        advance(1, 1),
        observe(40, 40, vec![parked(987)]),
        grid(2),
        snapshot,
        advance(2, 400),
    ];
    let replies = run(&commands);
    let clean = run(&[
        grid(1),
        advance(1, 40),
        advance(1, 40),
        grid(2),
        advance(2, 400),
    ]);
    for i in (2..=6).chain([9]) {
        rejected(&replies[i], &commands[i]);
    }
    assert_eq!(replies[1], clean[1]);
    assert_eq!(replies[7..=8], clean[2..=3]);
    assert_eq!(replies[10], clean[4]);
}

#[test]
fn invalid_snapshots_do_not_change_the_field_or_require_a_refresh() {
    let mut commands = vec![grid(1), advance(1, 40)];
    let car = parked(987);
    commands.extend([
        observe(40, 41, vec![car.clone()]),
        observe(41, 1, vec![car.clone()]),
        observe(40, 1, (1..=25).map(parked).collect()),
        observe(40, 1, vec![car.clone(), car.clone()]),
        observe(40, 1, vec![car.clone(), parked(720)]),
        observe(40, 1, vec![parked(0)]),
        observe(40, 1, vec![parked(1000)]),
        observe(40, 1, vec![json!([987, 0, 0, 0, 0, 0, 0])]),
    ]);
    for key in ["number", "xM", "zM", "yawRad", "vxMps", "vzMps"] {
        let mut missing = car.clone();
        missing.as_object_mut().unwrap().remove(key);
        commands.push(observe(40, 1, vec![missing]));
    }
    for (key, value) in [
        ("xM", 1_000_001.),
        ("zM", -1_000_001.),
        ("yawRad", 1_000_001.),
        ("yawRateRps", -20.01),
        ("slot", 1.),
    ] {
        let mut invalid = car.clone();
        invalid[key] = value.into();
        commands.push(observe(40, 1, vec![invalid]));
    }
    let mut fast = car;
    fast["vxMps"] = 110.into();
    fast["vzMps"] = (-110).into();
    commands.push(observe(40, 1, vec![fast]));
    for snapshot in [
        "null",
        "[40,[]]",
        r#"{"tick":40}"#,
        r#"{"cars":[]}"#,
        r#"{"tick":40,"cars":[],"extra":0}"#,
        r#"{"tick":40,"tick":40,"cars":[]}"#,
        r#"{"tick":40,"cars":[{"number":6,"number":7,"xM":0,"zM":0,"yawRad":0,"vxMps":0,"vzMps":0}]}"#,
    ] {
        commands.push(format!(
            r#"{{"op":"advance","epoch":1,"ticks":1,"traffic":{snapshot}}}"#
        ));
    }
    let last = commands.len();
    commands.push(advance(1, 400));
    let replies = run(&commands);
    for i in 2..last {
        rejected(&replies[i], &commands[i]);
    }
    let clean = run(&[grid(1), advance(1, 40), advance(1, 400)]);
    local_car(&replies[last], 440);
    assert_eq!(replies[last], clean[2]);
}
