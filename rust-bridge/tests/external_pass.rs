//! Check a pass on the start straight of Mixed through the offline driver.
mod common;

use common::run;
use serde_json::{json, Value};

const YAW: f64 = 0.37;
const STEPS: usize = 80;
const CLEAR_GAP_M: f64 = 145.;
const CHANGE_STEP: usize = 15;

enum Reports {
    Fixed,
    Reordered,
    Departed,
    Blocked,
}

// Each 40-tick batch moves the observed cars 2 m at 20 m/s.
fn leader_station(step: usize) -> f64 {
    -50. + 2. * step as f64
}

fn observed(number: u16, station: f64, lane: f64) -> Value {
    let (sin, cos) = YAW.sin_cos();
    json!({"number":number, "xM":140. + station * cos - lane * sin,
        "zM":-230. + station * sin + lane * cos, "yawRad":YAW,
        "vxMps":20. * cos, "vzMps":20. * sin})
}

fn one_second() -> String {
    json!({"op":"advance", "epoch":1, "ticks":400}).to_string()
}

fn commands(slot: u8, lane: f64, reports: Reports) -> Vec<String> {
    // The last row starts 99 m before the signal. After two seconds
    // the local car is about 30 m behind number 987.
    let mut commands = vec![
        json!({"op":"grid", "epoch":1, "releaseMs":0, "greenMs":1000,
            "cars":[{"number":720, "slot":slot}]})
        .to_string(),
        one_second(),
        one_second(),
    ];
    for step in 0..STEPS {
        let station = leader_station(step);
        let leader = observed(987, station, lane);
        let other = observed(29, station + CLEAR_GAP_M, -lane);
        // Put number 29 at the old index of number 987 during the
        // lane change. It stays ahead for the rest of the straight.
        let cars = match reports {
            Reports::Reordered if step >= CHANGE_STEP => vec![other, leader],
            Reports::Departed if step >= CHANGE_STEP => vec![other],
            Reports::Blocked => vec![leader, observed(29, station, -lane)],
            _ => vec![leader, other],
        };
        commands.push(
            json!({"op":"advance", "epoch":1, "ticks":40,
            "traffic":{"tick":800 + 40 * step,"cars":cars}})
            .to_string(),
        );
    }
    commands
}

fn local_car(reply: &Value, slot: u8) -> &Value {
    assert_eq!(reply["ok"], true, "{reply}");
    assert_eq!(reply["phase"], "green");
    let cars = reply["cars"].as_array().unwrap();
    assert_eq!(cars.len(), 1);
    assert_eq!(cars[0]["number"], 720);
    assert_eq!(cars[0]["slot"], slot);
    &cars[0]
}

fn position(reply: &Value, slot: u8, step: usize) -> (f64, f64) {
    let car = local_car(reply, slot);
    assert_eq!(reply["tick"], 800 + 40 * step);
    assert_eq!(reply["laps"], json!([]));
    assert_eq!(car["completed"], 0);
    let dx = car["xM"].as_f64().unwrap() - 140.;
    let dz = car["zM"].as_f64().unwrap() + 230.;
    let (sin, cos) = YAW.sin_cos();
    let station = dx * cos + dz * sin;
    let offset = dz * cos - dx * sin;
    (station - leader_station(step), offset)
}

fn check_lap(replies: &[Value], slot: u8) {
    let mut finishes = 0;
    for reply in replies {
        let car = local_car(reply, slot);
        for lap in reply["laps"].as_array().unwrap() {
            assert_eq!(lap["number"], 720);
            assert_eq!(lap["slot"], slot);
            assert_eq!(lap["valid"], true);
            finishes += 1;
        }
        assert_eq!(car["completed"], finishes);
    }
    assert_eq!(finishes, 1);
}

#[test]
fn pass_from_either_lane_return_and_finish_only_the_local_lap() {
    for (slot, lane) in [(23, 1.75), (24, -1.75)] {
        let fixed = run(&commands(slot, lane, Reports::Fixed));
        let mut stream = commands(slot, lane, Reports::Reordered);
        // Clear the observations after the cars cross the timing line.
        stream.push(
            json!({"op":"advance", "epoch":1, "ticks":400,
            "traffic":{"tick":800 + 40 * STEPS,"cars":[]}})
            .to_string(),
        );
        stream.extend(vec![one_second(); 55]);
        let replies = run(&stream);
        let (pass, lap) = replies.split_at(fixed.len());
        let mut alongside = false;
        for (step, reply) in pass[2..].iter().enumerate() {
            assert_eq!(reply, &fixed[step + 2], "slot {slot}, step {step}");
            let (lead, offset) = position(reply, slot, step);
            if step == 0 {
                assert!(lead < -12. && (offset - lane).abs() < 0.1);
            }
            assert!(CLEAR_GAP_M - lead > 5., "too close to number 29");
            // Project the local 4.8 m by 2 m body onto the road axes.
            // The other car is parallel to the road.
            let yaw = reply["cars"][0]["yawRad"].as_f64().unwrap() - YAW;
            let (sin, cos) = yaw.sin_cos();
            if lead.abs() <= 2.4 + 2.4 * cos.abs() + sin.abs() {
                assert!((offset - lane).abs() > 1. + cos.abs() + 2.4 * sin.abs());
                assert!((offset + lane).abs() < 0.5, "slot {slot}, step {step}");
                alongside = true;
            }
            if step == STEPS {
                assert!(alongside, "slot {slot} did not draw alongside");
                assert!(lead > 12. && (offset - lane).abs() < 0.3, "{reply}");
            }
        }
        check_lap(lap, slot);
    }
}

#[test]
fn follow_when_another_car_blocks_the_passing_lane() {
    let replies = run(&commands(23, 1.75, Reports::Blocked));
    for (step, reply) in replies[2..].iter().enumerate() {
        let (lead, offset) = position(reply, 23, step);
        assert!(lead < -5. && (offset - 1.75).abs() < 0.1, "{reply}");
        if step == STEPS {
            assert!(lead > -20., "the driver did not follow the slower cars");
        }
    }
}

#[test]
fn return_when_the_leader_leaves_during_the_lane_change() {
    let replies = run(&commands(23, 1.75, Reports::Departed));
    let mut reached_other_lane = false;
    for (step, reply) in replies[2..].iter().enumerate() {
        let (lead, offset) = position(reply, 23, step);
        if step == CHANGE_STEP {
            assert!(lead < 0. && offset.abs() < 1., "{reply}");
        }
        reached_other_lane |= offset < -1.25;
        if step == STEPS {
            assert!(reached_other_lane);
            assert!((offset - 1.75).abs() < 0.3, "{reply}");
        }
    }
}
