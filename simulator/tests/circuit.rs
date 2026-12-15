//! A synthetic stadium with a straight approach and a run past the finish.
use server_bots_sim::{
    driver::{Driver, Route},
    dynamics::{State, HZ},
};
use std::f64::consts::PI;

// Position records use X/Z for the road and Y for elevation. Both turns
// have a radius of 60 m. Only the sample spacing on the straights varies.
fn stadium(per_metre: i32) -> Vec<[f64; 3]> {
    let x = |i| f64::from(i) / f64::from(per_metre);
    let turn = |i| {
        let (s, c) = (PI * f64::from(i) / 1024.0).sin_cos();
        (60.0 * s, 60.0 * c)
    };
    let mut points: Vec<_> = (-120 * per_metre..=500 * per_metre)
        .map(|i| [x(i), 0.0, 0.0])
        .collect();
    for i in 1..1024 {
        let (dx, dy) = turn(i);
        points.push([500.0 + dx, 0.0, 60.0 - dy]);
    }
    points.extend((0..=500 * per_metre).rev().map(|i| [x(i), 0.0, 120.0]));
    for i in 1..1024 {
        let (dx, dy) = turn(i);
        points.push([-dx, 0.0, 60.0 + dy]);
    }
    points.extend((0..=250 * per_metre).map(|i| [x(i), 0.0, 0.0]));
    points
}

// Fixed gate centres and forward unit vectors, independent of route progress.
const GATES: [[f64; 4]; 5] = [
    [150.0, 0.0, 1.0, 0.0],
    [500.0, 0.0, 1.0, 0.0],
    [560.0, 60.0, 0.0, 1.0],
    [250.0, 120.0, -1.0, 0.0],
    [-60.0, 60.0, 0.0, -1.0],
];

fn crossed([x, y, dx, dy]: [f64; 4], before: State, after: State) -> bool {
    let along = |p: State| (p.x_m - x) * dx + (p.y_m - y) * dy;
    let (a, b) = (along(before), along(after));
    if a >= 0.0 || b < 0.0 {
        return false;
    }
    let t = -a / (b - a);
    let u = before.x_m + t * (after.x_m - before.x_m) - x;
    let v = before.y_m + t * (after.y_m - before.y_m) - y;
    (v * dx - u * dy).abs() <= 2.0
}

fn drive(points: &[[f64; 3]]) -> Vec<u32> {
    let route = Route::from_positions(points, 18.0, 120.0).unwrap();
    let mut car = route.vehicle();
    assert_eq!(car.body().center, [-120.0, 0.0]);
    let mut driver = Driver::new(route);
    let mut crossings = Vec::new();
    let mut peak = 0.0_f64;
    let mut braked = false;
    for tick in 1..=90 * HZ {
        let before = car.state();
        let controls = driver
            .controls(std::slice::from_ref(&car), 0, true)
            .unwrap();
        car.step(controls);
        let after = car.state();
        if crossings.is_empty() && before.x_m < 0.0 {
            assert!(after.speed_mps * 3.6 <= 60.0, "pit speed at {after:?}");
        }
        if !crossings.is_empty() {
            // The entire stadium is 60 m from the segment joining the turn centres.
            let dx = after.x_m - after.x_m.clamp(0.0, 500.0);
            let error = dx.hypot(after.y_m - 60.0) - 60.0;
            assert!(error.abs() < 2.0, "off course at {after:?}");
        }
        if crossings.len() == 1 {
            peak = peak.max(after.speed_mps);
            braked |= before.x_m < 470.0 && before.speed_mps > 40.0 && controls.brake > 0.05;
        }
        for (i, gate) in GATES.into_iter().enumerate() {
            if !crossed(gate, before, after) {
                continue;
            }
            assert_eq!(i, crossings.len() % GATES.len(), "gate order at {after:?}");
            let (s, c) = after.yaw_rad.sin_cos();
            assert!(c * gate[2] + s * gate[3] > 0.98, "heading at gate {i}");
            if i == 1 {
                assert!(peak > 50.0, "straight peak {peak} m/s");
                assert!(braked, "no braking before the first turn");
                assert!(after.speed_mps < 30.0, "turn entry at {after:?}");
            }
            crossings.push(tick);
            if crossings.len() == GATES.len() + 1 {
                eprintln!("Gate ticks {crossings:?}, straight peak {peak:.2} m/s");
                return crossings;
            }
        }
    }
    panic!("missed gate after ticks {crossings:?} at {:?}", car.state());
}

#[test]
fn drives_one_lap_independently_of_sample_timing_and_height() {
    let reference = drive(&stadium(4));
    let mut varied = stadium(8);
    for (i, p) in varied.iter_mut().enumerate() {
        p[1] = 3.0 * (i as f64 / 200.0).sin();
    }
    let stopped = varied[0];
    varied.splice(0..0, [stopped; HZ as usize]);
    assert_eq!(drive(&varied), reference);
}
