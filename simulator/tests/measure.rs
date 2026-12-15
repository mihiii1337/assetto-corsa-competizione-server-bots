//! Synthetic signals exercise sparse sampling independently of any file reader.
use server_bots_sim::{
    dynamics::{Controls, Vehicle, HZ},
    measure::{run, Report},
    recording::Recording,
};

// Start one slow frame into the recording to catch accidental use of frame 0.
const FIRST: usize = 3;
const LAST: usize = FIRST + 60;
const RATIO: f64 = 15.0;

fn straight() -> Recording {
    let mut r = Recording {
        throttle: vec![0.0; LAST + 1],
        brake: vec![0.0; LAST + 1],
        clutch: vec![0.0; LAST + 1],
        steer_deg: vec![0.0; LAST + 1],
        speed_mps: vec![27.5; LAST + 1],
        rpm: vec![6000.0; LAST + 1],
        gear: vec![2; LAST / 3 + 1],
        lateral_raw: vec![0.0; LAST / 3 + 1],
        longitudinal_raw: vec![0.0; LAST / 3 + 1],
    };
    r.speed_mps[..FIRST].fill(0.0);
    r.gear[0] = 1;
    r
}

fn measure(r: &Recording) -> Report {
    run(r, FIRST, LAST, RATIO, None).unwrap()
}

fn close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-8, "{actual} vs {expected}");
}

#[test]
fn sparse_controls_match_independent_fixed_steps_and_interpolated_outputs() {
    assert_eq!(HZ, 400);
    let mut r = straight();
    let mut car = Vehicle::rolling(27.5, 2).unwrap();
    let mut states = vec![car.state()];
    for frame in 0..60 {
        let i = FIRST + frame;
        r.throttle[i] = [0.2, 0.95, 0.0][frame % 3];
        r.brake[i] = if frame % 3 == 2 { 0.1 } else { 0.0 };
        // At 400 Hz each set of three 60 Hz inputs spans 7, 7 and 6 steps.
        for _ in 0..[7, 7, 6][frame % 3] {
            car.step(Controls {
                throttle: r.throttle[i],
                brake: r.brake[i],
                steer: 0.0,
            });
            states.push(car.state());
        }
    }
    assert_eq!(states.len(), 401);
    for frame in 1..=60 {
        let time = frame as f64 * 400.0 / 60.0;
        let lo = states[time.floor() as usize];
        let hi = states[time.ceil() as usize];
        let mix = |a: f64, b: f64| a * (1.0 - time.fract()) + b * time.fract();
        r.speed_mps[FIRST + frame] = mix(lo.speed_mps, hi.speed_mps);
        r.rpm[FIRST + frame] = mix(lo.rpm, hi.rpm);
        if frame % 3 == 0 {
            r.gear[(FIRST + frame) / 3] = lo.gear as i8;
        }
    }
    let report = measure(&r);
    assert_eq!(report.frames(), FIRST..=LAST);
    close(report.initial_mps, 27.5);
    close(report.simulated_mps, car.state().speed_mps);
    close(report.speed_rms(), 0.0);
    close(report.rpm_rms(), 0.0);
    assert_eq!(report.gear_errors, 0);

    // Later measurements affect only errors. The last input has no step to drive.
    r.throttle[LAST] = 1.0;
    for i in FIRST + 1..=LAST {
        r.speed_mps[i] += 0.2;
        r.rpm[i] -= 120.0;
    }
    r.gear[FIRST / 3 + 1..].fill(6);
    r.lateral_raw.fill(1.0 / 9.81);
    let changed = measure(&r);
    close(changed.simulated_mps, report.simulated_mps);
    close(changed.speed_rms(), 0.2);
    close(changed.rpm_rms(), 120.0);
    close(changed.lateral_rms(), 1.0);
    close(changed.distance_error_m, -0.2 * 59.5 / 60.0);
    assert_eq!(changed.gear_errors, 20);
}

#[test]
fn power_coast_braking_and_lateral_response_are_visible() {
    let mut r = straight();
    let coast = measure(&r);
    assert!(coast.simulated_mps < coast.initial_mps);
    close(coast.lateral_rms(), 0.0);
    r.throttle.fill(1.0);
    assert!(measure(&r).simulated_mps > coast.initial_mps);
    r.throttle.fill(0.0);
    r.brake.fill(0.5);
    assert!(measure(&r).simulated_mps < coast.simulated_mps);
    r.brake.fill(0.0);
    r.steer_deg[FIRST + 6..].fill(30.0);
    let turning = measure(&r);
    assert!(turning.lateral_rms() > 1.0);
    let mirror = run(&r, FIRST, LAST, -RATIO, None).unwrap();
    close(mirror.lateral_rms(), turning.lateral_rms());
    close(mirror.simulated_mps, turning.simulated_mps);
}

#[test]
fn rejects_short_misaligned_incomplete_and_invalid_inputs() {
    for gear in [-1, 0, 7, 8] {
        let mut r = straight();
        r.gear[2] = gear;
        let error = run(&r, FIRST, LAST, RATIO, None).unwrap_err();
        assert!(error.contains(&format!("gear {gear} at frame 6")));
        assert!(error.contains("1 to 6"));
    }
    for ratio in [0.0, 61.0, f64::NAN] {
        assert!(run(&straight(), FIRST, LAST, ratio, None).is_err());
    }
    for (first, last) in [(FIRST, LAST - 3), (1, LAST), (0, LAST - 1), (LAST, FIRST)] {
        assert!(run(&straight(), first, last, RATIO, None).is_err());
    }
    let invalid: &[fn(&mut Recording)] = &[
        |r| r.throttle.truncate(LAST),
        |r| r.gear.truncate(LAST / 3),
        |r| r.lateral_raw[3] = f64::NAN,
        |r| r.lateral_raw[3] = f64::MAX,
        |r| r.speed_mps[30] += 1.1,
        |r| r.rpm[LAST] = f64::INFINITY,
        |r| r.gear[2] = 0,
        |r| r.brake[LAST] = -0.1,
        |r| r.throttle[4] = 1.01,
        |r| r.clutch[8] = 0.5,
        |r| r.steer_deg[FIRST] = 3.1,
    ];
    for (case, change) in invalid.iter().enumerate() {
        let mut r = straight();
        change(&mut r);
        assert!(run(&r, FIRST, LAST, RATIO, None).is_err(), "case {case}");
    }
}
