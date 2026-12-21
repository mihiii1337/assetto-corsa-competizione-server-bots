//! Synthetic signals exercise sparse sampling independently of any file reader.
use server_bots_sim::{
    dynamics::{Controls, Vehicle, HZ},
    measure::{run, run_calibrated, run_pit_exit, Report},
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
        yaw_rate_rps: vec![0.0; LAST / 3 + 1],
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
    close(report.yaw_rms(), 0.0);
    assert_eq!(report.gear_errors, 0);

    // Later measurements affect only errors. The last input has no step to drive.
    r.throttle[LAST] = 1.0;
    for i in FIRST + 1..=LAST {
        r.speed_mps[i] += 0.2;
        r.rpm[i] -= 120.0;
    }
    r.gear[FIRST / 3 + 1..].fill(6);
    r.lateral_raw.fill(1.0 / 9.81);
    r.yaw_rate_rps[LAST / 3] = -0.4;
    let changed = measure(&r);
    close(changed.simulated_mps, report.simulated_mps);
    close(changed.speed_rms(), 0.2);
    close(changed.rpm_rms(), 120.0);
    close(changed.lateral_rms(), 1.0);
    close(changed.yaw_rms(), 0.4 / 20.0_f64.sqrt());
    close(changed.distance_error_m, -0.2 * 59.5 / 60.0);
    assert_eq!(changed.gear_errors, 20);
}

#[test]
fn yaw_comparison_uses_the_end_of_each_block_and_the_signed_ratio() {
    let mut r = straight();
    r.steer_deg[FIRST + 6..].fill(27.);
    let mut car = Vehicle::rolling(r.speed_mps[FIRST], 2).unwrap();
    // Deliberately wrong starting measurement. It must not rotate the car.
    r.yaw_rate_rps[FIRST / 3] = 2.;
    for tick in 0..HZ as usize {
        let angle = if tick < 40 { 0.0 } else { 27.0_f64 };
        car.step(Controls {
            steer: angle.to_radians() / RATIO / server_bots_sim::dynamics::MAX_STEER_RAD,
            ..Controls::default()
        });
        if (tick + 1) % 20 == 0 {
            r.yaw_rate_rps[FIRST / 3 + (tick + 1) / 20] = car.state().yaw_rate_rps;
        }
    }
    assert!(r.yaw_rate_rps[LAST / 3] > 0.1);
    for sign in [1., -1.] {
        let result = run(&r, FIRST, LAST, sign * RATIO, None).unwrap();
        close(result.yaw_rms(), 0.);
        close(result.simulated_mps, car.state().speed_mps);
    }
}

#[test]
fn shift_calibration_changes_the_model_without_reading_later_gears() {
    let ratios = [11.2, 8.1, 6.35, 5.15, 4.30, 3.70];
    let mut r = straight();
    r.throttle.fill(1.);
    let compare =
        |log: &Recording, rpm| run_calibrated(log, FIRST, LAST, RATIO, ratios, rpm).unwrap();
    let fallback = compare(&r, None);
    close(fallback.simulated_mps, measure(&r).simulated_mps);
    let early = compare(&r, Some(6400.));
    assert!(early.gear_errors > fallback.gear_errors);
    assert!((early.simulated_mps - fallback.simulated_mps).abs() > 0.01);
    r.gear[FIRST / 3 + 1..].fill(3);
    let changed = compare(&r, Some(6400.));
    assert!(changed.gear_errors < early.gear_errors);
    close(changed.simulated_mps, early.simulated_mps);
    close(changed.rpm_rms(), early.rpm_rms());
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
        |r| r.yaw_rate_rps.truncate(LAST / 3),
        |r| r.yaw_rate_rps[2] = f64::NAN,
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

fn pit_run() -> Recording {
    let mut r = straight();
    r.speed_mps.fill(13.75);
    r.gear.fill(1);
    r.throttle.fill(1.);
    r
}

#[test]
fn limiter_releases_on_the_first_tick_of_the_absolute_input_frame() {
    let r = pit_run();
    let free = measure(&r);
    assert!(!free.to_string().contains("limiter"));
    for (frames, ticks) in [(1, 7), (2, 14), (3, 20), (31, 207), (60, 400)] {
        let end = FIRST + frames;
        let result = run_pit_exit(&r, FIRST, LAST, RATIO, None, end).unwrap();
        let mut car = Vehicle::rolling(13.75, 1).unwrap();
        let full = Controls {
            throttle: 1.,
            ..Controls::default()
        };
        for _ in 0..ticks {
            car.step_pit_limited(full);
        }
        for _ in ticks..400 {
            car.step(full);
        }
        close(result.simulated_mps, car.state().speed_mps);
        assert!(result.simulated_mps < free.simulated_mps);
        assert!(result
            .to_string()
            .contains(&format!("excluding frame {end}.")));
    }
}

#[test]
fn limiter_ignores_measured_speed_after_launch_and_rejects_invalid_releases() {
    let mut r = pit_run();
    for end in [0, FIRST, LAST + 1, usize::MAX] {
        assert!(run_pit_exit(&r, FIRST, LAST, RATIO, None, end).is_err());
    }
    let limited = run_pit_exit(&r, FIRST, LAST, RATIO, None, LAST).unwrap();
    assert!(limited.speed_rms() < 0.15);
    for i in FIRST + 1..=LAST {
        r.speed_mps[i] += (i - FIRST) as f64 * 0.1;
    }
    let changed = run_pit_exit(&r, FIRST, LAST, RATIO, None, LAST).unwrap();
    close(changed.simulated_mps, limited.simulated_mps);
    assert!(changed.speed_rms() > 3.);
}

#[test]
fn full_throttle_pit_launch_settles_below_the_limit_and_accelerates_after_release() {
    let mut car = Vehicle::rolling(1., 1).unwrap();
    let full = Controls {
        throttle: 1.,
        ..Controls::default()
    };
    for tick in 0..HZ * 8 {
        car.step_pit_limited(full);
        assert!(car.state().speed_mps * 3.6 < 50.);
        if tick > HZ * 4 {
            assert!(car.state().speed_mps * 3.6 > 49.);
        }
    }
    for _ in 0..HZ {
        car.step(full);
    }
    assert!(car.state().speed_mps * 3.6 > 65.);
}

#[test]
fn pit_limiter_cuts_throttle_without_clamping_speed_or_changing_other_controls() {
    for (speed, pedal, expected) in [
        (22., 1., 0.),
        (13.5, 0.1, 0.1),
        (12., 1., 1.),
        (13.7, f64::NAN, 0.),
    ] {
        let mut car = Vehicle::rolling(speed, 1).unwrap();
        let mut reference = Vehicle::rolling(speed, 1).unwrap();
        let inputs = Controls {
            throttle: pedal,
            brake: 0.2,
            steer: -0.06,
        };
        car.step_pit_limited(inputs);
        reference.step(Controls {
            throttle: expected,
            ..inputs
        });
        assert_eq!(car.state(), reference.state());
    }
}
