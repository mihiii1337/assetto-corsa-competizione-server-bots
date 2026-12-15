use server_bots_sim::dynamics::{Controls, Vehicle, HZ};

fn deceleration_g(speed_mps: f64, gear: u8, steer: f64, brake: f64) -> f64 {
    let mut car = Vehicle::rolling(speed_mps, gear).unwrap();
    let mut controls = Controls {
        steer,
        ..Controls::default()
    };
    // Establish the turn before the brake application.
    for _ in 0..HZ / 4 {
        car.step(controls);
    }
    let start = car.state();
    if steer > 0.0 {
        assert!(start.yaw_rate_rps > 0.1, "{start:?}");
    }
    controls.brake = brake;
    for _ in 0..HZ / 10 {
        car.step(controls);
    }
    // Use speed magnitude so the change in heading does not count as braking.
    (start.speed_mps - car.state().speed_mps) / (0.1 * 9.81)
}

#[test]
fn full_braking_increases_with_speed_and_decreases_in_a_turn() {
    let slow = deceleration_g(30.0, 2, 0.0, 1.0);
    let straight = deceleration_g(40.0, 3, 0.0, 1.0);
    let fast = deceleration_g(50.0, 4, 0.0, 1.0);
    let turn = deceleration_g(40.0, 3, 0.09, 1.0);
    assert!(
        1.35 < slow && slow < straight && straight < fast && fast < 2.15,
        "straight deceleration in g at 30, 40 and 50 m/s = {slow}, {straight}, {fast}"
    );
    assert!(fast - slow > 0.15, "slow {slow} g, fast {fast} g");
    assert!(
        0.7 < turn && turn < straight - 0.15,
        "turn {turn} g, straight {straight} g"
    );
}

#[test]
fn light_braking_adds_to_closed_throttle_deceleration() {
    let coast = deceleration_g(40.0, 3, 0.0, 0.0);
    let light = deceleration_g(40.0, 3, 0.0, 0.2);
    assert!((0.10..0.40).contains(&coast), "coast {coast} g");
    assert!(
        (0.20..0.45).contains(&(light - coast)),
        "coast {coast} g, light braking {light} g"
    );
}

#[test]
fn overlapping_pedals_keep_drive_at_speed_but_allow_a_full_stop() {
    let mut car = Vehicle::with_ratios(19., 1, [8.6, 6.4, 5.2, 4.3, 3.7, 3.3]).unwrap();
    let mut command = Controls {
        steer: 0.,
        throttle: 1.,
        brake: 0.6,
    };
    for _ in 0..2 * HZ {
        car.step(command);
    }
    assert!((15.0..23.0).contains(&car.state().speed_mps));
    command.brake = 1.;
    for _ in 0..3 * HZ {
        car.step(command);
    }
    assert_eq!(car.state().speed_mps, 0.);
}

#[test]
fn increasing_lock_does_not_make_the_rear_slide_away_in_a_steady_turn() {
    for direction in [-1.0, 1.0] {
        let mut car = Vehicle::with_ratios(31., 2, [8.6, 6.4, 5.2, 4.3, 3.7, 3.3]).unwrap();
        for tick in 0..2 * HZ {
            let ramp = (f64::from(tick) / f64::from(HZ)).min(1.);
            car.step(Controls {
                steer: direction * 0.24 * ramp,
                brake: 0.,
                throttle: 0.25,
            });
        }
        let state = car.state();
        let [vx, vy] = car.body().velocity;
        let side_speed = vy * state.yaw_rad.cos() - vx * state.yaw_rad.sin();
        assert!(side_speed.abs() < 0.10 * state.speed_mps, "{state:?}");
        assert!(
            (0.35..0.85).contains(&(direction * state.yaw_rate_rps)),
            "{state:?}"
        );
        assert_eq!(state.gear, 2);
    }
}
