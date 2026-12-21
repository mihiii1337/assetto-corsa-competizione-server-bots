use server_bots_sim::{
    dynamics::{Controls, Vehicle, MAX_STEER_RAD, WHEEL_RADIUS},
    motion::{steered_wheel_rates, wheel_rates, MotionSink},
};

#[test]
fn a_sideways_slide_does_not_turn_straight_wheels() {
    let mut cars = [Vehicle::default()];
    let mut sink = MotionSink::new(&[1], &cars).unwrap();
    cars[0].place(0., 0.025, 0.);
    let sample = sink.record(1, &cars).unwrap()[0];
    assert_eq!(sample.wheel_rad, [0.; 4]);
    assert_eq!(wheel_rates(0., [0., 10.], 0.), [0.; 4]);
}

#[test]
fn only_the_steered_front_wheels_roll_during_pure_side_motion() {
    for steer in [-0.75, 0.75] {
        let mut cars = [Vehicle::default()];
        let mut sink = MotionSink::new(&[2], &cars).unwrap();
        cars[0].step(Controls {
            steer,
            ..Controls::default()
        });
        cars[0].place(0., 0.025, 0.);
        let sample = sink.record(1, &cars).unwrap()[0];
        let angle = 0.025 * (steer * MAX_STEER_RAD).sin() / WHEEL_RADIUS;
        for (actual, expected) in sample.wheel_rad.into_iter().zip([angle, angle, 0., 0.]) {
            assert!((actual - expected).abs() < 1e-12);
        }
    }
}

#[test]
fn keep_roll_direction_across_the_heading_boundary() {
    for side in [-1., 1.] {
        let mut cars = [Vehicle::default()];
        let pi = std::f64::consts::PI;
        let half = 0.001;
        cars[0].place(0., 0., side * (pi - half));
        let mut sink = MotionSink::new(&[1], &cars).unwrap();
        cars[0].place(-0.025, 0., -side * (pi - half));
        let now = sink.record(1, &cars).unwrap()[0];
        let shift = 2. * 0.8 * side * half.sin();
        for (i, roll) in now.wheel_rad.into_iter().enumerate() {
            let distance = if i % 2 == 0 {
                0.025 - shift
            } else {
                0.025 + shift
            };
            assert!((roll * WHEEL_RADIUS - distance).abs() < 1e-12);
        }
    }
}

#[test]
fn include_the_velocity_due_to_yaw_at_the_steered_front_axle() {
    for sign in [-1., 1.] {
        let angle = sign * 0.25;
        let rate = steered_wheel_rates(std::f64::consts::FRAC_PI_2, [3., -4.], sign * 2., angle);
        for (i, wheel) in rate.into_iter().enumerate() {
            let along = -4. + if i % 2 == 0 { -1.6 * sign } else { 1.6 * sign };
            let expected = if i < 2 {
                along * angle.cos() + (-3. + 2. * sign * 1.45) * angle.sin()
            } else {
                along
            };
            assert!((wheel * WHEEL_RADIUS - expected).abs() < 1e-12);
        }
    }
}
