use server_bots_sim::{
    driver::{CircuitLine, Driver},
    dynamics::Vehicle,
};
use std::f64::consts::FRAC_PI_2;

#[test]
fn rolling_start_requires_a_valid_line_and_forward_motion() {
    assert!(CircuitLine::new(&[]).is_err());
    assert!(CircuitLine::new(&[[0., 0.], [100., f64::NAN]]).is_err());
    let line = CircuitLine::new(&[[0., 0.], [100., 0.]]).unwrap();
    assert!(Driver::rolling(&line, 0., &Vehicle::default()).is_err());
    let mut car = Vehicle::rolling(19., 2).unwrap();
    assert!(Driver::rolling(&line, 0., &car).is_ok());
    for s in [-0.1, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(Driver::rolling(&line, s, &car).is_err(), "progress {s}");
    }
    for (y, yaw) in [
        (3.5, 0.),
        (0., FRAC_PI_2),
        (f64::NAN, 0.),
        (0., f64::INFINITY),
    ] {
        car.place(0., y, yaw);
        assert!(
            Driver::rolling(&line, 0., &car).is_err(),
            "y {y}, yaw {yaw}"
        );
    }
    car.place(99.75, 0., 0.);
    for s in [100., 100.25] {
        assert!(Driver::rolling(&line, s, &car).is_err(), "progress {s}");
    }
    car.place(100., 0., 0.);
    assert!(Driver::rolling(&line, 99.75, &car).is_err());
}

#[test]
fn a_short_final_segment_does_not_hide_the_end_of_the_line() {
    for end in [10.1, 10.125, 100.125] {
        let line = CircuitLine::new(&[[0., 0.], [end, 0.]]).unwrap();
        let mut car = Vehicle::rolling(19., 2).unwrap();
        car.place(end, 0., 0.);
        assert!(Driver::rolling(&line, end - 1., &car).is_err(), "end {end}");
        car.place(end - 0.125, 0., 0.);
        let driver = Driver::rolling(&line, end - 1., &car).unwrap();
        assert!((driver.progress_m() - (end - 0.125)).abs() < 1e-9);
    }
}

#[test]
fn rolling_start_keeps_the_assigned_lap_on_a_repeated_straight() {
    // The first lap turns left at x = 100 m. The second continues straight.
    let line = CircuitLine::new(&[
        [0., 0.],
        [100., 0.],
        [100., 100.],
        [0., 100.],
        [0., 0.],
        [300., 0.],
    ])
    .unwrap();
    let mut car = Vehicle::rolling(19., 2).unwrap();
    car.place(90.25, 0., 0.);
    let mut driver = Driver::rolling(&line, 490., &car).unwrap();
    assert!(driver.departed());
    assert!((driver.progress_m() - 490.25).abs() < 1e-9);
    let controls = driver.controls(&[car], 0, false).unwrap();
    assert!(controls.throttle > 0. && controls.brake == 0.);
}
