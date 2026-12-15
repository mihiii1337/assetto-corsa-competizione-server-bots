use server_bots_sim::{
    driver::{Driver, Route},
    dynamics::{Controls, Vehicle, HZ},
    field::Field,
};

#[test]
fn respects_the_pit_exit_and_brakes_early_for_a_stopped_car() {
    const EXIT: f64 = 120.25; // Between two route samples.
    const LEADER: f64 = 1400.0;
    let route = Route::new(&[[0.0, 0.0], [1600.0, 0.0]], 18.0, EXIT).unwrap();
    let mut leader = Vehicle::default();
    leader.place(LEADER, 0.0, 0.0);
    let mut field = Field::new(vec![route.vehicle(), leader], vec![]).unwrap();
    let mut driver = Driver::new(route);
    let mut braked = false;

    for _ in 0..60 * HZ {
        let before = field.cars()[0].state();
        let command = driver.controls(field.cars(), 0, true).unwrap();
        if !braked && before.speed_mps > 50.0 && command.brake > 0.05 {
            // Allow 0.5 m/s² above the traffic target for sampling and brake response.
            let remaining = LEADER - before.x_m - 6.0;
            let stopping_distance = before.speed_mps.powi(2) / (2.0 * 7.5);
            assert!(remaining > stopping_distance, "late braking at {before:?}");
            braked = true;
        }
        let hits = field.step(&[command, Controls::default()]).unwrap();
        assert!(hits.is_empty(), "{hits:?}");
        if before.x_m <= EXIT {
            let after = field.cars()[0].state();
            assert!(after.speed_mps * 3.6 <= 60.0, "{after:?}");
        }
    }
    let car = field.cars()[0].state();
    assert!(braked, "no braking at circuit speed");
    assert_eq!(car.speed_mps, 0.0);
    assert!((5.0..=7.0).contains(&(LEADER - car.x_m)), "{car:?}");
}
