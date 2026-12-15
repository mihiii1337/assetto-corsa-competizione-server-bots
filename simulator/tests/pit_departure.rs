//! Synthetic pit lane. After the initial placement, only the field moves the cars.
use server_bots_sim::{
    contact::Body,
    driver::{Driver, Route},
    dynamics::{Controls, State, Vehicle, HZ},
    field::Field,
};

const MERGE_M: f64 = 18.0;
const PIT_END_M: f64 = 220.0;

fn route() -> Route {
    // Join the straight at x = 15 m with zero slope at both ends of the turn.
    let points: Vec<_> = (0..=600)
        .map(|i| {
            let x = f64::from(i) * 0.5;
            let t = (x / 15.0).min(1.0);
            [x, -6.0 * (1.0 - t * t * (3.0 - 2.0 * t))]
        })
        .collect();
    Route::new(&points, MERGE_M, PIT_END_M).unwrap()
}

fn field(cars: Vec<Vehicle>) -> Field {
    // The wall starts at x = 15 m. Driving straight out of the box hits it.
    let wall = Body {
        center: [120.0, -5.5],
        half_length: 105.0,
        half_width: 2.5,
        inv_mass: 0.0,
        inv_inertia: 0.0,
        ..Vehicle::default().body()
    };
    Field::new(cars, vec![wall]).unwrap()
}

fn cruise(car: &Vehicle) -> Controls {
    Controls {
        throttle: (15.15 - car.state().speed_mps).clamp(0.0, 1.0),
        ..Controls::default()
    }
}

fn step(field: &mut Field, driver: &mut Driver, release: bool, other: Controls) -> State {
    let n = field.cars().len();
    let command = driver.controls(field.cars(), 0, release).unwrap();
    let hits = field.step(&[command, other][..n]).unwrap();
    assert!(hits.is_empty(), "{hits:?}");
    let state = field.cars()[0].state();
    assert!(state.speed_mps * 3.6 <= 60.0, "{state:?}");
    state
}

// Return the first tick of physical motion. The starter can run before then.
fn departure(traffic_x: Option<f64>, stalled: bool) -> u32 {
    let path = route();
    let merge_x = path.point(MERGE_M)[0];
    let exit_x = path.point(PIT_END_M)[0];
    let mut car = path.vehicle();
    if stalled {
        car.stall();
    }
    let initial = car.body();
    let mut cars = vec![car];
    if let Some(x) = traffic_x {
        let mut through = Vehicle::rolling(15.0, 1).unwrap();
        through.place(x, 0.0, 0.0);
        cars.push(through);
    }
    let mut field = field(cars);
    let mut driver = Driver::new(path);
    let mut launch = None;
    for tick in 0..30 * HZ {
        let release = tick >= HZ;
        let traffic = field.cars().get(1);
        let blocked = traffic.is_some_and(|c| c.state().x_m - c.body().half_length <= merge_x);
        let other = traffic.map(cruise).unwrap_or_default();
        let state = step(&mut field, &mut driver, release, other);
        if !release || blocked {
            assert_eq!(field.cars()[0].body(), initial, "tick {tick}");
        }
        if !release {
            assert!(!driver.departed());
            assert_eq!(field.restart_count(0), Some(0));
        }
        if state.speed_mps > 0.0 {
            launch.get_or_insert(tick);
        }
        if state.x_m >= exit_x {
            assert!(driver.departed());
            assert!(driver.progress_m() > 200.0 && state.x_m > 200.0);
            assert!(state.y_m.abs() < 0.25, "{state:?}");
            assert!(field.cars()[0].engine_running());
            assert_eq!(field.restart_count(0), Some(u64::from(stalled)));
            return launch.unwrap();
        }
    }
    panic!(
        "did not reach the pit exit at {:?}",
        field.cars()[0].state()
    );
}

#[test]
fn holds_in_the_box_until_the_neighbour_clears_the_turn() {
    for spacing in [7.5, 8., 8.5] {
        let path = route();
        let mut neighbour = Vehicle::default();
        neighbour.place(spacing, -6., 0.);
        let mut field = Field::new(vec![path.vehicle(), neighbour], vec![]).unwrap();
        let mut driver = Driver::new(path);
        let initial = field.cars()[0].body();
        for tick in 0..10 * HZ {
            // Start the parked neighbour only after the original collision window.
            let other = if tick < 3 * HZ {
                Controls::default()
            } else {
                cruise(&field.cars()[1])
            };
            step(&mut field, &mut driver, true, other);
            if tick < 3 * HZ {
                assert_eq!(field.cars()[0].body(), initial);
                assert!(!driver.departed());
            }
        }
        assert!(driver.progress_m() > 30.);
    }
}

#[test]
fn leaves_when_the_next_box_is_clear_of_the_turn() {
    let path = route();
    let mut neighbour = Vehicle::default();
    neighbour.place(11., -6., 0.);
    let mut field = Field::new(vec![path.vehicle(), neighbour], vec![]).unwrap();
    let mut driver = Driver::new(path);
    for _ in 0..8 * HZ {
        step(&mut field, &mut driver, true, Controls::default());
    }
    assert!(driver.progress_m() > 50.);
}

#[test]
fn stops_for_a_sideways_car_with_its_nose_in_the_lane() {
    let path = route();
    let mut obstacle = Vehicle::default();
    obstacle.place(100., 3., -std::f64::consts::FRAC_PI_2);
    let mut field = field(vec![path.vehicle(), obstacle]);
    let mut driver = Driver::new(path);
    for _ in 0..20 * HZ {
        step(&mut field, &mut driver, true, Controls::default());
    }
    let car = field.cars()[0].state();
    assert_eq!(car.speed_mps, 0.);
    assert!((91.0..96.0).contains(&car.x_m));
}

#[test]
fn does_not_report_departure_during_a_downshift_at_rest() {
    let path = route();
    let initial = path.vehicle().state();
    let mut car = Vehicle::rolling(0., 2).unwrap();
    car.place(initial.x_m, initial.y_m, initial.yaw_rad);
    let mut field = field(vec![car]);
    let mut driver = Driver::new(path);
    step(&mut field, &mut driver, true, Controls::default());
    assert_eq!(field.cars()[0].state().speed_mps, 0.);
    for _ in 0..HZ {
        step(&mut field, &mut driver, false, Controls::default());
        assert!(!driver.departed());
        assert_eq!(field.cars()[0].state().speed_mps, 0.);
    }
    for _ in 0..HZ {
        step(&mut field, &mut driver, true, Controls::default());
    }
    assert!(driver.departed());
}

#[test]
fn waits_for_release_and_for_the_last_car_to_pass() {
    let clear = departure(None, false);
    let early = departure(Some(-12.0), false);
    let late = departure(Some(-70.0), false);
    assert!(clear < early && early < late, "{clear} {early} {late}");
}

#[test]
fn stalled_car_restarts_once_and_waits_for_traffic() {
    let running = departure(Some(-70.0), false);
    let stalled = departure(Some(-70.0), true);
    assert!(stalled >= running + HZ * 400 / 1000);
}

#[test]
fn rechecks_traffic_during_the_restart() {
    let path = route();
    let merge_x = path.point(MERGE_M)[0];
    let mut car = path.vehicle();
    car.stall();
    let initial = car.body();
    let mut traffic = Vehicle::default();
    traffic.place(-20.0, 0.0, 0.0);
    let mut field = field(vec![car, traffic]);
    let mut driver = Driver::new(path);

    // The lane is initially clear. Traffic starts to move on the first
    // starter tick, before the engine can drive the departing car.
    for _ in 0..8 * HZ {
        let other = cruise(&field.cars()[1]);
        let state = step(&mut field, &mut driver, true, other);
        assert_eq!(field.restart_count(0), Some(1));
        if state.speed_mps > 0.0 {
            let passing = field.cars()[1].body();
            assert!(passing.center[0] - passing.half_length > merge_x);
            return;
        }
        assert_eq!(field.cars()[0].body(), initial);
    }
    panic!("did not leave after traffic passed");
}

#[test]
fn stops_behind_a_stationary_leader_and_follows_it_out() {
    let path = route();
    let exit_x = path.point(PIT_END_M)[0];
    let mut leader = Vehicle::default();
    leader.place(100.0, 0.0, 0.0);
    let mut field = field(vec![path.vehicle(), leader]);
    let mut driver = Driver::new(path);
    for tick in 0..35 * HZ {
        let other = if tick < 20 * HZ {
            Controls::default()
        } else {
            cruise(&field.cars()[1])
        };
        let state = step(&mut field, &mut driver, true, other);
        let gap = field.cars()[1].state().x_m - state.x_m;
        assert!(gap > 5.0, "centre gap {gap} m at tick {tick}");
        if (18 * HZ..20 * HZ).contains(&tick) {
            assert!(gap < 15.0, "centre gap {gap} m at tick {tick}");
            assert_eq!(state.speed_mps, 0.0, "{state:?}");
        }
        if state.x_m >= exit_x {
            assert!(tick > 20 * HZ && state.speed_mps > 10.0);
            return;
        }
    }
    panic!(
        "did not follow the leader out at {:?}",
        field.cars()[0].state()
    );
}
