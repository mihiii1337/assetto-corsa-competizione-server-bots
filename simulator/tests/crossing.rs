//! Cross two level straights. In free motion the first car reaches the
//! crossing six seconds after the start. Use no changes to poses in motion.
use server_bots_sim::{
    driver::{CircuitLine, Driver},
    dynamics::{Controls, State, Vehicle, HZ},
    field::Field,
};
use std::f64::consts::FRAC_PI_2;

const START_MPS: f64 = 50.;
const CROSS: u32 = 6 * HZ;
const END: u32 = 13 * HZ;

fn approach() -> (Vehicle, Driver, Vec<State>) {
    let line = CircuitLine::new(&[[0., 0.], [1500., 0.]]).unwrap();
    let car = Vehicle::rolling(START_MPS, 4).unwrap();
    let mut solo = car.clone();
    let mut free = Driver::rolling(&line, 0., &solo).unwrap();
    let mut reference = vec![solo.state()];
    for _ in 0..END {
        let cmd = free
            .controls(std::slice::from_ref(&solo), 0, false)
            .unwrap();
        solo.step(cmd);
        reference.push(solo.state());
    }
    let driver = Driver::rolling(&line, 0., &car).unwrap();
    (car, driver, reference)
}

// Find a fixed pedal position that balances drag. Check the resulting
// motion independently on every tick of the crossing test.
fn cruise(car: &Vehicle) -> Controls {
    let (mut lo, mut hi) = (0., 1.);
    let mut cmd = Controls::default();
    for _ in 0..52 {
        cmd.throttle = (lo + hi) / 2.;
        let mut probe = car.clone();
        probe.step(cmd);
        if probe.state().speed_mps < car.state().speed_mps {
            lo = cmd.throttle;
        } else {
            hi = cmd.throttle;
        }
    }
    cmd
}

fn check_crossing(side: f64, speed: f64, offset_s: f64) {
    let (car, mut driver, reference) = approach();
    let x = reference[CROSS as usize].x_m;
    let time = f64::from(CROSS) / f64::from(HZ) + offset_s;
    let mut priority = Vehicle::rolling(speed, if speed < 20. { 1 } else { 4 }).unwrap();
    let gas = cruise(&priority);
    priority.place(x, -side * speed * time, side * FRAC_PI_2);
    let reach = car.body().half_length + priority.body().half_width;
    let mut field = Field::new(vec![car, priority], vec![]).unwrap();
    let mut first_brake = None;
    for tick in 1..=END {
        let cmd = driver.controls(field.cars(), 0, false).unwrap();
        if cmd.brake > 0. {
            first_brake.get_or_insert(tick);
        }
        assert!(
            field.step(&[cmd, gas]).unwrap().is_empty(),
            "contact at tick {tick}"
        );
        let a = field.cars()[0].state();
        let b = field.cars()[1].state();
        let expected = side * speed * (f64::from(tick) / f64::from(HZ) - time);
        assert!((b.x_m - x).hypot(b.y_m - expected) < 1e-7);
        if offset_s != 0. {
            assert_eq!(a, reference[tick as usize]);
        } else if side * b.y_m <= reach {
            assert!(a.x_m < x - reach, "late response at tick {tick}");
        }
    }
    assert!(field.cars()[0].state().x_m > x + 50.);
    if offset_s == 0. {
        assert!(first_brake.unwrap() + HZ < CROSS);
    } else {
        assert!(first_brake.is_none());
    }
}

#[test]
fn a_slow_car_holds_the_brake_inside_the_margin_then_moves_again() {
    for (speed, x, y) in [(1., 4., 9.), (3., 4.3, 10.), (10., 7.5, 15.)] {
        for side in [1., -1.] {
            let line = CircuitLine::new(&[[0., 0.], [300., 0.]]).unwrap();
            let car = Vehicle::rolling(speed, 1).unwrap();
            let mut driver = Driver::rolling(&line, 0., &car).unwrap();
            let mut other = Vehicle::rolling(10., 1).unwrap();
            let gas = cruise(&other);
            other.place(x, -side * y, side * FRAC_PI_2);
            let mut field = Field::new(vec![car, other], vec![]).unwrap();
            let mut stopped = false;
            for tick in 1..=4 * HZ {
                let cmd = driver.controls(field.cars(), 0, false).unwrap();
                assert!(
                    field.step(&[cmd, gas]).unwrap().is_empty(),
                    "contact at tick {tick}"
                );
                let state = field.cars()[0].state();
                if tick <= HZ {
                    stopped |= state.speed_mps == 0.;
                }
            }
            assert!(stopped);
            assert!(field.cars()[0].state().x_m > 10.);
        }
    }
}

#[test]
fn clear_a_short_crossing_when_there_is_no_space_to_stop() {
    for (speed, x, y, cross_speed) in [
        (10., 6.5, 15.5, 17.),
        (10., 6.5, 10.52, 10.),
        (10., 6.5, 14., 10.),
        (20., 14., 13., 10.),
        (3., 3.5, 13.5, 10.),
        (10., 7., 13.5, 10.),
        (20., 17., 13.5, 10.),
        (20., 4.5, 7., 10.),
        (20., 14.5, 11., 10.),
    ] {
        for side in [1., -1.] {
            let line = CircuitLine::new(&[[0., 0.], [300., 0.]]).unwrap();
            let car = Vehicle::rolling(speed, 1).unwrap();
            let mut driver = Driver::rolling(&line, 0., &car).unwrap();
            let mut other = Vehicle::rolling(cross_speed, 1).unwrap();
            let gas = cruise(&other);
            other.place(x, -side * y, side * FRAC_PI_2);
            let mut field = Field::new(vec![car, other], vec![]).unwrap();
            for tick in 1..=2 * HZ {
                let cmd = driver.controls(field.cars(), 0, false).unwrap();
                assert!(
                    field.step(&[cmd, gas]).unwrap().is_empty(),
                    "contact at tick {tick}"
                );
            }
            assert!(field.cars()[0].state().x_m > x + 3.4);
        }
    }
}

#[test]
fn check_the_crossing_point_even_when_the_other_car_starts_behind() {
    check_diagonal(-4., 10., 42., 4);
}

#[test]
fn a_diagonal_car_can_leave_room_to_stop_inside_the_projected_bounds() {
    check_diagonal(2.5, 2., 10., 1);
}

fn check_diagonal(x: f64, vx: f64, vy: f64, gear: u8) {
    for side in [-1., 1.] {
        let line = CircuitLine::new(&[[0., 0.], [300., 0.]]).unwrap();
        let car = Vehicle::rolling(1., 1).unwrap();
        let mut driver = Driver::rolling(&line, 0., &car).unwrap();
        let mut other = Vehicle::rolling(vx.hypot(vy), gear).unwrap();
        let gas = cruise(&other);
        other.place(x, -side * vy, side * vy.atan2(vx));
        let mut field = Field::new(vec![car, other], vec![]).unwrap();
        for tick in 1..=4 * HZ {
            let cmd = driver.controls(field.cars(), 0, false).unwrap();
            assert!(
                field.step(&[cmd, gas]).unwrap().is_empty(),
                "contact at tick {tick}"
            );
            let b = field.cars()[1].state();
            let t = f64::from(tick) / f64::from(HZ);
            assert!((b.x_m - x - vx * t).hypot(b.y_m - side * vy * (t - 1.)) < 1e-7);
        }
        assert!(field.cars()[0].state().x_m > 10.);
    }
}

#[test]
fn passing_the_intersection_does_not_move_the_end_of_the_required_straight() {
    let car = Vehicle::rolling(20., 1).unwrap();
    let mut other = Vehicle::rolling(0.25_f64.hypot(1.25), 1).unwrap();
    other.place(0.79, -3.95, 1.25_f64.atan2(-0.25));
    let mut field = [car, other];
    field[0].place(0.1, 0., 0.);
    let command = |end| {
        let line = CircuitLine::new(&[[0., 0.], [end, 0.]]).unwrap();
        let mut driver = Driver::rolling(&line, 0.1, &field[0]).unwrap();
        driver.controls(&field, 0, false).unwrap()
    };
    assert_eq!(command(12.), command(13.));
    assert!(command(12.).throttle > 0.);
    assert_eq!(command(11.99).brake, 1.);
}

#[test]
fn diagonal_crossing_has_twelve_metres_of_straight_after_the_intersection() {
    for side in [-1., 1.] {
        let line = CircuitLine::new(&[[0., 0.], [112., 0.]]).unwrap();
        let car = Vehicle::rolling(50., 4).unwrap();
        let mut driver = Driver::rolling(&line, 0., &car).unwrap();
        let mut other = Vehicle::rolling(2_f64.hypot(10.), 1).unwrap();
        let gas = cruise(&other);
        other.place(96.2, -side * 19., side * 10_f64.atan2(2.));
        let mut field = Field::new(vec![car, other], vec![]).unwrap();
        for tick in 1..=5 * HZ {
            let cmd = driver.controls(field.cars(), 0, false).unwrap();
            assert!(
                field.step(&[cmd, gas]).unwrap().is_empty(),
                "contact at tick {tick}"
            );
            if field.cars()[0].state().x_m > 106. {
                break;
            }
        }
        assert!(field.cars()[0].state().x_m > 106.);
    }
}

#[test]
fn preserve_the_passage_when_both_drivers_have_too_little_space_to_stop() {
    for reverse in [false, true] {
        let mut cars = Vec::new();
        let mut drivers = Vec::new();
        for (points, speed) in [
            ([[-4., 0.], [300., 0.]], 8.),
            ([[0., -13.8], [0., 300.]], 20.),
        ] {
            let line = CircuitLine::new(&points).unwrap();
            let mut car = Vehicle::rolling(speed, 1).unwrap();
            car.place(points[0][0], points[0][1], line.heading(0.));
            drivers.push(Driver::rolling(&line, 0., &car).unwrap());
            cars.push(car);
        }
        if reverse {
            cars.reverse();
            drivers.reverse();
        }
        let mut field = Field::new(cars, vec![]).unwrap();
        for tick in 1..=4 * HZ {
            let commands = [
                drivers[0].controls(field.cars(), 0, false).unwrap(),
                drivers[1].controls(field.cars(), 1, false).unwrap(),
            ];
            assert!(
                field.step(&commands).unwrap().is_empty(),
                "contact at tick {tick}"
            );
        }
        assert!(field.cars()[usize::from(reverse)].state().x_m > 10.);
        assert!(field.cars()[usize::from(!reverse)].state().y_m > 10.);
    }
}

#[test]
fn the_other_car_moves_along_both_axes_during_the_crossing() {
    for side in [-1., 1.] {
        let line = CircuitLine::new(&[[0., 0.], [300., 0.]]).unwrap();
        let car = Vehicle::rolling(10., 1).unwrap();
        let mut driver = Driver::rolling(&line, 0., &car).unwrap();
        let mut other = Vehicle::rolling(10_f64.hypot(2.), 1).unwrap();
        let gas = cruise(&other);
        other.place(8.5, -side * 11., side * 10_f64.atan2(-2.));
        let mut field = Field::new(vec![car, other], vec![]).unwrap();
        for tick in 1..=2 * HZ {
            let cmd = driver.controls(field.cars(), 0, false).unwrap();
            assert!(
                field.step(&[cmd, gas]).unwrap().is_empty(),
                "contact at tick {tick}"
            );
        }
        assert!(field.cars()[0].state().x_m > 15.);
    }
}

#[test]
fn two_drivers_can_start_again_after_stopping_at_the_crossing() {
    shared_stop(7.2, 10., FRAC_PI_2, 200.);
}

#[test]
fn a_shared_stop_uses_the_same_margin_at_rest_and_in_motion() {
    for cm in 395..=415 {
        shared_stop(f64::from(cm) / 100., 1., FRAC_PI_2, 200.);
    }
}

#[test]
fn a_diagonal_stop_uses_the_intersection_and_leaves_room_to_pass() {
    for (degrees, distance) in [(80_f64, 3.604), (95., 3.503), (100., 3.604)] {
        shared_stop(distance, 0.016, degrees.to_radians(), 12.);
    }
}

fn shared_stop(distance: f64, speed: f64, heading: f64, runout: f64) {
    let (s, c) = heading.sin_cos();
    for reverse in [false, true] {
        let a_line = CircuitLine::new(&[[-distance, 0.], [runout, 0.]]).unwrap();
        let b_line =
            CircuitLine::new(&[[-distance * c, -distance * s], [runout * c, runout * s]]).unwrap();
        let mut a = Vehicle::rolling(speed, 1).unwrap();
        let mut b = a.clone();
        a.place(-distance, 0., 0.);
        b.place(-distance * c, -distance * s, heading);
        let mut da = Driver::rolling(&a_line, 0., &a).unwrap();
        let mut db = Driver::rolling(&b_line, 0., &b).unwrap();
        let mut cars = vec![a, b];
        if reverse {
            cars.reverse();
        }
        let i = usize::from(reverse);
        let j = 1 - i;
        let mut field = Field::new(cars, vec![]).unwrap();
        let mut commands = [Controls::default(); 2];
        let mut stopped = false;
        for tick in 1..=8 * HZ {
            commands[i] = da.controls(field.cars(), i, false).unwrap();
            commands[j] = db.controls(field.cars(), j, false).unwrap();
            assert!(
                field.step(&commands).unwrap().is_empty(),
                "contact at tick {tick}"
            );
            stopped |= field.cars().iter().all(|c| c.state().speed_mps == 0.);
            if stopped && field.cars()[i].state().speed_mps > 0. {
                assert!(field.cars()[j].state().y_m > 0.);
            }
            if runout == 12. && field.cars()[i].state().x_m > 0. {
                break;
            }
        }
        assert!(stopped);
        let finish = if runout == 12. { 0. } else { 20. };
        assert!(field.cars()[i].state().x_m > finish && field.cars()[j].state().y_m > finish);
    }
}

#[test]
fn a_lateral_offset_does_not_create_clearance_on_the_planned_line() {
    let line = CircuitLine::new(&[[0., 0.], [300., 0.]]).unwrap();
    let mut car = Vehicle::rolling(0.1, 1).unwrap();
    car.place(0., -0.6, 0.);
    let mut driver = Driver::rolling(&line, 0., &car).unwrap();
    let mut stopped = Vehicle::default();
    stopped.place(0.5, 2.9, -FRAC_PI_2);
    let mut field = Field::new(vec![car, stopped], vec![]).unwrap();
    for tick in 1..=2 * HZ {
        let cmd = driver.controls(field.cars(), 0, false).unwrap();
        assert!(
            field.step(&[cmd, Controls::default()]).unwrap().is_empty(),
            "contact at tick {tick}"
        );
    }
    assert_eq!(field.cars()[0].state().speed_mps, 0.);
}

#[test]
fn slow_traffic_can_block_the_straight_for_several_seconds() {
    let (car, mut driver, _) = approach();
    let mut other = Vehicle::rolling(0.9, 1).unwrap();
    let gas = cruise(&other);
    other.place(110., -5., FRAC_PI_2);
    let mut field = Field::new(vec![car, other], vec![]).unwrap();
    for tick in 1..=20 * HZ {
        let cmd = driver.controls(field.cars(), 0, false).unwrap();
        assert!(
            field.step(&[cmd, gas]).unwrap().is_empty(),
            "contact at tick {tick}"
        );
        let expected = -5. + 0.9 * f64::from(tick) / f64::from(HZ);
        assert!((field.cars()[1].state().y_m - expected).abs() < 1e-7);
    }
    assert!(field.cars()[0].state().x_m > 160.);
}

#[test]
fn yield_to_a_vehicle_from_either_side_then_continue() {
    for side in [1., -1.] {
        check_crossing(side, 50., 0.);
        check_crossing(side, 10., 0.);
    }
}

#[test]
fn keep_the_solo_pace_if_the_other_car_clears_in_time() {
    for side in [1., -1.] {
        for offset in [-5., -2., -1., 1., 2., 5.] {
            check_crossing(side, 50., offset);
            check_crossing(side, 10., offset);
        }
    }
}

#[test]
fn identical_drivers_can_cross_in_either_input_order() {
    for reverse in [false, true] {
        let (a, mut driver, reference) = approach();
        let x = reference[CROSS as usize].x_m;
        let line = CircuitLine::new(&[[x, -x], [x, 1000.]]).unwrap();
        let mut b = a.clone();
        b.place(x, -x, FRAC_PI_2);
        let mut other = Driver::rolling(&line, 0., &b).unwrap();
        let mut cars = vec![a, b];
        if reverse {
            cars.reverse();
        }
        let mut field = Field::new(cars, vec![]).unwrap();
        let i = usize::from(reverse);
        let j = 1 - i;
        let mut commands = [Controls::default(); 2];
        for tick in 1..=END {
            commands[i] = driver.controls(field.cars(), i, false).unwrap();
            commands[j] = other.controls(field.cars(), j, false).unwrap();
            assert!(field.step(&commands).unwrap().is_empty());
            if tick == CROSS {
                assert!(field.cars()[i].state().x_m < x - 5.);
                assert!(field.cars()[j].state().y_m.abs() < 1e-6);
            }
        }
        assert!(field.cars()[i].state().x_m > x + 50.);
        assert!(field.cars()[j].state().y_m > 50.);
    }
}
