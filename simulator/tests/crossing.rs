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
    for (speed, x, y) in [
        (10., 6.5, 14.),
        (20., 14., 13.),
        (3., 3.5, 13.5),
        (10., 7., 13.5),
        (20., 17., 13.5),
        (20., 4.5, 7.),
        (20., 14.5, 11.),
    ] {
        for side in [1., -1.] {
            let line = CircuitLine::new(&[[0., 0.], [300., 0.]]).unwrap();
            let car = Vehicle::rolling(speed, 1).unwrap();
            let mut driver = Driver::rolling(&line, 0., &car).unwrap();
            let mut other = Vehicle::rolling(10., 1).unwrap();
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
