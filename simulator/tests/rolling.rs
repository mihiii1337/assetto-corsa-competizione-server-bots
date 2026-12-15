use server_bots_sim::{
    driver::{CircuitLine, Driver},
    dynamics::{Controls, HZ},
    field::Field,
    formation::{Formation, Start},
};

fn line(y: f64) -> CircuitLine {
    CircuitLine::new(&[[-150., y], [2200., y]]).unwrap()
}

fn rolling_pair() -> (Field, Driver) {
    let cars = Formation::new(&[22, 24])
        .unwrap()
        .cars(Start::Rolling)
        .unwrap();
    let driver = Driver::rolling(&line(-1.75), 51., &cars[1]).unwrap();
    (Field::new(cars, vec![]).unwrap(), driver)
}

#[test]
fn the_last_row_accelerates_at_green_without_a_brake_pulse() {
    let (mut field, mut follower) = rolling_pair();
    let gas = Controls {
        throttle: 1.,
        ..Controls::default()
    };
    for tick in 0..HZ {
        let command = follower.controls(field.cars(), 1, false).unwrap();
        assert_eq!(command.brake, 0., "brake at tick {tick}");
        assert!(command.throttle > 0., "no throttle at tick {tick}");
        assert!(field.step(&[gas, command]).unwrap().is_empty());
    }
    assert!(field.cars()[1].state().speed_mps > 22.);
}

#[test]
fn the_last_car_stops_behind_a_braking_leader() {
    for delay in [0, 2 * HZ, 6 * HZ, 12 * HZ] {
        let (mut field, mut follower) = rolling_pair();
        let mut closest = f64::INFINITY;
        for tick in 0..delay + 15 * HZ {
            let lead = if tick < delay {
                Controls {
                    throttle: 1.,
                    ..Controls::default()
                }
            } else {
                Controls {
                    brake: 1.,
                    ..Controls::default()
                }
            };
            let command = follower.controls(field.cars(), 1, false).unwrap();
            let hits = field.step(&[lead, command]).unwrap();
            assert!(hits.is_empty(), "contact at tick {tick}, brake at {delay}");
            let cars = field.cars();
            let gap = cars[0].state().x_m - cars[1].state().x_m;
            closest = closest.min(gap);
        }
        let cars = field.cars();
        let gap = cars[0].state().x_m - cars[1].state().x_m;
        eprintln!("Braking at {delay}, closest {closest:.3} m, stopped at {gap:.3} m");
        assert!(closest > 5.);
        assert!((5.0..=7.0).contains(&gap));
        assert_eq!(cars[1].state().speed_mps, 0.);
    }
}

#[test]
fn a_leader_can_hold_formation_speed_then_stop() {
    for seconds in [3, 6, 10, 20] {
        let (mut field, mut follower) = rolling_pair();
        let mut formation = Formation::new(&[22, 24]).unwrap();
        let mut closest = f64::INFINITY;
        for tick in 0..(seconds + 5) * HZ {
            let lead = if tick < seconds * HZ {
                formation.controls(field.cars(), true).unwrap()[0]
            } else {
                Controls {
                    brake: 1.,
                    ..Controls::default()
                }
            };
            let command = follower.controls(field.cars(), 1, false).unwrap();
            let hits = field.step(&[lead, command]).unwrap();
            assert!(hits.is_empty(), "contact at tick {tick}");
            let gap = field.cars()[0].state().x_m - field.cars()[1].state().x_m;
            closest = closest.min(gap);
        }
        eprintln!("After {seconds} s at formation speed, closest {closest:.3} m");
        assert!(closest > 5.);
        assert_eq!(field.cars()[1].state().speed_mps, 0.);
    }
}

#[test]
fn both_columns_stop_when_the_leaders_brake_one_second_after_green() {
    let slots: Vec<_> = (1..=24).collect();
    let grid = Formation::new(&slots).unwrap();
    let lanes = [line(1.75), line(-1.75)];
    let mut field = Field::new(grid.cars(Start::Rolling).unwrap(), vec![]).unwrap();
    let mut drivers: Vec<_> = field
        .cars()
        .iter()
        .enumerate()
        .map(|(i, car)| Driver::rolling(&lanes[i % 2], car.state().x_m + 150., car).unwrap())
        .collect();
    let mut commands = [Controls::default(); 24];
    for tick in 0..8 * HZ {
        for (i, driver) in drivers.iter_mut().enumerate() {
            commands[i] = if i < 2 && tick >= HZ {
                Controls {
                    brake: 1.,
                    ..Controls::default()
                }
            } else {
                driver.controls(field.cars(), i, false).unwrap()
            };
        }
        if tick < HZ {
            assert!(
                commands.iter().all(|c| c.brake == 0.),
                "brake at tick {tick}"
            );
        }
        assert!(
            field.step(&commands).unwrap().is_empty(),
            "contact at tick {tick}"
        );
        for row in field.cars().windows(3) {
            assert!(row[0].state().x_m - row[2].state().x_m > 5.);
        }
    }
    assert!(field.cars().iter().all(|car| car.state().speed_mps == 0.));
}
