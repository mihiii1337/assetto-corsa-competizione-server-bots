use server_bots_sim::{
    dynamics::HZ,
    road::Road,
    rolling::{Phase, RollingField},
};
use std::f64::consts::FRAC_PI_2;

const LINE: [[f64; 2]; 2] = [[320., -640.], [320., 1360.]];
const SLOTS: [u8; 3] = [24, 3, 1];
const POLE: f64 = 140.;

fn reject(field: &mut RollingField, phase: Phase) {
    let before = field.samples().to_vec();
    assert!(field.step(phase).is_err());
    assert_eq!(field.samples(), before);
}

#[test]
fn sparse_rows_keep_their_positions_in_both_orders() {
    let road = Road::new(&LINE, 5.).unwrap();
    let mut a = RollingField::new(&SLOTS, &LINE, POLE, &road).unwrap();
    let mut b = RollingField::new(&[3, 1, 24], &LINE, POLE, &road).unwrap();
    let mut distance = [0.; 3];
    let mut speed = [0.; 3];
    for tick in 0..=10 * HZ {
        if tick > 0 {
            for field in [&mut a, &mut b] {
                field
                    .step(if tick <= HZ {
                        Phase::Hold
                    } else if tick <= 9 * HZ {
                        Phase::Formation
                    } else {
                        Phase::Green
                    })
                    .unwrap();
            }
        }
        // Only the first field sees invalid transitions. Motion must still agree.
        if tick == HZ {
            reject(&mut a, Phase::Green);
        } else if tick == 2 * HZ {
            reject(&mut a, Phase::Hold);
        } else if tick == 9 * HZ + 1 {
            reject(&mut a, Phase::Formation);
        }
        let cars = a.samples();
        assert_eq!(cars.len(), 3);
        assert_eq!(b.samples(), [cars[1], cars[2], cars[0]]);
        let travel = cars[2].center[1] + 500.;
        // The cars face +Y. The odd slots are on the side with lower X.
        let starts = [[321.75, -599.], [318.25, -509.], [318.25, -500.]];
        for (i, car) in cars.iter().enumerate() {
            let [x, y] = starts[i];
            assert_eq!((car.slot, car.tick), (SLOTS[i], u64::from(tick)));
            assert!((car.yaw_rad - FRAC_PI_2).abs() < 0.01);
            assert!((car.center[0] - x).abs() < 0.01);
            distance[i] += (speed[i] + car.speed_mps) * 0.5 / f64::from(HZ);
            speed[i] = car.speed_mps;
            assert!((car.center[1] - y - distance[i]).abs() < 0.01);
            let kmh = car.speed_mps * 3.6;
            if tick <= HZ {
                assert!((car.center[0] - x).hypot(car.center[1] - y) < 1e-7);
                assert_eq!(kmh, 0.);
                assert_eq!(car.wheel_rad, [0.; 4]);
            } else if tick <= 9 * HZ {
                assert!((car.center[1] - y - travel).abs() < 1.);
                assert!((0.0..=70.).contains(&kmh));
                if tick == 9 * HZ {
                    assert!(travel > 0. && kmh >= 69.8);
                }
            } else if tick == 10 * HZ {
                assert!(kmh > 70.);
            }
        }
    }
}

#[test]
fn rolling_grid_requires_valid_slots_space_and_road() {
    let road = Road::new(&LINE, 5.).unwrap();
    for slots in [&[][..], &[0], &[25], &[3, 3]] {
        assert!(RollingField::new(slots, &LINE, POLE, &road).is_err());
    }
    // Slot 24 needs 99 m of line behind the pole.
    assert!(RollingField::new(&SLOTS, &LINE, 98., &road).is_err());
    let wrong = Road::new(&[[340., -640.], [340., 1360.]], 5.).unwrap();
    assert!(RollingField::new(&SLOTS, &LINE, POLE, &wrong).is_err());
}

#[test]
fn formation_cannot_run_past_the_end_of_the_line() {
    let road = Road::new(&LINE, 5.).unwrap();
    let short = [LINE[0], [320., -495.]];
    let mut field = RollingField::new(&SLOTS, &short, POLE, &road).unwrap();
    field.step(Phase::Hold).unwrap();
    for _ in 0..5 * HZ {
        let before = field.samples().to_vec();
        if field.step(Phase::Formation).is_err() {
            assert_eq!(before, field.samples());
            reject(&mut field, Phase::Formation);
            reject(&mut field, Phase::Green);
            return;
        }
        assert!(field.samples()[2].center[1] <= short[1][1]);
    }
    panic!("the pole car had only 5 m of line ahead");
}

#[test]
fn green_requires_enough_line_for_the_race_driver() {
    let road = Road::new(&LINE, 5.).unwrap();
    let mut field = RollingField::new(&[1], &[LINE[0], [320., -495.]], POLE, &road).unwrap();
    for _ in 0..HZ / 2 {
        field.step(Phase::Formation).unwrap();
    }
    for _ in 0..3 * HZ {
        if field.step(Phase::Green).is_err() {
            assert!(field.samples()[0].center[1] < -495.);
            reject(&mut field, Phase::Green);
            return;
        }
    }
    panic!("the race driver passed the end of the line");
}

#[test]
fn the_first_and_last_rows_follow_two_opposite_turns() {
    // Two tangent 45 degree turns of radius 20 m. Check the car
    // positions against the circles, independently of the waypoints.
    let r = 20.;
    let x_end = r * 2_f64.sqrt();
    let y_end = 2. * r - x_end;
    let mut line = vec![[-320., 0.]];
    for i in 0..=80 {
        let angle = FRAC_PI_2 * f64::from(i.min(80 - i)) / 80.;
        let x = r * angle.sin();
        let y = r * (1. - angle.cos());
        line.push(if i <= 40 {
            [x, y]
        } else {
            [x_end - x, y_end - y]
        });
    }
    line.push([500., y_end]);
    let road = Road::new(&line, 5.).unwrap();
    let mut field = RollingField::new(&[2, 23, 1, 24], &line, POLE, &road).unwrap();
    for _ in 0..30 * HZ {
        field.step(Phase::Formation).unwrap();
        for car in field.samples() {
            let [x, y] = car.center;
            let lateral = if x < 0. {
                y
            } else if x > x_end {
                y - y_end
            } else if x + y <= r {
                r - x.hypot(r - y)
            } else {
                (x_end - x).hypot(r - y_end + y) - r
            };
            let expected = if car.slot % 2 == 1 { 1.75 } else { -1.75 };
            assert!((lateral - expected).abs() < 0.5, "{car:?}");
        }
        if field.samples().iter().all(|s| s.center[0] > x_end + 100.) {
            return;
        }
    }
    panic!("the last row did not exit the second turn");
}
