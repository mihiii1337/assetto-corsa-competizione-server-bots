//! Observations from other controllers on the Mixed circuit.
use server_bots_sim::{
    contact::{resolve, Body},
    dynamics::{Vehicle, HZ},
    race::{AssignedCar, ClosedCourse, PracticeField},
};

fn straight(course: &ClosedCourse, station: f64, offset: f64, speed: f64) -> Body {
    let [x, z] = course.outline()[0];
    let [a, b] = course.outline()[1];
    let yaw = (b - z).atan2(a - x);
    let (sin, cos) = yaw.sin_cos();
    Body {
        center: [
            x + station * cos - offset * sin,
            z + station * sin + offset * cos,
        ],
        velocity: [speed * cos, speed * sin],
        yaw,
        ..Vehicle::default().body()
    }
}

fn observation(car: &AssignedCar) -> Body {
    let m = car.motion;
    Body {
        center: m.center,
        velocity: car.velocity_mps,
        yaw: m.yaw_rad,
        yaw_rate: car.state.yaw_rate_rps,
        ..Vehicle::default().body()
    }
}

#[test]
fn a_blocked_box_does_not_reserve_the_lane() {
    let course = ClosedCourse::mixed().unwrap();
    let mut field = PracticeField::new_at(&course, &[1, 24], 0).unwrap();
    let parked = straight(&course, -5., -10., 0.);
    let initial = field.cars()[0].motion;
    for _ in 0..HZ {
        let cars = field.step_with_traffic(true, &[parked]).unwrap();
        assert_eq!(cars.len(), 2);
        assert_eq!(cars[0].motion.center, initial.center);
        assert_eq!(cars[0].controls.brake, 1.);
    }
    assert!(field.cars()[1].motion.speed_mps > 0.);
}

#[test]
fn check_the_stopping_gap_before_release_and_replace_traffic_each_step() {
    let course = ClosedCourse::mixed().unwrap();
    let mut field = PracticeField::new_at(&course, &[1], 35).unwrap();
    // This car is beyond the turn out of the box, but the driver
    // would have to stop before the next car can leave.
    let parked = straight(&course, 6., -10., 0.);
    for _ in 0..HZ {
        let car = field.step_with_traffic(true, &[parked]).unwrap()[0];
        assert_eq!(car.motion.wheel_rad, [0.; 4]);
        assert_eq!(car.controls.brake, 1.);
    }
    let clear = straight(&course, 6., 0., 0.);
    let car = field.step_with_traffic(true, &[clear]).unwrap()[0];
    assert!(car.motion.speed_mps > 0.);
}

#[test]
fn distant_traffic_and_rejected_updates_leave_the_original_drive_unchanged() {
    let course = ClosedCourse::mixed().unwrap();
    let mut solo = PracticeField::new_at(&course, &[2], 0).unwrap();
    let mut observed = PracticeField::new_at(&course, &[2], 0).unwrap();
    for tick in 0..15 * HZ {
        let s = -200. + 50. * f64::from(tick) / f64::from(HZ);
        let far = straight(&course, s, 100., 50.);
        if tick == 6 * HZ {
            let mut bad = far;
            bad.velocity[1] = f64::NAN;
            assert!(observed.step_with_traffic(true, &[far, bad]).is_err());
            assert!(observed.step_with_traffic(true, &[far; 25]).is_err());
            assert_eq!(observed.tick(), solo.tick());
            assert_eq!(observed.cars(), solo.cars());
        }
        let expected = solo.step(true).unwrap();
        assert_eq!(observed.step_with_traffic(true, &[far]).unwrap(), expected);
    }
    assert!(observed.cars()[0].station_m > 135.);
}

#[test]
fn yield_to_a_returning_driver_even_with_one_missing_observation() {
    let course = ClosedCourse::mixed().unwrap();
    let mut returning = PracticeField::new_at(&course, &[1], 0).unwrap();
    for _ in 0..21_000 {
        returning.step(true).unwrap();
    }
    let mut solo = PracticeField::new_at(&course, &[2], returning.tick()).unwrap();
    let mut exiting = PracticeField::new_at(&course, &[2], returning.tick()).unwrap();
    let mut missed = false;
    let mut yielded = false;
    for _ in 0..20 * HZ {
        let other = observation(&returning.cars()[0]);
        let s = exiting.cars()[0].station_m;
        let car = if s >= 30. && !missed {
            missed = true;
            exiting.step(true).unwrap()[0]
        } else {
            exiting.step_with_traffic(true, &[other]).unwrap()[0]
        };
        let free = solo.step(true).unwrap()[0];
        let arriving = returning.step(true).unwrap()[0];
        if s < 74. && arriving.station_m < course.length_m() + s {
            yielded |= car.motion.speed_mps + 1. < free.motion.speed_mps;
        }
        let hit = resolve(&mut observation(&car), &mut observation(&arriving)).unwrap();
        assert!(hit.is_none(), "contact at {}", car.motion.tick);
        if car.station_m >= 135. {
            assert!(missed && yielded);
            assert!(arriving.station_m > course.length_m() + 135.);
            assert!(free.station_m > car.station_m);
            assert_eq!(exiting.stage(0), "outLap");
            return;
        }
    }
    panic!("the driver did not leave the pit exit");
}

#[test]
fn stop_behind_traffic_follow_it_and_finish_a_timed_lap() {
    let course = ClosedCourse::mixed().unwrap();
    let mut field = PracticeField::new_at(&course, &[3], 23).unwrap();
    let parked = straight(&course, 210., 0., 0.);
    let mut braked = false;
    for _ in 0..25 * HZ {
        let car = field.step_with_traffic(true, &[parked]).unwrap()[0];
        braked |= car.station_m > 135. && car.controls.brake > 0.1;
        assert!(car.station_m < 205.);
        assert_eq!((car.completed, car.lap, car.best), (0, None, None));
    }
    let stopped = field.cars()[0];
    assert!(braked);
    assert_eq!(stopped.motion.speed_mps, 0.);
    assert!((203.0..205.0).contains(&stopped.station_m));
    for tick in 1..=4 * HZ {
        let s = 210. + 6. * f64::from(tick) / f64::from(HZ);
        let moving = straight(&course, s, 0., 6.);
        let car = field.step_with_traffic(false, &[moving]).unwrap()[0];
        assert!(s - car.station_m > 5.);
    }
    assert!((5.0..7.0).contains(&field.cars()[0].motion.speed_mps));
    assert_eq!(field.stage(0), "outLap");
    for _ in 0..150 * HZ {
        let car = field.step(false).unwrap()[0];
        if let Some(lap) = car.lap {
            assert_eq!(field.stage(0), "timed");
            assert_eq!((lap.slot, lap.invalid), (3, None));
            assert_eq!(car.completed, 1);
            assert_eq!(car.best, Some(lap));
            assert_eq!(lap.sectors_ms.iter().sum::<u64>(), lap.elapsed_ms());
            return;
        }
    }
    panic!("missing timed lap after the traffic cleared");
}

#[test]
fn leave_room_for_fast_and_slow_cars_across_the_full_width_of_the_merge() {
    let course = ClosedCourse::mixed().unwrap();
    for (start, offset, speed) in [(-200., -2., 65.), (-100., -4., 50.), (60., 0., 10.)] {
        let mut field = PracticeField::new_at(&course, &[1], 0).unwrap();
        while field.cars()[0].station_m < 0. {
            field.step(true).unwrap();
            assert!(field.tick() < u64::from(10 * HZ));
        }
        let step = speed / f64::from(HZ);
        for tick in 0..20 * HZ {
            let s = start + step * f64::from(tick);
            let traffic = straight(&course, s, offset, speed);
            let car = field.step_with_traffic(true, &[traffic]).unwrap()[0];
            let mut other = straight(&course, s + step, offset, speed);
            let hit = resolve(&mut observation(&car), &mut other).unwrap();
            assert!(hit.is_none(), "contact at {s} m, offset {offset} m");
            if s > 155. {
                break;
            }
        }
        for _ in 0..10 * HZ {
            field.step(false).unwrap();
        }
        assert!(field.cars()[0].station_m > 135.);
    }
}

#[test]
fn wait_before_the_merge_when_the_handover_is_blocked() {
    let course = ClosedCourse::mixed().unwrap();
    let mut field = PracticeField::new_at(&course, &[1], 0).unwrap();
    let mut stopped = straight(&course, 135., 3.25, 0.);
    stopped.yaw += std::f64::consts::FRAC_PI_2;
    let clear = straight(&course, 135., 4., 0.);
    for i in 0..15 * HZ {
        // The reported speed can vary around zero. Include a small
        // reverse velocity that the forward traffic check cannot use.
        if i == HZ {
            stopped.velocity = straight(&course, 135., 0., -0.05).velocity;
        }
        let traffic = if i % 2 == 0 {
            [clear, stopped]
        } else {
            [stopped, clear]
        };
        let car = field.step_with_traffic(true, &traffic).unwrap()[0];
        assert!(car.station_m <= 47., "passed the yield point at tick {i}");
        assert!(resolve(&mut observation(&car), &mut { stopped })
            .unwrap()
            .is_none());
    }
    let waiting = field.cars()[0];
    assert!((46.0..=47.).contains(&waiting.station_m));
    assert_eq!(waiting.motion.speed_mps, 0.);
    for _ in 0..12 * HZ {
        field.step_with_traffic(true, &[clear]).unwrap();
    }
    assert!(field.cars()[0].station_m > 140.);
}
