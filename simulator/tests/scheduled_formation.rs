use server_bots_sim::{
    dynamics::HZ,
    race::{AssignedField, ClosedCourse},
    rolling::Phase,
};

#[test]
fn a_sparse_grid_reaches_the_signal_at_speed_and_starts_the_first_timed_lap() {
    let course = ClosedCourse::mixed().unwrap();
    let line = course.length_m();
    for seconds in [145, 190] {
        let green = u64::from(seconds * HZ);
        let mut field = AssignedField::new(&course, &[1, 23]).unwrap();
        field.schedule_formation(0, green);
        let mut approach_ticks = 0;
        let mut previous = [0.; 2];
        for _ in 0..green {
            let cars = field.step(Phase::Formation).unwrap();
            let approach = cars[0].station_m >= line - 100.;
            approach_ticks += u32::from(approach);
            for (car, before) in cars.iter().zip(&mut previous) {
                let speed = car.motion.speed_mps;
                // The scheduled delay alone must not cause hard braking.
                assert!((*before - speed) * f64::from(HZ) < 4.);
                *before = speed;
                assert!(3.6 * speed <= 70.);
                assert!(!approach || 3.6 * speed >= 69.8);
                assert_eq!((car.completed, car.lap), (0, None));
            }
        }
        assert!(approach_ticks >= 5 * HZ);
        assert!((field.cars()[0].station_m - line).abs() < 1.);
        assert!((field.cars()[1].station_m + 99. - line).abs() < 1.);

        // Mixed has a timing line 100 m after the signal. If a driver
        // passed it before green, the first finish would be a lap late.
        let mut finished = [false; 2];
        for _ in 0..90 * HZ {
            let cars = field.step(Phase::Green).unwrap();
            for (car, done) in cars.iter().zip(&mut finished) {
                if let Some(lap) = car.lap {
                    assert!(lap.start_ms > u64::from(seconds) * 1000);
                    assert!(lap.invalid.is_none());
                    assert!((car.station_m - 2. * line - 100.).abs() < 0.5);
                    *done = true;
                }
            }
            if finished == [true; 2] {
                break;
            }
        }
        assert_eq!(finished, [true; 2]);
    }
}

#[test]
fn short_and_multi_lap_schedules_keep_the_original_formation_pace() {
    let course = ClosedCourse::mixed().unwrap();
    for seconds in [4, 215] {
        let green = u64::from(seconds * HZ);
        let mut reference = AssignedField::new(&course, &[24]).unwrap();
        let mut scheduled = AssignedField::new(&course, &[24]).unwrap();
        scheduled.schedule_formation(0, green);
        for _ in 0..green {
            assert_eq!(
                scheduled.step(Phase::Formation).unwrap(),
                reference.step(Phase::Formation).unwrap()
            );
        }
    }
}
