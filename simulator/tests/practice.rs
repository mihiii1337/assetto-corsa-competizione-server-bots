//! Practice and qualifying start in the assigned pit boxes.
use server_bots_sim::{
    dynamics::{HZ, MAX_STEER_RAD, WHEEL_RADIUS},
    race::{ClosedCourse, PracticeField},
    test_course::course_with_laps,
};

#[test]
fn sparse_slots_keep_their_boxes_and_clock_across_roster_changes() {
    let course = ClosedCourse::mixed().unwrap();
    for slots in [&[0][..], &[25], &[3, 3]] {
        assert!(PracticeField::new_at(&course, slots, 91).is_err());
    }
    let mut field = PracticeField::new_at(&course, &[24, 3], 91).unwrap();
    let initial = field.cars().to_vec();
    assert_ne!(initial[0].motion.center, initial[1].motion.center);
    for slot in [0, 3, 25] {
        assert!(field.join(slot).is_err());
    }
    assert!(field.remove(10).is_err());
    assert_eq!(field.cars(), initial);
    for tick in 92..=191 {
        field.step(false).unwrap();
        assert_eq!(field.tick(), tick);
        for (i, car) in field.cars().iter().enumerate() {
            let mut held = initial[i].motion;
            held.tick = tick;
            assert_eq!(car.motion, held);
            assert_eq!(field.stage(i), "pit");
        }
    }
    let waiting = field.cars()[1];
    field.remove(24).unwrap();
    field.join(24).unwrap();
    assert_eq!(field.cars()[0], waiting);
    let fresh = field.cars()[1];
    assert_eq!(fresh.motion.slot, 24);
    assert_eq!(fresh.motion.center, initial[0].motion.center);
    assert_eq!(fresh.motion.tick, field.tick());
    assert_eq!(fresh.motion.wheel_rad, [0.; 4]);
    assert_eq!((fresh.completed, fresh.best, fresh.lap), (0, None, None));
}

#[test]
fn the_lowest_slot_leaves_first_and_keeps_moving_during_a_hold() {
    let course = ClosedCourse::mixed().unwrap();
    let mut field = PracticeField::new_at(&course, &[24, 10], 0).unwrap();
    field.join(3).unwrap();
    let boxes = field.cars().to_vec();
    for _ in 0..5 * HZ {
        let cars = field.step(true).unwrap();
        if cars.iter().any(|c| c.motion.speed_mps > 0.) {
            break;
        }
    }
    let first = field.cars()[2].motion;
    assert_eq!(first.slot, 3);
    assert!(first.speed_mps > 0.);
    for _ in 0..6 * HZ {
        field.step(false).unwrap();
    }
    assert!(field.cars()[2].motion.wheel_rad[0] > first.wheel_rad[0]);
    for (car, start) in field.cars()[..2].iter().zip(&boxes) {
        assert_eq!(car.motion.center, start.motion.center);
        assert_eq!(car.motion.wheel_rad, [0.; 4]);
    }
}

#[test]
fn hold_the_car_and_obey_the_pit_limit_on_a_descent() {
    // Tilt the straight in both directions. The recording importer
    // chooses which straight is at the start of this oval.
    let mut downhill = false;
    for slope in [-0.19, 0.19] {
        let mut points = Vec::new();
        for p in course_with_laps(1., 1).windows(2) {
            for i in 0..5 {
                let t = f64::from(i) / 5.;
                let x = p[0][0] + t * (p[1][0] - p[0][0]);
                let z = p[0][1] + t * (p[1][1] - p[0][1]);
                points.push([x, 100. + slope * x, z]);
            }
        }
        let course = ClosedCourse::from_recording(&points, 140.).unwrap();
        let mut session = PracticeField::new_at(&course, &[24], 0).unwrap();
        let box_center = session.cars()[0].motion.center;
        for _ in 0..HZ {
            assert_eq!(session.step(false).unwrap()[0].motion.center, box_center);
        }
        while session.stage(0) == "pit" {
            let car = session.step(true).unwrap()[0];
            let kmh = car.motion.speed_mps * 3.6;
            downhill |= car.grade < -0.18 && kmh > 55.;
            assert!(kmh <= 60., "speed {kmh} km/h on grade {}", car.grade);
            assert!(car.motion.tick < u64::from(30 * HZ));
        }
    }
    assert!(downhill);
}

#[test]
fn pit_exit_yields_to_a_car_about_to_complete_its_out_lap() {
    let course = ClosedCourse::mixed().unwrap();
    // Test the two adjacent release ticks where the order changes
    // and three joins that previously caused contact near the line.
    for (slot, at, yield_to_track) in [
        (2, 20_664, false),
        (2, 20_665, true),
        (2, 21_000, true),
        (2, 21_044, true),
        (24, 16_740, true),
    ] {
        let mut session = PracticeField::new_at(&course, &[1], 0).unwrap();
        let mut clear = false;
        for tick in 1..=90 * u64::from(HZ) {
            if tick == at + 1 {
                session.join(slot).unwrap();
            }
            let cars = session.step(true).unwrap();
            if cars.len() == 2 {
                let [x, z] = cars[0].motion.center;
                let [a, b] = cars[1].motion.center;
                assert!((x - a).hypot(z - b) > 3.5);
                if cars[1].station_m >= 135. {
                    assert_eq!(cars[0].station_m > course.length_m() + 135., yield_to_track);
                    assert!(cars[1].motion.speed_mps > 10.);
                    clear = true;
                    break;
                }
            }
        }
        assert!(clear, "slot {slot} did not clear the merge");
    }
}

#[test]
#[ignore = "run with cargo test --release --test practice -- --ignored"]
fn all_24_cars_merge_with_returning_traffic_and_complete_two_valid_laps() {
    let course = ClosedCourse::mixed().unwrap();
    let slots: [u8; 24] = std::array::from_fn(|i| ((7 * i + 5) % 24 + 1) as u8);
    let mut field = PracticeField::new_at(&course, &slots, 0).unwrap();
    // Measure crossings directly from the car centres on the Mixed start straight.
    let [x, y] = course.outline()[0];
    let [u, v] = course.outline()[1];
    let (sin, cos) = (v - y).atan2(u - x).sin_cos();
    let along = |[a, b]: [f64; 2]| (a - x) * cos + (b - y) * sin - 100.;
    let across = |[a, b]: [f64; 2]| (b - y) * cos - (a - x) * sin;
    let mut previous = field.cars().to_vec();
    let mut stages = ["pit"; 24];
    let mut starts = [None; 24];
    let mut overlap = false;
    let mut next_slot = 1;
    for tick in 1..=600 * u64::from(HZ) {
        field
            .step(true)
            .unwrap_or_else(|e| panic!("tick {tick}: {e}"));
        assert_eq!(field.cars().len(), 24);
        for (i, car) in field.cars().iter().enumerate() {
            let (before, now) = (previous[i].motion, car.motion);
            let slot = slots[i];
            assert_eq!((now.tick, now.slot), (tick, slot));
            if before.wheel_rad == [0.; 4] && now.speed_mps > 0. {
                eprintln!("slot {slot} left the box at tick {tick}");
                assert_eq!(slot, next_slot);
                next_slot += 1;
            }
            let wheels = before.wheel_centers().into_iter().zip(now.wheel_centers());
            for (j, ([a, b], [c, d])) in wheels.enumerate() {
                let distance = (c - a).hypot(d - b);
                let roll = (now.wheel_rad[j] - before.wheel_rad[j]) * WHEEL_RADIUS;
                let steer = if j < 2 {
                    car.controls.steer * MAX_STEER_RAD
                } else {
                    0.
                };
                let yaw = before.yaw_rad + steer;
                let end = now.yaw_rad + steer;
                let (sin, cos) = (yaw.sin() + end.sin())
                    .atan2(yaw.cos() + end.cos())
                    .sin_cos();
                let projected = (c - a) * cos + (d - b) * sin;
                assert!(
                    distance <= 0.31 && (roll - projected).abs() < 1e-7,
                    "slot {slot} at {tick}"
                );
            }
            let stage = field.stage(i);
            if stage == "pit" {
                assert_eq!(stages[i], "pit");
                assert_eq!((car.lap, car.best), (None, None));
                assert!(now.speed_mps * 3.6 <= 60., "slot {slot} at {tick}");
            } else {
                let (a, b) = (along(before.center), along(now.center));
                // The exit route can cross the line as the car merges.
                // Only a return from the far side of the circuit starts timing.
                let cross = car.station_m > course.length_m()
                    && a < 0.
                    && b >= 0.
                    && across(now.center).abs() <= 5.;
                assert_eq!(car.lap.is_some(), cross && starts[i].is_some());
                if cross {
                    assert_ne!(stages[i], "pit");
                    let ms = ((tick as f64 - 1. - a / (b - a)) * 1000. / f64::from(HZ))
                        .round_ties_even() as u64;
                    if let Some(lap) = car.lap {
                        eprintln!("slot {slot} finished lap {} at tick {tick}", car.completed);
                        assert_eq!((lap.slot, lap.invalid), (slot, None));
                        assert_eq!(Some(lap.start_ms), starts[i]);
                        assert_eq!(lap.finish_ms, ms);
                        assert!(!lap.sectors_ms.contains(&0));
                        assert_eq!(lap.sectors_ms.iter().sum::<u64>(), lap.elapsed_ms());
                    }
                    starts[i] = Some(ms);
                }
                let expected = if starts[i].is_some() {
                    "timed"
                } else {
                    "outLap"
                };
                assert_eq!(stage, expected, "slot {slot} at tick {tick}");
            }
            stages[i] = stage;
            assert_eq!(
                car.completed,
                previous[i].completed + u64::from(car.lap.is_some())
            );
            assert_eq!(car.best.is_some(), car.completed > 0);
        }
        overlap |= stages.contains(&"pit") && stages.contains(&"timed");
        if field.cars().iter().all(|c| c.completed >= 2) {
            assert!(overlap);
            assert_eq!(next_slot, 25);
            return;
        }
        previous.copy_from_slice(field.cars());
    }
    panic!("some cars did not finish two timed laps in 600 s");
}
