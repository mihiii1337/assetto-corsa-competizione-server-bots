use server_bots_sim::{
    contact::Body,
    dynamics::{Vehicle, HZ},
    race::{AssignedField, ClosedCourse},
    rolling::Phase,
};

// Place a stopped car on the start straight, in the lane of the first
// assigned car. Use its actual heading on this rotated circuit.
fn stopped_ahead(field: &AssignedField<'_>, gap: f64) -> Body {
    let start = field.cars()[0].motion;
    let (sin, cos) = start.yaw_rad.sin_cos();
    Body {
        center: [start.center[0] + gap * cos, start.center[1] + gap * sin],
        yaw: start.yaw_rad,
        ..Vehicle::default().body()
    }
}

#[test]
fn the_car_beside_the_partner_keeps_its_measured_brake_limit() {
    let course = ClosedCourse::mixed().unwrap();
    let run = |estimate| {
        let mut field = AssignedField::new(&course, &[2, 4]).unwrap();
        let green = (course.length_m() / 19. * f64::from(HZ)) as u64;
        field.schedule_formation(0, green);
        let grid = field.cars()[0].motion;
        let (sin, cos) = grid.yaw_rad.sin_cos();
        let mut other = Body {
            center: [grid.center[0] - 3.5 * sin, grid.center[1] + 3.5 * cos],
            yaw: grid.yaw_rad,
            ..Vehicle::default().body()
        };
        // Identify the occupied slot at release. Both local cars reach
        // full speed on the start straight.
        field
            .step_with_numbered_traffic(Phase::Formation, &[other], &[9])
            .unwrap();
        for _ in 0..4 * HZ {
            field.step(Phase::Formation).unwrap();
        }
        let [x, y] = field.cars()[0].motion.center;
        other.center = [x + 0.4 * cos - 3.5 * sin, y + 0.4 * sin + 3.5 * cos];
        other.yaw += 0.002;
        other.yaw_rate = 0.02;
        other.velocity = [18. * cos + 0.6 * sin, 18. * sin - 0.6 * cos];
        let cars = field
            .step_with_turn_estimates(Phase::Formation, &[other], &[9], &[estimate])
            .unwrap();
        [cars[0].controls.brake, cars[1].controls.brake]
    };
    assert_eq!(run(0.), [1., 1.]);
    assert_eq!(run(0.2), [1., 0.]);
}

#[test]
fn rejected_turn_estimates_leave_the_clock_and_traffic_unchanged() {
    let course = ClosedCourse::mixed().unwrap();
    let mut field = AssignedField::new(&course, &[2]).unwrap();
    let mut reference = AssignedField::new(&course, &[2]).unwrap();
    let traffic = [stopped_ahead(&field, 2000.)];
    for phase in [Phase::Hold, Phase::Formation, Phase::Green] {
        for rates in [&[f64::NAN][..], &[1.01], &[-1.01], &[0., 0.]] {
            assert!(field
                .step_with_turn_estimates(phase, &traffic, &[5], rates)
                .is_err());
        }
        let rates: &[f64] = if phase == Phase::Formation {
            &[0.2]
        } else {
            assert!(field
                .step_with_turn_estimates(phase, &traffic, &[5], &[0.2])
                .is_err());
            &[]
        };
        assert_eq!(field.cars(), reference.cars());
        assert_eq!(
            field
                .step_with_turn_estimates(phase, &traffic, &[5], rates)
                .unwrap(),
            reference
                .step_with_numbered_traffic(phase, &traffic, &[5])
                .unwrap()
        );
    }
}

#[test]
fn invalid_observations_allow_a_retry_and_distant_cars_do_not_affect_a_step() {
    let course = ClosedCourse::mixed().unwrap();
    let mut field = AssignedField::new(&course, &[3, 2, 1]).unwrap();
    let mut reference = AssignedField::new(&course, &[3, 2, 1]).unwrap();
    let far = stopped_ahead(&field, 2000.);
    let invalid = Body {
        yaw: f64::NAN,
        ..far
    };
    for phase in [Phase::Hold, Phase::Formation, Phase::Green] {
        assert!(field.step_with_traffic(phase, &[far, invalid]).is_err());
        assert_eq!(field.cars(), reference.cars());
        for _ in 0..4 * HZ {
            assert_eq!(
                field.step_with_traffic(phase, &[far]).unwrap(),
                reference.step(phase).unwrap()
            );
        }
    }
}

#[test]
fn a_blocked_grid_car_can_wait_through_green_then_drive_away() {
    let course = ClosedCourse::mixed().unwrap();
    let mut field = AssignedField::new(&course, &[2]).unwrap();
    let grid = field.cars()[0];
    // An overlapping observation must not apply an impulse or move the grid.
    let overlap = stopped_ahead(&field, 1.);
    let held = field.step_with_traffic(Phase::Hold, &[overlap]).unwrap();
    assert_eq!(held[0].state, grid.state);
    let other = stopped_ahead(&field, 5.5);
    for phase in [Phase::Formation, Phase::Green] {
        for _ in 0..3 * HZ {
            let car = field.step_with_traffic(phase, &[other]).unwrap()[0];
            assert_eq!(car.state, grid.state);
            assert_eq!(car.velocity_mps, [0., 0.]);
            assert_eq!(car.motion.wheel_rad, grid.motion.wheel_rad);
            assert_eq!((car.controls.throttle, car.controls.brake), (0., 1.));
            assert_eq!((car.completed, car.lap, car.best), (0, None, None));
        }
    }
    assert_eq!(field.tick(), 1 + u64::from(6 * HZ));
    for _ in 0..2 * HZ {
        field.step(Phase::Green).unwrap();
    }
    let car = field.cars()[0];
    assert!(car.station_m > 10.);
    let (sin, cos) = grid.motion.yaw_rad.sin_cos();
    let [vx, vy] = car.velocity_mps;
    assert!((vx - car.state.speed_mps * cos).abs() < 1e-6);
    assert!((vy - car.state.speed_mps * sin).abs() < 1e-6);
}

#[test]
fn both_rows_brake_in_formation_and_keep_their_spacing_until_traffic_clears() {
    let course = ClosedCourse::mixed().unwrap();
    let mut field = AssignedField::new(&course, &[1, 2, 3, 4]).unwrap();
    let other = stopped_ahead(&field, 120.);
    let mut braked = false;
    for _ in 0..17 * HZ {
        let cars = field.step_with_traffic(Phase::Formation, &[other]).unwrap();
        braked |= cars[0].state.speed_mps > 15. && cars[0].controls.brake > 0.1;
        assert!(cars[0].station_m < 115.);
        for (i, car) in cars.iter().enumerate() {
            assert!(car.motion.speed_mps * 3.6 <= 70.);
            let row = if i < 2 { 0. } else { 9. };
            assert!((cars[0].station_m - car.station_m - row).abs() < 0.1);
        }
    }
    assert!(braked);
    assert!(field.cars()[0].station_m > 113.);
    for car in field.cars() {
        assert_eq!(car.state.speed_mps, 0.);
        assert_eq!(car.controls.brake, 1.);
    }
    for _ in 0..4 * HZ {
        for car in field.step(Phase::Formation).unwrap() {
            assert!(car.state.speed_mps * 3.6 <= 70.);
        }
    }
    assert!(field.cars().iter().all(|c| c.state.speed_mps * 3.6 > 69.8));
}

#[test]
fn a_green_driver_brakes_for_a_stopped_car_and_resumes_when_it_leaves() {
    let course = ClosedCourse::mixed().unwrap();
    let mut field = AssignedField::new(&course, &[1]).unwrap();
    let other = stopped_ahead(&field, 200.);
    field.step(Phase::Formation).unwrap();
    let mut braked = false;
    for _ in 0..18 * HZ {
        let car = field.step_with_traffic(Phase::Green, &[other]).unwrap()[0];
        braked |= car.state.speed_mps > 25. && car.controls.brake > 0.1;
        assert!(car.station_m < 195.);
    }
    assert!(braked);
    assert!(field.cars()[0].station_m > 193.);
    assert_eq!(field.cars()[0].state.speed_mps, 0.);
    for _ in 0..2 * HZ {
        field.step(Phase::Green).unwrap();
    }
    assert!(field.cars()[0].station_m > 200.);
}

#[test]
fn a_driver_stopped_on_a_bend_can_take_green_and_complete_a_lap() {
    let course = ClosedCourse::mixed().unwrap();
    let mut leader = AssignedField::new(&course, &[1]).unwrap();
    while leader.cars()[0].station_m < 340. {
        leader.step(Phase::Formation).unwrap();
        assert!(leader.tick() < u64::from(25 * HZ));
    }
    let pose = leader.cars()[0].motion;
    let other = Body {
        center: pose.center,
        yaw: pose.yaw_rad,
        ..Vehicle::default().body()
    };
    let mut field = AssignedField::new(&course, &[1]).unwrap();
    for _ in 0..28 * HZ {
        let car = field.step_with_traffic(Phase::Formation, &[other]).unwrap()[0];
        assert!(car.state.speed_mps * 3.6 <= 70.);
        assert!(car.station_m < 335.);
    }
    let stopped = field.cars()[0];
    assert!(stopped.station_m > 332.);
    assert_eq!(stopped.state.speed_mps, 0.);
    for _ in 0..HZ {
        let car = field.step_with_traffic(Phase::Green, &[other]).unwrap()[0];
        assert_eq!(car.state, stopped.state);
    }
    let released = field.tick() * 1000 / u64::from(HZ);
    while field.tick() < course.limit_ticks() {
        if let Some(lap) = field.step(Phase::Green).unwrap()[0].lap {
            assert!(lap.start_ms > released);
            assert!(lap.invalid.is_none());
            return;
        }
    }
    panic!("driver did not finish a lap");
}

#[test]
fn formation_stops_on_a_grade_then_resumes_when_the_leader_moves() {
    let points = server_bots_sim::test_course::course(1.);
    for slope in [-0.18, 0.18] {
        let mut recording = Vec::new();
        for pair in points.windows(2) {
            let [x, y] = pair[0];
            let [u, v] = pair[1];
            for i in 0..4 {
                let t = f64::from(i) * 0.25;
                let x = x + t * (u - x);
                recording.push([x, slope * x, y + t * (v - y)]);
            }
        }
        let course = ClosedCourse::from_recording(&recording, 140.).unwrap();
        let mut field = AssignedField::new(&course, &[1, 2, 3, 4]).unwrap();
        let mut other = stopped_ahead(&field, 80.);
        for _ in 0..15 * HZ {
            let cars = field.step_with_traffic(Phase::Formation, &[other]).unwrap();
            assert!(cars[0].station_m < 75.);
            assert!(cars.iter().all(|c| c.state.speed_mps * 3.6 <= 70.));
        }
        for car in field.cars() {
            assert!((car.grade.abs() - 0.18).abs() < 1e-5);
            assert_eq!(car.state.speed_mps, 0., "{car:?}");
            assert_eq!(car.controls.brake, 1.);
        }
        let (sin, cos) = other.yaw.sin_cos();
        other.velocity = [4. * cos, 4. * sin];
        for _ in 0..2 * HZ {
            other.center[0] += other.velocity[0] / f64::from(HZ);
            other.center[1] += other.velocity[1] / f64::from(HZ);
            let cars = field.step_with_traffic(Phase::Formation, &[other]).unwrap();
            assert!(cars[0].station_m < 83.);
        }
        assert!(field.cars()[0].station_m > 80.);
    }
}
