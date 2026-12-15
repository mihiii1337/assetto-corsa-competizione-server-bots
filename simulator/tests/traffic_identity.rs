use server_bots_sim::{
    contact::{resolve, Body},
    dynamics::{Vehicle, HZ},
    race::{outline, AssignedField, ClosedCourse},
    rolling::Phase,
};

#[test]
fn invalid_race_numbers_leave_the_field_in_formation_for_a_retry() {
    let course = ClosedCourse::mixed().unwrap();
    let mut field = AssignedField::new(&course, &[3]).unwrap();
    let mut reference = AssignedField::new(&course, &[3]).unwrap();
    let traffic = [2000., 2010.].map(|x| Body {
        center: [x, 0.],
        ..Vehicle::default().body()
    });
    field.step(Phase::Formation).unwrap();
    reference.step(Phase::Formation).unwrap();

    for numbers in [&[][..], &[1], &[1, 2, 3], &[7, 7], &[1, 0], &[1, 1000]] {
        assert!(
            field
                .step_with_numbered_traffic(Phase::Green, &traffic, numbers)
                .is_err(),
            "accepted {numbers:?}"
        );
        assert_eq!(field.cars(), reference.cars());
    }
    let numbers: Vec<_> = (1..=25).collect();
    assert!(field
        .step_with_numbered_traffic(Phase::Green, &[traffic[0]; 25], &numbers)
        .is_err());
    assert_eq!(field.cars(), reference.cars());

    // The failed requests must not change the phase or advance the clock.
    for phase in [Phase::Formation, Phase::Green] {
        assert_eq!(
            field
                .step_with_numbered_traffic(phase, &traffic, &[1, 999])
                .unwrap(),
            reference.step(phase).unwrap()
        );
    }
}

fn long_straight() -> ClosedCourse {
    let mut points = outline();
    for [x, _] in &mut points {
        *x *= 4.;
    }
    ClosedCourse::new(&points, [100., 1200., 2400.]).unwrap()
}

fn start(course: &ClosedCourse) -> AssignedField<'_> {
    let mut field = AssignedField::new(course, &[1]).unwrap();
    for _ in 0..6 * HZ {
        field.step(Phase::Formation).unwrap();
    }
    field
}

#[test]
fn a_driver_follows_an_unnumbered_leader_on_a_clear_straight() {
    let course = long_straight();
    let mut anonymous = start(&course);
    let mut numbered = start(&course);
    let [start, lane] = anonymous.cars()[0].motion.center;
    let mut leader = Body {
        center: [start + 35., lane],
        velocity: [16., 0.],
        ..Vehicle::default().body()
    };
    for _ in 0..12 * HZ {
        let car = anonymous
            .step_with_traffic(Phase::Green, &[leader])
            .unwrap()[0];
        numbered
            .step_with_numbered_traffic(Phase::Green, &[leader], &[42])
            .unwrap();
        leader.center[0] += leader.velocity[0] / f64::from(HZ);
        let [x, y] = car.motion.center;
        assert!((y - lane).abs() < 0.3);
        assert!(leader.center[0] - x > 4.8);
    }
    assert!(leader.center[0] - anonymous.cars()[0].motion.center[0] < 20.);
    assert!(numbered.cars()[0].motion.center[0] > leader.center[0] + 12.);
}

#[test]
fn pass_a_slow_leader_when_the_other_lane_clears_after_following() {
    let course = long_straight();
    let mut field = start(&course);
    let [x, lane] = field.cars()[0].motion.center;
    let mut traffic = [lane, -lane].map(|y| Body {
        center: [x + 35., y],
        velocity: [12., 0.],
        ..Vehicle::default().body()
    });
    for tick in 0..26 * HZ {
        let count = if tick < 10 * HZ { 2 } else { 1 };
        let car = field
            .step_with_numbered_traffic(Phase::Green, &traffic[..count], &[42, 43][..count])
            .unwrap()[0];
        let mut own = Body {
            center: car.motion.center,
            yaw: car.motion.yaw_rad,
            velocity: car.velocity_mps,
            yaw_rate: car.state.yaw_rate_rps,
            ..Vehicle::default().body()
        };
        for other in &mut traffic[..count] {
            other.center[0] += other.velocity[0] / f64::from(HZ);
            assert!(resolve(&mut own, other).unwrap().is_none(), "tick {tick}");
        }
        let [x, y] = car.motion.center;
        let gap = traffic[0].center[0] - x;
        if count == 2 {
            assert!(gap > 4.8 && (y - lane).abs() < 0.3);
            if tick + 1 == 10 * HZ {
                assert!(gap < 8., "gap {gap} m");
                assert!((car.motion.speed_mps - 12.).abs() < 0.3);
            }
        } else if gap < -12. && (y - lane).abs() < 0.2 {
            return;
        }
    }
    panic!("the driver did not pass car 42 and return to the starting lane");
}
