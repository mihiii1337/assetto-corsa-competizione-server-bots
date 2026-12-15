use server_bots_sim::{
    contact::Body,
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

#[test]
fn a_driver_follows_an_unnumbered_leader_on_a_clear_straight() {
    let mut points = outline();
    for [x, _] in &mut points {
        *x *= 4.;
    }
    let course = ClosedCourse::new(&points, [100., 1200., 2400.]).unwrap();
    let mut anonymous = AssignedField::new(&course, &[1]).unwrap();
    let mut numbered = AssignedField::new(&course, &[1]).unwrap();
    for _ in 0..6 * HZ {
        anonymous.step(Phase::Formation).unwrap();
        numbered.step(Phase::Formation).unwrap();
    }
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
