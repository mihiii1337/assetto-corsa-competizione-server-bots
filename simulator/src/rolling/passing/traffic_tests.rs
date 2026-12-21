use super::*;
use crate::dynamics::Vehicle;
use std::f64::consts::FRAC_PI_2;

fn alongside(car: &Sample, x: f64) -> Body {
    Body {
        center: [x, car.center[1]],
        velocity: [0., car.speed_mps],
        yaw: FRAC_PI_2,
        ..Vehicle::default().body()
    }
}

#[test]
fn use_world_velocity_to_check_the_target_lane_on_a_rotated_straight() {
    let line = [[0., 0.], [0., 2500.]];
    let road = Road::new(&line, 5.).unwrap();
    let mut field = RollingField::new(&[1], &line, 140., &road).unwrap();
    for _ in 0..6 * HZ {
        field.step(Phase::Formation).unwrap();
    }
    let frame = Frame::at(&field, 0);
    let car = &field.samples()[0];
    let clear = |other| clear_lane(&field, 0, &frame, 0., car.speed_mps, &[other]);
    let mut rear = alongside(car, OFFSET_M);
    rear.center[1] -= 45.;
    assert!(clear(rear));
    rear.velocity[1] += 20.;
    assert!(!clear(rear));

    let mut side = alongside(car, OFFSET_M + 4.);
    assert!(clear(side));
    side.velocity[0] = -2.;
    assert!(!clear(side));

    let mut ahead = alongside(car, OFFSET_M);
    ahead.center[1] += 120.;
    ahead.velocity[1] = 0.;
    assert!(clear(ahead));
    ahead.yaw = -FRAC_PI_2;
    ahead.velocity[1] = -20.;
    assert!(!clear(ahead));
}

#[test]
fn reserve_the_full_lane_change_before_returning_to_a_blocked_lane() {
    let line = [[0., 0.], [0., 2500.]];
    let road = Road::new(&line, 5.).unwrap();
    let mut field = RollingField::new(&[1], &line, 140., &road).unwrap();
    for _ in 0..6 * HZ / 5 {
        field.step(Phase::Formation).unwrap();
    }
    let frame = Frame::at(&field, 0);
    let car = &field.samples()[0];
    let mut other = alongside(car, OFFSET_M);
    other.velocity = [0.; 2];
    other.center[1] += 60.;
    let clear = |other| clear_lane(&field, 0, &frame, 0., car.speed_mps, &[other]);
    assert!(required_gap(0., car.speed_mps) < 60.);
    assert!(!clear(other));
    // At 100 m the gap also covers the full closing time and braking.
    other.center[1] += 40.;
    assert!(clear(other));
}

#[test]
fn a_rear_car_can_cross_the_curved_lane_change_without_steering() {
    // The driver leaves the left lane as the road bends to the left.
    // The other car stays on its initial heading through the bend.
    let mut line = vec![[-200., 0.], [3., 0.]];
    for k in 1..=400 {
        let [x, y] = *line.last().unwrap();
        let heading = 0.09_f64 * k.min(50) as f64 / 50.;
        line.push([x + heading.cos(), y + heading.sin()]);
    }
    let road = Road::new(&line, 5.).unwrap();
    let mut field = RollingField::new(&[1], &line, 192., &road).unwrap();
    for _ in 0..13 * HZ / 10 {
        field.step(Phase::Formation).unwrap();
    }
    assert!((11.5..12.5).contains(&field.samples()[0].speed_mps));
    let frame = Frame::at(&field, 0);
    let rear = Body {
        center: frame.world(-58., 0.),
        velocity: [24., 0.],
        ..Vehicle::default().body()
    };
    assert!(!clear_lane(&field, 0, &frame, 0., 12., &[rear]));
}

#[test]
fn a_shift_in_the_road_must_not_hide_a_blocker_beyond_the_lane_change() {
    for (start, shift, distance, lateral, speed, returns) in [
        (15., 3.5, 345., 3.5, -65., false),
        (15., 3.5, 345., 3.5, 0., false),
        (105., -3.5, 245., 0., -45., false),
        (15., 3.5, 345., 3.5, -65., true),
    ] {
        let line: Vec<_> = (-300..=600)
            .map(|x| {
                // In the last case the road shifts back before the
                // approaching car. Only the middle of the bend conflicts.
                let delta = x as f64 - start;
                let d = if returns {
                    delta.min(260. - delta)
                } else {
                    delta
                };
                let t = (d / 120.).clamp(0., 1.);
                [x as f64, shift * t * t * (3. - 2. * t)]
            })
            .collect();
        let road = Road::new(&line, 5.).unwrap();
        let mut field = RollingField::new(&[1], &line, 200., &road).unwrap();
        for _ in 0..6 * HZ {
            field.step(Phase::Formation).unwrap();
        }
        let frame = Frame::at(&field, 0);
        assert!(frame.yaw.abs() < 1e-6, "the test must start on the tangent");
        let other = Body {
            center: frame.world(distance, frame.shift + lateral),
            velocity: [speed, 0.],
            yaw: std::f64::consts::PI,
            ..Vehicle::default().body()
        };
        assert!(corridor::room(
            &field,
            0,
            &frame,
            &road,
            278.,
            Rival::Observed(301)
        ));
        assert!(
            !clear_lane(&field, 0, &frame, 42., 18., &[other]),
            "missed car {distance} m ahead at {speed} m/s, road returns {returns}"
        );
    }
}

#[test]
fn check_the_straight_approach_from_an_offset_section_behind_the_driver() {
    // The road moves one lane to the left. The approaching car
    // continues straight and enters the lane to the right of slot 1.
    let line: Vec<_> = (-200..=500)
        .map(|x| {
            let t = ((x as f64 + 70.) / 50.).clamp(0., 1.);
            [x as f64, 2. * OFFSET_M * (t * t * (3. - 2. * t) - 1.)]
        })
        .collect();
    let road = Road::new(&line, 5.).unwrap();
    let field = RollingField::new(&[1], &line, 200., &road).unwrap();
    let frame = Frame::at(&field, 0);
    let rear = Body {
        center: frame.world(-80., frame.shift),
        velocity: [65., 0.],
        ..Vehicle::default().body()
    };
    assert!(frame.project(&field, 0, rear.center).y.abs() < 0.1);
    assert!(!clear_lane(&field, 0, &frame, 0., 18., &[rear]));
}

#[test]
fn retire_a_car_during_a_pass_without_changing_the_other_drivers() {
    let line = [[0., 0.], [0., 2500.]];
    let road = Road::new(&line, 5.).unwrap();
    for retire_passer in [true, false] {
        let mut field = PassingField::new(&[24, 1, 11], &line, 140., &road, &[(1, 22.)]).unwrap();
        for _ in 0..6 * HZ {
            field.step(Phase::Formation).unwrap();
        }
        for _ in 0..12 * HZ {
            field.step(Phase::Green).unwrap();
            if field.plan.active.is_some() {
                break;
            }
        }
        let before = field.samples().to_vec();
        field.retire(0).unwrap();
        assert_eq!(field.samples(), &before[1..]);
        let pass = field.plan.active.as_ref().unwrap();
        assert_eq!(pass.car, 1);
        assert!(matches!(pass.rival, Rival::Local { index: 0, .. }));
        field.retire(usize::from(retire_passer)).unwrap();
        if retire_passer {
            assert!(field.plan.active.is_none());
        } else {
            let pass = field.plan.active.as_ref().unwrap();
            assert_eq!(pass.car, 0);
            assert!(matches!(pass.rival, Rival::Departed));
        }
        for _ in 0..12 * HZ {
            field.step(Phase::Green).unwrap();
        }
        assert!(field.plan.active.is_none());
        let car = field.samples()[0];
        assert_eq!(car.slot, if retire_passer { 1 } else { 11 });
        assert!((car.center[0] + OFFSET_M).abs() < 0.1);
        assert!(if retire_passer {
            car.speed_mps < 24.
        } else {
            car.speed_mps > 28.
        });
    }
}

#[test]
fn traffic_can_delay_both_the_pass_and_the_return_to_the_starting_lane() {
    let line = [[0., 0.], [0., 2500.]];
    let road = Road::new(&line, 5.).unwrap();
    let mut field = PassingField::new(&[1, 11], &line, 140., &road, &[(1, 22.)]).unwrap();
    for _ in 0..6 * HZ {
        field.step(Phase::Formation).unwrap();
    }
    // Keep a car beside the faster driver until it catches the leader.
    for _ in 0..8 * HZ {
        let other = alongside(&field.samples()[1], OFFSET_M);
        field.step_with_traffic(Phase::Green, &[other]).unwrap();
        assert!((field.samples()[1].center[0] + OFFSET_M).abs() < 0.1);
    }
    let gap = field.samples()[0].center[1] - field.samples()[1].center[1];
    assert!((5.0..20.).contains(&gap));
    for _ in 0..10 * HZ {
        field.step(Phase::Green).unwrap();
        let cars = field.samples();
        if cars[1].center[1] > cars[0].center[1] + 12. {
            break;
        }
    }
    assert!(field.samples()[1].center[1] > field.samples()[0].center[1] + 12.);
    for _ in 0..4 * HZ {
        let other = alongside(&field.samples()[1], -OFFSET_M);
        field.step_with_traffic(Phase::Green, &[other]).unwrap();
        assert!((field.samples()[1].center[0] - OFFSET_M).abs() < 0.2);
    }
    for _ in 0..6 * HZ {
        field.step(Phase::Green).unwrap();
    }
    assert!((field.samples()[1].center[0] + OFFSET_M).abs() < 0.1);
}
