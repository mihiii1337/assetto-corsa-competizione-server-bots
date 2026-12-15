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
    other.center[1] += 20.;
    assert!(clear(other));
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
