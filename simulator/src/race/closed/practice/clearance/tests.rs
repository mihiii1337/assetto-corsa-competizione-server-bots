use super::*;
use crate::dynamics::Vehicle;
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};

fn body(x: f64, z: f64, yaw: f64) -> Body {
    let mut car = Vehicle::default();
    car.place(x, z, yaw);
    car.body()
}

fn check(car: &Body, mut ends: Segment, expected: f64) {
    for _ in 0..2 {
        let gap = gap_squared(car, car.yaw.sin_cos(), ends).sqrt();
        assert!((gap - expected).abs() < 1e-9, "{ends:?} {gap} {expected}");
        ends.reverse();
    }
}

#[test]
fn include_corners_crossings_and_a_wall_end_inside_the_car() {
    let car = body(0., 0., 0.);
    check(&car, [[-3., 0.], [3., 0.]], 0.);
    check(&car, [[1., 0.], [1.1, 0.]], 0.);
    check(&car, [[2.4, 1.], [4., 3.]], 0.);
    check(&car, [[0., 1.2], [0., 2.]], 0.2);
    check(&car, [[2.7, 1.4], [2.7, 2.]], 0.5);
    check(&car, [[1.4, 3.], [4.4, 0.]], 0.5_f64.sqrt());
    check(&car, [[-10., -1.25], [10., -1.25]], 0.25);
}

#[test]
fn rotate_the_body_and_keep_the_closest_wall_when_the_index_changes() {
    let car = body(600., -30., FRAC_PI_2);
    check(&car, [[601.25, -40.], [601.25, -25.]], 0.25);
    let walls = [
        [[599., -33.], [602., -33.]],
        [[599., -27.5], [602., -27.5]],
        [[0., 0.], [2., 0.]],
    ]
    .map(|s| Wall::new(s).unwrap());
    for start in 0..walls.len() {
        let (i, d) = nearest(&car, &walls, start);
        assert_eq!(i, 1);
        assert!((d - 0.1).abs() < 1e-9);
    }
    let corner = body(0., 0., FRAC_PI_4);
    check(&corner, [[2.3, 0.95], [2.3, 1.1]], 0.);
}

#[test]
fn account_for_translation_and_rotation_between_clear_samples() {
    let a = body(-2.5, 0., 0.);
    let b = body(2.5, 0., 0.);
    let wall = [[0., -5.], [0., 5.]];
    for car in [a, b] {
        check(&car, wall, 0.1);
    }
    assert_eq!(lower_bound(&a, &b, 0.1), 0.);
    // A corner sweeps through the wall before the next sample.
    let a = body(0., 0., 0.);
    let b = body(0., 0., FRAC_PI_4);
    let wall = [[2.55, -1.], [2.55, 1.]];
    check(&a, wall, 0.15);
    check(&b, wall, 2.55 - 3.4 * FRAC_PI_4.cos());
    check(&body(0., 0., 1_f64.atan2(2.4)), wall, 0.);
    assert_eq!(lower_bound(&a, &b, 0.14), 0.);
    let near_wrap = lower_bound(&body(0., 0., PI - 0.01), &body(0., 0., -PI + 0.01), 0.1);
    assert!((0.0739..0.0741).contains(&near_wrap));
}

#[test]
fn keep_a_one_millimetre_wall_away_from_the_origin() {
    assert!(Wall::new([[1000., 0.], [1000.001, 0.]]).is_ok());
    assert!(Wall::new([[1000., 0.], [1000.00099, 0.]]).is_err());
}

#[test]
fn reject_bad_measurements() {
    for x in [0., 0.0001, f64::NAN, f64::INFINITY, 100_001.] {
        assert!(Wall::new([[0.; 2], [x, 0.]]).is_err());
    }
}
