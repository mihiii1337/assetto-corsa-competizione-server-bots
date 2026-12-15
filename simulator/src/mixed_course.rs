//! A flat test circuit with two long straights and two sets of alternating turns.

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};

const HEADING: f64 = 0.37;
const START: [f64; 2] = [140., -230.];

/// Return a closed centre line in metres. The first point is halfway
/// along a 520 m straight. The first and last points are identical.
pub fn mixed_loop() -> Vec<[f64; 2]> {
    let mut points = vec![[0., 0.]];
    straight(&mut points, 0., 260.);
    turn(&mut points, 0., FRAC_PI_2, 70.);
    straight(&mut points, FRAC_PI_2, 66.);
    turn(&mut points, FRAC_PI_2, FRAC_PI_4, 60.);
    turn(&mut points, FRAC_PI_4, FRAC_PI_2, 60.);
    straight(&mut points, FRAC_PI_2, 66.);
    turn(&mut points, FRAC_PI_2, PI, 100.);
    straight(&mut points, PI, 260.);

    // Rotate the first half by 180 degrees about the midpoint of its
    // endpoints. The tangents match at both joins. Skip the shared point.
    let [end_x, end_y] = *points.last().unwrap();
    for i in 1..points.len() {
        let [x, y] = points[i];
        points.push([end_x - x, end_y - y]);
    }

    let (sin, cos) = HEADING.sin_cos();
    for point in &mut points {
        let [x, y] = *point;
        *point = [START[0] + cos * x - sin * y, START[1] + sin * x + cos * y];
    }
    points
}

// Include the exact end of each segment. Divide the length evenly to
// avoid a short final interval at the transition to the next segment.
fn append(points: &mut Vec<[f64; 2]>, length: f64, offset: impl Fn(f64) -> [f64; 2]) {
    let [x, y] = *points.last().unwrap();
    let steps = (length / 0.8).ceil() as u32;
    for i in 1..=steps {
        let [dx, dy] = offset(f64::from(i) / f64::from(steps));
        points.push([x + dx, y + dy]);
    }
}

fn straight(points: &mut Vec<[f64; 2]>, heading: f64, length: f64) {
    let (sin, cos) = heading.sin_cos();
    append(points, length, |t| [t * length * cos, t * length * sin]);
}

fn turn(points: &mut Vec<[f64; 2]>, entry: f64, exit: f64, radius: f64) {
    let sweep = exit - entry;
    let r = radius.copysign(sweep);
    let (sin, cos) = entry.sin_cos();
    append(points, radius * sweep.abs(), |t| {
        let (s, c) = (entry + sweep * t).sin_cos();
        [r * (s - sin), r * (cos - c)]
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn one_closed_lap_has_regular_spacing() {
        let points = mixed_loop();
        assert_eq!(points[0], START);
        assert_eq!(points.last(), points.first());
        let mut length = 0.;
        for pair in points.windows(2) {
            let distance = (pair[1][0] - pair[0][0]).hypot(pair[1][1] - pair[0][1]);
            assert!((0.5..=1.).contains(&distance));
            length += distance;
        }
        // Each half has 652 m of straights and four circular arcs.
        let expected = 2. * (652. + 230. * FRAC_PI_2);
        assert!((length - expected).abs() < 0.01);
    }

    #[test]
    fn the_start_straight_is_continuous_across_the_join() {
        let points = mixed_loop();
        let (sin, cos) = HEADING.sin_cos();
        for direction in [-1., 1.] {
            let mut distance = 0.;
            for i in 1..points.len() {
                let j = if direction > 0. {
                    i
                } else {
                    points.len() - 1 - i
                };
                let x = points[j][0] - START[0];
                let y = points[j][1] - START[1];
                assert!((y * cos - x * sin).abs() < 1e-9);
                let along = direction * (x * cos + y * sin);
                assert!(along > distance);
                distance = along;
                if distance >= 260. - 1e-9 {
                    break;
                }
            }
            assert!((distance - 260.).abs() < 1e-9);
        }
    }

    #[test]
    fn turns_change_direction_without_sharp_joins() {
        let mut left = 0.;
        let mut right = 0.;
        for triple in mixed_loop().windows(3) {
            let [a, b, c] = [triple[0], triple[1], triple[2]];
            let (x, y) = (b[0] - a[0], b[1] - a[1]);
            let (u, v) = (c[0] - b[0], c[1] - b[1]);
            let angle = (x * v - y * u).atan2(x * u + y * v);
            assert!(angle.abs() < 0.014);
            left += angle.max(0.);
            right -= angle.min(0.);
        }
        assert!((left - 5. * FRAC_PI_2).abs() < 0.02);
        assert!((right - FRAC_PI_2).abs() < 0.02);
    }
}
