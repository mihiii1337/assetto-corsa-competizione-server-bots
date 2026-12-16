//! Extract a test circuit and keep its location in the source recording.

use super::closed::LAP_LENGTH_M;
use crate::{driver::Route, timing::Gate};
use std::f64::consts::FRAC_PI_6;

pub(crate) const BLEND_M: i32 = 10;
const MAX_GAP_M: f64 = 2.;
const APPROACH: usize = 220;
const EXIT: usize = 110;

pub(super) struct RecordedLap {
    pub points: Vec<[f64; 2]>,
    /// Horizontal distance between the two crossings before blending.
    pub length_m: f64,
    /// Index of the green signal before the cyclic shift.
    pub rotation: usize,
}

pub(crate) fn blend_weight(offset: f64) -> f64 {
    let blend = f64::from(BLEND_M);
    let t = (offset + blend) / (2. * blend);
    t * t * (3. - 2. * t)
}

fn next_crossing(route: &Route, start: f64) -> Result<f64, String> {
    let gate = Gate::on_route(route, start, MAX_GAP_M)?;
    let mut a = start;
    let mut before = route.point(a);
    while a < route.length_m() {
        let b = (a + 0.5).min(route.length_m());
        let after = route.point(b);
        if let Some((true, fraction)) = gate.crossing(before, after) {
            return Ok(a + (b - a) * fraction);
        }
        a = b;
        before = after;
    }
    Err("no second forward crossing of the test line".into())
}

fn distance([x, y]: [f64; 2], [u, v]: [f64; 2]) -> f64 {
    (u - x).hypot(v - y)
}

fn check_overlap(route: &Route, start: f64, end: f64) -> Result<(), String> {
    let (sin, cos) = route.heading(start).sin_cos();
    let mut previous: Option<[[f64; 2]; 2]> = None;
    for i in -BLEND_M..=BLEND_M {
        let pair = [start, end].map(|s| route.point(s + f64::from(i)));
        if distance(pair[0], pair[1]) > MAX_GAP_M {
            return Err("paths are more than 2 m apart in the overlap".into());
        }
        // Both passes must advance in the initial direction. A turn back
        // on the line can give a forward crossing with no useful heading.
        if let Some(last) = previous {
            for ([x, y], [u, v]) in pair.into_iter().zip(last) {
                if (x - u) * cos + (y - v) * sin < FRAC_PI_6.cos() {
                    return Err("path changes direction at the test line".into());
                }
            }
        }
        previous = Some(pair);
    }
    Ok(())
}

/// Return one closed lap of 500 m to 30 km. Set `start_m` on a straight.
/// Include 10 m before the first crossing and 10 m after the next one.
/// At 1 m intervals, both paths must stay within 2 m of each other and
/// within 30 degrees of the initial heading. The first point sets green.
pub(super) fn lap_from_route(route: &Route, start_m: f64) -> Result<RecordedLap, String> {
    let blend = f64::from(BLEND_M);
    if !start_m.is_finite() || start_m < blend {
        return Err("expected a test line at least 10 m into the route".into());
    }
    if start_m > route.length_m() {
        return Err(format!(
            "The crossing is beyond the end of the recording ({:.1} m).",
            route.length_m()
        ));
    }
    let end = next_crossing(route, start_m)?;
    let length = end - start_m;
    if !LAP_LENGTH_M.contains(&length) {
        return Err("expected a lap of 500 m to 30 km".into());
    }
    // The sum of short segments can lose a fraction of a micrometre.
    if end + blend > route.length_m() + 1e-6 {
        return Err("expected 10 m after the second crossing".into());
    }
    check_overlap(route, start_m, end)?;

    // Use a cubic weight with zero slope at each end of the overlap.
    let n = length.round() as usize;
    let mut lap = Vec::with_capacity(n + 1);
    for i in 0..n {
        let d = length * i as f64 / n as f64;
        if (blend..=length - blend).contains(&d) {
            lap.push(route.point(start_m + d));
            continue;
        }
        let offset = if d < blend { d } else { d - length };
        let weight = blend_weight(offset);
        let [x, y] = route.point(end + offset);
        let [u, v] = route.point(start_m + offset);
        lap.push([x + weight * (u - x), y + weight * (v - y)]);
    }

    // The longest chord selects the straightest 330 m section.
    let chord = |i: usize| distance(lap[i], lap[(i + APPROACH + EXIT) % n]);
    let first = (0..n)
        .max_by(|&a, &b| chord(a).total_cmp(&chord(b)))
        .ok_or("empty lap")?;
    let rotation = (first + APPROACH) % n;
    lap.rotate_left(rotation);
    lap.push(lap[0]);
    Ok(RecordedLap {
        points: lap,
        length_m: length,
        rotation,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_course::{course_with_laps, LAP_M};

    #[test]
    fn closes_one_lap_and_sets_green_on_a_straight() {
        let route = Route::new(&course_with_laps(1., 2), 18., 100.).unwrap();
        let lap = lap_from_route(&route, 140.).unwrap().points;
        let n = lap.len() - 1;
        assert_eq!(n, LAP_M.round() as usize);
        assert_eq!(lap.first(), lap.last());
        assert!(distance(lap[n - APPROACH], lap[EXIT]) > 329.9);
        assert!(lap
            .windows(2)
            .all(|p| (0.99..1.01).contains(&distance(p[0], p[1]))));
    }

    // Each corner lies on a route sample. The test line is at x = 0.
    fn rectangle(half_length: f64, return_path: &[[f64; 2]]) -> Route {
        let mut points = vec![
            [-20., 0.],
            [half_length, 0.],
            [half_length, 100.],
            [-half_length, 100.],
            [-half_length, return_path[0][1]],
        ];
        points.extend_from_slice(return_path);
        Route::new(&points, 10., 15.).unwrap()
    }

    #[test]
    fn blends_a_lateral_offset_on_both_sides_of_the_line() {
        let route = rectangle(300., &[[20., 1.]]);
        let lap = lap_from_route(&route, 20.).unwrap().points;
        for p in [[-5., 0.84375], [0., 0.5], [5., 0.15625]] {
            assert!(lap.contains(&p));
        }
    }

    #[test]
    fn requires_a_finite_start_and_a_complete_overlap() {
        let route = rectangle(300., &[[20., 0.]]);
        for start in [f64::NAN, f64::INFINITY, -1., 9., route.length_m() + 1.] {
            assert!(lap_from_route(&route, start).is_err());
        }
        for exit in [-1., 9.] {
            assert!(lap_from_route(&rectangle(300., &[[exit, 0.]]), 20.).is_err());
        }
    }

    #[test]
    fn accept_exactly_ten_metres_after_the_second_crossing() {
        let positions: Vec<_> = (0..=100).map(|i| [f64::from(i) * 0.1, 0.]).collect();
        let route = rectangle(300., &positions);
        lap_from_route(&route, 20.).unwrap();
        assert!(lap_from_route(&rectangle(300., &[[9.9999, 0.]]), 20.).is_err());
    }

    #[test]
    fn accepts_thirty_kilometres_and_rejects_laps_outside_the_range() {
        // The perimeter is four times the half length plus two 100 m ends.
        let lap = lap_from_route(&rectangle(7450., &[[20., 0.]]), 20.).unwrap();
        assert_eq!(lap.length_m, 30_000.);
        for span in [50., 7450.5] {
            assert!(lap_from_route(&rectangle(span, &[[20., 0.]]), 20.).is_err());
        }
    }

    #[test]
    fn rejects_diverging_paths_and_invalid_crossings() {
        let miss = rectangle(300., &[[20., 3.]]);
        let diverge = rectangle(300., &[[-10., 2.5], [-4., 0.], [20., 0.]]);
        let oblique = rectangle(300., &[[-1.5, -1.], [0., 1.], [20., 1.]]);
        let reverse = rectangle(300., &[[0., 0.], [-20., 0.]]);
        for route in [miss, diverge, oblique, reverse] {
            assert!(lap_from_route(&route, 20.).is_err());
        }
    }
}
