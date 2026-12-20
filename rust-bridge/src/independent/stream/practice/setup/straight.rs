//! Try a chord across a shallow bend beside a straight row of boxes.
//! Use this estimate only if all the unmodified laps fail the pit checks.
use super::{track_outline, Frame};
use std::io::Write;

type Point = [f64; 2];

fn distance(a: Point, b: Point) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

pub(super) fn estimate(csv: &[u8], first: &Frame) -> Option<Vec<u8>> {
    let mut line = track_outline::line_points(csv).ok()?;
    let boxes: Vec<_> = first
        .cars
        .iter()
        .filter(|(&id, _)| id != first.player)
        .map(|(_, p)| [p[0], p[2]])
        .collect();
    straighten(&mut line, &boxes)?;
    let mut result = b"x,z\n".to_vec();
    for [x, z] in line {
        writeln!(result, "{x:.4},{z:.4}").ok()?;
    }
    Some(result)
}

fn straighten(line: &mut [Point], boxes: &[Point]) -> Option<()> {
    // Keep the finish point. Reject a section across the lap boundary.
    if boxes.len() < 6 {
        return None;
    }
    let mut first = line.len();
    let mut last = 0;
    let mut gap = f64::INFINITY;
    for &b in boxes {
        let (index, d) = line
            .iter()
            .enumerate()
            .map(|(i, &p)| (i, distance(b, p)))
            .min_by(|a, b| a.1.total_cmp(&b.1))?;
        if !(10.0..=16.0).contains(&d) {
            return None;
        }
        gap = gap.min(d);
        first = first.min(index);
        last = last.max(index);
    }
    if gap >= 11.75 {
        return None;
    }
    // Take an anchor on the same drive at least 24 m beyond each end.
    let start = (1..first)
        .rev()
        .find(|&i| distance(line[i], line[first]) >= 24.)?;
    let end = (last + 1..line.len()).find(|&i| distance(line[i], line[last]) >= 24.)?;
    let [x, z] = line[start];
    let span = distance(line[start], line[end]);
    if !(100.0..=320.0).contains(&span) {
        return None;
    }
    let dx = (line[end][0] - x) / span;
    let dz = (line[end][1] - z) / span;
    let side = |[a, b]: Point| (b - z) * dx - (a - x) * dz;
    let sign = side(boxes[0]).signum();
    let mut low = f64::INFINITY;
    let mut high = f64::NEG_INFINITY;
    for &b in boxes {
        low = low.min(side(b) * sign);
        high = high.max(side(b) * sign);
    }
    if low < 11.75 || high - low > 1.75 {
        return None;
    }
    // The original section must follow the chord in one direction.
    // Reject bends and isolated points before we change the line.
    for pair in line[start..=end].windows(2) {
        let [a, b] = [pair[0], pair[1]];
        let advance = (b[0] - a[0]) * dx + (b[1] - a[1]) * dz;
        if advance <= 0. || advance < 0.99 * distance(a, b) || advance > 6. {
            return None;
        }
        if !(-0.15..=1.75).contains(&(side(b) * sign)) {
            return None;
        }
    }
    for p in &mut line[start + 1..end] {
        let s = (p[0] - x) * dx + (p[1] - z) * dz;
        let d = side(*p) * sign;
        // Taper at both ends. Never move a point towards the boxes.
        let u = (s.min(span - s) / 38.).min(1.);
        let shift = d.max(0.) * sign * u * u * (3. - 2. * u);
        p[0] += dz * shift;
        p[1] -= dx * shift;
    }
    Some(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(side: f64) -> (Vec<Point>, Vec<Point>) {
        let line = (-90..=90)
            .map(|x| {
                let s = f64::from(x);
                [s, side * 1.5 * (1. - (s / 65.).powi(2)).max(0.).powi(2)]
            })
            .collect();
        let boxes = (-4..=4).map(|x| [f64::from(x) * 10., side * 13.]).collect();
        (line, boxes)
    }

    #[test]
    fn keep_both_ends_and_move_away_from_each_side() {
        for sign in [1., -1.] {
            let (mut line, boxes) = sample(sign);
            let original = line.clone();
            straighten(&mut line, &boxes).unwrap();
            assert!(line[90][1].abs() < 0.01);
            assert_eq!(line[..27], original[..27]);
            assert_eq!(line[154..], original[154..]);
            for (p, q) in line.iter().zip(original) {
                assert!(distance(*p, q) <= 1.75);
                assert!(boxes.iter().all(|&b| distance(b, *p) >= distance(b, q)));
            }
        }
    }

    #[test]
    fn reject_bad_sections_before_any_point_changes() {
        for case in 0..8 {
            let (mut line, mut boxes) = sample(1.);
            match case {
                0 => boxes[0][1] *= -1.,
                1 => line[90][1] = 2.,
                2 => line[93][0] = 1.5,
                3 => line.rotate_left(90),
                4 => boxes.truncate(5),
                5 => boxes.iter_mut().for_each(|p| p[1] += 1.),
                6 => {
                    line.drain(60..68);
                }
                _ => line[101][1] -= 0.3,
            }
            let original = line.clone();
            assert!(straighten(&mut line, &boxes).is_none(), "{case}");
            assert_eq!(line, original);
        }
    }
}
