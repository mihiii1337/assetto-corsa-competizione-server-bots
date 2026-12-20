//! Retry a practice lap with one short, steep section. Always prefer
//! an unfiltered pass, including a later pass from a different car.
use super::{span, ClosedCourse, Point, MAX_SAMPLES};

const GRADE_ERROR: &str = "road grade exceeds 20%";
const RADIUS_M: usize = 17;
const FADE_M: usize = 3 * RADIUS_M;
const MAX_CHANGE_M: f64 = 0.5;

#[derive(Default)]
pub(crate) struct GradeRetry {
    failed_grade: bool,
    pass: Option<Vec<Point>>,
}

impl GradeRetry {
    pub(super) fn take_pass(&mut self) -> Option<Vec<Point>> {
        self.pass.take()
    }

    pub(super) fn consider(&mut self, course: &ClosedCourse, trace: &[Point], error: &str) {
        if error == GRADE_ERROR && self.pass.is_none() {
            self.failed_grade = true;
            self.pass = smooth_peak(course, trace);
        }
    }

    #[cfg(windows)]
    pub(crate) fn finish(self) -> std::io::Result<Vec<Point>> {
        self.pass.ok_or_else(|| {
            std::io::Error::other(if self.failed_grade {
                "The road grade exceeds 20%. Check the map and record another lap."
            } else {
                "No continuous lap matched this map. Record a complete lap and at least 30 m more."
            })
        })
    }
}

fn smooth_peak(course: &ClosedCourse, trace: &[Point]) -> Option<Vec<Point>> {
    // Work in horizontal metres. A stop must not add weight to a sample.
    let mut distance = Vec::with_capacity(trace.len());
    let mut length = 0.;
    distance.push(length);
    for pair in trace.windows(2) {
        length += span(pair[0], pair[1]);
        distance.push(length);
    }
    let height = |s: usize| {
        let s = s as f64;
        let i = distance.partition_point(|&d| d < s);
        let f = (s - distance[i - 1]) / (distance[i] - distance[i - 1]);
        let y = trace[i - 1][1];
        y + f * (trace[i][1] - y)
    };

    // Locate the largest height change over 12 m. Require a complete
    // window on each side. Do not extend the trace or join two passes.
    let mut center = 0;
    let mut peak = 0.;
    for s in 7..(length as usize).saturating_sub(6) {
        let rise = (height(s + 6) - height(s - 6)).abs();
        if rise > peak {
            center = s;
            peak = rise;
        }
    }
    let margin = FADE_M + RADIUS_M;
    if peak <= 0.20 * 12. || center <= margin || center + margin > length as usize {
        return None;
    }
    // Calculate a symmetric mean at each metre. Fade its effect to zero
    // at both ends. Keep all horizontal coordinates and sample times.
    let start = center - FADE_M;
    let mean: Vec<_> = (start..=center + FADE_M)
        .map(|s| (s - RADIUS_M..=s + RADIUS_M).map(height).sum::<f64>() / (2 * RADIUS_M + 1) as f64)
        .collect();
    let mut filtered = trace.to_vec();
    for (p, &d) in filtered.iter_mut().zip(&distance) {
        let delta = (d - center as f64).abs();
        if delta >= FADE_M as f64 {
            continue;
        }
        let i = d as usize - start;
        let y = mean[i] + d.fract() * (mean[i + 1] - mean[i]);
        let weight = 0.5 * (1. + (std::f64::consts::PI * delta / FADE_M as f64).cos());
        let next = ((p[1] + weight * (y - p[1])) * 1e7).round() / 1e7;
        if (next - p[1]).abs() > MAX_CHANGE_M {
            return None;
        }
        p[1] = next;
    }

    // The same raw pass must have crossed all gates and passed the
    // overlap check. Test the rounded result with the usual grade limit.
    let range = course.recorded_height_span(&filtered).ok()?;
    if range.len() > MAX_SAMPLES
        || course
            .recorded_height_span(&trace[range.clone()])
            .err()
            .as_deref()
            != Some(GRADE_ERROR)
    {
        return None;
    }
    Some(filtered[range].to_vec())
}

#[cfg(all(test, windows))]
mod tests {
    use super::*;
    use crate::independent::stream::{replay, track_outline};
    use server_bots_sim::{driver::CircuitLine, mixed_course::mixed_loop};

    fn hill(sustained: bool) -> (ClosedCourse, Vec<(f64, Point)>) {
        let points = mixed_loop();
        let map = serde_json::to_vec(&serde_json::json!({"points":points})).unwrap();
        let course = track_outline::read(&map[..], None).unwrap();
        let line = CircuitLine::new(&points).unwrap();
        let drive = (0..line.length_m().ceil() as usize + 60)
            .map(|i| {
                let s = i as f64 % line.length_m();
                let [x, z] = line.point(s);
                // Climb 22.9 m, then descend over 400 m. The shorter
                // peak is on a 10% slope. The long climb exceeds 20%
                // for 100 m and must fail after smoothing.
                let d = s - 500.;
                let rise = if sustained {
                    0.229 * (d + 50.).clamp(0., 100.)
                } else {
                    0.1 * (d + 100.).clamp(0., 200.) + 1.45 * (1. + (d / 10.).tanh())
                };
                let y = rise - 22.9 * ((d - 200.) / 400.).clamp(0., 1.);
                (i as f64 * 0.04, [x, y, z])
            })
            .collect();
        (course, drive)
    }

    #[test]
    fn retry_only_a_short_peak_and_keep_the_recorded_path() {
        let (course, drive) = hill(false);
        let raw = replay::samples(&drive);
        assert_eq!(course.recorded_height_span(&raw).unwrap_err(), GRADE_ERROR);
        assert!(replay::check(&course, &drive, &mut 0, None)
            .unwrap()
            .is_none());
        let mut grade = GradeRetry::default();
        assert!(replay::check(&course, &drive, &mut 0, Some(&mut grade))
            .unwrap()
            .is_none());
        let pass = grade.finish().unwrap();
        let first = raw.iter().position(|&p| p == pass[0]).unwrap();
        let changes = pass
            .iter()
            .zip(&raw[first..])
            .filter(|(p, q)| {
                assert_eq!([p[0], p[2]], [q[0], q[2]]);
                assert!((p[1] - q[1]).abs() <= 0.5);
                p[1] != q[1]
            })
            .count();
        assert!(changes > 0 && changes < 105 * 16);
        course.with_recorded_heights(&pass).unwrap();
    }

    #[test]
    fn prefer_an_unmodified_lap_from_a_later_car_within_the_search_limit() {
        let (course, mut drive) = hill(false);
        let mut grade = GradeRetry::default();
        let mut trials = 0;
        assert!(
            replay::check(&course, &drive, &mut trials, Some(&mut grade))
                .unwrap()
                .is_none()
        );
        assert!(grade.pass.is_some());
        for (_, position) in &mut drive {
            position[1] = 15.;
        }
        let clean = replay::check(&course, &drive, &mut trials, Some(&mut grade))
            .unwrap()
            .unwrap();
        assert!(clean.iter().all(|p| p[1] == 15.));
        trials = replay::MAX_TRIALS;
        let fallback = replay::check(&course, &drive, &mut trials, Some(&mut grade))
            .unwrap()
            .unwrap();
        assert!(fallback.iter().any(|p| p[1] != 15.));
        assert_eq!(trials, replay::MAX_TRIALS);
    }

    #[test]
    fn reject_a_sustained_grade_and_report_the_cause() {
        let (course, drive) = hill(true);
        let mut grade = GradeRetry::default();
        assert!(replay::check(&course, &drive, &mut 0, Some(&mut grade))
            .unwrap()
            .is_none());
        assert!(grade.finish().unwrap_err().to_string().contains("20%"));
    }
}
