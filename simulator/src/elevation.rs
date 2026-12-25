//! Estimate the road profile from the Y positions of one recorded lap.
mod alignment;

use crate::{
    dynamics::HZ,
    race::recorded::{blend_weight, BLEND_M},
};

const MAX_GRADE: f64 = 0.20;
const MAX_OVERLAP_M: f64 = 0.5;
const RADIUS: usize = 12;
const WIDE_RADIUS: usize = 16;
const RETRY_GRADE: f64 = 0.21;
const MAX_RETRY_DISTANCE_M: f64 = 8.;

#[derive(Clone, Copy, PartialEq)]
enum Profile {
    Recording,
    Map,
    WideMap,
    Filtered,
}

#[derive(Clone, Copy, Debug, Default)]
struct Station {
    distance_m: f64,
    height_m: f64,
    grade: f64,
}

#[derive(Clone, Debug)]
pub(crate) struct Elevation {
    pub(crate) green_y_m: f64,
    stations: Vec<Station>,
}

// Use the same X/Z distance and duplicate point rule as Route::build.
// A stop must not add distance or give the height samples more weight.
fn heights(points: &[[f64; 3]], start: f64, length: f64, n: usize) -> Result<Vec<f64>, String> {
    let mut last = *points.first().ok_or("empty elevation recording")?;
    if points
        .windows(2)
        .any(|p| (p[1][1] - p[0][1]).abs() > 120. / f64::from(HZ) + 1e-8)
    {
        return Err("vertical position jump in recording".into());
    }
    let mut raw = Vec::with_capacity(points.len());
    let mut distance = 0.;
    for &[x, y, z] in points {
        if !(x.abs() <= 1e7 && y.abs() <= 1e7 && z.abs() <= 1e7) {
            return Err("invalid elevation recording coordinate".into());
        }
        let ds = (x - last[0]).hypot(z - last[2]);
        if ds < 1e-6 && !raw.is_empty() {
            continue;
        }
        distance += ds;
        raw.push((distance, y));
        last = [x, y, z];
    }
    let end = start + length;
    let blend = f64::from(BLEND_M);
    if !start.is_finite() || start < blend || end + blend > distance + 1e-6 {
        return Err("incomplete elevation recording at the test line".into());
    }
    let height = |s: f64| {
        let i = raw.partition_point(|&(d, _)| d < s).clamp(1, raw.len() - 1);
        let (a, y) = raw[i - 1];
        let (b, v) = raw[i];
        y + (v - y) * ((s - a) / (b - a)).clamp(0., 1.)
    };
    for i in -BLEND_M..=BLEND_M {
        let offset = f64::from(i);
        if (height(start + offset) - height(end + offset)).abs() > MAX_OVERLAP_M {
            return Err("heights differ by more than 0.5 m in the overlap".into());
        }
    }

    let mut lap = Vec::with_capacity(n);
    for i in 0..n {
        let d = length * i as f64 / n as f64;
        if (blend..=length - blend).contains(&d) {
            lap.push(height(start + d));
        } else {
            let offset = if d < blend { d } else { d - length };
            let y = height(end + offset);
            lap.push(y + blend_weight(offset) * (height(start + offset) - y));
        }
    }
    Ok(lap)
}

// A symmetric triangular filter reduces suspension motion.
// Wrap both ends to keep the slope through the line.
fn smooth(lap: &[f64], i: usize, radius: usize) -> f64 {
    let n = lap.len();
    let peak = radius + 1;
    let mut sum = peak as f64 * lap[i];
    for d in 1..=radius {
        sum += (peak - d) as f64 * (lap[(i + n - d) % n] + lap[(i + d) % n]);
    }
    sum / (peak * peak) as f64
}

impl Elevation {
    /// Use the crossing distances before the blend. The closed outline
    /// starts at the green signal and repeats that point at the end.
    pub(crate) fn from_recording(
        points: &[[f64; 3]],
        start_m: f64,
        length_m: f64,
        rotation: usize,
        outline: &[[f64; 2]],
    ) -> Result<Self, String> {
        let n = outline.len().saturating_sub(1);
        if n <= RADIUS
            || length_m.round() != n as f64
            || rotation >= n
            || outline.first() != outline.last()
        {
            return Err("invalid lap for the elevation profile".into());
        }
        let mut lap = heights(points, start_m, length_m, n)?;
        lap.rotate_left(rotation);
        Self::from_lap(&lap, outline, Profile::Recording)
    }

    pub(crate) fn relative_heights(&self) -> Vec<f64> {
        self.stations.iter().map(|s| s.height_m).collect()
    }

    pub(crate) fn filtered(
        green_y_m: f64,
        heights: &[f64],
        outline: &[[f64; 2]],
    ) -> Result<Self, String> {
        if heights.len() < 4
            || heights.len() != outline.len()
            || heights.first() != Some(&0.)
            || heights.last() != Some(&0.)
            || !(-1e7..=1e7).contains(&green_y_m)
            || heights.iter().any(|h| !h.is_finite())
        {
            return Err("Invalid circuit height profile.".into());
        }
        // The input already contains the filtered height at each vertex.
        // Rebuild distances and slopes and check the maximum grade.
        let mut result = Self::from_lap(&heights[..heights.len() - 1], outline, Profile::Filtered)?;
        result.green_y_m = green_y_m;
        Ok(result)
    }

    fn from_lap(lap: &[f64], outline: &[[f64; 2]], profile: Profile) -> Result<Self, String> {
        let n = lap.len();
        let radius = match profile {
            Profile::Filtered => 0,
            Profile::WideMap => WIDE_RADIUS,
            _ => RADIUS,
        };
        let green_y_m = smooth(lap, 0, radius);
        let mut excess_m = 0.;
        let mut stations = vec![Station::default(); n + 1];
        for (i, pair) in outline.windows(2).enumerate() {
            // The overlap can change the horizontal distance between samples.
            let run = (pair[1][0] - pair[0][0]).hypot(pair[1][1] - pair[0][1]);
            if !run.is_finite() || run < 1e-6 {
                return Err("invalid horizontal step in the elevation profile".into());
            }
            let height_m = smooth(lap, (i + 1) % n, radius) - green_y_m;
            let grade = (height_m - stations[i].height_m) / run;
            if grade.abs() > MAX_GRADE + 1e-9 {
                excess_m += run;
                if profile != Profile::Map
                    || n <= 2 * WIDE_RADIUS
                    || grade.abs() > RETRY_GRADE
                    || excess_m > MAX_RETRY_DISTANCE_M
                {
                    return Err("road grade exceeds 20%".into());
                }
            }
            // Average the incoming and outgoing slopes at each vertex.
            stations[i].grade += grade * 0.5;
            stations[i + 1] = Station {
                distance_m: stations[i].distance_m + run,
                height_m,
                grade: grade * 0.5,
            };
        }
        if excess_m > 0. {
            // The car can take a tighter line than the map in a steep turn.
            // Use one window for the entire lap. Check each slope again.
            return Self::from_lap(lap, outline, Profile::WideMap);
        }
        stations[0].grade += stations[n].grade;
        stations[n].grade = stations[0].grade;
        Ok(Self {
            green_y_m,
            stations,
        })
    }

    /// The grade is linear between stations. Check both ends of the
    /// interval and all stations in it, including the lap boundary.
    pub(crate) fn max_abs_grade(&self, start: f64, ahead: f64, current: f64) -> f64 {
        let path = &self.stations;
        let lap = path.last().unwrap().distance_m;
        let from = start.rem_euclid(lap);
        let end = from + ahead;
        let mut peak = current.abs().max(self.sample(start + ahead).1.abs());
        let first = path.partition_point(|p| p.distance_m <= from);
        for p in path[first..].iter().take_while(|p| p.distance_m < end) {
            peak = peak.max(p.grade.abs());
        }
        if end > lap {
            for p in path.iter().take_while(|p| p.distance_m < end - lap) {
                peak = peak.max(p.grade.abs());
            }
        }
        peak
    }

    /// Return height relative to green in metres and rise per horizontal
    /// metre. Negative distances follow the grid approach on the same lap.
    pub(crate) fn sample(&self, distance_m: f64) -> (f64, f64) {
        let path = &self.stations;
        let s = distance_m.rem_euclid(path[path.len() - 1].distance_m);
        let i = path.partition_point(|p| p.distance_m < s).max(1);
        let (a, b) = (path[i - 1], path[i]);
        let t = (s - a.distance_m) / (b.distance_m - a.distance_m);
        (
            a.height_m + t * (b.height_m - a.height_m),
            a.grade + t * (b.grade - a.grade),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_grade_preview_includes_the_next_lap_but_excludes_passed_peaks() {
        let profile = Elevation {
            green_y_m: 0.,
            stations: [0., -0.18, 0., 0., 0., 0., 0., 0., 0.]
                .into_iter()
                .enumerate()
                .map(|(i, grade)| Station {
                    distance_m: i as f64,
                    height_m: 0.,
                    grade,
                })
                .collect(),
        };
        for start in [-2., 6., 14.] {
            assert_eq!(profile.max_abs_grade(start, 2.5, 0.), 0.09);
            assert_eq!(profile.max_abs_grade(start, 6., 0.), 0.18);
        }
        assert_eq!(profile.max_abs_grade(1.5, 6., -0.09), 0.09);
        assert_eq!(profile.max_abs_grade(2., 6., 0.), 0.);
    }

    // Four 150 m sides. The test line is 25 m into the first side.
    fn square(s: f64) -> [f64; 2] {
        let d = (s + 25.).rem_euclid(600.);
        if d < 150. {
            [d, 0.]
        } else if d < 300. {
            [150., d - 150.]
        } else if d < 450. {
            [450. - d, 150.]
        } else {
            [0., 600. - d]
        }
    }

    fn recording(height: impl Fn(f64) -> f64) -> Vec<[f64; 3]> {
        (-40..=2440)
            .map(|i| {
                let s = f64::from(i) / 4.;
                let [x, z] = square(s);
                [x, height(s), z]
            })
            .collect()
    }

    fn outline() -> Vec<[f64; 2]> {
        (75..=675).map(|i| square(f64::from(i))).collect()
    }

    fn hill(s: f64) -> f64 {
        let t = (s + 150.).rem_euclid(600.);
        t.min(600. - t)
    }

    #[test]
    fn follows_the_rotated_outline_through_both_lines_and_across_laps() {
        let mut points = recording(|s| 123. + hill(s) * 0.05);
        points.splice(0..0, [points[0]; 400]);
        let profile = Elevation::from_recording(&points, 10., 600., 75, &outline()).unwrap();
        assert_eq!(profile.sample(0.).0, 0.);
        for lap in [-2., 0., 3.] {
            for d in [-75.25, -75., -74.75, -0.25, 0., 0.25, 225.] {
                let (y, grade) = profile.sample(600. * lap + d);
                let expected = 0.05 * (hill(75. + d) - hill(75.));
                assert!((y - expected).abs() < 1e-9);
                assert!((grade - if d < 75. { 0.05 } else { -0.05 }).abs() < 1e-9);
            }
        }
    }

    #[test]
    fn uses_actual_horizontal_distance_after_blending() {
        let points = recording(|s| 0.05 * hill(s));
        let mut lap = outline();
        for p in &mut lap {
            p[0] *= 0.95;
        }
        let profile = Elevation::from_recording(&points, 10., 600., 75, &lap).unwrap();
        // The next 225 original metres contain 75 m along X and 150 m along Z.
        let (y, grade) = profile.sample(75. * 0.95 + 150.);
        assert!((y + 3.75).abs() < 1e-9);
        assert!((grade + 0.05 / 0.95).abs() < 1e-9);
        assert!(profile.sample(585.).0.abs() < 1e-9);
    }

    #[test]
    fn blends_both_passes_when_their_heights_differ_slightly() {
        let points = recording(|s| 0.0005 * s);
        let profile = Elevation::from_recording(&points, 10., 600., 75, &outline()).unwrap();
        // At the test line, the two passes are at 0 and 0.30 m. The
        // symmetric blend must cross 0.15 m. Green is 75 m further on.
        let (y, grade) = profile.sample(-75.);
        assert!((y - (0.15 - 0.0005 * 75.)).abs() < 1e-9);
        assert!(grade < 0.);
    }

    #[test]
    fn suppresses_short_vertical_oscillations() {
        let points = recording(|s| 0.05 * (std::f64::consts::PI * s).cos());
        let profile = Elevation::from_recording(&points, 10., 600., 75, &outline()).unwrap();
        assert!(profile.green_y_m.abs() < 0.001);
        for d in 0..600 {
            let (y, grade) = profile.sample(f64::from(d));
            assert!(y.abs() < 0.001 && grade.abs() < 0.001);
        }
    }

    #[test]
    fn rejects_vertical_jumps_mismatched_passes_and_excessive_slopes() {
        let build =
            |points: &[[f64; 3]]| Elevation::from_recording(points, 10., 600., 75, &outline());
        let mut points = recording(|_| 0.);
        points[500][1] = 0.4;
        assert!(build(&points).unwrap_err().contains("jump"));
        // Both positions are within 0.3 m of the last retained sample.
        let [x, _, z] = points[499];
        points.splice(500..501, [[x, 0.2, z], [x, -0.2, z]]);
        assert!(build(&points).unwrap_err().contains("jump"));
        let drift = recording(|s| s * 0.001);
        assert!(build(&drift).unwrap_err().contains("overlap"));
        for grade in [-0.21, 0.21] {
            let steep = recording(|s| grade * hill(s));
            assert!(build(&steep).unwrap_err().contains("20%"));
        }
    }

    #[test]
    fn widen_only_for_a_short_peak_on_a_map() {
        // A short descent and a gradual return to the initial height.
        let descent = |amplitude: f64| -> Vec<_> {
            (0..600)
                .map(|i| {
                    let x = f64::from(i) - 300.;
                    amplitude * (x / 300. - (x / 16.).tanh())
                })
                .collect()
        };
        let line = outline();
        let short = descent(3.84);
        assert!(Elevation::from_lap(&short, &line, Profile::Recording).is_err());
        for shift in [0, 300] {
            let mut lap = short.clone();
            lap.rotate_left(shift);
            let road = Elevation::from_lap(&lap, &line, Profile::Map).unwrap();
            let peak = road
                .stations
                .iter()
                .map(|s| s.grade.abs())
                .fold(0., f64::max);
            assert!((0.19..=MAX_GRADE).contains(&peak));
            assert_eq!(road.sample(0.), road.sample(600.));
        }

        // Two peaks exceed the distance budget even if each one is short.
        let one = descent(3.61);
        let twice: Vec<_> = (0..600).map(|i| one[i] - one[(i + 300) % 600]).collect();
        assert!(Elevation::from_lap(&twice, &line, Profile::WideMap).is_ok());
        assert!(Elevation::from_lap(&twice, &line, Profile::Map).is_err());
        assert!(Elevation::from_lap(&descent(4.5), &line, Profile::Map).is_err());

        // The peak exceeds 21% for less than 8 m. The wider filter alone
        // would accept it. The first check must prevent this retry.
        let high: Vec<_> = (0..600)
            .map(|i| {
                let x = f64::from(i) - 300.;
                2.74 * (x / 300. - (x / 10.).tanh())
            })
            .collect();
        assert!(Elevation::from_lap(&high, &line, Profile::WideMap).is_ok());
        assert!(Elevation::from_lap(&high, &line, Profile::Map).is_err());

        let ordinary = descent(3.);
        let map = Elevation::from_lap(&ordinary, &line, Profile::Map).unwrap();
        let fixed = Elevation::from_lap(&ordinary, &line, Profile::Recording).unwrap();
        for i in 0..600 {
            assert_eq!(map.sample(f64::from(i)), fixed.sample(f64::from(i)));
        }
    }

    #[test]
    fn rejects_invalid_samples_and_incomplete_geometry() {
        let mut points = recording(|_| 0.);
        let mut lap = outline();
        let build = |p: &[[f64; 3]], l: &[[f64; 2]]| Elevation::from_recording(p, 10., 600., 75, l);
        assert!(build(&[], &lap).is_err());
        assert!(build(&points[1..], &lap).is_err());
        assert!(build(&points, &[]).is_err());
        assert!(Elevation::from_recording(&points, f64::NAN, 600., 75, &lap).is_err());
        assert!(Elevation::from_recording(&points, 10., 600., 600, &lap).is_err());
        lap[8] = lap[7];
        assert!(build(&points, &lap).is_err());
        points[100][1] = f64::NAN;
        assert!(build(&points, &outline()).is_err());
    }
}
