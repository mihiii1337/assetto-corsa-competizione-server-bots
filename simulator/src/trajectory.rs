//! Position-only recordings include the initial pose at tick 0.
//! All distances follow the 3D polyline, including reversing and position jumps.
use crate::dynamics::HZ;
use std::fmt;

pub const HEADER: &str = "tick,x_m,y_m,z_m";
const WINDOW: usize = HZ as usize / 10;
const DISTANCES_M: [u32; 3] = [10, 18, 100];

/// Use the same 1 m/s threshold for launch detection and initial speed checks.
/// Subtracting translated world coordinates can put an exact 1 m/s window
/// slightly above the threshold. This margin only applies to the decision.
pub(crate) fn above_launch_threshold(speed_mps: f64) -> bool {
    const ROUNDING_MPS: f64 = 1e-7;
    speed_mps > 1.0 + ROUNDING_MPS
}

fn point(line: &str, tick: usize) -> Result<[f64; 3], String> {
    let mut cells = line.split(',');
    if cells.next().and_then(|s| s.parse::<usize>().ok()) != Some(tick) {
        return Err(format!("expected tick {tick} on line {}", tick + 2));
    }
    let mut xyz = [0.0; 3];
    for (v, name) in xyz.iter_mut().zip(["x_m", "y_m", "z_m"]) {
        *v = cells
            .next()
            .and_then(|s| s.parse::<f64>().ok())
            .filter(|x| x.is_finite())
            .ok_or_else(|| format!("invalid {name} at tick {tick}"))?;
    }
    if cells.next().is_some() {
        return Err(format!("extra columns at tick {tick}"));
    }
    Ok(xyz)
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1]).hypot(a[2] - b[2])
}

#[derive(Debug, Default)]
pub struct Summary {
    steps: usize,
    path_m: f64,
    displacement_m: f64,
    max_step_m: f64,
    peak_mps: f64,
    final_mps: f64,
    launch: Option<usize>,
    splits: [Option<usize>; DISTANCES_M.len()],
}

fn seconds(tick: usize) -> f64 {
    tick as f64 / f64::from(HZ)
}

fn reached(tick: Option<usize>) -> String {
    tick.map(|n| format!("{:.4} s", seconds(n)))
        .unwrap_or_else(|| "not reached".into())
}

impl fmt::Display for Summary {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        writeln!(
            f,
            "Position only, {} steps at {HZ} Hz ({:.4} s)",
            self.steps,
            seconds(self.steps)
        )?;
        writeln!(
            f,
            "3D path {:.3} m, displacement {:.3} m, largest step {:.4} m",
            self.path_m, self.displacement_m, self.max_step_m
        )?;
        for (m, tick) in DISTANCES_M.iter().zip(self.splits) {
            writeln!(f, "{m} m of accumulated 3D path | {}", reached(tick))?;
        }
        if self.steps < WINDOW {
            return write!(f, "Speed and launch unavailable (less than 0.1 s)");
        }
        writeln!(
            f,
            "Trailing 0.1 s speed, peak {:.3} m/s, final {:.3} m/s",
            self.peak_mps, self.final_mps
        )?;
        write!(
            f,
            "First window ending above 1 m/s: {}",
            reached(self.launch)
        )
    }
}

/// Splits use accumulated 3D path length from tick zero, including reversals.
/// Launch is the end of the first full window above the shared speed threshold.
pub fn summarize(csv: &str) -> Result<Summary, String> {
    scan(csv, |_| {})
}

/// Preserve all three coordinates in input order, starting at tick zero.
pub fn positions(csv: &str) -> Result<Vec<[f64; 3]>, String> {
    let mut points = Vec::new();
    scan(csv, |xyz| points.push(xyz))?;
    Ok(points)
}

fn scan(csv: &str, mut observe: impl FnMut([f64; 3])) -> Result<Summary, String> {
    let mut lines = csv.strip_prefix('\u{feff}').unwrap_or(csv).lines();
    if lines.next() != Some(HEADER) {
        return Err(format!("trajectory requires header {HEADER}"));
    }
    let first = point(lines.next().ok_or("missing initial position")?, 0)?;
    observe(first);
    let mut prev = first;
    let mut result = Summary::default();
    let mut recent = [0.0; WINDOW];
    let mut residual = 0.0;
    for (i, line) in lines.enumerate() {
        let tick = i + 1;
        let xyz = point(line, tick)?;
        observe(xyz);
        let step = distance(prev, xyz);
        prev = xyz;
        result.steps = tick;
        result.max_step_m = result.max_step_m.max(step);
        // Compensate for rounding when accumulating thousands of small steps.
        let increment = step - residual;
        let total = result.path_m + increment;
        residual = (total - result.path_m) - increment;
        if !total.is_finite() {
            return Err(format!("path length overflow at tick {tick}"));
        }
        result.path_m = total;
        for (m, split) in DISTANCES_M.iter().zip(&mut result.splits) {
            if total >= f64::from(*m) {
                split.get_or_insert(tick);
            }
        }
        recent[i % WINDOW] = step;
        if tick >= WINDOW {
            // Sum the bounded window directly. Old errors cannot accumulate.
            let speed = recent.iter().sum::<f64>() / seconds(WINDOW);
            if !speed.is_finite() {
                return Err(format!("speed overflow at tick {tick}"));
            }
            result.final_mps = speed;
            result.peak_mps = result.peak_mps.max(speed);
            if above_launch_threshold(speed) {
                result.launch.get_or_insert(tick);
            }
        }
    }
    if result.steps == 0 {
        return Err("trajectory requires at least one step after tick 0".into());
    }
    result.displacement_m = distance(first, prev);
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fmt::Write;

    fn straight(steps: usize, x: impl Fn(usize) -> f64) -> Summary {
        let mut csv = format!("\u{feff}{HEADER}\r\n");
        for i in 0..=steps {
            write!(csv, "{i},{},0,0\r\n", x(i)).unwrap();
        }
        summarize(&csv).unwrap()
    }

    #[test]
    fn preserve_axes_and_ticks() {
        let csv = format!("{HEADER}\n0,3.5,-1,4\n1,4.5,-3,7");
        assert_eq!(
            positions(&csv).unwrap(),
            [[3.5, -1.0, 4.0], [4.5, -3.0, 7.0]]
        );
    }

    #[test]
    fn three_dimensions_and_reversing() {
        let result = summarize(&format!("{HEADER}\n0,0,0,0\n1,3,4,12\n2,0,0,0")).unwrap();
        assert_eq!(result.path_m, 26.0);
        assert_eq!(result.displacement_m, 0.0);
        assert_eq!(result.max_step_m, 13.0);
        assert_eq!(result.splits, [Some(1), Some(2), None]);
        assert!(result.to_string().contains("unavailable"));
    }

    #[test]
    fn full_window_has_forty_intervals() {
        let result = straight(4000, |tick| tick as f64 / 40.0);
        assert_eq!(result.launch, Some(40));
        assert_eq!(result.splits, [Some(400), Some(720), Some(4000)]);
        assert!((result.final_mps - 10.0).abs() < 1e-10);
        assert!((result.peak_mps - 10.0).abs() < 1e-10);
        assert!(result.to_string().contains("10.0000 s"));
    }

    #[test]
    fn launch_threshold_is_consistent_under_translation() {
        for offset in [0.0, 1000.0] {
            for (speed, moving) in [(1.0, false), (1.000_001, true)] {
                let x = |i: usize| offset + speed * seconds(i);
                let steps = 2 * HZ as usize;
                let points: Vec<_> = (0..=steps).map(|i| [x(i), 0.0, 0.0]).collect();
                let summary = straight(steps, x);
                assert_eq!(summary.launch, moving.then_some(WINDOW));
                for error in [
                    crate::tracking::follow_speed(&points).err(),
                    crate::guidance::follow_path(&points).err(),
                ] {
                    if moving {
                        assert!(error.unwrap().contains("moving launch"));
                    } else {
                        assert_eq!(error, None);
                    }
                }
            }
        }
    }

    #[test]
    fn delayed_launch_and_stop() {
        let result = straight(120, |tick| tick.saturating_sub(40).min(40) as f64 / 32.0);
        assert_eq!(result.launch, Some(44));
        assert_eq!(result.peak_mps, 12.5);
        assert_eq!(result.final_mps, 0.0);
        assert_eq!(straight(80, |_| 1.0).launch, None);
    }

    #[test]
    fn reject_bad_trajectories() {
        for data in [
            "",
            "0,0,0,0",
            "0,0,0,0\n0,0,0,0",
            "0,0,0,0\n2,0,0,0",
            "1,0,0,0\n2,1,1,1",
            "0,0,0,0\n1,NaN,0,0",
            "0,0,0,0\n1,1,2,3,4",
            "0,0,0,0\n1,1,2",
            "0,1e308,0,0\n1,-1e308,0,0",
        ] {
            let csv = format!("{HEADER}\n{data}");
            assert!(summarize(&csv).is_err(), "{data}");
            assert!(positions(&csv).is_err(), "{data}");
        }
        assert!(summarize("tick,x_cm,y_m,z_m\n0,0,0,0\n1,1,2,3").is_err());
    }
}
