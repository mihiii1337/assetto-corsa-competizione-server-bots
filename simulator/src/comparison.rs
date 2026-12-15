//! Offline, post-step samples. Tick zero is the result of the first step.
//! Inputs are compared exactly after parsing. No interpolation or time shifts.
use crate::dynamics::HZ;
use std::fmt;

pub const HEADER: &str =
    "tick,throttle,brake,steer,x_m,y_m,yaw_rad,speed_mps,yaw_rate_rps,rpm,gear";

pub type Controls = (u64, f64, f64, f64);

struct Sample {
    controls: Controls,
    x: f64,
    y: f64,
    yaw: f64,
    speed: f64,
    yaw_rate: f64,
    rpm: f64,
    gear: i8,
}

fn parse_row(line: &str, tick: u64) -> Result<Sample, String> {
    let mut cells = line.split(',');
    let mut field = |name: &str| cells.next().ok_or_else(|| format!("missing {name}"));
    if field("tick")?.parse::<u64>() != Ok(tick) {
        return Err(format!("expected tick {tick}"));
    }
    let mut number = |name: &str, min: f64, max: f64| {
        field(name)?
            .parse::<f64>()
            .ok()
            .filter(|x| (min..=max).contains(x))
            .ok_or_else(|| format!("invalid {name}"))
    };
    let controls = (
        tick,
        number("throttle", 0.0, 1.0)?,
        number("brake", 0.0, 1.0)?,
        number("steer", -1.0, 1.0)?,
    );
    let sample = Sample {
        controls,
        x: number("x_m", f64::MIN, f64::MAX)?,
        y: number("y_m", f64::MIN, f64::MAX)?,
        yaw: number("yaw_rad", f64::MIN, f64::MAX)?,
        speed: number("speed_mps", 0.0, f64::MAX)?,
        yaw_rate: number("yaw_rate_rps", f64::MIN, f64::MAX)?,
        rpm: number("rpm", 0.0, f64::MAX)?,
        gear: field("gear")?
            .parse::<i8>()
            .ok()
            .filter(|g| (-1..=8).contains(g))
            .ok_or("invalid gear")?,
    };
    if cells.next().is_some() {
        return Err("extra columns".into());
    }
    Ok(sample)
}

fn rows<'a>(
    text: &'a str,
    label: &'static str,
) -> Result<impl Iterator<Item = Result<Sample, String>> + 'a, String> {
    let mut lines = text.strip_prefix('\u{feff}').unwrap_or(text).lines();
    if lines.next() != Some(HEADER) {
        return Err(format!("{label} requires header {HEADER}"));
    }
    if lines.clone().next().is_none() {
        return Err(format!("{label} has no samples"));
    }
    Ok(lines.enumerate().map(move |(i, line)| {
        parse_row(line, i as u64).map_err(|e| format!("{label} line {}: {e}", i + 2))
    }))
}

/// Validate the entire reference before replaying any of its inputs.
pub fn reference_controls(reference: &str) -> Result<Vec<Controls>, String> {
    rows(reference, "reference")?
        .map(|row| row.map(|r| r.controls))
        .collect()
}

#[derive(Debug, Default)]
pub(crate) struct ErrorStats {
    pub(crate) peak: f64,
    scaled_squares: f64,
}

impl ErrorStats {
    // Scale errors to the largest one seen so that squaring cannot overflow.
    pub(crate) fn record(&mut self, delta: f64) {
        let e = delta.abs();
        if e > self.peak {
            self.scaled_squares *= (self.peak / e).powi(2);
            self.peak = e;
        }
        if e > 0.0 {
            self.scaled_squares += (e / self.peak).powi(2);
        }
    }

    pub(crate) fn rms(&self, n: u64) -> f64 {
        self.peak * (self.scaled_squares / n as f64).sqrt()
    }
}

#[derive(Debug)]
pub struct Report {
    samples: u64,
    metrics: [ErrorStats; 5],
    gear_mismatches: u64,
}

impl fmt::Display for Report {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        writeln!(
            f,
            "{} samples at {HZ} Hz ({:.4} s)",
            self.samples,
            self.samples as f64 / f64::from(HZ)
        )?;
        let labels = [
            "Position (m)",
            "Speed (m/s)",
            "Yaw (rad)",
            "Yaw rate (rad/s)",
            "Engine speed (rpm)",
        ];
        writeln!(f, "{:<20} {:>14} {:>14}", "Error", "RMS", "Peak")?;
        for (name, m) in labels.iter().zip(&self.metrics) {
            writeln!(
                f,
                "{name:<20} {:>14.6} {:>14.6}",
                m.rms(self.samples),
                m.peak
            )?;
        }
        write!(
            f,
            "Gear mismatches: {} / {}",
            self.gear_mismatches, self.samples
        )
    }
}

pub fn compare_csv(reference: &str, candidate: &str) -> Result<Report, String> {
    let mut a = rows(reference, "reference")?;
    let mut b = rows(candidate, "candidate")?;
    let mut report = Report {
        samples: 0,
        metrics: Default::default(),
        gear_mismatches: 0,
    };
    loop {
        let tick = report.samples;
        let (a, b) = match (a.next().transpose()?, b.next().transpose()?) {
            (Some(a), Some(b)) => (a, b),
            (None, None) => return Ok(report),
            _ => return Err(format!("sample counts differ at tick {tick}")),
        };
        if a.controls != b.controls {
            return Err(format!("controls differ at tick {tick}"));
        }
        let angle = (a.yaw - b.yaw).abs() % std::f64::consts::TAU;
        let errors = [
            (a.x - b.x).hypot(a.y - b.y),
            a.speed - b.speed,
            angle.min(std::f64::consts::TAU - angle),
            a.yaw_rate - b.yaw_rate,
            a.rpm - b.rpm,
        ];
        for (metric, error) in report.metrics.iter_mut().zip(errors) {
            if !error.is_finite() {
                return Err(format!("unrepresentable error at tick {tick}"));
            }
            metric.record(error);
        }
        report.gear_mismatches += u64::from(a.gear != b.gear);
        report.samples += 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FIRST: &str = "0,0.5,0,-1,1,2,0,3,0.1,4000,2";
    const SECOND: &str = "1,0,1,0,1,2,0,3,0.1,4000,2";

    #[test]
    fn replay_and_identity() {
        let a = format!("\u{feff}{HEADER}\r\n{FIRST}\r\n{SECOND}\r\n");
        let b = format!("{HEADER}\n{FIRST}\n{SECOND}");
        assert_eq!(
            reference_controls(&a).unwrap(),
            [(0, 0.5, 0.0, -1.0), (1, 0.0, 1.0, 0.0)]
        );
        let report = compare_csv(&a, &b).unwrap();
        assert_eq!(report.samples, 2);
        assert!(report.metrics.iter().all(|m| m.peak == 0.0));
        assert_eq!(report.gear_mismatches, 0);
        assert!(report.to_string().contains("0.0050 s"));
    }

    #[test]
    fn physical_units_and_shortest_heading_distance() {
        let a = format!("{HEADER}\n{FIRST}\n{SECOND}");
        let yaw = std::f64::consts::TAU * 2.0 - 0.25;
        let b = format!("{HEADER}\n{FIRST}\n1,0,1,0,4,-2,{yaw},1,-0.4,4500,3");
        for report in [compare_csv(&a, &b).unwrap(), compare_csv(&b, &a).unwrap()] {
            for (m, peak) in report.metrics.iter().zip([5.0, 2.0, 0.25, 0.5, 500.0]) {
                assert!((m.peak - peak).abs() < 1e-12);
                assert!((m.rms(2) - peak / 2f64.sqrt()).abs() < 1e-12);
            }
            assert_eq!(report.gear_mismatches, 1);
        }
    }

    #[test]
    fn reject_misaligned_or_unmatched_runs() {
        let a = format!("{HEADER}\n{FIRST}\n{SECOND}");
        for b in [
            format!("{HEADER}\n{FIRST}"),
            format!("{HEADER}\n{SECOND}"),
            format!("{HEADER}\n{FIRST}\n{FIRST}"),
            a.replace("\n1,", "\n2,"),
            a.replace("0.5,", "0.50000001,"),
            a.replace(",1,0,1,2,", ",0,0,1,2,"),
            a.replace(",-1,", ",1,"),
        ] {
            assert!(compare_csv(&a, &b).is_err(), "{b}");
            assert!(compare_csv(&b, &a).is_err(), "{b}");
        }
    }

    #[test]
    fn reject_malformed_samples_before_replay() {
        let a = format!("{HEADER}\n{FIRST}");
        for b in [
            String::new(),
            format!("{HEADER}\n"),
            a.replace("speed_mps", "speed_kph"),
            format!("{a}\n\n"),
            format!("{a},1"),
            a[..a.len() - 2].to_owned(),
            a.replace("0.5", "NaN"),
            a.replace("0.5", "1.1"),
            a.replace(",-1,", ",-2,"),
            a.replace("0.1", "-inf"),
            a.replace(",3,", ",-3,"),
            a.replace("4000", "-1"),
            a.replace("4000", "1e999"),
            a.replace("4000,2", "4000,2.5"),
        ] {
            assert!(reference_controls(&b).is_err(), "{b}");
            assert!(compare_csv(&a, &b).is_err(), "{b}");
        }
    }

    #[test]
    fn rms_stays_finite_or_reports_overflow() {
        let a = format!("{HEADER}\n{FIRST}\n{SECOND}");
        let b = a.replace("0.1,", "1e308,");
        let c = a.replace("0.1,", "-1e308,");
        assert_eq!(compare_csv(&a, &b).unwrap().metrics[3].rms(2), 1e308);
        assert!(compare_csv(&b, &c).is_err());
    }
}
