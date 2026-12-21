//! Compare the default and calibrated models on the same three-second windows.
use server_bots_sim::{
    gearing::Calibration,
    measure::{self, Report},
    recording::{self, Recording},
};
use std::{collections::HashSet, env, ffi::OsStr, fs, process::ExitCode};

const USAGE: &str = "usage: compare_runs <signed-ratio> <gear-run.ld> <test-run.ld> ...";
const SPAN: usize = 3 * 60;
const STRIDE: usize = 60 / 20;
const GROUPS: [&str; 6] = [
    "all",
    "turn",
    "braking",
    "both pedals",
    "both >=1 s",
    "steady accel",
];

// Count only applied controls. The final sample is a measurement.
fn groups(r: &Recording, first: usize) -> [bool; GROUPS.len()] {
    let mut turning = 0;
    let mut braking = false;
    let mut both = 0;
    let mut steady = true;
    for i in first..first + SPAN {
        let angle = r.steer_deg[i].abs();
        let brake = r.brake[i];
        let throttle = r.throttle[i];
        turning += usize::from(angle >= 12.0);
        braking |= brake >= 0.05;
        both += usize::from(brake >= 0.05 && throttle >= 0.05);
        steady &= throttle >= 0.90 && brake <= 0.02 && angle <= 5.0;
    }
    [true, turning >= 12, braking, both > 0, both >= 60, steady]
}

#[derive(Default)]
struct Errors {
    speed: f64,
    rpm: f64,
    lateral: f64,
    yaw: f64,
    gears: usize,
}

impl Errors {
    // All windows have equal sample counts for each metric. Pool mean
    // squares before taking the square root.
    fn add(&mut self, report: &Report) {
        self.speed += report.speed_rms().powi(2);
        self.rpm += report.rpm_rms().powi(2);
        self.lateral += report.lateral_rms().powi(2);
        self.yaw += report.yaw_rms().powi(2);
        self.gears += report.gear_errors;
    }
}

#[derive(Default)]
struct Pair {
    windows: usize,
    default: Errors,
    calibrated: Errors,
}

#[derive(Default)]
struct Comparison {
    seen: HashSet<[u64; SPAN + 1]>,
    duplicates: usize,
    totals: [Pair; GROUPS.len()],
}

impl Comparison {
    fn add_run(
        &mut self,
        r: &Recording,
        ratio: f64,
        calibration: Calibration,
        calibration_speed: &[f64],
    ) -> Result<(), String> {
        let n = r.speed_mps.len().min(STRIDE * r.lateral_raw.len());
        let mut start = 0;
        while start + SPAN < n {
            let first = start;
            let last = first + SPAN;
            start += STRIDE;
            let speed = &r.speed_mps[first..=last];
            if r.lateral_raw[first / STRIDE..first / STRIDE + 2]
                .iter()
                .any(|a| a.abs() > 0.15)
                || speed.iter().any(|&v| v < 12.0)
                || speed.windows(2).any(|v| (v[1] - v[0]).abs() > 0.6)
            {
                continue;
            }
            // measure checks the first six steering samples and validates
            // the full interval, including the clutch, gears and rpm.
            let Ok(default) = measure::run(r, first, last, ratio, None) else {
                continue;
            };
            // Advance even for duplicates. A repeat must not contribute
            // shifted copies of the same windows.
            start = last + STRIDE;
            if calibration_speed.windows(speed.len()).any(|v| v == speed)
                || !self
                    .seen
                    .insert(std::array::from_fn(|i| speed[i].to_bits()))
            {
                self.duplicates += 1;
                continue;
            }
            let calibrated = measure::run_with_calibration(r, first, last, ratio, calibration)?;
            for (pair, include) in self.totals.iter_mut().zip(groups(r, first)) {
                if include {
                    pair.windows += 1;
                    pair.default.add(&default);
                    pair.calibrated.add(&calibrated);
                }
            }
        }
        Ok(())
    }

    fn print(&self) {
        println!(
            "Excluded {} duplicate or calibration windows. Groups can overlap.",
            self.duplicates
        );
        println!("Each 3 s window has 180 speed and rpm samples, 59 lateral samples and 60 yaw rate and gear samples.");
        println!(
            "Group        Windows Model       RMS m/s   RMS rpm   RMS m/s²   RMS rad/s   Gear differences"
        );
        for (name, pair) in GROUPS.iter().zip(&self.totals) {
            let n = pair.windows;
            if n == 0 {
                println!("{name:<12} {n:>7}");
                continue;
            }
            let rms = |sum: f64| (sum / n as f64).sqrt();
            for (label, e) in [("default", &pair.default), ("calibrated", &pair.calibrated)] {
                println!(
                    "{name:<12} {n:>7} {label:<10} {:>8.3} {:>9.1} {:>10.3} {:>11.4}   {} of {}",
                    rms(e.speed),
                    rms(e.rpm),
                    rms(e.lateral),
                    rms(e.yaw),
                    e.gears,
                    n * SPAN / STRIDE
                );
            }
        }
    }
}

fn load(path: &OsStr) -> Result<Recording, String> {
    recording::read(&fs::read(path).map_err(|_| "Cannot read recording")?)
}

fn run() -> Result<(), String> {
    let args: Vec<_> = env::args_os().skip(1).collect();
    let [ratio, source, tests @ ..] = args.as_slice() else {
        return Err(USAGE.into());
    };
    if tests.is_empty() {
        return Err(USAGE.into());
    }
    let ratio = ratio
        .to_str()
        .and_then(|s| s.parse::<f64>().ok())
        .filter(|v| (1.0..=60.0).contains(&v.abs()))
        .ok_or("Specify a signed steering ratio with magnitude 1 to 60")?;
    let (source, calibration) =
        Calibration::read_ld(&fs::read(source).map_err(|_| "Cannot read recording")?)?;
    let mut comparison = Comparison::default();
    for test in tests {
        comparison.add_run(&load(test)?, ratio, calibration, &source.speed_mps)?;
    }
    if comparison.seen.is_empty() {
        return Err("No eligible windows outside calibration".into());
    }
    println!("{}", measure::calibration_summary(Some(calibration)));
    comparison.print();
    Ok(())
}

fn main() -> ExitCode {
    if let Err(e) = run() {
        eprintln!("{e}");
        return ExitCode::FAILURE;
    }
    ExitCode::SUCCESS
}

#[cfg(test)]
mod tests {
    use super::*;
    use server_bots_sim::dynamics::WHEEL_RADIUS;
    use std::f64::consts::TAU;

    fn drive(n: usize) -> Recording {
        Recording {
            speed_mps: (0..n).map(|i| 20.0 + i as f64 * 0.05).collect(),
            steer_deg: vec![0.; n],
            rpm: vec![4500.; n],
            clutch: vec![0.; n],
            brake: vec![0.; n],
            throttle: vec![1.; n],
            gear: vec![2; n.div_ceil(STRIDE)],
            yaw_rate_rps: vec![0.; n.div_ceil(STRIDE)],
            lateral_raw: vec![0.; n.div_ceil(STRIDE)],
            longitudinal_raw: vec![0.; n.div_ceil(STRIDE)],
        }
    }

    fn gear_run(braking: bool) -> Calibration {
        let mut run = drive(6 * 240);
        run.throttle.fill(0.6);
        for (gear, ratio) in [9., 7., 5.5, 4.6, 3.9, 3.3].into_iter().enumerate() {
            run.gear[gear * 80..(gear + 1) * 80].fill(gear as i8 + 1);
            for i in gear * 240..(gear + 1) * 240 {
                let mut scale = ratio * 60. / (TAU * WHEEL_RADIUS);
                // Brake for two seconds in third and fourth gear.
                if braking && matches!(gear, 2 | 3) && i % 240 >= 120 {
                    run.throttle[i] = 0.;
                    run.brake[i] = 1.;
                    run.speed_mps[i] = run.speed_mps[i - 1] - 0.2;
                    scale *= 0.95;
                }
                run.rpm[i] = run.speed_mps[i] * scale;
            }
        }
        Calibration::from_recording(&run).unwrap()
    }

    #[test]
    fn applies_the_reported_rpm_reduction_to_the_calibrated_model() {
        let fit = gear_run(true);
        assert!(measure::calibration_summary(Some(fit))
            .contains("Maximum rpm reduction under braking 5.0%."));
        let mut r = drive(SPAN + 1);
        r.throttle.fill(0.);
        r.brake[..60].fill(1.);
        let mut c = Comparison::default();
        c.add_run(&r, 17., fit, &[]).unwrap();
        let pair = &c.totals[0];
        assert_eq!(pair.windows, 1);
        let gears_only = measure::run(&r, 0, SPAN, 17., Some(fit.ratios())).unwrap();
        assert_ne!(pair.calibrated.rpm, gears_only.rpm_rms().powi(2));
        let default = measure::run(&r, 0, SPAN, 17., None).unwrap();
        assert_eq!(pair.default.rpm, default.rpm_rms().powi(2));
    }

    #[test]
    fn pools_matching_windows_at_aligned_disjoint_starts() {
        let mut r = drive(367);
        r.steer_deg[2] = -3.1; // Skip the first candidate.
        r.lateral_raw[20..60].fill(0.25);
        r.yaw_rate_rps[90..].fill(-0.1);
        let mut c = Comparison::default();
        let fit = gear_run(false);
        assert_eq!(fit.upshift_rpm(), None);
        assert_eq!(fit.braking_reduction(), None);
        c.add_run(&r, 17., fit, &[]).unwrap();
        let pair = &c.totals[0];
        assert_eq!(pair.windows, 2);
        for (gears, errors) in [
            (None, &pair.default),
            (Some(fit.ratios()), &pair.calibrated),
        ] {
            let a = measure::run(&r, 3, 183, 17., gears).unwrap();
            let b = measure::run(&r, 186, 366, 17., gears).unwrap();
            assert_eq!(errors.speed, a.speed_rms().powi(2) + b.speed_rms().powi(2));
            assert_eq!(errors.rpm, a.rpm_rms().powi(2) + b.rpm_rms().powi(2));
            assert_eq!(
                errors.lateral,
                a.lateral_rms().powi(2) + b.lateral_rms().powi(2)
            );
            assert_eq!(errors.yaw, a.yaw_rms().powi(2) + b.yaw_rms().powi(2));
            assert_eq!(errors.gears, a.gear_errors + b.gear_errors);
        }
    }

    #[test]
    fn excludes_calibration_even_at_an_offset_and_repeated_tests() {
        let r = drive(364);
        let mut calibration = vec![0.];
        calibration.extend_from_slice(&r.speed_mps[..=SPAN]);
        let mut c = Comparison::default();
        for _ in 0..2 {
            c.add_run(&r, 17., gear_run(false), &calibration).unwrap();
        }
        assert_eq!(c.totals[0].windows, 1);
        assert_eq!(c.duplicates, 3);
    }

    #[test]
    fn rejects_bad_or_incomplete_windows() {
        for case in 0..7 {
            let mut r = drive(181);
            match case {
                0 => r.lateral_raw[1] = -0.16,
                1 => r.steer_deg[5] = 3.1,
                2 => r.speed_mps[180] += 0.6,
                3 => r.speed_mps.fill(11.99),
                4 => r.lateral_raw.truncate(60),
                5 => r.clutch[95] = 0.2,
                _ => r.gear[60] = 0,
            }
            let mut c = Comparison::default();
            c.add_run(&r, 17., gear_run(false), &[]).unwrap();
            assert_eq!(c.totals[0].windows, 0);
        }
    }

    #[test]
    fn groups_use_applied_controls_only() {
        let mut r = drive(181);
        r.brake[180] = 1.;
        assert_eq!(groups(&r, 0), [true, false, false, false, false, true]);
        r.steer_deg[6..18].fill(-12.);
        r.brake[..60].fill(0.05);
        r.throttle[0] = 0.;
        assert_eq!(groups(&r, 0), [true, true, true, true, false, false]);
        r.throttle[0] = 0.05;
        assert_eq!(groups(&r, 0), [true, true, true, true, true, false]);
    }
}
