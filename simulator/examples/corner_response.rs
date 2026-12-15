//! Estimate steering wheel angle divided by an equivalent road-wheel angle.
//! Only the sign relative to the recorded lateral channel is observable here.
use server_bots_sim::recording::{self, Recording};
use std::{env, fs, process::ExitCode};

const WHEELBASE_M: f64 = 2.8;
const G: f64 = 9.81;
const STEPS: usize = 18; // 0.30 s at 60 Hz, six intervals at 20 Hz.
const EDGES: [u32; 10] = [8, 12, 16, 20, 24, 30, 40, 50, 60, 90];

fn mean(values: &[f64]) -> f64 {
    values.iter().sum::<f64>() / values.len() as f64
}

fn span(values: &[f64]) -> f64 {
    let hi = values.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let lo = values.iter().copied().fold(f64::INFINITY, f64::min);
    hi - lo
}

fn estimate(r: &Recording, i: usize) -> Option<(f64, f64)> {
    let fast = i..=i + STEPS;
    let slow = i / 3..=(i + STEPS) / 3;
    let gear = r.gear.get(slow.clone())?;
    let speed = r.speed_mps.get(fast.clone())?;
    let angle = r.steer_deg.get(fast.clone())?;
    let lateral = r.lateral_raw.get(slow.clone())?;
    if !(1..=6).contains(&gear[0])
        || gear.iter().any(|g| *g != gear[0])
        || speed.iter().any(|v| !(8.0..90.0).contains(v))
        || span(speed) > 1.0
        || r.clutch.get(fast.clone())?.iter().any(|v| *v > 0.01)
        || r.brake.get(fast.clone())?.iter().any(|v| *v > 0.10)
        || span(r.throttle.get(fast.clone())?) > 0.3
        || r.longitudinal_raw.get(slow)?.iter().any(|v| v.abs() > 0.45)
    {
        return None;
    }
    // Reject abrupt changes in engine speed relative to road speed.
    // This is a proxy for driveline transients, not a slip measurement.
    let rpm = r.rpm.get(fast)?;
    let initial = rpm[0] / speed[0];
    if initial <= 0.0
        || rpm
            .iter()
            .zip(speed)
            .any(|(n, v)| (n / v / initial - 1.0).abs() > 0.06)
    {
        return None;
    }
    let steer = mean(angle);
    let lat = mean(lateral);
    if !(0.15..=1.2).contains(&lat.abs())
        || steer.abs() < 8.0
        || span(lateral) > (0.30 * lat.abs()).max(0.15)
        || span(angle) > (0.15 * steer.abs()).max(3.0)
        || lateral.iter().any(|a| a * lat <= 0.0)
    {
        return None;
    }
    let v = mean(speed);
    let equivalent_deg = (WHEELBASE_M * G * lat / (v * v)).atan().to_degrees();
    Some((v, steer / equivalent_deg))
}

fn quantile(sorted: &[f64], p: f64) -> f64 {
    let index = (sorted.len() - 1) as f64 * p;
    let a = sorted[index.floor() as usize];
    a + (sorted[index.ceil() as usize] - a) * index.fract()
}

fn main() -> ExitCode {
    let mut buckets: [Vec<f64>; EDGES.len() - 1] = Default::default();
    let mut failed = false;
    let mut inputs = env::args_os().skip(1).peekable();
    if inputs.peek().is_none() {
        eprintln!("usage: corner_response <input.ld> ...");
        return ExitCode::FAILURE;
    }
    for (i, path) in inputs.enumerate() {
        let Some(r) = fs::read(path).ok().and_then(|b| recording::read(&b).ok()) else {
            eprintln!("Run {} could not be read or decoded", i + 1);
            failed = true;
            continue;
        };
        let mut n = 0;
        for start in (0..r.speed_mps.len().saturating_sub(STEPS)).step_by(STEPS) {
            if let Some((speed, ratio)) = estimate(&r, start) {
                let bucket = EDGES.partition_point(|&x| f64::from(x) <= speed) - 1;
                buckets[bucket].push(ratio);
                n += 1;
            }
        }
        println!("Run {} accepted {n} steady 0.30 s windows", i + 1);
    }
    println!("Pooled windows. Assumes a 2.8 m wheelbase and G_LAT in g.");
    println!("Effective ratio includes tire and vehicle response. No steering rack calibration.");
    println!("Speed (m/s)   Windows   Same sign as G_LAT    Absolute ratio Q1 / median / Q3");
    for (range, values) in EDGES.windows(2).zip(&mut buckets) {
        if values.is_empty() {
            continue;
        }
        let same = values.iter().filter(|v| **v > 0.0).count();
        values.iter_mut().for_each(|v| *v = v.abs());
        values.sort_unstable_by(f64::total_cmp);
        println!(
            "[{:2}, {:2})    {:7}   {:18}    {:8.2} / {:6.2} / {:6.2}",
            range[0],
            range[1],
            values.len(),
            same,
            quantile(values, 0.25),
            quantile(values, 0.5),
            quantile(values, 0.75)
        );
    }
    if buckets.iter().all(Vec::is_empty) {
        println!("Insufficient steady turning data");
    }
    if failed {
        ExitCode::FAILURE
    } else {
        ExitCode::SUCCESS
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn trial() -> Recording {
        // Radius 50 m, wheelbase 2.8 m, speed 15 m/s, ratio 16.
        let wheel_deg = (2.8_f64 / 50.0).atan().to_degrees() * 16.0;
        Recording {
            throttle: vec![0.2; 19],
            brake: vec![0.; 19],
            clutch: vec![0.; 19],
            steer_deg: vec![wheel_deg; 19],
            speed_mps: vec![15.0; 19],
            rpm: vec![4100.0; 19],
            gear: vec![2; 7],
            lateral_raw: vec![4.5 / 9.81; 7],
            longitudinal_raw: vec![0.; 7],
            yaw_rate_rps: vec![0.; 7],
        }
    }

    #[test]
    fn recovers_effective_ratio_and_relative_sign() {
        let mut r = trial();
        assert!((estimate(&r, 0).unwrap().1 - 16.).abs() < 1e-10);
        r.lateral_raw.fill(-4.5 / 9.81);
        assert!((estimate(&r, 0).unwrap().1 + 16.).abs() < 1e-10);
        assert!(estimate(&r, 3).is_none());
        assert_eq!(quantile(&[12., 15., 17., 19.], 0.5), 16.);
    }

    #[test]
    fn rejects_ambiguous_and_transient_turns() {
        for case in 0..9 {
            let mut r = trial();
            match case {
                0 => r.speed_mps.fill(2.),
                1 => r.lateral_raw.fill(0.01),
                2 => r.lateral_raw[3] = -0.4,
                3 => r.steer_deg[5] *= 1.6,
                4 => r.rpm[5] *= 1.3,
                5 => r.gear[2] = 3,
                6 => r.clutch[3] = 1.,
                7 => r.lateral_raw.fill(1.7),
                _ => r.longitudinal_raw[3] = -0.6,
            }
            assert!(estimate(&r, 0).is_none(), "case {case}");
        }
    }
}
