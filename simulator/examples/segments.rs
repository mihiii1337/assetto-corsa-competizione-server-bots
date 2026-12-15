//! Offline path-following error by ten-second interval, using horizontal x/z.
use server_bots_sim::{dynamics::HZ, guidance, trajectory};
use std::{env, fs};

// Estimate the reference time at the closest point within one second of the
// peak. A segment's distance fraction is also its interpolated tick fraction.
fn local_lag(points: &[[f64; 3]], tick: usize, [x, z]: [f64; 2]) -> (f64, Option<f64>) {
    let start = tick.saturating_sub(HZ as usize);
    let end = (tick + HZ as usize).min(points.len() - 1);
    let mut candidates = Vec::new();
    for i in start..end {
        let [ax, _, az] = points[i];
        let [bx, _, bz] = points[i + 1];
        let (dx, dz) = (bx - ax, bz - az);
        let (u, v) = (x - ax, z - az);
        let len2 = dx * dx + dz * dz;
        if len2 == 0.0 {
            // Both endpoints are valid matches at different times.
            candidates.push((u.hypot(v), i as f64));
            candidates.push((u.hypot(v), (i + 1) as f64));
            continue;
        }
        let f = ((u * dx + v * dz) / len2).clamp(0.0, 1.0);
        candidates.push(((u - f * dx).hypot(v - f * dz), i as f64 + f));
    }
    let &(distance, at) = candidates
        .iter()
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .unwrap();
    // Reject clipped matches, ties and nearby alternative branches at crossings.
    let ambiguous = at <= start as f64
        || at >= end as f64
        || candidates.iter().any(|&(d, t)| {
            let gap = (t - at).abs();
            (d <= distance + 1e-7 && gap > 1e-6)
                || (d <= distance + 0.05 && gap > 0.1 * f64::from(HZ))
        });
    (
        distance,
        (!ambiguous).then_some((tick as f64 - at) / f64::from(HZ)),
    )
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<_> = env::args_os().collect();
    let [_, file] = args.as_slice() else {
        return Err("usage: cargo run --example segments -- <positions.csv>".into());
    };
    let points = trajectory::positions(&fs::read_to_string(file)?)?;
    let (_, simulated) = guidance::simulate_path(&points)?;
    let hz = f64::from(HZ);
    let interval = 10 * HZ as usize;
    let last = points.len() - 1;
    let mut overall = (0.0, 1);
    println!("Horizontal errors on (start, end] intervals. Peak speed uses single steps.");
    for start in (0..last).step_by(interval) {
        let end = (start + interval).min(last);
        let mut squared = 0.0;
        let mut peak = 0.0;
        let mut worst = start + 1;
        let mut reference_speed = 0.0_f64;
        let mut simulated_speed = 0.0_f64;
        for tick in start + 1..=end {
            let [x, _, z] = points[tick];
            let [sx, sz] = simulated[tick];
            let error = (sx - x).hypot(sz - z);
            squared += error * error;
            if error > peak {
                peak = error;
                worst = tick;
            }
            let [px, _, pz] = points[tick - 1];
            let [psx, psz] = simulated[tick - 1];
            reference_speed = reference_speed.max((x - px).hypot(z - pz) * hz);
            simulated_speed = simulated_speed.max((sx - psx).hypot(sz - psz) * hz);
        }
        if peak > overall.0 {
            overall = (peak, worst);
        }
        let rms = (squared / (end - start) as f64).sqrt();
        println!(
            "({:.4}, {:.4}] s | RMS {rms:.3} m | peak {peak:.3} m at tick {worst} ({:.4} s) | peak speed {reference_speed:.3} m/s reference, {simulated_speed:.3} m/s simulated",
            start as f64 / hz,
            end as f64 / hz,
            worst as f64 / hz
        );
    }
    let (peak, tick) = overall;
    let (distance, lag) = local_lag(&points, tick, simulated[tick]);
    let timing = match lag {
        Some(s) => format!("estimated lag {:+.1} ms (positive = behind)", s * 1000.0),
        None => "timing unavailable (ambiguous or clipped match)".to_owned(),
    };
    println!("Overall peak {peak:.3} m at tick {tick} ({:.4} s) | local path distance {distance:.4} m | {timing}", tick as f64 / hz);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn interpolates_progress_in_both_directions() {
        let path = [[0., 0., 0.], [1., 0., 0.], [2., 0., 0.]];
        for offset in [-0.5, 0.0, 0.5] {
            let (d, lag) = local_lag(&path, 1, [1. + offset, 0.25]);
            assert_eq!(d, 0.25);
            assert_eq!(lag, Some(-offset / f64::from(HZ)));
        }
        assert!(local_lag(&path, 1, [3., 0.]).1.is_none());
    }

    #[test]
    fn no_unique_time_at_stop_or_crossing() {
        let stop = [[-1., 0., 0.], [0.; 3], [0.; 3], [1., 0., 0.]];
        let crossing = [[-1., 0., -1.], [1., 0., 1.], [1., 0., -1.], [-1., 0., 1.]];
        for path in [stop, crossing] {
            assert_eq!(local_lag(&path, 1, [0.; 2]), (0.0, None));
        }
    }
}
