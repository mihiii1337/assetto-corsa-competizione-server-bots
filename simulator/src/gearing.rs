//! Optional, per-recording estimates for six-speed transmissions. The
//! assumed rolling radius and any remaining wheel slip affect these values.
//! A stable estimate is useful for matching rpm at road speed. It cannot
//! identify individual gear teeth, the final drive or a true rolling radius.

use crate::{dynamics::WHEEL_RADIUS, recording::Recording};
use std::f64::consts::TAU;

const WIDTH: usize = 12; // 200 ms at 60 Hz
const GUARD: usize = 2; // 100 ms at 20 Hz on each side of each window

fn median(values: &mut [f64]) -> f64 {
    values.sort_unstable_by(f64::total_cmp);
    (values[(values.len() - 1) / 2] + values[values.len() / 2]) * 0.5
}

fn window_ratio(run: &Recording, start: usize) -> Option<f64> {
    let end = start + WIDTH;
    // Exclude creeping, the pit limiter and near-constant road speeds.
    let change = run.speed_mps[end - 1] - run.speed_mps[start];
    if !(0.06..=2.0).contains(&change) {
        return None;
    }
    let mut ratios = [0.0; WIDTH];
    for (j, value) in ratios.iter_mut().enumerate() {
        let i = start + j;
        let speed = run.speed_mps[i];
        let rpm = run.rpm[i];
        // Moderate or greater throttle. Full throttle must pass the same
        // stability checks, since top gear often only occurs at full load.
        if !(15.0..=120.0).contains(&speed)
            || !(2000.0..=20_000.0).contains(&rpm)
            || !(0.15..=1.0).contains(&run.throttle[i])
            || !(0.0..=0.01).contains(&run.clutch[i])
            || !(0.0..=0.02).contains(&run.brake[i])
            || !(-12.0..=12.0).contains(&run.steer_deg[i])
            || (j > 0 && (speed - run.speed_mps[i - 1]).abs() > 0.4)
        {
            return None;
        }
        *value = (rpm * TAU / 60.0) * WHEEL_RADIUS / speed;
    }
    let center = median(&mut ratios);
    // Reject a transient shift or changing wheel slip inside the window.
    (ratios[WIDTH - 1] <= 1.03 * ratios[0]).then_some(center)
}

/// Estimate engine angular speed divided by implied wheel angular speed.
/// Each gear needs one second of non-overlapping, eligible 200 ms windows.
/// Return only complete, strictly descending sets. No model is modified.
pub fn estimate(run: &Recording) -> Result<[f64; 6], String> {
    let n = run.speed_mps.len();
    let fast = [
        &run.throttle,
        &run.brake,
        &run.clutch,
        &run.rpm,
        &run.steer_deg,
    ];
    if fast.iter().any(|x| x.len() != n) || n.abs_diff(run.gear.len() * 3) > 3 {
        return Err("inconsistent channel lengths for gearing".into());
    }
    let mut windows: [Vec<f64>; 6] = std::array::from_fn(|_| Vec::new());
    // Speed, rpm and pedal samples are at 60 Hz. Gear samples are at 20 Hz.
    for start in (3 * GUARD..=n.saturating_sub(WIDTH)).step_by(WIDTH) {
        let gear_start = start / 3;
        let gear_end = gear_start + WIDTH / 3;
        let Some(gears) = run.gear.get(gear_start - GUARD..gear_end + GUARD) else {
            break;
        };
        let gear = gears[0];
        if !(1..=6).contains(&gear) || gears.iter().any(|&g| g != gear) {
            continue;
        }
        if let Some(ratio) = window_ratio(run, start) {
            windows[gear as usize - 1].push(ratio);
        }
    }

    let mut result = [0.0; 6];
    for (i, values) in windows.iter_mut().enumerate() {
        let gear = i + 1;
        if values.len() < 5 {
            return Err(format!(
                "gear {gear} has {} usable windows, need at least 5",
                values.len()
            ));
        }
        let center = median(values);
        for x in values.iter_mut() {
            *x = (*x / center - 1.0).abs();
        }
        let close = values.iter().filter(|&&d| d <= 0.05).count();
        if median(values) > 0.02 || close * 5 < values.len() * 4 {
            return Err(format!("unstable speed-to-rpm relationship in gear {gear}"));
        }
        if i > 0 && center >= result[i - 1] {
            return Err(format!("estimated ratios do not decrease at gear {gear}"));
        }
        result[i] = center;
    }
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;

    const RATIOS: [f64; 6] = [9.0, 7.0, 5.5, 4.6, 3.9, 3.3];

    fn drive() -> Recording {
        let n = 6 * 120;
        let speed_mps: Vec<_> = (0..n).map(|i| 18.0 + i as f64 * 0.04).collect();
        let rpm = speed_mps
            .iter()
            .enumerate()
            .map(|(i, &v)| v / WHEEL_RADIUS * RATIOS[i / 120] * 60.0 / TAU)
            .collect();
        Recording {
            throttle: vec![0.6; n],
            brake: vec![0.0; n],
            clutch: vec![0.0; n],
            steer_deg: vec![0.0; n],
            speed_mps,
            rpm,
            gear: (0..n / 3).map(|i| 1 + (i / 40) as i8).collect(),
            lateral_raw: vec![0.0; n / 3],
            longitudinal_raw: vec![0.0; n / 3],
        }
    }

    #[test]
    fn recovers_ratios_despite_shift_transients_and_outliers() {
        let mut run = drive();
        run.throttle[600..].fill(1.0);
        run.rpm[119..123].fill(8500.0);
        for rpm in &mut run.rpm[30..42] {
            *rpm *= 1.15;
        }
        for (actual, expected) in estimate(&run).unwrap().into_iter().zip(RATIOS) {
            assert!((actual - expected).abs() < 1e-9);
        }
    }

    #[test]
    fn refuses_missing_stalled_turning_or_misaligned_data() {
        for variant in 0..7 {
            let mut run = drive();
            match variant {
                0 => run.gear[200..].fill(0),
                1 => run.clutch[..120].fill(0.50),
                2 => run.brake[..120].fill(0.12),
                3 => run.steer_deg[..120].fill(35.0),
                4 => run.speed_mps[..120].fill(24.0),
                5 => run.throttle[..120].fill(0.0),
                _ => run.rpm.truncate(1),
            }
            assert!(estimate(&run).is_err());
        }
    }

    #[test]
    fn rejects_inconsistent_or_non_descending_gearing() {
        let mut run = drive();
        for rpm in &mut run.rpm[600..660] {
            *rpm *= 1.3;
        }
        assert!(estimate(&run).unwrap_err().contains("unstable"));
        for rpm in &mut run.rpm[660..] {
            *rpm *= 1.3;
        }
        assert!(estimate(&run).unwrap_err().contains("decrease"));
    }
}
