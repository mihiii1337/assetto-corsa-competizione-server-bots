//! Estimate horizontal accelerations from overlapping position windows.
//! The estimates include impacts and position jumps. They describe recorded
//! motion and cannot establish tyre grip or the driver's control inputs.
use server_bots_sim::{dynamics::HZ, trajectory};
use std::{collections::BTreeMap, env, fs};

const STEPS: usize = HZ as usize * 150 / 1000;
const DT: f64 = STEPS as f64 / HZ as f64;
const SAMPLES: usize = 2 * STEPS + 1;
const WIDTH: u32 = 5;

#[derive(Default)]
struct Bin {
    longitudinal: Vec<f64>,
    lateral: Vec<f64>,
    total: Vec<f64>,
}

fn bins(points: &[[f64; 3]]) -> Result<BTreeMap<u32, Bin>, String> {
    if points.len() < SAMPLES {
        return Err(format!(
            "need at least {SAMPLES} positions for two 150 ms windows"
        ));
    }
    let mut result = BTreeMap::<u32, Bin>::new();
    for (start, window) in points.windows(SAMPLES).enumerate() {
        let [x0, _, z0] = window[0];
        let [x1, _, z1] = window[STEPS];
        let [x2, _, z2] = window[2 * STEPS];
        let before = [(x1 - x0) / DT, (z1 - z0) / DT];
        let after = [(x2 - x1) / DT, (z2 - z1) / DT];
        let vx = 0.5 * (before[0] + after[0]);
        let vz = 0.5 * (before[1] + after[1]);
        let speed = vx.hypot(vz);
        let ax = (after[0] - before[0]) / DT;
        let az = (after[1] - before[1]) / DT;
        let total = ax.hypot(az);
        if !total.is_finite() || speed > f64::from(u32::MAX - WIDTH) || !speed.is_finite() {
            return Err(format!("unrepresentable motion at tick {}", start + STEPS));
        }
        // Keep exact bin boundaries stable after translating world coordinates.
        let lower = (speed + 1e-7) as u32 / WIDTH * WIDTH;
        if lower < 10 {
            continue;
        }
        let (hx, hz) = (vx / speed, vz / speed);
        let bin = result.entry(lower).or_default();
        bin.longitudinal.push(ax * hx + az * hz);
        bin.lateral.push((az * hx - ax * hz).abs());
        bin.total.push(total);
    }
    Ok(result)
}

fn percentile(sorted: &[f64], percent: usize) -> f64 {
    sorted[(percent * sorted.len()).div_ceil(100) - 1]
}

// Independent estimate from centered differences over +/-100 ms. Use the
// same assumed mass (kg), air density (kg/m³) and areas (m²) as the dry GT.
// This estimates combined tire demand for the assumed downforce. It cannot
// separate friction and downforce from positions alone. Road banking, wind,
// vertical load changes and contact forces are unmodeled.
fn effective_grip(points: &[[f64; 3]]) -> Result<Option<(usize, f64)>, String> {
    const OFFSET: usize = HZ as usize / 10;
    const H: f64 = OFFSET as f64 / HZ as f64;
    const G: f64 = 9.81;
    const AIR_PER_MASS: f64 = 0.5 * 1.225 / 1390.0;
    const DRAG_AREA: f64 = 1.0;
    const DOWNFORCE_AREA: f64 = 3.5;
    const ROLLING: f64 = 0.014;

    let mut demand = Vec::new();
    for (start, window) in points.windows(2 * OFFSET + 1).enumerate() {
        let [x0, y0, z0] = window[0];
        let [x1, _, z1] = window[OFFSET];
        let [x2, y2, z2] = window[2 * OFFSET];
        let vx = (x2 - x0) / (2.0 * H);
        let vz = (z2 - z0) / (2.0 * H);
        let speed = vx.hypot(vz);
        if speed < 10.0 {
            continue;
        }
        let ax = (x2 - 2.0 * x1 + x0) / (H * H);
        let az = (z2 - 2.0 * z1 + z0) / (H * H);
        let lateral = (vx * az - vz * ax).abs() / speed;
        // Positive y denotes climbing. Add the signed small-angle grade
        // and road loads to the observed longitudinal acceleration.
        let grade = (y2 - y0) / (2.0 * H * speed);
        let aero = AIR_PER_MASS * speed * speed;
        let longitudinal = (vx * ax + vz * az) / speed + ROLLING * G + aero * DRAG_AREA + G * grade;
        let mu = lateral.hypot(longitudinal) / (G + aero * DOWNFORCE_AREA);
        if !mu.is_finite() {
            return Err(format!(
                "unrepresentable grip demand at tick {}",
                start + OFFSET
            ));
        }
        demand.push(mu);
    }
    if demand.is_empty() {
        return Ok(None);
    }
    // Reproduce the lower p99 order statistic from the calibration run,
    // independently of the nearest-rank convention for the 150 ms bins.
    let n = demand.len();
    let index = 99 * (n - 1) / 100;
    let value = *demand.select_nth_unstable_by(index, f64::total_cmp).1;
    Ok(Some((n, value)))
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<_> = env::args_os().collect();
    let [_, file] = args.as_slice() else {
        return Err("usage: cargo run --example envelope -- <positions.csv>".into());
    };
    let points = trajectory::positions(&fs::read_to_string(file)?)?;
    let groups = bins(&points)?;
    let grip = effective_grip(&points)?;
    println!("Horizontal acceleration (m/s²), nearest-rank percentiles at {HZ} Hz.");
    println!(
        "Overlapping samples from adjacent 150 ms mean velocities. Includes impacts and jumps."
    );
    println!("m/s     | windows | long p01 | abs lat p95 | abs lat p99 | total p95 | total p99");
    if groups.is_empty() {
        println!("No windows at or above 10 m/s.");
    }
    for (low, mut bin) in groups {
        for values in [&mut bin.longitudinal, &mut bin.lateral, &mut bin.total] {
            values.sort_unstable_by(f64::total_cmp);
        }
        println!(
            "[{low:2},{:2}) | {:7} | {:8.3} | {:11.3} | {:11.3} | {:9.3} | {:9.3}",
            low + WIDTH,
            bin.total.len(),
            percentile(&bin.longitudinal, 1),
            percentile(&bin.lateral, 95),
            percentile(&bin.lateral, 99),
            percentile(&bin.total, 95),
            percentile(&bin.total, 99),
        );
    }
    println!(
        "Combined grip demand, centered +/-100 ms differences, assumed 3.5 m² downforce area."
    );
    match grip {
        Some((n, value)) => println!("Lower p99 {value:.8} from {n} windows at or above 10 m/s."),
        None => println!("No windows at or above 10 m/s."),
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn trace(f: impl Fn(f64) -> [f64; 3]) -> Vec<[f64; 3]> {
        (0..=HZ).map(|i| f(f64::from(i) / f64::from(HZ))).collect()
    }

    #[test]
    fn steady_speed_uses_grade_and_aero_in_grip_estimate() {
        for grade in [-0.04, 0.0, 0.04] {
            let points = trace(|t| [12.0 * t, grade * 20.0 * t, 16.0 * t]);
            let (count, value) = effective_grip(&points).unwrap().unwrap();
            assert_eq!(count, 321);
            // At 20 m/s the dynamic pressure is 245 Pa. All tire effort
            // balances the grade, rolling resistance and aerodynamic drag.
            let weight = 1390.0 * 9.81;
            let expected = ((grade + 0.014) * weight + 245.0).abs() / (weight + 245.0 * 3.5);
            assert!((value - expected).abs() < 1e-9);
        }
        let slow = trace(|t| [8.0 * t, 0.0, 0.0]);
        assert!(effective_grip(&slow).unwrap().is_none());
    }

    #[test]
    fn straight_braking_is_signed_and_ignores_height() {
        let points = trace(|t| [50.0, t * t * 30.0, 1000.0 - 14.0 * t + t * t]);
        let groups = bins(&points).unwrap();
        let b = &groups[&10];
        assert_eq!(b.total.len(), points.len() - 2 * STEPS);
        assert!(b.longitudinal.iter().all(|a| (a + 2.0).abs() < 1e-8));
        assert!(b.lateral.iter().all(|a| *a == 0.0));
        assert!(b.total.iter().all(|a| (a - 2.0).abs() < 1e-8));
    }

    #[test]
    fn circle_both_directions_matches_centripetal_acceleration() {
        for speed in [-17.5, 17.5] {
            let r = 25.0;
            let points = trace(|t| [r * (speed * t / r).cos(), 0.0, r * (speed * t / r).sin()]);
            let groups = bins(&points).unwrap();
            let b = &groups[&15];
            // Differencing mean velocities slightly smooths the theoretical value.
            assert!(b.longitudinal.iter().all(|a| a.abs() < 1e-8));
            assert!(b
                .lateral
                .iter()
                .all(|a| (a - speed * speed / r).abs() < 0.02));
            assert!(b
                .total
                .iter()
                .zip(&b.lateral)
                .all(|(a, b)| (a - b).abs() < 1e-8));
        }
    }

    #[test]
    fn complete_windows_and_nearest_ranks() {
        let points = trace(|t| [1000.0 + 10.0 * t, 0.0, 0.0]);
        assert!(bins(&points[..SAMPLES - 1]).is_err());
        let groups = bins(&points[..SAMPLES]).unwrap();
        assert_eq!(groups[&10].total.len(), 1);
        assert!(bins(&trace(|t| [9.99 * t, 0.0, 0.0])).unwrap().is_empty());
        let sorted: Vec<_> = (1..=100).map(f64::from).collect();
        for p in [1, 95, 99] {
            assert_eq!(percentile(&sorted, p), p as f64);
            assert_eq!(percentile(&sorted[..1], p), 1.0);
        }
    }
}
