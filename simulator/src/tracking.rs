//! Closed-loop longitudinal experiment. The controller sees only the past
//! speeds of two paths. It cannot set the simulated position or velocity.
//! A small tracking error does not imply matching steering, controls or tires.

use crate::dynamics::{Controls, Vehicle, HZ};
use crate::trajectory::above_launch_threshold;
use std::fmt;

const WINDOW: usize = HZ as usize / 10;
const WINDOW_S: f64 = WINDOW as f64 / HZ as f64;
const MAX_STEP_M: f64 = 120.0 / HZ as f64;

#[derive(Debug)]
pub struct Tracking {
    pub duration_s: f64,
    pub reference_m: f64,
    pub simulated_m: f64,
    pub rms_mps: f64,
    pub peak_mps: f64,
}

impl fmt::Display for Tracking {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        writeln!(
            f,
            "Closed-loop speed following, {:.4} s at {HZ} Hz",
            self.duration_s
        )?;
        writeln!(
            f,
            "Reference 3D path {:.3} m, simulated straight line {:.3} m",
            self.reference_m, self.simulated_m
        )?;
        writeln!(
            f,
            "Trailing 0.1 s speed error, RMS {:.3} m/s, peak {:.3} m/s",
            self.rms_mps, self.peak_mps
        )?;
        write!(
            f,
            "Throttle and brake feedback only. No handling or input parity test."
        )
    }
}

/// Tick zero is the initial pose. The simulated car waits for a full window.
/// Reject traces averaging over 1 m/s of 3D travel in the first 0.1 s,
/// allowing for rounding. Slower rolling starts can pass this check.
/// Errors include every full window, with no time shift.
pub fn follow_speed(points: &[[f64; 3]]) -> Result<Tracking, String> {
    if points.len() <= WINDOW {
        return Err(format!(
            "need at least {} positions for a 0.1 s window",
            WINDOW + 1
        ));
    }
    if points.iter().flatten().any(|v| !v.is_finite()) {
        return Err("non-finite position in trajectory".into());
    }
    let mut car = Vehicle::default();
    let mut controls = Controls::default();
    let mut steps = [0.0; WINDOW];
    let mut positions = [0.0; WINDOW];
    let mut reference_m = 0.0;
    let mut sum_squares = 0.0;
    let mut peak_mps: f64 = 0.0;

    for (i, pair) in points.windows(2).enumerate() {
        let [x, y, z] = pair[0];
        let [nx, ny, nz] = pair[1];
        let step = (nx - x).hypot(ny - y).hypot(nz - z);
        let tick = i + 1;
        if step > MAX_STEP_M {
            return Err(format!(
                "position jump at tick {tick} exceeds {MAX_STEP_M} m"
            ));
        }
        reference_m += step;
        let slot = i % WINDOW;
        steps[slot] = step;

        // Advance with the last known command before observing the new tick.
        car.step(controls);
        let x_m = car.state().x_m;
        let old_x = positions[slot];
        positions[slot] = x_m;
        if tick < WINDOW {
            continue;
        }
        let target = steps.iter().sum::<f64>() / WINDOW_S;
        if tick == WINDOW && above_launch_threshold(target) {
            return Err("moving launch, first 0.1 s averages over 1 m/s".into());
        }
        let actual = (x_m - old_x) / WINDOW_S;
        let error = target - actual;
        sum_squares += error * error;
        peak_mps = peak_mps.max(error.abs());

        // Proportional feedback. Brake authority is higher than drive torque.
        controls.throttle = (0.9 * error).clamp(0.0, 1.0);
        controls.brake = (-0.55 * error).clamp(0.0, 1.0);
    }
    Ok(Tracking {
        duration_s: (points.len() - 1) as f64 / f64::from(HZ),
        reference_m,
        simulated_m: car.state().x_m,
        rms_mps: (sum_squares / (points.len() - WINDOW) as f64).sqrt(),
        peak_mps,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn at_rest_for_one_window() {
        let result = follow_speed(&[[8.0, 7.0, 6.0]; WINDOW + 1]).unwrap();
        assert_eq!(result.duration_s, 0.1);
        assert_eq!(result.reference_m, 0.0);
        assert_eq!(result.simulated_m, 0.0);
        assert_eq!(result.peak_mps, 0.0);
        assert_eq!(result.rms_mps, 0.0);
    }

    #[test]
    fn launch_cruise_and_stop_along_a_3d_line() {
        // 2 m/s^2 to 4 m/s, cruise for 3 s, brake at 2 m/s^2 and wait.
        let mut points = vec![[0.0; 3]];
        let mut path = 0.0;
        for tick in 1..=10 * HZ {
            let t = (f64::from(tick) - 0.5) / f64::from(HZ);
            let v = (2.0 * t).min(2.0 * (7.0 - t)).clamp(0.0, 4.0);
            path += v / f64::from(HZ);
            points.push([0.0, 0.6 * path, 0.8 * path]);
        }
        let result = follow_speed(&points).unwrap();
        assert!((result.reference_m - 20.0).abs() < 1e-8);
        assert!((result.simulated_m - 20.0).abs() < 1.0);
        assert!(result.rms_mps < 0.3 && result.peak_mps < 0.5);
    }

    #[test]
    fn implausibly_fast_acceleration_exposes_vehicle_limits() {
        let mut points = vec![[0.0; 3]; WINDOW + 1];
        points.extend((1..=HZ).map(|i| [f64::from(i) * 0.2, 0.0, 0.0]));
        let result = follow_speed(&points).unwrap();
        assert!(result.simulated_m > 1.0 && result.simulated_m < 10.0);
        assert!(result.peak_mps > 70.0 && result.rms_mps > 60.0);
    }

    #[test]
    fn rejects_short_nonfinite_jumping_and_moving_starts() {
        assert!(follow_speed(&[[0.0; 3]; WINDOW]).is_err());
        let mut points = [[0.0; 3]; WINDOW + 1];
        points[WINDOW][1] = f64::NAN;
        assert!(follow_speed(&points).is_err());
        points[WINDOW][1] = 2.0;
        assert!(follow_speed(&points).unwrap_err().contains("jump"));
        let moving: Vec<_> = (0..=WINDOW).map(|i| [0.01 * i as f64, 0.0, 0.0]).collect();
        assert!(follow_speed(&moving).unwrap_err().contains("moving launch"));
    }
}
