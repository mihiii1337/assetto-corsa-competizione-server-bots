//! Independent, offline path-following controller. Geometry is known in
//! advance. Speed feedback sees the trace only through the current tick.
//! This experiment does not run or reproduce the game's driver AI.

use crate::dynamics::{Controls, State, Vehicle, HZ, MAX_STEER_RAD};
use crate::trajectory::above_launch_threshold;
use std::fmt;

const WINDOW: usize = HZ as usize / 10;
const WINDOW_S: f64 = WINDOW as f64 / HZ as f64;

#[derive(Clone, Copy, Default)]
pub(crate) struct Point {
    pub(crate) x: f64,
    pub(crate) y: f64,
    pub(crate) s: f64, // horizontal distance along the reference
}

fn normalize(points: &[[f64; 3]]) -> Result<(Vec<Point>, f64), String> {
    if points.len() <= WINDOW || points.iter().flatten().any(|v| !v.is_finite()) {
        return Err("expected at least 0.1 s of finite positions".into());
    }
    let [x0, _, z0] = points[0];
    // A metre of displacement gives a more robust heading than one tick
    // when the initial frames have small position fluctuations at rest.
    let &[x1, _, z1] = points
        .iter()
        .find(|[x, _, z]| (x - x0).hypot(z - z0) >= 1.0)
        .ok_or("need at least 1 m of horizontal displacement for heading")?;
    let heading = (z1 - z0).atan2(x1 - x0);
    let (sin, cos) = heading.sin_cos();
    let mut path = Vec::with_capacity(points.len());
    path.push(Point::default());
    let mut s = 0.0;
    for (i, pair) in points.windows(2).enumerate() {
        let [x, y, z] = pair[1];
        let step = (x - pair[0][0]).hypot(z - pair[0][2]);
        if step.hypot(y - pair[0][1]) > 120.0 / f64::from(HZ) {
            return Err(format!("position jump at tick {}", i + 1));
        }
        s += step;
        if i + 1 == WINDOW && above_launch_threshold(s / WINDOW_S) {
            return Err("moving launch, first 0.1 s averages over 1 m/s horizontally".into());
        }
        path.push(Point {
            x: cos * (x - x0) + sin * (z - z0),
            y: cos * (z - z0) - sin * (x - x0),
            s,
        });
    }
    Ok((path, heading))
}

/// Project locally to avoid jumping to another branch at a crossing.
pub(crate) fn project(path: &[Point], state: State, previous: f64) -> (f64, f64) {
    project_near(path, state, previous, 0.5)
}

pub(crate) fn project_near(path: &[Point], state: State, previous: f64, radius: f64) -> (f64, f64) {
    let start = path
        .partition_point(|p| p.s < previous - radius)
        .saturating_sub(1);
    let mut nearest = (previous, f64::INFINITY);
    for pair in path[start..].windows(2) {
        let (a, b) = (pair[0], pair[1]);
        if a.s > previous + radius {
            break;
        }
        let (dx, dy) = (b.x - a.x, b.y - a.y);
        let (x, y) = (state.x_m - a.x, state.y_m - a.y);
        let t = ((x * dx + y * dy) / (dx * dx + dy * dy).max(f64::MIN_POSITIVE)).clamp(0.0, 1.0);
        let distance = (x - t * dx).hypot(y - t * dy);
        if distance < nearest.1 {
            nearest = (a.s + t * (b.s - a.s), distance);
        }
    }
    nearest
}

/// Pure pursuit. Extend the final segment as a tangent so steering remains
/// defined when less than one lookahead distance remains.
/// The circuit driver blends in a shorter preview and more slip
/// compensation at speed. Trace following keeps its original settings.
pub(crate) fn steering(path: &[Point], state: State, progress: f64, blend: f64) -> f64 {
    // Look farther ahead at speed. A short preview can keep the wheel
    // at full lock when the front tires saturate on corner exit.
    let target = progress + 3.0 + (0.65 - 0.10 * blend) * state.speed_mps;
    steer_towards(path, state, target, blend, 0.)
}

// In a tight turn the centre can run wide while the car points at
// the preview point. Also steer towards the current point on the
// measured lane. Use the car axes so a change of segment cannot
// reverse the correction at a vertex.
fn exit_offset(path: &[Point], i: usize, progress: f64, state: State) -> f64 {
    let speed = state.speed_mps;
    let weight = ((speed - 8.) / 6.).clamp(0., 1.) * ((25. - speed) / 5.).clamp(0., 1.);
    if weight == 0. {
        return 0.;
    }
    let (a, b) = (path[i], path[i + 1]);
    let t = ((progress - a.s) / (b.s - a.s)).clamp(0., 1.);
    let x = a.x + t * (b.x - a.x) - state.x_m;
    let y = a.y + t * (b.y - a.y) - state.y_m;
    let (sin, cos) = state.yaw_rad.sin_cos();
    let lateral = y * cos - x * sin;
    // Reduce corrections for small errors. Limit the displacement
    // of the steering target to 0.25 m.
    let relative = (lateral / 0.25).clamp(-1., 1.);
    weight * 0.25 * relative * relative.abs()
}

/// A tight exit can slow the car below pit speed again. Use distance
/// from the limit marker to keep the short preview through the turn.
pub(crate) fn exit_steering(
    path: &[Point],
    car: &Vehicle,
    i: usize,
    progress: f64,
    limit_end: f64,
    yield_m: f64,
) -> f64 {
    let state = car.state();
    // At 50 km/h the long preview is about 12 m. Start two previews
    // before the marker. Keep the long preview for the first 18 m
    // that Route::measured_exit reserves for the turn out of the box.
    let start = (limit_end - 24.).max(18.);
    let blend = ((progress - start) / 12.).clamp(0., 1.);
    // Increase the preview from 0.25 s to 0.55 s between 40 and 60 m/s.
    let slow = ((60. - state.speed_mps) / 20.).clamp(0., 1.);
    let preview = 0.65 - (0.10 + 0.30 * slow) * blend;
    let target = progress + 3. + preview * state.speed_mps;
    // At speed, the car can move sideways while it turns. Allow for part
    // of that movement. The lateral speed can change during the preview.
    // Limit the drift allowance to 0.5 m.
    let weight = ((state.speed_mps - 20.) / 10.).clamp(0., 1.);
    let drift = (0.6 * car.lateral_speed_mps() * preview * weight).clamp(-0.5, 0.5);
    // A recorded route can use a constructed merge after the yield
    // point. Remove the correction before that section.
    let fade = ((yield_m - progress) / 12.).clamp(0., 1.);
    let offset = if blend > 0. && fade > 0. {
        fade * exit_offset(path, i, progress, state)
    } else {
        0.
    };
    steer_towards(path, state, target, blend, blend * (offset - drift))
}

/// In formation the next turn can start before the car leaves the
/// previous turn. Use the shorter preview only below the formation cap.
pub(crate) fn formation_steering(
    path: &[Point],
    state: State,
    progress: f64,
    offset_m: f64,
) -> f64 {
    steer_towards(
        path,
        state,
        progress + 2.5 + 0.30 * state.speed_mps,
        1.0,
        offset_m,
    )
}

fn steer_towards(path: &[Point], state: State, target: f64, blend: f64, offset_m: f64) -> f64 {
    let j = path.partition_point(|p| p.s < target).min(path.len() - 1);
    let (a, b) = (path[j - 1], path[j]);
    let t = (target - a.s) / (b.s - a.s);
    let x = a.x + t * (b.x - a.x) - state.x_m;
    let y = a.y + t * (b.y - a.y) - state.y_m;
    let (sin, cos) = state.yaw_rad.sin_cos();
    let curvature = 2.0 * (y * cos - x * sin + offset_m) / (x * x + y * y).max(0.01);
    // Generic 2.8 m wheelbase and 0.45 rad maximum steering angle.
    // A purely geometric steering demand understeers at speed. Compensate for
    // slip using a bounded gain. The model still limits the tire forces.
    let gain = (1.0 + (0.0009 + 0.0002 * blend) * state.speed_mps.powi(2)).min(5.0);
    (gain * (2.8 * curvature).atan() / MAX_STEER_RAD).clamp(-1.0, 1.0)
}

#[derive(Debug, Default)]
pub struct Error {
    sum_squared: f64,
    pub peak: f64,
    samples: usize,
}

impl Error {
    fn add(&mut self, e: f64) {
        self.sum_squared += e * e;
        self.peak = self.peak.max(e.abs());
        self.samples += 1;
    }
    pub fn rms(&self) -> f64 {
        (self.sum_squared / self.samples.max(1) as f64).sqrt()
    }
}

#[derive(Debug, Default)]
pub struct Guidance {
    pub duration_s: f64,
    pub length_m: f64,
    pub progress_m: f64,
    pub travel_m: f64,
    pub position: Error,
    /// Distance to finite local segments, including overshoot past an endpoint.
    pub cross_track: Error,
    pub speed: Error,
}

impl fmt::Display for Guidance {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        writeln!(
            f,
            "Offline path following, {:.4} s at {HZ} Hz",
            self.duration_s
        )?;
        writeln!(
            f,
            "Horizontal progress {:.3} / {:.3} m, simulated travel {:.3} m",
            self.progress_m, self.length_m, self.travel_m
        )?;
        writeln!(
            f,
            "Time-matched position error, RMS {:.3} m, peak {:.3} m",
            self.position.rms(),
            self.position.peak
        )?;
        writeln!(
            f,
            "Distance to local path, RMS {:.3} m, peak {:.3} m",
            self.cross_track.rms(),
            self.cross_track.peak
        )?;
        writeln!(
            f,
            "Trailing 0.1 s horizontal speed error, RMS {:.3} m/s, peak {:.3} m/s",
            self.speed.rms(),
            self.speed.peak
        )?;
        write!(
            f,
            "Independent controller using known geometry and observed speeds. No game AI."
        )
    }
}

/// Normalize ground coordinates [x, z] once. The car starts at rest at the
/// origin and receives only pedal and steering commands after each tick.
/// The reference can roll up to 1 m/s on average over the first 0.1 s of
/// horizontal travel, allowing for rounding.
pub fn follow_path(points: &[[f64; 3]]) -> Result<Guidance, String> {
    simulate_path(points).map(|(report, _)| report)
}

/// Return one simulated [x, z] point per tick in the reference coordinate
/// system, including the initial pose. Transform for reporting only.
pub fn simulate_path(points: &[[f64; 3]]) -> Result<(Guidance, Vec<[f64; 2]>), String> {
    let (trace, heading) = normalize(points)?;
    let (sin, cos) = heading.sin_cos();
    let [x0, _, z0] = points[0];
    let mut samples = Vec::with_capacity(trace.len());
    samples.push([x0, z0]);
    let mut path = trace.clone();
    path.dedup_by(|a, b| a.s == b.s);
    let mut result = Guidance {
        duration_s: (trace.len() - 1) as f64 / f64::from(HZ),
        length_m: trace[trace.len() - 1].s,
        ..Guidance::default()
    };
    let mut car = Vehicle::default();
    let mut controls = Controls::default();
    let mut travel = [0.0; WINDOW];
    for tick in 1..trace.len() {
        let old = car.state();
        car.step(controls);
        let state = car.state();
        samples.push([
            x0 + cos * state.x_m - sin * state.y_m,
            z0 + sin * state.x_m + cos * state.y_m,
        ]);
        let (s, distance) = project(&path, state, result.progress_m);
        result.progress_m = s;
        result.travel_m += (state.x_m - old.x_m).hypot(state.y_m - old.y_m);
        let reference = trace[tick];
        result
            .position
            .add((state.x_m - reference.x).hypot(state.y_m - reference.y));
        result.cross_track.add(distance);
        controls.steer = steering(&path, state, s, 0.0);
        let slot = tick % WINDOW;
        if tick >= WINDOW {
            let target = (reference.s - trace[tick - WINDOW].s) / WINDOW_S;
            let actual = (result.travel_m - travel[slot]) / WINDOW_S;
            let error = target - actual;
            result.speed.add(error);
            // Offset persistent speed lag using the current along-track error.
            // Bound the correction to +/-1 m/s when a target is unreachable.
            let command = error + (2.0 * (reference.s - s)).clamp(-1.0, 1.0);
            controls.throttle = (0.9 * command).clamp(0.0, 1.0);
            controls.brake = (-0.55 * command).clamp(0.0, 1.0);
        }
        travel[slot] = result.travel_m;
    }
    Ok((result, samples))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn correct_the_side_error_in_car_axes_only_at_exit_speeds() {
        let path = [
            Point {
                x: 4.,
                y: 0.,
                s: 0.,
            },
            Point {
                x: 4.,
                y: 5.,
                s: 5.,
            },
            Point {
                x: 7.,
                y: 9.,
                s: 10.,
            },
        ];
        let offset = |speed_mps, x_m, i| {
            let state = State {
                x_m,
                y_m: 5.,
                speed_mps,
                yaw_rad: std::f64::consts::FRAC_PI_2,
                ..State::default()
            };
            exit_offset(&path, i, 5., state)
        };
        for i in [0, 1] {
            assert_eq!(offset(8., 5., i), 0.);
            assert_eq!(offset(25., 5., i), 0.);
            assert_eq!(offset(11., 5., i), 0.125);
            assert_eq!(offset(22.5, 3., i), -0.125);
            assert_eq!(offset(14., 5., i), 0.25);
            assert_eq!(offset(20., 3., i), -0.25);
            assert_eq!(offset(17., 4., i), 0.);
            assert_eq!(offset(17., 4.125, i), 0.0625);
        }
    }

    #[test]
    fn increase_the_correction_before_the_marker_and_fade_before_yield() {
        let path = [
            Point::default(),
            Point {
                x: 100.,
                y: 0.,
                s: 100.,
            },
        ];
        let mut car = Vehicle::default();
        let mut body = car.body();
        body.velocity = [16., 0.];
        car.apply_body(body);
        for s in [19., 20., 26., 32., 44., 50., 56., 60.] {
            car.place(s, 0.25, 0.);
            let command = exit_steering(&path, &car, 0, s, 44., 56.);
            let blend = ((s - 20.) / 12.).clamp(0., 1.);
            let target = s + 3. + (0.65 - 0.40 * blend) * 16.;
            let extra = match s as u32 {
                26 | 50 => -0.125,
                32 | 44 => -0.25,
                _ => 0.,
            };
            let expected = steer_towards(&path, car.state(), target, blend, extra);
            assert!((command - expected).abs() < 1e-12, "at {s} m");
        }
    }

    #[test]
    fn shorten_the_preview_before_the_marker_only_after_the_box_departure() {
        let path = [
            Point::default(),
            Point {
                x: 100.,
                y: 0.,
                s: 100.,
            },
        ];
        let mut car = Vehicle::rolling(13., 2).unwrap();
        // A nearby marker must not change the turn out of the box.
        for (marker, start) in [(20., 18.), (42., 18.), (72., 48.)] {
            car.place(start, 0.25, 0.);
            let command = exit_steering(&path, &car, 0, start, marker, 90.);
            assert_eq!(command, steering(&path, car.state(), start, 0.));
            car.place(start + 6., 0.25, 0.);
            let halfway = exit_steering(&path, &car, 0, start + 6., marker, 90.);
            assert!(halfway < command);
            car.place(start + 12., 0.25, 0.);
            assert!(exit_steering(&path, &car, 0, start + 12., marker, 90.) < halfway);
        }
    }

    fn sample(path: impl Fn(f64) -> [f64; 3]) -> Vec<[f64; 3]> {
        (0..=10 * HZ)
            .map(|i| {
                let t = (f64::from(i) / f64::from(HZ) - 1.0).max(0.0);
                let s = if t < 4.0 {
                    t * t
                } else {
                    16.0 + 8.0 * (t - 4.0)
                };
                path(s)
            })
            .collect()
    }

    #[test]
    fn translated_rotated_straight_ignores_height() {
        let points = sample(|s| [45.0, 0.2 * s, 5.0 - s]);
        let result = follow_path(&points).unwrap();
        assert!((result.length_m - 56.0).abs() < 1e-7);
        assert!(result.cross_track.peak < 1e-8);
        assert!(result.position.rms() > 0.01 && result.position.peak < 0.5);
        assert!(result.speed.rms() < 0.4);
    }

    #[test]
    fn follows_gentle_arc_in_both_directions() {
        for radius in [35.0, -35.0] {
            let points = sample(|s| {
                [
                    radius * (s / radius).sin(),
                    0.0,
                    radius * (1.0 - (s / radius).cos()),
                ]
            });
            let result = follow_path(&points).unwrap();
            assert!(result.progress_m > 54.0);
            assert!(result.cross_track.peak < 0.5);
            assert!(result.position.peak < 2.0);
        }
    }

    #[test]
    fn rejects_undefined_heading_and_discontinuity() {
        assert!(follow_path(&[[0.0; 3]; WINDOW + 1]).is_err());
        let mut points = sample(|s| [s, 0.0, 0.0]);
        points[20][1] = 5.0;
        assert!(follow_path(&points).is_err());
    }
}
