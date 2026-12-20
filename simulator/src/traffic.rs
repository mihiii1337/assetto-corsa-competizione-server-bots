//! Traffic checks for a locally straight lane. All distances are in metres.

use crate::contact::{resolve, Body};
use crate::dynamics::{Controls, Vehicle, HZ};

// The car enters the lane before it reaches the merge point. Include the
// nose at the merge and allow 0.75 m on each side of the 2 m wide car.
const APPROACH: f64 = 18.0;
const AHEAD: f64 = 3.0;
const HALF_WIDTH: f64 = 1.75;
const RESERVE_S: f64 = 1.0;
const ACCEL_MPS2: f64 = 5.0;

/// Observations come from another controller. They have no local slot
/// or contact response. Reject the entire set before any car moves.
pub(crate) fn validate_observations(traffic: &[Body]) -> Result<(), String> {
    if traffic.len() > crate::field::MAX_CARS
        || traffic.iter().any(|b| {
            !b.valid()
                || b.half_length > 2.4
                || b.half_width > 1.
                || b.velocity[0].hypot(b.velocity[1]) > 150.
                || b.yaw_rate.abs() > 20.
                // Allow for 100 ms of motion after the initial sample.
                || b.center.iter().any(|v| v.abs() > 1_000_015.)
                || b.yaw.abs() > 1_000_002.
        })
    {
        return Err("invalid external vehicle observations".into());
    }
    Ok(())
}

// On a very short approach the stopping distance can exceed the space
// available. Test the two possible passages with the actual gear and
// shift state. No input or position is written to the real car.
fn contact_on_approach(car: &Vehicle, other: Body, ticks: u32, brake: bool) -> bool {
    let mut probe = car.clone();
    let cmd = Controls {
        throttle: if brake { 0. } else { 1. },
        brake: if brake { 1. } else { 0. },
        steer: 0.,
    };
    for tick in 1..=ticks {
        probe.step(cmd);
        // Both bodies must be at the same tick. A rectangle over the
        // entire crossing would include space that the car has left.
        let t = f64::from(tick) / f64::from(HZ);
        let mut b = other;
        b.center[0] += b.velocity[0] * t;
        b.center[1] += b.velocity[1] * t;
        let state = probe.state();
        if (state.x_m - b.center[0]).abs() < 6.
            && (state.y_m - b.center[1]).abs() < 6.
            && !matches!(resolve(&mut probe.body(), &mut b), Ok(None))
        {
            return true;
        }
    }
    false
}

/// Return the distance to a crossing and the maximum approach speed.
/// Predict a short passage across a straight at constant velocity.
/// The driver must check the road ahead before using this prediction.
pub(crate) fn crossing(car: &Vehicle, own: Body, other: Body) -> Option<(f64, f64)> {
    const MARGIN: f64 = 0.75;
    const MAX_SLOPE: f64 = 0.25;
    let (sin, cos) = own.yaw.sin_cos();
    let [vx, vy] = other.velocity;
    let across = cos * vy - sin * vx;
    let along = cos * vx + sin * vy;
    let moving = across.abs() >= 1e-8
        && along.abs() <= MAX_SLOPE * across.abs()
        && other.yaw_rate.abs() <= 0.05;
    let slow =
        car.state().speed_mps < 3. && other.yaw_rate.abs() <= 1e-6 && (0.0..3.0).contains(&across);
    if !moving && !slow {
        return None;
    }
    let dx = other.center[0] - own.center[0];
    let dy = other.center[1] - own.center[1];
    let x = cos * dx + sin * dy;
    let y = cos * dy - sin * dx;
    let (a, b) = (other.yaw - own.yaw).sin_cos();
    let reach = own.half_width + other.half_length * a.abs() + other.half_width * b.abs();
    // Two cars can stop just short of the crossing. Only the car with
    // a stationary car on its left can pass at walking speed. Require
    // physical clearance outside the other car's nose.
    if slow && b.abs() <= MAX_SLOPE * a.abs() && y.abs() <= reach + MARGIN {
        // Use the centre-line intersection and the same margin here
        // and in motion. The centre of a diagonal car is offset.
        let distance = x - y * b / a;
        if (-6.0..=6.0).contains(&distance) {
            if a < 0. && y > reach + 0.01 && vx == 0. && vy == 0. {
                return Some((distance, 2.));
            }
            // Keep yielding as the two cars slow down. Do this only
            // if the driver can stop outside the other car's path.
            let stop = car.state().speed_mps.powi(2) / 20.;
            if a > 0. && y < -reach && distance * a > reach + stop + 0.01 {
                return Some((distance, 0.));
            }
        }
    }
    if !moving {
        return None;
    }
    let width = reach + MARGIN;
    let half = own.half_length + other.half_length * b.abs() + other.half_width * a.abs();
    let arrival = -y / across;
    let enter = (arrival - width / across.abs()).max(0.);
    let leave = arrival + width / across.abs();
    // Give traffic from the right an earlier response. Two identical
    // drivers must not slow down at the same time and block each other.
    let from_right = across > 0.;
    let horizon = if from_right { 3.25 } else { 2.5 };
    if leave <= 0. || enter > horizon {
        return None;
    }
    let start = x + along * enter;
    let end = x + along * leave;
    let near = start.min(end) - half;
    let far = start.max(end) + half + MARGIN;
    let speed = own.velocity[0] * cos + own.velocity[1] * sin;
    // A car can start behind us and reach the lane ahead of us.
    if speed * enter > far {
        return None;
    }
    // Use the body bounds without the extra margin for the last chance
    // to clear the crossing. Skip the probes if braking at 10 m/s²
    // can keep the car short of the crossing until the other car exits,
    // or if even an acceleration of 15 m/s² cannot clear the crossing.
    let entry = (arrival - (width - MARGIN) / across.abs()).max(0.);
    let exit = arrival + (width - MARGIN) / across.abs();
    // Measure the straight from the intersection of the centre lines.
    // The end of the swept body can be beyond that intersection.
    // Keep the sign after passage so the required endpoint stays fixed.
    let distance = x + along * arrival;
    let braking_time = exit.min(speed / 10.);
    // A crawling car can occupy the crossing for a long time. Use
    // the full clearance time for the speed limit. Bound each trial.
    let after = (leave.min(12.) * f64::from(HZ)).ceil() as u32;
    let no_lead = distance + 1e-6 >= speed * arrival;
    if near < 0. {
        // The rectangle for the entire interval can overlap the nose
        // while there is still room to stop beside a diagonal car.
        // Do not brake into a car that will pass behind us.
        let hits_at_speed = contact_on_approach(car, other, after, false);
        if hits_at_speed && (no_lead || !contact_on_approach(car, other, after, true)) {
            return Some((distance, 0.));
        }
        return (!hits_at_speed).then_some((distance, f64::INFINITY));
    }
    if near < braking_time * (speed - 0.5 * 10. * braking_time)
        && (speed + 0.5 * 15. * entry) * entry >= near
        && contact_on_approach(car, other, after, true)
    {
        if contact_on_approach(car, other, after, false) {
            // Both trials assume that the other car keeps its speed.
            // Neither gives a way through. Brake on equal or later
            // arrival. An earlier car can still clear the road if
            // the other driver brakes. Keep its usual following rule.
            if no_lead {
                return Some((distance, 0.));
            }
            return None;
        }
        // Keep the normal speed plan. Other cars and corners can still
        // reduce it. Do not request extra throttle to force a passage.
        return Some((distance, f64::INFINITY));
    }
    // Inside the margin there is still room to stop. Keep the brake
    // on until the other car leaves. Do not accelerate into its path.
    let reserve = if from_right { 0.35 } else { 0.15 };
    Some((distance, (near - MARGIN).max(0.) / (leave + reserve)))
}

/// Check the lane before starting from rest. Exclude the departing car from
/// `traffic`. Supply the lane heading in radians from +X and the time to
/// reach lane speed near `merge`. Invalid input prevents release.
///
/// Project moving traffic along its current velocity. Allow for acceleration
/// and one extra second of travel. For drift up to 2 mm/s outside the lane,
/// use the measured sweep only. This cannot predict a change of course
/// or a new departure from rest.
pub fn clear_to_merge(
    merge: [f64; 2],
    heading: f64,
    seconds: f64,
    traffic: impl IntoIterator<Item = Body>,
) -> bool {
    if !merge
        .into_iter()
        .chain([heading, seconds])
        .all(f64::is_finite)
        || seconds <= 0.0
    {
        return false;
    }
    let (s, c) = heading.sin_cos();
    let lane = |[x, y]: [f64; 2]| [c * x + s * y, c * y - s * x];
    let horizon = seconds + RESERVE_S;
    traffic.into_iter().all(|car| {
        if !car.valid() {
            return false;
        }
        let [x, y] = lane([car.center[0] - merge[0], car.center[1] - merge[1]]);
        let [vx, vy] = lane(car.velocity);
        let speed = vx.hypot(vy);
        // Project the rectangle onto both lane axes. If the car turns at its
        // current rate, a corner moves at most its arc length about the centre.
        let (sin, cos) = (car.yaw - heading).sin_cos();
        let radius = car.half_length.hypot(car.half_width);
        let arc = radius * car.yaw_rate.abs() * horizon;
        let length = car.half_length * cos.abs() + car.half_width * sin.abs();
        let width = car.half_length * sin.abs() + car.half_width * cos.abs();
        let side = HALF_WIDTH + (width + arc).min(radius);

        // Sweep the entire segment up to v*t + a*t²/2. A car at rest
        // occupies only its current position, including in adjacent boxes.
        // A parked car can report a drift of 1 mm/s. Keep its measured
        // sweep and rotation. Do not project a new departure from this
        // drift alone (90 m of extra travel over six seconds).
        // Preserve the acceleration allowance for traffic in the lane.
        let end_y = y + vy * horizon;
        let adjacent = (y > side && end_y > side) || (y < -side && end_y < -side);
        let extra = if speed > 0. && (!adjacent || speed > 0.002) {
            0.5 * ACCEL_MPS2 * horizon * horizon / speed
        } else {
            0.0
        };
        let (dx, dy) = (vx * (horizon + extra), vy * (horizon + extra));

        if ![x, y, dx, dy, radius, length, width]
            .into_iter()
            .all(f64::is_finite)
        {
            return false;
        }
        let reach = (length + arc).min(radius);

        // Clip to the same fraction of the segment on both axes. A crossing
        // between the two endpoints must also prevent release.
        let mut enter = 0.0_f64;
        let mut leave = 1.0_f64;
        for (p, delta, low, high) in [
            (x, dx, -APPROACH - reach, AHEAD + reach),
            (y, dy, -side, side),
        ] {
            if delta == 0.0 {
                if p < low || p > high {
                    return true;
                }
            } else {
                let a = (low - p) / delta;
                let b = (high - p) / delta;
                enter = enter.max(a.min(b));
                leave = leave.min(a.max(b));
            }
        }
        enter > leave
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    fn car(x: f64, y: f64, vx: f64, vy: f64) -> Body {
        Body {
            center: [x, y],
            velocity: [vx, vy],
            ..Vehicle::default().body()
        }
    }

    fn clear<const N: usize>(traffic: [Body; N]) -> bool {
        clear_to_merge([0.0; 2], 0.0, 4.0, traffic)
    }

    #[test]
    fn allows_departing_traffic_and_parked_neighbours() {
        assert!(clear([]));
        let passed = car(6.0, 0.0, 12.0, 0.0);
        let parked = car(-12.0, 4.5, 0.0, 0.0);
        assert!(clear([passed, parked, car(-12.0, -4.5, 0.0, 0.0)]));
        assert!(!clear([passed, parked, car(-15.0, 0.0, 0.0, 0.0)]));
        assert!(!clear([car(6.0, 0.0, -12.0, 0.0)]));
    }

    #[test]
    fn keep_the_measured_sweep_for_a_parked_car() {
        assert!(clear([car(-12., 5., 0., -0.001)]));
        assert!(!clear([car(-12., 2.754, 0., -0.001)]));
        assert!(!clear([car(-12., 5., 0., -0.003)]));
        assert!(!clear([car(-40., 0., 0.001, 0.)]));
        // Drift can reach the lane before the start of the reservation.
        for sign in [-1., 1.] {
            assert!(!clear([car(-22., sign * 2.751, 0.001, -sign * 0.0004)]));
            assert!(clear([car(-22., sign * 2.753, 0.001, -sign * 0.0004)]));
        }
    }

    #[test]
    fn allow_for_acceleration_when_a_corner_extends_into_the_lane() {
        let yaw = -0.2_f64;
        let mut angled = car(-22., 3., 0.001 * yaw.cos(), 0.001 * yaw.sin());
        angled.yaw = yaw;
        assert!(!clear([angled]));
        angled.yaw = 0.;
        angled.yaw_rate = -0.04;
        assert!(!clear([angled]));
    }

    #[test]
    fn allows_for_acceleration_and_a_late_merge() {
        // At 5 m/s with 5 m/s² the car covers 60 m in 4 s or 87.5 m
        // in 5 s. Its nose can reach the approach during the reserve.
        let rear = car(-100.0, 0.0, 5.0, 0.0);
        assert!(!clear([rear]));
        assert!(clear_to_merge([0.0; 2], 0.0, 3.0, [rear]));
        assert!(clear([car(-110.0, 0.0, 5.0, 0.0)]));
    }

    #[test]
    fn checks_crossings_between_endpoints_on_both_axes() {
        let mut crossing = car(-12.0, 10.0, 0.0, -8.0);
        crossing.yaw = -FRAC_PI_2;
        assert!(!clear([crossing]));
        // The diagonal crosses the lane only after passing the merge.
        assert!(clear([car(-24.0, 10.0, 10.0, -2.0)]));
    }

    #[test]
    fn accounts_for_the_orientation_and_turn_of_a_nearby_car() {
        let mut nearby = car(0.0, 3.9, 0.0, 0.0);
        assert!(clear([nearby]));
        nearby.yaw = FRAC_PI_2;
        assert!(!clear([nearby]));
        nearby.yaw = 0.0;
        nearby.yaw_rate = -0.5;
        assert!(!clear([nearby]));
    }

    #[test]
    fn uses_the_lane_frame_for_position_velocity_and_yaw() {
        let merge = [12.0, 40.0];
        let mut rear = car(12.0, -60.0, 0.0, 5.0);
        rear.yaw = FRAC_PI_2;
        assert!(!clear_to_merge(merge, FRAC_PI_2, 4.0, [rear]));
        rear.center[0] += 3.9;
        assert!(clear_to_merge(merge, FRAC_PI_2, 4.0, [rear]));
        rear.yaw = 0.0;
        assert!(!clear_to_merge(merge, FRAC_PI_2, 4.0, [rear]));
    }

    #[test]
    fn invalid_input_prevents_release() {
        assert!(!clear_to_merge([0.0; 2], 0.0, 0.0, []));
        assert!(!clear_to_merge([0.0; 2], f64::NAN, 4.0, []));
        assert!(!clear_to_merge([f64::INFINITY, 0.0], 0.0, 4.0, []));
        assert!(!clear([car(100.0, 0.0, f64::NAN, 0.0)]));
    }
}
