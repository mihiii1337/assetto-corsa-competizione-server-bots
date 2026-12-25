//! Offline driver. The geometry has no time axis. Only the vehicle model
//! advances the car. The caller assigns a pit box or a rolling position.

use crate::contact::Body;
use crate::dynamics::{Controls, Vehicle, HZ};
use crate::formation::TARGET_KMH;
use crate::guidance::{exit_steering, project, project_near, steering, Point};
use crate::traffic::{clear_to_merge, crossing};
use std::sync::Arc;

const SPACING: f64 = 0.5;
const MAX_ROUTE_KM: u32 = 100;
// Four 30 km laps, the grid approach and the extra distance in the outside lane.
const MAX_LINE_KM: u32 = 125;
pub(crate) const BOX_SPEED: f64 = 5.5;
pub(crate) const YIELD_SPEED: f64 = 1.;
pub(crate) const LANE_SPEED: f64 = 16.5;
// Keep the straight target above the normal top speed. The corner and
// traffic plans still set the braking point.
pub(crate) const CRUISE: f64 = 80.0;
// Retain the larger stopping distance in the pit lane and behind traffic.
const DECEL: f64 = 7.0;
const CIRCUIT_DECEL: f64 = 9.0;
const CIRCUIT_LATERAL_MPS2: f64 = 12.;
const BRAKE_PREVIEW_M: f64 = 4.0;
pub(crate) const STOP_GAP_M: f64 = 6.0;
// A fast car gains a full stop gap in 0.6 s at the formation limit.
pub(crate) const FAST_PASS_MPS: f64 = STOP_GAP_M / 0.6;
pub(crate) const PARALLEL_CLEARANCE_M: f64 = 0.10;
// Include an outside car up to one metre beyond the next column.
pub(crate) const FORMATION_REACH_M: f64 = 2. * crate::formation::OFFSET_M + 1.;
const GAP_RESPONSE_S: f64 = 0.8;
const FOLLOW_TIME_S: f64 = 0.12;
pub(crate) const CROSSING_TIME_S: f64 = 1.5;
const EXIT_PREVIEW_S: f64 = 3.;

#[derive(Clone, Copy, PartialEq)]
pub(crate) struct RowPartner {
    pub index: usize,
    pub holds_speed: bool,
    pub missed_turn_rad: f64,
}

impl RowPartner {
    // Apply the correction to the brake check only. Keep the original
    // body for contact, steering and the other speed limits.
    fn enters_lane(
        self,
        other: Body,
        yaw: f64,
        offset: f64,
        margin: f64,
        along: f64,
        closing: f64,
    ) -> bool {
        let side = offset.signum();
        let turn = -side * self.missed_turn_rad;
        if turn <= 0. || yaw.cos() <= 0. || side * yaw.sin() >= 0. {
            return false;
        }
        let (sin, cos) = (yaw + self.missed_turn_rad).sin_cos();
        let width = other.half_length * sin.abs() + other.half_width * cos.abs();
        let approach = closing * turn.cos() + along * turn.sin();
        offset.abs() - width - margin < 2. * approach
    }
}

#[derive(Clone, Copy, Default, PartialEq)]
pub(crate) struct FormationPass {
    // Zero keeps the normal following distance on both sides.
    pub side: f64,
    // Only for a straight pass with the row partner behind us.
    pub parallel_side: f64,
    pub close_pass: bool,
    // The row partner approaches from the opposite side.
    pub outward_side: f64,
    pub parallel_partner: Option<ParallelPartner>,
    // A brake command can put the rear of the local car in the
    // path of the other car in its row.
    pub rear_guard: RearGuard,
}

#[derive(Clone, Copy, Default, PartialEq)]
pub(crate) enum RearGuard {
    #[default]
    None,
    Formation,
    Lane,
}

impl RearGuard {
    pub fn speed(self) -> f64 {
        match self {
            Self::Lane => LANE_SPEED,
            Self::None | Self::Formation => TARGET_KMH / 3.6,
        }
    }
}

#[derive(Clone, Copy, PartialEq)]
enum TrafficSource {
    Local,
    ObservedFormation {
        partner: Option<RowPartner>,
        estimate: f64,
        pass: FormationPass,
    },
    ObservedDrive,
    LaneChange,
}

// A parallel car can start to turn away between two reports. Use the
// same tail swing estimate as in outward_pass. At the circuit corner
// acceleration, the initial turn rate is acceleration divided by speed.
fn tail_swing(other: Body, speed: f64) -> f64 {
    let radius_sq = other.half_length.powi(2) + other.half_width.powi(2);
    CIRCUIT_LATERAL_MPS2 * radius_sq / (2. * speed.powi(2))
}

// The outside car can turn away before the next report. Its tail
// moves from the local centre (fraction 0) to the local nose (1).
pub(crate) fn close_pass_offset(other: Body, speed: f64, space: f64, tail_fraction: f64) -> f64 {
    const BASE_M: f64 = 0.08;
    const MAX_EXTRA_M: f64 = PARALLEL_CLEARANCE_M - BASE_M;
    // At very small gaps the extra steering can keep the local nose
    // beside the outside tail for longer. Increase the allowance
    // smoothly from zero to its maximum over the first 20 mm.
    let t = (space / MAX_EXTRA_M).clamp(0., 1.);
    let allowance = MAX_EXTRA_M * t * t * (3. - 2. * t);
    let missing = (tail_swing(other, speed) - space).max(0.);
    // The steering target is several metres ahead. The nose can
    // move only part of the requested distance during a short pass.
    // Increase the target while we coast. Remove the increase by the
    // point where the driver can accelerate. Keep the original target
    // for gaps up to 5 mm to limit the swing of our own tail.
    let coast = (1. - 2. * tail_fraction).clamp(0., 1.);
    let room = ((space - 0.005) / 0.005).clamp(0., 1.);
    let correction = missing.min(allowance);
    // Give the nose more room in the middle of the coast. Keep the
    // same target at both ends. The parabolic term adds at most 25
    // times the correction, when the tail is a quarter of the way past.
    // With more space, the extra input can put the rear corner in
    // the path of the row partner. Taper it from 20 to 40 mm.
    let tight = (2. - space / MAX_EXTRA_M).clamp(0., 1.);
    let pulse = 100. * coast * (1. - coast) * tight;
    BASE_M + correction * (1. + (pulse + 6. * coast) * room)
}

pub(crate) fn room_for_tail(other: Body, speed: f64, space: f64) -> bool {
    speed > 0. && space > tail_swing(other, speed) && space <= PARALLEL_CLEARANCE_M
}

#[derive(Clone, Copy, PartialEq)]
pub(crate) struct ParallelPartner {
    pub overlap_m: f64,
    pub min_speed_mps: f64,
}

impl FormationPass {
    // Keep room for both the outside tail and the parallel partner.
    // A small change in the reported angle can move the tail across
    // the 0.10 m threshold. At constant deceleration, stopping
    // distance is proportional to speed squared. Interpolate that
    // distance with the space left after both allowances.
    fn close_limit(self, other: Body, along: f64, space: f64) -> Option<f64> {
        let partner = self.parallel_partner?;
        let overlap = partner.overlap_m;
        if other.yaw_rate != 0. || along <= 0. || space > PARALLEL_CLEARANCE_M {
            return None;
        }
        let swing = tail_swing(other, along);
        if space - overlap <= swing {
            return None;
        }
        // Allow for rounding of the heading and velocity in the relay.
        let (sin, cos) = other.yaw.sin_cos();
        let slip = other.velocity[1] * cos - other.velocity[0] * sin;
        if slip.abs() > 1e-5 {
            return None;
        }
        let fraction = (space - overlap - swing) / (PARALLEL_CLEARANCE_M - swing);
        let limit =
            (BOX_SPEED.powi(2) + (LANE_SPEED.powi(2) - BOX_SPEED.powi(2)) * fraction).sqrt();
        (limit >= partner.min_speed_mps).then_some(limit)
    }
}

// Return the distance from the outside car to the farthest point
// its nose can reach before it gains a stop gap on the straight.
// Assume constant speed and yaw rate for at most one second.
fn outward_pass(
    body: Body,
    other: Body,
    side: f64,
    gap: f64,
    along: f64,
    outward: f64,
    clearance: f64,
) -> Option<f64> {
    const PREVIEW_S: f64 = 1.;
    let rate = side * other.yaw_rate;
    let turn = rate * PREVIEW_S;
    let radius = other.half_length.hypot(other.half_width);
    if rate < 0.
        || turn >= std::f64::consts::FRAC_PI_2
        || along <= 0.
        || outward < 0.
        || radius + body.half_length >= STOP_GAP_M
    {
        return None;
    }
    // If the centre moves out faster than any corner can swing in,
    // the current clearance is sufficient. Otherwise, require motion
    // along the vehicle axis before we use a circular path.
    if outward <= rate * radius {
        let (sin, cos) = other.yaw.sin_cos();
        let slip = other.velocity[1] * cos - other.velocity[0] * sin;
        // For a turn through angle a, set d = 2 sin(a/2). A corner
        // can move in by at most radius * d relative to the centre.
        // The centre moves out by at least along * d² / (2 * rate).
        // The maximum difference gives the extra clearance in metres.
        let swing = rate * radius.powi(2) / (2. * along);
        if slip.abs() > 1e-6 || clearance <= PARALLEL_CLEARANCE_M + swing {
            return None;
        }
    }
    // Forward speed decreases during this turn. Its value at the
    // end of the preview gives an upper bound on the time to pass.
    let (sin, cos) = turn.sin_cos();
    let gain = along * cos - outward * sin - TARGET_KMH / 3.6;
    let remaining = STOP_GAP_M - gap;
    if gain * PREVIEW_S <= remaining {
        return None;
    }
    Some(along * (remaining / gain) + radius)
}

fn moving_limit(lead: f64) -> f64 {
    (lead * (1. - FOLLOW_TIME_S / GAP_RESPONSE_S)).min(TARGET_KMH / 3.6)
}

// Invert the speed limit for a following car. A merge at a shorter
// distance would immediately ask the following driver to brake.
pub(crate) fn following_gap(lead: f64, follower: f64) -> f64 {
    STOP_GAP_M + GAP_RESPONSE_S * (follower - moving_limit(lead)).max(0.)
}

const HOLD: Controls = Controls {
    throttle: 0.0,
    brake: 1.0,
    steer: 0.0,
};

/// The first waypoint is the centre of the assigned box. Use a common
/// coordinate system for all cars and walls. Distances are in metres.
#[derive(Clone)]
pub struct Route {
    path: Vec<Point>,
    speeds: Vec<f64>,
    merge_m: f64,
    pit_end_m: f64,
    measured_yield_m: Option<f64>,
}

/// One lane for a rolling start. Distances increase along the lane.
/// Include a run-out beyond the last point of interest. Closed circuits
/// can reuse the same interior section for successive laps.
/// Drivers in the same lane share the geometry and the speed plan.
#[derive(Clone)]
pub struct CircuitLine(Arc<Route>);

impl CircuitLine {
    pub fn new(points: &[[f64; 2]]) -> Result<Self, String> {
        Ok(Self(Arc::new(Route::build(points, None, MAX_LINE_KM)?)))
    }

    pub fn length_m(&self) -> f64 {
        self.0.length_m()
    }

    pub fn point(&self, s: f64) -> [f64; 2] {
        self.0.point(s)
    }

    pub fn heading(&self, s: f64) -> f64 {
        self.0.heading(s)
    }

    pub(crate) fn straight_for_close_pass(&self, progress: f64, outside: &Body) -> bool {
        self.0.straight_for_close_pass(progress, outside)
    }

    pub(crate) fn path(&self) -> &[Point] {
        &self.0.path
    }

    pub(crate) fn speed_at(&self, s: f64) -> f64 {
        let i = self.path().partition_point(|p| p.s <= s).saturating_sub(1);
        self.0.speeds[i]
    }

    // Check a brake release at the entrance to a bend. The other car
    // can be behind our centre and still cut across the outside lane.
    pub(crate) fn crossing_at_entry(&self, car: &Vehicle, progress: f64, other: Body) -> bool {
        let speed = car.state().speed_mps;
        let body = car.body();
        let heading = self.heading(progress);
        let (sin, cos) = heading.sin_cos();
        let dx = other.center[0] - body.center[0];
        let dy = other.center[1] - body.center[1];
        let lateral = dy * cos - dx * sin;
        let side = lateral.signum();
        let closing = side * (other.velocity[0] * sin - other.velocity[1] * cos);
        let forward = other.velocity[0] * cos + other.velocity[1] * sin;
        let lead = dx * cos + dy * sin;
        // Only extend braking after the car moves inside the normal
        // spacing of the two columns. A car further away can slow down
        // again and pass behind us if we release the brake.
        let inward = -side * other.yaw_rate;
        if lateral.abs() >= 2. * crate::formation::OFFSET_M
            || inward < 0.
            || closing < 0.35
            || forward < 10.
            || lead < -0.5 * body.half_length
            || lead + CROSSING_TIME_S * (forward - speed) < -other.half_length
        {
            return false;
        }
        // A turn of our lane alone can give a high closing speed.
        // For a slow crossing, require at least 0.1 m of projected
        // movement across the direction of the approach as well.
        let previous = self.heading(progress - 2. * STOP_GAP_M);
        let (ps, pc) = previous.sin_cos();
        let drift = side * (other.velocity[0] * ps - other.velocity[1] * pc);
        // A slower car can still cross behind us. Do not keep braking
        // in its path unless it also moves across the approach quickly.
        if forward < LANE_SPEED && speed > forward && drift < 0.9 {
            return false;
        }
        let turning = side * (heading - previous).sin() >= 0.01;
        if (previous - heading).cos() < 0.15_f64.cos()
            || (closing < 0.9 && (!turning || inward > 0.1 || drift * CROSSING_TIME_S < 0.1))
            || side * (self.heading(progress + speed) - heading).sin() < 0.05
        {
            return false;
        }
        // Project both cars to the same time at intervals of 0.1 s.
        // Follow our lane at the current speed. Use the measured velocity
        // of the other car. Check its nose when the sides first meet.
        for step in 1..=15 {
            let t = f64::from(step) * 0.1;
            let s = progress + speed * t;
            let [x, y] = self.point(s);
            let angle = self.heading(s);
            let (sin, cos) = angle.sin_cos();
            let dx = other.center[0] + other.velocity[0] * t - x;
            let dy = other.center[1] + other.velocity[1] * t - y;
            let (a, b) = (other.yaw - angle).sin_cos();
            let width = other.half_length * a.abs() + other.half_width * b.abs();
            if side * (dy * cos - dx * sin) < width + body.half_width {
                let length = other.half_length * b.abs() + other.half_width * a.abs();
                return dx * cos + dy * sin > -(body.half_length + length);
            }
        }
        false
    }

    pub(crate) fn traffic_limit(
        &self,
        car: &Vehicle,
        progress_m: f64,
        traffic: &[Body],
        partner: Option<RowPartner>,
        estimate: f64,
        pass: FormationPass,
    ) -> f64 {
        if traffic.is_empty() {
            return f64::INFINITY;
        }
        let i = self
            .path()
            .partition_point(|p| p.s <= progress_m)
            .saturating_sub(1);
        self.0.traffic_limit(
            car,
            progress_m,
            i,
            traffic.iter().copied(),
            TrafficSource::ObservedFormation {
                partner,
                estimate,
                pass,
            },
        )
    }
}

fn sample(path: &[Point], s: f64) -> [f64; 2] {
    let j = path.partition_point(|p| p.s < s).clamp(1, path.len() - 1);
    let (a, b) = (path[j - 1], path[j]);
    let t = ((s - a.s) / (b.s - a.s)).clamp(0.0, 1.0);
    [a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t]
}

impl Route {
    fn traffic_limit(
        &self,
        car: &Vehicle,
        progress: f64,
        i: usize,
        traffic: impl Iterator<Item = Body>,
        source: TrafficSource,
    ) -> f64 {
        let observed = source != TrafficSource::Local;
        let state = car.state();
        let path = &self.path;
        let mut target = f64::INFINITY;
        // Apply the most restrictive limit from leaders on the next section.
        // Treat a stationary leader as a stop line with 6 m centre spacing.
        let horizon =
            15. + state.speed_mps * GAP_RESPONSE_S + state.speed_mps.powi(2) / (2. * DECEL);
        let end = path.partition_point(|p| p.s <= progress + horizon);
        let body = car.body();
        for (index, other) in traffic.enumerate() {
            if self.on_circuit(progress) {
                if let Some((distance, limit)) = crossing(car, body, other) {
                    if self.aligned_for_crossing(body, progress, distance) {
                        // This car will clear the straight. Treating it as
                        // a stopped leader would cause a second brake pulse.
                        target = target.min(limit);
                        continue;
                    }
                }
            }
            let [x, y] = other.center;
            if (state.x_m - x).hypot(state.y_m - y) > horizon + 4. {
                continue;
            }
            let margin = body.half_width + 0.5;
            // Project onto segments. Rounding the leader's position to a
            // waypoint would change the requested speed in half-metre jumps.
            // A car in the next lane can start a diagonal move before
            // either rectangle reaches the edge of the current lane.
            let reach =
                other.half_length.hypot(other.half_width) + margin + if observed { 6. } else { 0. };
            let mut nearest_sq = reach.powi(2);
            let mut ahead = None;
            for pair in path[i..end].windows(2) {
                let (p, q) = (pair[0], pair[1]);
                let (px, py) = (x - p.x, y - p.y);
                // The segment is at most SPACING metres long.
                if px.abs() > reach + SPACING || py.abs() > reach + SPACING {
                    continue;
                }
                let (dx, dy) = (q.x - p.x, q.y - p.y);
                let t = ((px * dx + py * dy) / (dx * dx + dy * dy)).clamp(0., 1.);
                let distance_sq = (px - t * dx).powi(2) + (py - t * dy).powi(2);
                if distance_sq < nearest_sq {
                    nearest_sq = distance_sq;
                    ahead = Some(p.s + t * (q.s - p.s));
                }
            }
            if let Some(s) = ahead {
                let gap = s - progress;
                let partner = match source {
                    TrafficSource::ObservedFormation {
                        partner: Some(p),
                        estimate,
                        ..
                    } if p.index == index => Some((p, estimate)),
                    _ => None,
                };
                let crossing = partner.is_some_and(|(p, _)| p.holds_speed)
                    && self.crossing_at_exit(body, other, progress, state.speed_mps);
                if gap <= 0. && !crossing {
                    continue;
                }
                let heading = self.heading(s);
                let (a, b) = (other.yaw - heading).sin_cos();
                let width = other.half_length * a.abs() + other.half_width * b.abs();
                let (sin, cos) = heading.sin_cos();
                let along = other.velocity[0] * cos + other.velocity[1] * sin;
                // Reserve space for the nose and tail to swing past a
                // slow obstacle. Keep it as we brake to a stop. Reduce it
                // as the other car accelerates so two formation lanes
                // can travel side by side through the same bend.
                let margin = if observed
                    && self.on_circuit(s)
                    && along < LANE_SPEED
                    && nearest_sq > (width + margin).powi(2)
                {
                    let factor = ((LANE_SPEED - along) / (LANE_SPEED - BOX_SPEED)).min(1.);
                    let allowance = self.bend_allowance(s, sin, cos, body, source);
                    margin + factor * allowance
                } else {
                    margin
                };
                let outside = nearest_sq > (width + margin).powi(2);
                let close_in_formation = matches!(source, TrafficSource::ObservedFormation { .. })
                    && gap < STOP_GAP_M
                    && nearest_sq < FORMATION_REACH_M.powi(2);
                if outside || close_in_formation {
                    if outside && (!observed || along <= 0.) {
                        continue;
                    }
                    // Project the lateral velocity in the frame of the
                    // road at the other car. Limit the prediction on a
                    // bend to the next 0.15 radians of heading change.
                    let [px, py] = self.point(s);
                    let offset = (y - py) * cos - (x - px) * sin;
                    let closing =
                        offset.signum() * (other.velocity[0] * sin - other.velocity[1] * cos);
                    let entry = offset.abs() - width - margin;
                    let side = offset.signum();
                    // Check the passing car again on every step. Keep
                    // steering checks and limits from all other cars.
                    if let TrafficSource::ObservedFormation { pass, .. } = source {
                        let space = offset.abs() - body.half_width - width;
                        // Coast until the outside tail passes the front
                        // half of our car. Check its heading and velocity
                        // again in the frame of the road at that car.
                        if pass.close_pass
                            && pass.parallel_side == side
                            && pass.rear_guard == RearGuard::Lane
                            && close_in_formation
                            && partner.is_none()
                            && along > TARGET_KMH / 3.6 + 2.
                            && other.yaw_rate == 0.
                            && side * a >= -1e-6
                            && b > 0.
                            && closing <= 1e-6
                            && gap > other.extent_along(heading)
                            && self.straight_for_close_pass(progress, &other)
                        {
                            target = target.min(
                                if gap
                                    < 0.5 * body.extent_along(heading) + other.extent_along(heading)
                                {
                                    state.speed_mps
                                } else {
                                    LANE_SPEED
                                },
                            );
                            continue;
                        }
                        let close_limit = if pass.outward_side == side {
                            pass.close_limit(other, along, space)
                        } else {
                            None
                        };
                        if close_in_formation
                            && partner.is_none()
                            && pass.outward_side == side
                            && b > 0.
                            && side * a > 0.
                            // The relay can supply heading and velocity
                            // without a turn rate. Use a straight path
                            // only if both point out of the lane.
                            && (other.yaw_rate != 0. || (a.abs() > 1e-6 && -closing > 1e-6))
                            && (space > PARALLEL_CLEARANCE_M || close_limit.is_some())
                            && outward_pass(body, other, side, gap, along, -closing, space)
                            .is_some_and(|distance| {
                                self.straight_ahead(body, progress, s + distance)
                            })
                        {
                            target = target.min(close_limit.unwrap_or(f64::INFINITY));
                            continue;
                        }
                        // A parallel car can pass inside the normal 0.5 m
                        // margin if it stays clear of the full straight.
                        if close_in_formation
                            && partner.is_none()
                            && along > state.speed_mps + 2.
                            && along > TARGET_KMH / 3.6
                            && other.yaw_rate == 0.
                            && closing <= 1e-6
                        {
                            let normal = pass.side == side
                                && space - closing.max(0.) * CROSSING_TIME_S > 0.30;
                            // Require parallel headings and motion for the
                            // smaller margin. Check the full pass at the
                            // speed limit for this step.
                            let parallel = pass.parallel_side == side
                                && along > TARGET_KMH / 3.6 + 2.
                                && a.abs() < 1e-6
                                && b > 0.
                                && closing.abs() <= 1e-6
                                && (space > PARALLEL_CLEARANCE_M
                                    || (pass.rear_guard == RearGuard::Lane
                                        && close_limit.is_some()));
                            // The tail has passed our centre. Braking to
                            // box speed can now put us in the path of the
                            // row partner. Keep the lower lane limit until
                            // the outside car has a full stop gap.
                            let gain = along - TARGET_KMH / 3.6;
                            if pass.outward_side == side
                                && a.abs() < 1e-6
                                && b > 0.
                                && closing.abs() <= 1e-6
                                && gap > other.half_length
                                && gain >= FAST_PASS_MPS
                                && room_for_tail(other, along, space)
                            {
                                let time = (STOP_GAP_M - gap) / gain;
                                let end = s + along * time + other.half_length;
                                if self.straight_ahead(body, progress, end) {
                                    target = target.min(LANE_SPEED);
                                    continue;
                                }
                            }
                            if normal || parallel {
                                let mut end = s + along * CROSSING_TIME_S;
                                let protect_rear = pass.rear_guard != RearGuard::None;
                                if parallel && (!normal || protect_rear) {
                                    let time =
                                        (STOP_GAP_M - gap) / (along - pass.rear_guard.speed());
                                    let clear = s + along * time;
                                    // When the row partner crosses behind us, check
                                    // the straight up to the nose at full clearance.
                                    // Do not brake for a bend beyond that point.
                                    end = if protect_rear {
                                        clear + other.half_length
                                    } else {
                                        end.max(clear)
                                    };
                                }
                                if self.straight_ahead(body, progress, end) {
                                    target = target.min(close_limit.unwrap_or(f64::INFINITY));
                                    continue;
                                }
                            }
                        }
                    }
                    // A car that pulls ahead can still cross our lane.
                    // Keep the speed low until its rear clears our nose.
                    if close_in_formation
                        && along > state.speed_mps + 2.
                        && !self.clear_of_partner(body, other, progress, s + along * 1.5, side)
                    {
                        target = target.min(BOX_SPEED);
                    }
                    // Before a bend the other car can turn across our path.
                    // Predict the lateral movement for up to one second.
                    let toward = -other.yaw_rate * side;
                    let gain = state.speed_mps - along;
                    // The relay moves the position to the report arrival
                    // time but leaves the heading and velocity unchanged.
                    // If we will draw level within one report window, we
                    // may lose the last chance to brake for the partner.
                    if close_in_formation
                        && gap > 0.
                        && gap < gain * 0.1
                        && along > LANE_SPEED
                        && closing > 0.3
                        && entry >= 2. * closing
                        && other.yaw_rate == 0.
                        && partner.is_some_and(|(p, _)| {
                            p.enters_lane(
                                other,
                                other.yaw - heading,
                                offset,
                                margin,
                                along,
                                closing,
                            )
                        })
                        && self.straight_ahead(body, progress, s + 2. * along)
                    {
                        target = target.min(YIELD_SPEED);
                    }
                    // Normally the prediction ends when the centres draw
                    // level. At a bend entry the nose can still swing into
                    // our lane. Allow for this only for a gradual turn and
                    // enough space to match speeds at half the usual
                    // deceleration. Look half a car length past the stop gap.
                    let preview = STOP_GAP_M + 0.5 * other.half_length;
                    let nose = if close_in_formation
                        && partner.is_some()
                        && along > LANE_SPEED
                        && closing > 0.08
                        && (0.05..0.15).contains(&toward)
                        && gap > gain.powi(2) / DECEL
                        && side * (self.heading(s + preview) - heading).sin() > 0.03
                        && self.crosses_approach(
                            s,
                            side,
                            other,
                            along,
                            entry,
                            body.half_length + other.half_length + gap.min(0.5),
                        ) {
                        other.half_length
                    } else {
                        0.
                    };
                    let horizon = if gain > 0. {
                        ((gap + nose) / gain).clamp(0., 1.)
                    } else {
                        1.
                    };
                    // The turn moves the nose sideways as well as the
                    // centre. Allow 25% of the lateral gap for uncertainty.
                    let across = closing + nose * toward + 0.5 * along * toward * horizon;
                    let turning_in = close_in_formation
                        && along > 0.
                        && (closing * horizon > 0.3
                            || (toward > 0.05 && across * horizon > 0.75 * entry))
                        && self.turns_toward(s, heading, side, along);
                    if outside && !turning_in {
                        let rate = if close_in_formation && toward <= 0. {
                            forecast_rate(body, other, offset, partner.map_or(0., |(_, rate)| rate))
                        } else {
                            other.yaw_rate.abs()
                        };
                        // Allow an extra second to slow down when a
                        // known partner points and moves across the lane.
                        let preview = if crossing
                            && toward >= 0.
                            && (self.heading(s + STOP_GAP_M) - heading).cos() > 0.01_f64.cos()
                        {
                            EXIT_PREVIEW_S
                        } else {
                            2.
                        };
                        if entry <= 0.
                            || closing <= 0.
                            || entry > preview * closing
                            || entry * rate > 0.15 * closing
                        {
                            continue;
                        }
                        // At the exit of a bend the tangent can point
                        // across our lane even if the road turns away.
                        // Check the full path up to the predicted entry.
                        if partner.is_some() && gap < body.half_length && entry > closing {
                            let end = s + along * (entry / closing);
                            if side * (self.heading(end) - heading).sin() < -0.15_f64.sin()
                                && self.clear_of_partner(body, other, s, end, side)
                            {
                                continue;
                            }
                        }
                    }
                    if turning_in || (close_in_formation && closing > 0.3 && entry < 2. * closing) {
                        // Move at walking speed while the other car
                        // crosses our lane. Keep the usual limit if it
                        // is already turning away.
                        target = target.min(if toward >= 0. { YIELD_SPEED } else { BOX_SPEED });
                    }
                }
                let lead = along.max(0.);
                let space = gap - STOP_GAP_M;
                // A leader can stop after the passing car has moved
                // sideways. Check the entire remaining passage before
                // continuing at the pit box speed.
                if source == TrafficSource::LaneChange
                    && gap < STOP_GAP_M + 1.
                    && other.velocity == [0.; 2]
                    && other.yaw_rate == 0.
                    && self.beside_stopped_car(body, other, progress, s)
                {
                    target = target.min(BOX_SPEED);
                    continue;
                }
                // A small throttle demand can balance gravity just
                // before the stopping point. Hold the brake there.
                if observed && lead < 0.01 && space <= 0.15 {
                    return 0.;
                }
                let allowed = (lead * lead + 2. * DECEL * space).max(0.).sqrt();
                // Keep 0.12 s of following distance above the 6 m stop
                // gap. This reserves room for the leader to brake from a
                // steady pace. Above the cap the gap increases more quickly.
                let moving = if self.on_circuit(progress) {
                    moving_limit(lead)
                } else {
                    0.
                };
                target = target
                    .min(allowed)
                    .min((moving + space / GAP_RESPONSE_S).max(0.));
            }
        }
        target
    }

    // At a bend exit the inside car can run wide as the lanes straighten.
    // Use a fixed length behind us. Braking must not shorten this check.
    fn crossing_at_exit(&self, car: Body, other: Body, progress: f64, speed: f64) -> bool {
        let heading = self.heading(progress);
        let previous = self.heading(progress - EXIT_PREVIEW_S * TARGET_KMH / 3.6);
        crossing_beside(car, other, heading, previous)
            && (self.heading(progress + CROSSING_TIME_S * speed) - heading).cos() > 0.05_f64.cos()
    }

    // A bend changes the apparent lateral speed. Use the direction of
    // the approach to check that the other car also moves across the road.
    // At formation speed it must cover 75% of the gap before we pass it.
    // Count at most half a metre of its lead in the passing distance.
    fn crosses_approach(
        &self,
        s: f64,
        side: f64,
        other: Body,
        along: f64,
        entry: f64,
        distance: f64,
    ) -> bool {
        let (sin, cos) = self.heading(s - 2. * STOP_GAP_M).sin_cos();
        let drift = side * (other.velocity[0] * sin - other.velocity[1] * cos);
        drift > 0. && distance * drift > (TARGET_KMH / 3.6 - along) * 0.75 * entry
    }

    // At the end of a straight, look for a turn toward the adjacent
    // lane in the next 1.5 seconds. Check at quarter-second intervals
    // because an S-bend can return to the initial direction.
    fn turns_toward(&self, s: f64, heading: f64, side: f64, along: f64) -> bool {
        (self.heading(s - STOP_GAP_M) - heading).cos() > 0.03_f64.cos()
            && [0.25, 0.5, 0.75, 1., 1.25, 1.5]
                .into_iter()
                .any(|time| side * (self.heading(s + along * time) - heading).sin() > 0.05)
    }

    // Project the two rectangles onto the normal to the other car's
    // velocity. Every segment of our lane must stay on the same side
    // of this line. A change of direction can hide an earlier crossing.
    fn clear_of_partner(&self, car: Body, other: Body, start: f64, end: f64, side: f64) -> bool {
        let [vx, vy] = other.velocity;
        let speed = vx.hypot(vy);
        let (vx, vy) = (vx / speed, vy / speed);
        let (sin, cos) = other.yaw.sin_cos();
        let width = other.half_width * (vx * cos + vy * sin).abs()
            + other.half_length * (vx * sin - vy * cos).abs();
        let separation =
            |p: Point| side * (vx * (other.center[1] - p.y) - vy * (other.center[0] - p.x));
        let first = self.path.partition_point(|p| p.s < start).saturating_sub(1);
        end < self.length_m()
            && self.path[first..]
                .windows(2)
                .take_while(|p| p[0].s < end)
                .all(|p| {
                    let (dx, dy) = (p[1].x - p[0].x, p[1].y - p[0].y);
                    let reach = car.half_width * (vx * dx + vy * dy).abs()
                        + car.half_length * (vx * dy - vy * dx).abs();
                    let need = width + reach / dx.hypot(dy) + 0.5;
                    separation(p[0]).min(separation(p[1])) > need
                })
    }

    fn beside_stopped_car(&self, car: Body, other: Body, start: f64, at: f64) -> bool {
        let (sin, cos) = other.yaw.sin_cos();
        let side = |[x, y]: [f64; 2]| (y - other.center[1]) * cos - (x - other.center[0]) * sin;
        let sign = side(car.center).signum();
        let clear = |point, yaw: f64| {
            let (s, c) = (yaw - other.yaw).sin_cos();
            let width = car.half_width * c.abs() + car.half_length * s.abs();
            // Keep both vehicles on the same sides of a separating
            // line. Include the current heading and both bumpers.
            c > 0.98 && sign * side(point) > other.half_width + width + 0.30
        };
        let end = at + STOP_GAP_M;
        let first = self.path.partition_point(|p| p.s < start);
        end < self.length_m()
            && clear(car.center, car.yaw)
            && self.path[first..]
                .iter()
                .take_while(|p| p.s <= end)
                .all(|p| clear([p.x, p.y], self.heading(p.s)))
    }

    // Measure how far the road leaves the tangent on both sides of
    // the obstacle. Sample the near and far parts of the steering
    // preview so a change of turn direction does not hide the bend.
    fn bend_allowance(&self, s: f64, sin: f64, cos: f64, body: Body, source: TrafficSource) -> f64 {
        // Formation steering looks at most 8.4 m ahead. Reserve less
        // than the free space between lanes, even at a slow pace.
        // Otherwise each column can wait for the other one to move.
        let (preview, limit) = if matches!(source, TrafficSource::ObservedFormation { .. }) {
            (8., 0.5 * body.half_width)
        } else {
            (16., 0.5 * body.half_length)
        };
        let [x, y] = self.point(s);
        let mut sweep = 0_f64;
        for delta in [-preview, -0.5 * preview, 0.5 * preview, preview] {
            let [px, py] = self.point(s + delta);
            sweep = sweep.max(((py - y) * cos - (px - x) * sin).abs());
        }
        sweep.min(limit)
    }

    /// Use only the horizontal coordinates. Do not infer speed from the
    /// number of samples, the tick interval or the vertical displacement.
    /// Reject jumps in the 400 Hz recording before interpolating the path.
    pub fn from_positions(
        points: &[[f64; 3]],
        merge_m: f64,
        pit_end_m: f64,
    ) -> Result<Self, String> {
        Self::from_recording(points, Some((merge_m, pit_end_m)))
    }

    /// Read a 400 Hz recording for circuit geometry only. Ignore height
    /// and do not assign a pit lane or a merge point.
    pub fn from_circuit_positions(points: &[[f64; 3]]) -> Result<Self, String> {
        Self::from_recording(points, None)
    }

    fn from_recording(points: &[[f64; 3]], pit: Option<(f64, f64)>) -> Result<Self, String> {
        if points
            .windows(2)
            .any(|p| (p[1][0] - p[0][0]).hypot(p[1][2] - p[0][2]) > 120. / f64::from(HZ) + 1e-8)
        {
            return Err("horizontal position jump in recording".into());
        }
        let xy: Vec<_> = points.iter().map(|&[x, _, z]| [x, z]).collect();
        Self::build(&xy, pit, MAX_ROUTE_KM)
    }

    pub fn new(points: &[[f64; 2]], merge_m: f64, pit_end_m: f64) -> Result<Self, String> {
        Self::build(points, Some((merge_m, pit_end_m)), MAX_ROUTE_KM)
    }

    // The circuit driver takes over at the end of the measured lane.
    pub(crate) fn measured_exit(
        points: &[[f64; 2]],
        pit_end_m: f64,
        yield_m: f64,
    ) -> Result<Self, String> {
        let mut route = Self::new(points, 18., pit_end_m)?;
        route.measured_yield_m = Some(yield_m);
        Ok(route)
    }

    fn build(points: &[[f64; 2]], pit: Option<(f64, f64)>, max_km: u32) -> Result<Self, String> {
        let mut raw: Vec<Point> = Vec::new();
        let mut length = 0.0;
        for &[x, y] in points {
            if !(x.abs() <= 1e7 && y.abs() <= 1e7) {
                return Err("invalid waypoint coordinate".into());
            }
            if let Some(last) = raw.last() {
                let ds = (x - last.x).hypot(y - last.y);
                if ds < 1e-6 {
                    continue;
                }
                length += ds;
            }
            raw.push(Point { x, y, s: length });
        }
        if !(10.0..=f64::from(max_km) * 1000.).contains(&length) {
            return Err(format!("expected a route of 10 m to {max_km} km"));
        }
        let (merge_m, pit_end_m) = pit.unwrap_or_default();
        if pit.is_some()
            && !((10.0..=20.0).contains(&merge_m) && merge_m < pit_end_m && pit_end_m <= length)
        {
            return Err("expected a merge at 10 to 20 m, then a pit exit within the route".into());
        }
        // Equal distances remove all dwell samples. Include both endpoints.
        let n = (length / SPACING).ceil() as usize;
        let ds = length / n as f64;
        let path: Vec<_> = (0..=n)
            .map(|i| {
                let s = if i == n { length } else { i as f64 * ds };
                let [x, y] = sample(&raw, s);
                Point { x, y, s }
            })
            .collect();
        if path
            .windows(2)
            .any(|pair| (pair[1].x - pair[0].x).hypot(pair[1].y - pair[0].y) < 0.9 * ds)
        {
            return Err("route reverses direction within a sample".into());
        }
        let mut route = Self {
            path,
            speeds: vec![0.; n + 1],
            merge_m,
            pit_end_m,
            measured_yield_m: None,
        };
        // Set a corner speed from lateral acceleration.
        for i in 0..=n {
            let s = route.path[i].s;
            let in_lane = pit.is_some() && s <= pit_end_m;
            let radius = if in_lane { 3.0 } else { 10.0 };
            let [ax, ay] = route.point(s - radius);
            let [bx, by] = route.point(s);
            let [cx, cy] = route.point(s + radius);
            let twice_area = ((bx - ax) * (cy - ay) - (cx - ax) * (by - ay)).abs();
            let side_product =
                (bx - ax).hypot(by - ay) * (cx - ax).hypot(cy - ay) * (cx - bx).hypot(cy - by);
            let curve = 2.0 * twice_area / side_product.max(1e-9);
            let lateral = if in_lane { 4.0 } else { CIRCUIT_LATERAL_MPS2 };
            let corner = (lateral / curve.max(1e-6)).sqrt();
            let limit = if pit.is_some() && s <= merge_m.max(18.0) {
                BOX_SPEED
            } else if in_lane {
                LANE_SPEED
            } else {
                CRUISE
            };
            route.speeds[i] = limit.min(corner);
        }
        // Allow for the brake response. Work forwards so each window
        // contains only original limits. Never raise a limit on exit.
        let preview = (BRAKE_PREVIEW_M / ds).floor() as usize;
        let first = route
            .path
            .partition_point(|p| pit.is_some() && p.s <= pit_end_m);
        for i in first..=n {
            route.speeds[i] = route.speeds[i..=(i + preview).min(n)]
                .iter()
                .copied()
                .fold(f64::INFINITY, f64::min);
        }
        // Propagate each limit back through the braking zone. Include the
        // pit lane if a tight bend starts immediately after the exit.
        for i in (0..n).rev() {
            let decel = if i < first { DECEL } else { CIRCUIT_DECEL };
            let limit = (route.speeds[i + 1].powi(2) + 2.0 * decel * ds).sqrt();
            route.speeds[i] = route.speeds[i].min(limit);
        }
        Ok(route)
    }

    pub fn length_m(&self) -> f64 {
        self.path[self.path.len() - 1].s
    }

    pub fn point(&self, s: f64) -> [f64; 2] {
        sample(&self.path, s)
    }

    /// Radians from +X. At the box use the first metre of displacement.
    pub fn heading(&self, s: f64) -> f64 {
        let [x, y] = self.point(s - 1.);
        let [a, b] = self.point(s + 1.);
        (b - y).atan2(a - x)
    }

    pub fn vehicle(&self) -> Vehicle {
        let mut car = Vehicle::default();
        let [x, y] = self.point(0.);
        car.place(x, y, self.heading(0.));
        car
    }

    pub fn pit_end_m(&self) -> f64 {
        self.pit_end_m
    }

    pub fn merge_m(&self) -> f64 {
        self.merge_m
    }

    fn on_circuit(&self, s: f64) -> bool {
        self.pit_end_m == 0. || s > self.pit_end_m
    }

    // Verify the approach and the path beyond the other car's nose.
    // At a shared stop the clearance can be only a few centimetres.
    // Steering from an offset pose would invalidate the clearance.
    fn aligned_for_crossing(&self, body: Body, s: f64, distance: f64) -> bool {
        // A driver that has passed the intersection still needs to
        // clear the nose of a stopped car on a diagonal approach.
        distance >= -6. && self.straight_ahead(body, s, s + distance + 12.)
    }

    // The steering input moves the car off the lane centre. Check the
    // same road for both commands, independent of this displacement.
    fn straight_for_close_pass(&self, progress: f64, outside: &Body) -> bool {
        let origin = self.point(progress);
        let heading = self.heading(progress);
        let extent = outside.extent_along(heading);
        let (sin, cos) = heading.sin_cos();
        let gap = (outside.center[0] - origin[0]) * cos + (outside.center[1] - origin[1]) * sin;
        let along = outside.velocity[0] * cos + outside.velocity[1] * sin;
        if along <= LANE_SPEED || gap <= extent || gap >= STOP_GAP_M {
            return false;
        }
        let time = (STOP_GAP_M - gap) / (along - LANE_SPEED);
        let nose = progress + STOP_GAP_M + LANE_SPEED * time + extent;
        self.straight_from(origin, (sin, cos), progress, nose)
    }

    fn straight_ahead(&self, body: Body, s: f64, end: f64) -> bool {
        let (sin, cos) = body.yaw.sin_cos();
        let lateral = cos * body.velocity[1] - sin * body.velocity[0];
        if lateral.abs() > 1e-6 || body.yaw_rate.abs() > 1e-6 {
            return false;
        }
        self.straight_from(body.center, (sin, cos), s, end)
    }

    fn straight_from(&self, origin: [f64; 2], (sin, cos): (f64, f64), s: f64, end: f64) -> bool {
        if end > self.length_m() + 1e-6 {
            return false;
        }
        let matches = |d: f64, [x, y]: [f64; 2]| {
            (origin[0] + (d - s) * cos - x).abs() < 1e-6
                && (origin[1] + (d - s) * sin - y).abs() < 1e-6
        };
        let first = self.path.partition_point(|p| p.s <= s);
        matches(s, self.point(s))
            && matches(end, self.point(end))
            && self.path[first..]
                .iter()
                .take_while(|p| p.s < end)
                .all(|p| matches(p.s, [p.x, p.y]))
    }

    // On a straight exit the gap to a parked car entirely behind the
    // rear bumper can only increase. Keep the usual margin on a bend.
    fn parked_behind(&self, car: Body, other: Body, end: f64) -> bool {
        if !other.valid() || other.velocity != [0.; 2] || other.yaw_rate != 0. {
            return false;
        }
        let (sin, cos) = car.yaw.sin_cos();
        let behind =
            (car.center[0] - other.center[0]) * cos + (car.center[1] - other.center[1]) * sin;
        let (s, c) = (other.yaw - car.yaw).sin_cos();
        let length = car.half_length + other.half_length * c.abs() + other.half_width * s.abs();
        behind > length + 1e-6 && self.straight_ahead(car, 0., end.min(self.length_m()))
    }

    // The lane reservation alone misses a neighbouring box on the inside
    // of the turn. Project the other body on each local path frame.
    // Allow half a sample between centres and 0.75 m of tracking error.
    fn exit_clear(&self, car: Body, other: Body) -> bool {
        self.path_clear(car, other, 0., self.merge_m)
    }

    /// Another driver can occupy a box after the initial release.
    /// Keep that parking space clear along the rest of the pit lane.
    pub(crate) fn lane_clear_of_box(&self, other: &Self, end: f64) -> bool {
        self.path_clear(
            self.vehicle().body(),
            other.vehicle().body(),
            self.merge_m,
            end,
        )
    }

    fn path_clear(&self, car: Body, other: Body, start: f64, end: f64) -> bool {
        let margin = SPACING / 2. + 0.75;
        let reach = car.half_length.hypot(car.half_width)
            + other.half_length.hypot(other.half_width)
            + margin;
        let first = self.path.partition_point(|p| p.s < start - SPACING);
        for p in self.path[first..]
            .iter()
            .take_while(|p| p.s <= end + SPACING)
        {
            let dx = p.x - other.center[0];
            let dy = p.y - other.center[1];
            if dx * dx + dy * dy > reach * reach {
                continue;
            }
            let heading = self.heading(p.s);
            let (sin, cos) = heading.sin_cos();
            let (s, c) = (other.yaw - heading).sin_cos();
            let length = other.half_length * c.abs() + other.half_width * s.abs();
            let width = other.half_length * s.abs() + other.half_width * c.abs();
            if (dx * cos + dy * sin).abs() <= car.half_length + length + margin
                && (dy * cos - dx * sin).abs() <= car.half_width + width + margin
            {
                return false;
            }
        }
        true
    }
}

pub struct Driver {
    route: Arc<Route>,
    source: TrafficSource,
    progress: f64,
    error: f64,
    launch_requested: bool,
    departed: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum BoxClearance {
    Blocked,
    WaitForLeader,
    Clear,
}

impl Driver {
    pub fn new(route: Route) -> Self {
        Self {
            route: Arc::new(route),
            source: TrafficSource::ObservedDrive,
            progress: 0.,
            error: 0.,
            launch_requested: false,
            departed: false,
        }
    }

    /// Take control of a moving vehicle at green. The caller gives the
    /// distance along this lane, including any completed formation lap.
    /// Never search other laps or write to the vehicle on transfer.
    pub fn rolling(line: &CircuitLine, progress_m: f64, car: &Vehicle) -> Result<Self, String> {
        Self::take_control(line, progress_m, car, false)
    }

    /// A driver can wait behind traffic at the green signal. Keep the
    /// existing car at rest until it has room to move.
    pub(crate) fn rolling_from_grid(
        line: &CircuitLine,
        progress_m: f64,
        car: &Vehicle,
    ) -> Result<Self, String> {
        Self::take_control(line, progress_m, car, true)
    }

    pub(crate) fn lane_change(line: &CircuitLine, car: &Vehicle) -> Result<Self, String> {
        let mut driver = Self::rolling_from_grid(line, 0., car)?;
        driver.source = TrafficSource::LaneChange;
        Ok(driver)
    }

    fn take_control(
        line: &CircuitLine,
        progress_m: f64,
        car: &Vehicle,
        allow_stop: bool,
    ) -> Result<Self, String> {
        let body = car.body();
        if !(0.0..line.length_m()).contains(&progress_m) || !body.valid() {
            return Err("invalid rolling position".into());
        }
        let [x, y] = line.point(progress_m);
        let heading = line.heading(progress_m);
        let (sin, cos) = heading.sin_cos();
        if (x - body.center[0]).hypot(y - body.center[1]) > 1.0
            || (body.yaw - heading).cos() < 0.98
            || (body.velocity[0] * cos + body.velocity[1] * sin <= 0.0
                && !(allow_stop && car.state().speed_mps == 0.))
        {
            return Err("expected forward motion on the assigned line".into());
        }
        // Cover the full 1 m placement tolerance and a margin for bends.
        // The smaller per-tick search can miss a short final segment.
        let (progress, error) = project_near(&line.0.path, car.state(), progress_m, 1.5);
        if progress >= line.length_m() || !error.is_finite() {
            return Err("no circuit remains after the rolling start".into());
        }
        Ok(Self {
            route: Arc::clone(&line.0),
            source: TrafficSource::ObservedDrive,
            progress,
            error,
            launch_requested: false,
            departed: true,
        })
    }

    // A contact can interrupt a lane change. Resume the original lane at
    // the current station without moving the vehicle or changing its lap.
    pub(crate) fn resume_lane(&mut self, line: &CircuitLine, station: f64) {
        self.route = Arc::clone(&line.0);
        self.progress = station;
        self.source = TrafficSource::ObservedDrive;
    }

    fn measure(&mut self, car: &Vehicle, recovering: bool) -> Result<(), String> {
        let (progress, error) = project(&self.route.path, car.state(), self.progress);
        if !error.is_finite() || (!recovering && error > 2.) {
            return Err("car is more than 2 m from the route".into());
        }
        self.progress = progress;
        self.error = error;
        Ok(())
    }

    /// Locate the next projection on the same lane one circuit earlier.
    /// A temporary lane-change path has its own origin and stays finite.
    pub(crate) fn repeat_lane(&mut self, lane: &CircuitLine, at_m: f64) {
        if Arc::ptr_eq(&self.route, &lane.0) {
            self.progress = at_m;
        }
    }

    pub fn progress_m(&self) -> f64 {
        self.progress
    }
    /// Use the post-step pose without advancing the steering cursor.
    pub(crate) fn station_after(&self, car: &Vehicle) -> f64 {
        project(&self.route.path, car.state(), self.progress).0
    }
    pub(crate) fn remaining_m(&self) -> f64 {
        self.route.length_m() - self.progress
    }
    pub fn error_m(&self) -> f64 {
        self.error
    }
    /// True after the controller observes movement on a subsequent tick.
    pub fn departed(&self) -> bool {
        self.departed
    }

    /// Test the part of the pit exit that must stay clear until handover.
    /// Include the stopping gap so that the whole car can leave the merge.
    pub(crate) fn blocks_exit(&self, car: &Vehicle, other: Body, start: f64, end: f64) -> bool {
        !self
            .route
            .path_clear(car.body(), other, start, end + STOP_GAP_M)
    }

    /// Do not put a new car within a departing driver's stopping
    /// distance or block it before it can clear the merge.
    pub(crate) fn clear_of_box(&self, car: &Vehicle, incoming: Body) -> bool {
        let speed = car.state().speed_mps;
        let ahead = speed * GAP_RESPONSE_S + speed.powi(2) / (2. * DECEL);
        let end = (self.progress + ahead).max(self.route.merge_m + 3.) + STOP_GAP_M;
        (self.progress == 0. && self.route.parked_behind(car.body(), incoming, end))
            || self
                .route
                .path_clear(car.body(), incoming, self.progress, end)
    }

    pub(crate) fn merge_clear(
        &self,
        car: &Vehicle,
        traffic: impl Iterator<Item = Body> + Clone,
    ) -> bool {
        let s = self.route.merge_m;
        let body = car.body();
        let mut ahead = traffic.filter(|other| !self.route.parked_behind(body, *other, s));
        clear_to_merge(
            self.route.point(s),
            self.route.heading(s),
            5.,
            ahead.clone(),
        ) && ahead.all(|other| self.route.exit_clear(body, other))
    }

    // Only measured exits share a lane and a limiter marker after
    // the departure turn. Use the marker to compare lane positions.
    pub(crate) fn box_clearance(
        &self,
        car: &Vehicle,
        clear_m: f64,
        leader: &Self,
        other: &Vehicle,
    ) -> BoxClearance {
        if self.clear_of_box(car, other.body()) {
            return BoxClearance::Clear;
        }
        let offset = self.route.pit_end_m - leader.route.pit_end_m;
        if self.route.measured_yield_m.is_none()
            || leader.route.measured_yield_m.is_none()
            || offset <= 0.
        {
            return BoxClearance::Blocked;
        }
        // The leader can have a later control update in this tick.
        // Use the same pose for the marker, heading and gap checks.
        let station = leader.station_after(other);
        if station < leader.route.merge_m || station >= leader.route.pit_end_m {
            return BoxClearance::Blocked;
        }
        let (sin, cos) = leader.route.heading(station).sin_cos();
        let [vx, vy] = other.body().velocity;
        if vx * cos + vy * sin < BOX_SPEED {
            return BoxClearance::Blocked;
        }
        // Keep the stop gap between centres at the end of the
        // reservation. Check both bodies along the full turn.
        if offset + station >= clear_m + STOP_GAP_M
            && self.route.path_clear(car.body(), other.body(), 0., clear_m)
        {
            BoxClearance::Clear
        } else {
            BoxClearance::WaitForLeader
        }
    }

    /// Only one waiting car may receive a release in a shared lane at a
    /// time. Keep the grant until the car moves. Check for traffic again
    /// on each starter tick. Once moving, the car follows the lane.
    pub fn controls(
        &mut self,
        cars: &[Vehicle],
        index: usize,
        release: bool,
    ) -> Result<Controls, String> {
        self.controls_with_traffic(cars, index, release, CRUISE, &[])
    }

    pub(crate) fn controls_with_traffic(
        &mut self,
        cars: &[Vehicle],
        index: usize,
        release: bool,
        pace_mps: f64,
        observed: &[Body],
    ) -> Result<Controls, String> {
        self.drive(cars, index, release, pace_mps, observed, false)
    }

    pub(crate) fn drive(
        &mut self,
        cars: &[Vehicle],
        index: usize,
        release: bool,
        pace_mps: f64,
        observed: &[Body],
        recovering: bool,
    ) -> Result<Controls, String> {
        let car = cars.get(index).ok_or("invalid driver index")?;
        let state = car.state();
        let traffic = || {
            cars.iter()
                .enumerate()
                .filter(|(i, _)| *i != index)
                .map(|(_, v)| v.body())
        };
        if self.launch_requested && state.speed_mps > 0. {
            self.departed = true;
        }
        if !self.departed {
            let [x, y] = self.route.point(0.);
            if !car.body().valid()
                || state.speed_mps != 0.0
                || state.yaw_rate_rps != 0.0
                || (state.x_m - x).hypot(state.y_m - y) > 0.25
                || (state.yaw_rad - self.route.heading(0.)).cos() < 0.98
            {
                return Err("car does not match assigned pit box".into());
            }
            if !release || !self.merge_clear(car, traffic().chain(observed.iter().copied())) {
                self.launch_requested = false;
                return Ok(HOLD);
            }
        }
        self.measure(car, recovering)?;
        let pace_mps = if recovering && self.error > 1. {
            pace_mps.min(12.)
        } else {
            pace_mps
        };
        let path = &self.route.path;
        if self.progress >= self.route.length_m() {
            return Ok(HOLD);
        }
        let i = path
            .partition_point(|p| p.s <= self.progress)
            .saturating_sub(1);
        let mut target = self.route.speeds[i]
            .min(pace_mps)
            .min(
                self.route
                    .traffic_limit(car, self.progress, i, traffic(), TrafficSource::Local),
            );
        if !observed.is_empty() {
            target = target.min(self.route.traffic_limit(
                car,
                self.progress,
                i,
                observed.iter().copied(),
                self.source,
            ));
        }
        // Do not creep towards a stopped leader with a tiny throttle demand.
        if target < 0.01 {
            return Ok(HOLD);
        }
        let delta = target - state.speed_mps;
        self.launch_requested = delta > 0.;
        let steer = if let Some(yield_m) = self.route.measured_yield_m {
            exit_steering(path, car, i, self.progress, self.route.pit_end_m, yield_m)
        } else {
            let blend = if self.route.on_circuit(self.progress) {
                ((state.speed_mps - LANE_SPEED) / 5.).clamp(0., 1.)
            } else {
                0.
            };
            steering(path, state, self.progress, blend)
        };
        Ok(Controls {
            throttle: (delta * 1.4).clamp(0., 1.),
            brake: (-delta * 0.5).clamp(0., 1.),
            steer,
        })
    }
}

// Limit the shared prediction to the next 0.15 rad of the turn. Only
// use a faster estimate while the partner stays at the expected lane
// spacing, points away and turns at least as fast within 0.02 rad/s.
fn forecast_rate(car: Body, other: Body, offset: f64, estimate: f64) -> f64 {
    if offset * estimate > 0.
        && (offset.abs() - 2. * crate::formation::OFFSET_M).abs() < 0.1
        && (other.yaw - car.yaw).sin() * estimate >= 0.
        && estimate.abs() + 0.02 >= car.yaw_rate.abs()
    {
        estimate.abs().max(other.yaw_rate.abs())
    } else {
        other.yaw_rate.abs()
    }
}

// A row partner can move across our lane as its centre falls behind.
// Continue the brake checks while its nose is still alongside and it
// points and moves towards our lane.
fn crossing_beside(car: Body, other: Body, heading: f64, previous: f64) -> bool {
    let (sin, cos) = heading.sin_cos();
    let dx = other.center[0] - car.center[0];
    let dy = other.center[1] - car.center[1];
    let offset = dy * cos - dx * sin;
    let side = offset.signum();
    let closing = side * (other.velocity[0] * sin - other.velocity[1] * cos);
    let lead = dx * cos + dy * sin;
    let forward = other.velocity[0] * cos + other.velocity[1] * sin;
    if lead <= -other.half_length
        || closing <= 0.3
        || side * (heading - previous).sin() <= 0.05
        || forward < LANE_SPEED
    {
        return false;
    }
    if side * (other.yaw - heading).sin() >= -0.01 || side * (other.yaw - car.yaw).sin() >= -0.01 {
        return false;
    }
    // Project the separation from the point where the centres pass.
    // If the other car is already behind, use the actual gap. Do not
    // brake longer if its nose will drop back past our centre.
    let gain =
        (car.velocity[0] - other.velocity[0]) * cos + (car.velocity[1] - other.velocity[1]) * sin;
    lead.min(0.) - CROSSING_TIME_S * gain > -other.half_length
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn check_the_current_position_when_the_leader_crosses_the_marker() {
        let route = |start: f64| {
            Route::measured_exit(&[[start, 0.], [140., 0.]], 22. - start, 100. - start).unwrap()
        };
        let waiting = Driver::new(route(-6.));
        let car = waiting.route.vehicle();
        let mut leader = Driver::new(route(0.));
        let mut other = Vehicle::rolling(6., 1).unwrap();
        leader.progress = 21.99;
        other.place(21.99, 0., 0.);
        assert_eq!(
            waiting.box_clearance(&car, 21., &leader, &other),
            BoxClearance::Clear
        );
        // The leader has moved one step. Its controller still has the previous station.
        other.place(22.005, 0., 0.);
        assert_eq!(
            waiting.box_clearance(&car, 21., &leader, &other),
            BoxClearance::Blocked
        );
    }

    #[test]
    fn shorten_the_reservation_only_for_a_leader_that_moves_away_on_the_lane() {
        use BoxClearance::{Blocked, Clear, WaitForLeader};

        let route = |start: f64| {
            Route::measured_exit(&[[start, 0.], [140., 0.]], 80. - start, 100. - start).unwrap()
        };
        let waiting = Driver::new(route(-6.));
        let car = waiting.route.vehicle();
        let check = |path: Route, progress, x, speed, yaw| {
            let mut leader = Driver::new(path);
            leader.progress = progress;
            let mut other = Vehicle::rolling(speed, 1).unwrap();
            other.place(x, 0., yaw);
            assert!(!waiting.clear_of_box(&car, other.body()));
            waiting.box_clearance(&car, 21., &leader, &other)
        };

        assert_eq!(check(route(0.), 20.9, 20.9, 6., 0.), WaitForLeader);
        assert_eq!(check(route(0.), 22., 22., 6., 0.), Clear);
        assert_eq!(check(route(0.), 22., 22., 0., 0.), Blocked);
        assert_eq!(check(route(0.), 22., 22., 5., 0.), Blocked);
        assert_eq!(
            check(route(0.), 22., 22., 6., std::f64::consts::PI),
            Blocked
        );
        assert_eq!(check(route(0.), 21., 21., 6., 0.), WaitForLeader);
        // Opposite boxes can be only 0.1 m apart along the lane.
        // The final path sample still overlaps the clearance margin.
        assert_eq!(check(route(-5.9), 27., 21.1, 6., 0.), WaitForLeader);
        assert_eq!(check(route(-5.9), 27.5, 21.6, 6., 0.), Clear);
        assert_eq!(check(route(-7.), 28., 21., 6., 0.), Blocked);
        let custom = Route::new(&[[0., 0.], [140., 0.]], 18., 80.).unwrap();
        assert_eq!(check(custom, 22., 22., 6., 0.), Blocked);
    }

    const PARTNER: Option<RowPartner> = Some(RowPartner {
        index: 0,
        holds_speed: true,
        missed_turn_rad: 0.,
    });

    #[test]
    fn use_the_turn_before_arrival_only_for_an_inward_move_on_a_straight() {
        let mut car = Vehicle::rolling(19., 3).unwrap();
        car.place(0., 0., 0.);
        let other = Body {
            center: [0.09, 3.4],
            velocity: [17., -0.4],
            yaw: -0.024,
            ..car.body()
        };
        let limit = |angle, bend, body| {
            let line = CircuitLine::new(&[[-25., 0.], [20., 0.], [100., bend]]).unwrap();
            let partner = RowPartner {
                missed_turn_rad: angle,
                ..PARTNER.unwrap()
            };
            line.traffic_limit(
                &car,
                25.,
                &[body],
                Some(partner),
                0.,
                FormationPass::default(),
            )
        };
        assert_eq!(limit(-0.003, 0., other), YIELD_SPEED);
        assert!(limit(0., 0., other) > YIELD_SPEED);
        assert!(limit(0.003, 0., other) > YIELD_SPEED);
        assert!(limit(-0.003, 5., other) > YIELD_SPEED);
        assert!(
            limit(
                -0.003,
                0.,
                Body {
                    yaw: 0.024,
                    ..other
                }
            ) > YIELD_SPEED
        );
        assert!(
            limit(
                -0.003,
                0.,
                Body {
                    center: [0.3, 3.4],
                    ..other
                }
            ) > YIELD_SPEED
        );
    }

    #[test]
    fn keep_the_formation_speed_while_a_car_passes_clear_of_the_lane() {
        for (yaw, side) in [(0_f64, 1.), (0.63, -1.)] {
            let (sin, cos) = yaw.sin_cos();
            let xy = |x, y| [x * cos - side * y * sin, x * sin + side * y * cos];
            let mut car = Vehicle::rolling(17., 3).unwrap();
            car.place(0., 0., yaw);
            let limit = |bend, traffic: &[Body]| {
                let line = CircuitLine::new(&[xy(-25., 0.), xy(20., 0.), xy(100., bend)]).unwrap();
                line.traffic_limit(
                    &car,
                    25.,
                    traffic,
                    None,
                    0.,
                    FormationPass {
                        side,
                        ..Default::default()
                    },
                )
            };
            let passing = |gap, speed, inward: f64, turn| Body {
                center: xy(1., gap),
                velocity: xy(speed, -inward),
                yaw_rate: -side * turn,
                ..car.body()
            };
            let pass = passing(2.4, 27., 0., 0.);
            assert!(limit(0., &[pass]).is_infinite());
            let straight = CircuitLine::new(&[xy(-25., 0.), xy(100., 0.)]).unwrap();
            for blocked in [0., -side] {
                assert!(
                    straight.traffic_limit(
                        &car,
                        25.,
                        &[pass],
                        None,
                        0.,
                        FormationPass {
                            side: blocked,
                            ..Default::default()
                        }
                    ) < 17.
                );
            }
            assert!(limit(8., &[pass]) < 17.);
            for other in [
                passing(2.4, 27., 0.02, 0.),
                passing(2.4, 27., 0., 0.1),
                passing(2.2, 27., 0., 0.),
                passing(2.4, 19.2, 0., 0.),
            ] {
                assert!(limit(0., &[other]) < 17., "{other:?}");
            }

            // Keep the limit from a stopped leader in either report order.
            let stopped = Body {
                center: xy(12., 0.),
                velocity: [0.; 2],
                ..pass
            };
            let stop = limit(0., &[stopped]);
            assert!(stop < 17.);
            assert_eq!(limit(0., &[stopped, pass]), stop);
            assert_eq!(limit(0., &[pass, stopped]), stop);
        }
    }

    #[test]
    fn check_the_tail_and_the_end_of_the_straight_for_an_outward_pass() {
        for (yaw, side) in [(0_f64, 1.), (0.63, -1.)] {
            let (sin, cos) = yaw.sin_cos();
            let xy = |x, y| [x * cos - side * y * sin, x * sin + side * y * cos];
            let mut car = Vehicle::rolling(15., 3).unwrap();
            car.place(0., 0., yaw);
            let outside = Body {
                center: xy(1., 2.3),
                velocity: xy(28., 1.),
                yaw: yaw + side * 0.04,
                yaw_rate: side * 0.12,
                ..car.body()
            };
            let limit = |bend, allowed, traffic: &[Body]| {
                let line = CircuitLine::new(&[xy(-25., 0.), xy(bend, 0.), xy(100., 10.)]).unwrap();
                line.traffic_limit(
                    &car,
                    25.,
                    traffic,
                    None,
                    0.,
                    FormationPass {
                        outward_side: allowed,
                        ..Default::default()
                    },
                )
            };
            // The relay can report the direction of travel without
            // a turn rate. Keep the checks for the nose and the bend.
            let diagonal = Body {
                yaw_rate: 0.,
                ..outside
            };
            assert!(limit(22., side, &[diagonal]).is_infinite());
            assert!(limit(18., side, &[diagonal]) < 15.);
            for unsafe_pass in [
                Body {
                    yaw: yaw + side * 0.000_000_5,
                    ..diagonal
                },
                Body {
                    yaw: yaw - side * 0.04,
                    ..diagonal
                },
                Body {
                    velocity: xy(28., 0.000_000_5),
                    ..diagonal
                },
                Body {
                    velocity: xy(28., -1.),
                    ..diagonal
                },
                Body {
                    center: xy(1., 2.15),
                    ..diagonal
                },
                Body {
                    velocity: xy(24., 1.),
                    ..diagonal
                },
            ] {
                assert!(limit(70., side, &[unsafe_pass]) < 15., "{unsafe_pass:?}");
            }
            // On entry the centre moves out at only 0.14 m/s.
            // The projected width includes the current angle. At
            // 0.12 rad/s allow another 14.5 mm for the tail.
            let angle = 0.005_f64;
            let width = outside.half_length * angle.sin() + outside.half_width * angle.cos();
            let entry = |space| Body {
                center: xy(1., car.body().half_width + width + space),
                velocity: xy(28., 28. * angle.tan()),
                yaw: yaw + side * angle,
                ..outside
            };
            let clear = entry(PARALLEL_CLEARANCE_M + 0.015);
            let close = entry(PARALLEL_CLEARANCE_M + 0.014);
            assert!(limit(22., side, &[clear]).is_infinite());
            assert!(limit(22., side, &[close]) < 15.);
            assert!(limit(18., side, &[clear]) < 15.);
            // Do not use the arc if the car slides sideways.
            let slide = Body {
                velocity: xy(28., 0.10),
                ..clear
            };
            assert!(limit(22., side, &[slide]) < 15.);
            // The nose clears us in less than 22 m. A bend at 18 m
            // starts before the end of the pass.
            assert!(limit(22., side, &[outside]).is_infinite());
            assert!(limit(18., side, &[outside]) < 15.);
            for blocked in [0., -side] {
                assert!(limit(22., blocked, &[outside]) < 15.);
            }
            for other in [
                // The centre moves out, but the tail can swing in.
                Body {
                    velocity: xy(28., 0.20),
                    ..outside
                },
                Body {
                    velocity: xy(28., -1.),
                    ..outside
                },
                Body {
                    yaw_rate: -side * 0.12,
                    ..outside
                },
                Body {
                    yaw: yaw - side * 0.04,
                    ..outside
                },
                Body {
                    center: xy(1., 2.15),
                    ..outside
                },
                Body {
                    velocity: xy(24., 1.),
                    ..outside
                },
                Body {
                    half_length: 4.,
                    ..outside
                },
            ] {
                assert!(limit(70., side, &[other]) < 15., "{other:?}");
            }
            let stopped = Body {
                center: xy(7., 0.),
                velocity: [0.; 2],
                ..car.body()
            };
            let stop = limit(22., side, &[stopped]);
            assert!(stop < 15.);
            assert_eq!(limit(22., side, &[stopped, outside]), stop);
            assert_eq!(limit(22., side, &[outside, stopped]), stop);
        }
    }

    #[test]
    fn reserve_room_for_the_tail_and_the_parallel_partner() {
        let mut car = Vehicle::rolling(15., 3).unwrap();
        car.place(0., 0., 0.);
        let outside = Body {
            center: [1., 2.08],
            velocity: [28., 0.],
            ..car.body()
        };
        let pass = FormationPass {
            parallel_side: 1.,
            outward_side: 1.,
            rear_guard: RearGuard::Lane,
            parallel_partner: Some(ParallelPartner {
                overlap_m: 0.005,
                min_speed_mps: 11.,
            }),
            ..Default::default()
        };
        let limit = |bend, plan, traffic: &[Body]| {
            let line = CircuitLine::new(&[[-25., 0.], [bend, 0.], [100., 12.]]).unwrap();
            line.traffic_limit(&car, 25., traffic, None, 0., plan)
        };
        // At 28 m/s the tail needs 51.7 mm. Of the remaining
        // 28.3 mm, the partner needs 5 mm.
        let speed = limit(40., pass, &[outside]);
        assert!(speed > BOX_SPEED && speed < LANE_SPEED);
        let wider = Body {
            center: [1., 2.09],
            ..outside
        };
        assert!(limit(40., pass, &[wider]) > speed);
        for plan in [
            FormationPass {
                parallel_partner: None,
                ..pass
            },
            FormationPass {
                parallel_partner: Some(ParallelPartner {
                    overlap_m: 0.03,
                    min_speed_mps: 11.,
                }),
                ..pass
            },
            FormationPass {
                parallel_partner: Some(ParallelPartner {
                    overlap_m: 0.005,
                    min_speed_mps: speed + 0.01,
                }),
                ..pass
            },
            FormationPass {
                rear_guard: RearGuard::Formation,
                ..pass
            },
            FormationPass {
                outward_side: -1.,
                ..pass
            },
        ] {
            assert_eq!(limit(40., plan, &[outside]), BOX_SPEED);
        }
        assert_eq!(limit(14., pass, &[outside]), BOX_SPEED);
        let angle = 0.01_f64;
        let turn = Body {
            center: [1., 1.08 + angle.cos() + outside.half_length * angle.sin()],
            velocity: [28., 28. * angle.tan()],
            yaw: angle,
            ..outside
        };
        assert!((limit(40., pass, &[turn]) - speed).abs() < 1e-9);
        for unsafe_pass in [
            Body {
                velocity: [28., 0.1],
                ..turn
            },
            Body {
                yaw_rate: 0.1,
                ..turn
            },
            Body {
                yaw: -angle,
                ..turn
            },
            Body {
                velocity: [28., -0.1],
                ..turn
            },
        ] {
            assert!(limit(40., pass, &[unsafe_pass]) <= BOX_SPEED);
        }
        let stopped = Body {
            center: [7., 0.],
            velocity: [0.; 2],
            ..outside
        };
        let stop = limit(40., pass, &[stopped]);
        assert!(stop < speed);
        assert_eq!(limit(40., pass, &[stopped, turn]), stop);
        assert_eq!(limit(40., pass, &[outside, stopped]), stop);
    }

    #[test]
    fn limit_a_fast_parallel_pass_only_after_the_tail_passes_the_centre() {
        let mut car = Vehicle::rolling(18., 3).unwrap();
        car.place(0., 0., 0.);
        let outside = Body {
            center: [2.5, 2.05],
            velocity: [30., 0.],
            ..car.body()
        };
        let limit = |bend, side, traffic: &[Body]| {
            let line = CircuitLine::new(&[[-25., 0.], [bend, 0.], [100., 12.]]).unwrap();
            let pass = FormationPass {
                outward_side: side,
                ..Default::default()
            };
            line.traffic_limit(&car, 25., traffic, None, 0., pass)
        };
        // At 30 m/s the tail needs 45 mm. The nose reaches
        // approximately 14.85 m when the car is 6 m ahead.
        assert_eq!(limit(16., 1., &[outside]), LANE_SPEED);
        assert!(limit(14., 1., &[outside]) < LANE_SPEED);
        for side in [0., -1.] {
            assert!(limit(40., side, &[outside]) < LANE_SPEED);
        }
        for other in [
            Body {
                center: [2.5, 2.04],
                ..outside
            },
            Body {
                center: [2.4, 2.05],
                ..outside
            },
            Body {
                velocity: [29., 0.],
                ..outside
            },
            Body {
                velocity: [30., -0.01],
                ..outside
            },
            Body {
                yaw: -0.001,
                ..outside
            },
            Body {
                yaw_rate: -0.01,
                ..outside
            },
        ] {
            assert!(limit(40., 1., &[other]) < LANE_SPEED, "{other:?}");
        }
        let stopped = Body {
            center: [10., 0.],
            velocity: [0.; 2],
            ..outside
        };
        let stop = limit(40., 1., &[stopped]);
        assert!(stop < LANE_SPEED);
        assert_eq!(limit(40., 1., &[outside, stopped]), stop);
        assert_eq!(limit(40., 1., &[stopped, outside]), stop);
    }

    #[test]
    fn require_a_clear_straight_for_a_close_parallel_pass() {
        for (yaw, side) in [(0_f64, 1.), (0.63, -1.)] {
            let (sin, cos) = yaw.sin_cos();
            let xy = |x, y| [x * cos - side * y * sin, x * sin + side * y * cos];
            let mut car = Vehicle::rolling(15., 3).unwrap();
            car.place(0., 0., yaw);
            let pass = FormationPass {
                parallel_side: side,
                ..Default::default()
            };
            let outside = Body {
                center: xy(0.5, 2.11),
                velocity: xy(22., 0.),
                ..car.body()
            };
            let line = CircuitLine::new(&[xy(-25., 0.), xy(100., 0.)]).unwrap();
            let limit = |traffic: &[Body]| line.traffic_limit(&car, 25., traffic, None, 0., pass);
            assert!(limit(&[outside]).is_infinite());
            for other in [
                Body {
                    center: xy(0.5, 2.09),
                    ..outside
                },
                Body {
                    center: xy(0.5, -2.11),
                    ..outside
                },
                Body {
                    velocity: xy(22., -0.01),
                    ..outside
                },
                Body {
                    velocity: xy(21., 0.),
                    ..outside
                },
                Body {
                    yaw_rate: 0.01,
                    ..outside
                },
                Body {
                    yaw: yaw + 0.01,
                    ..outside
                },
            ] {
                assert!(limit(&[other]) < 15., "{other:?}");
            }
            // The next 1.5 s are straight. The pass can take longer.
            let bend = CircuitLine::new(&[xy(-25., 0.), xy(37., 0.), xy(100., 9.)]).unwrap();
            assert!(bend.traffic_limit(&car, 25., &[outside], None, 0., pass) < 15.);
            let stopped = Body {
                center: xy(12., 0.),
                velocity: [0.; 2],
                ..outside
            };
            let stop = limit(&[stopped]);
            assert!(stop < 15.);
            assert_eq!(limit(&[stopped, outside]), stop);
            assert_eq!(limit(&[outside, stopped]), stop);
        }
    }

    #[test]
    fn limit_the_extra_steering_target_to_the_missing_tail_clearance() {
        let other = Vehicle::default().body();
        // At 30 m/s the rear corner can move about 45.07 mm.
        assert_eq!(close_pass_offset(other, 30., 0.049, 0.5), 0.08);
        let offset = close_pass_offset(other, 30., 0.04, 0.5);
        assert!((offset - 0.085066667).abs() < 1e-9);
        assert_eq!(close_pass_offset(other, 30., 0., 0.5), 0.08);
        for (space, target) in [
            (0.005, 0.083125),
            (0.010, 0.09),
            (0.015, 0.096875),
            (0.020, 0.10),
        ] {
            assert!((close_pass_offset(other, 30., space, 0.5) - target).abs() < 1e-9);
        }
        // A shorter car needs less room at the same speed.
        let short = Body {
            half_length: 2.,
            ..other
        };
        assert_eq!(close_pass_offset(short, 30., 0.04, 0.5), 0.08);
    }

    #[test]
    fn give_the_nose_more_room_only_during_the_coast() {
        let other = Vehicle::default().body();
        let offset = |space, fraction| close_pass_offset(other, 30., space, fraction);
        for (fraction, target) in [(0., 0.22), (0.25, 0.66), (0.5, 0.10), (0.9, 0.10)] {
            assert!((offset(0.02, fraction) - target).abs() < 1e-9);
        }
        // The maximum of 6t + 100t(1-t) is at t = 0.53.
        let peak = offset(0.02, 0.235);
        assert!((peak - 0.6618).abs() < 1e-9);
        for (space, factor) in [(0.02, 29.), (0.03, 16.5), (0.04, 4.)] {
            let extra = offset(space, 0.5) - 0.08;
            assert!((offset(space, 0.25) - 0.08 - factor * extra).abs() < 1e-9);
        }
        assert_eq!(offset(0.005, 0.25), offset(0.005, 0.5));
        assert_eq!(offset(0.005, 0.), offset(0.005, 0.5));
        assert_eq!(offset(0.049, 0.), 0.08);
        let half = offset(0.0075, 0.5) - 0.08;
        assert!((offset(0.0075, 0.) - 0.08 - 4. * half).abs() < 1e-9);
    }

    #[test]
    fn check_the_front_corner_when_the_outside_car_turns_away() {
        let line = CircuitLine::new(&[[-25., 0.], [11.5, 0.], [91.5, 60.]]).unwrap();
        for side in [1., -1.] {
            let mut outside = Body {
                center: [3.852, side * 2.017],
                velocity: [28., 0.],
                ..Vehicle::default().body()
            };
            // The front edge reaches 11.482 m. A 0.04 rad turn puts
            // the front corner at 11.520 m, beyond the end of the straight.
            assert!(line.straight_for_close_pass(25., &outside));
            outside.yaw = side * 0.04;
            outside.velocity[1] = 28. * outside.yaw.tan();
            assert!(!line.straight_for_close_pass(25., &outside));
        }
    }

    #[test]
    fn check_the_nose_before_a_close_pass_at_lane_speed() {
        let mut car = Vehicle::rolling(14., 3).unwrap();
        car.place(0., 0., 0.);
        let initial = car.body();
        for side in [1., -1.] {
            for offset in [0., 0.015] {
                car.apply_body(Body {
                    center: [0., -side * offset],
                    yaw_rate: -side * offset,
                    ..initial
                });
                let limit = |bend, rise| {
                    let line =
                        CircuitLine::new(&[[-25., 0.], [bend, 0.], [100., side * rise]]).unwrap();
                    let pass = FormationPass {
                        parallel_side: side,
                        rear_guard: RearGuard::Lane,
                        close_pass: true,
                        ..Default::default()
                    };
                    let outside = Body {
                        center: [4., side * 2.017],
                        velocity: [28., 0.],
                        ..initial
                    };
                    line.traffic_limit(&car, 25., &[outside], None, 0., pass)
                };
                // At lane speed the centre clears at 8.87 m and the nose at 11.27 m.
                for rise in [15., 0.45] {
                    assert!(limit(10., rise) < 14.);
                    assert_eq!(limit(12., rise), LANE_SPEED);
                }
            }
        }
    }

    #[test]
    fn keep_the_outside_cars_nose_on_the_straight_during_a_crossing() {
        let mut car = Vehicle::rolling(14., 3).unwrap();
        car.place(0., 0., 0.);
        let outside = Body {
            center: [1., 2.2],
            velocity: [26., 0.],
            ..car.body()
        };
        let limit = |bend, rear_guard, other| {
            let line = CircuitLine::new(&[[-25., 0.], [bend, 0.], [100., 15.]]).unwrap();
            let pass = FormationPass {
                parallel_side: 1.,
                rear_guard,
                ..Default::default()
            };
            line.traffic_limit(&car, 25., &[other], None, 0., pass)
        };
        // The outside car must gain 5 m. At full formation speed
        // its centre clears us at about 21 m and its nose at 23 m.
        assert!(limit(22., RearGuard::Formation, outside) < 14.);
        assert!(limit(25., RearGuard::Formation, outside).is_infinite());
        assert!(limit(25., RearGuard::None, outside) < 14.);
        // At lane speed the nose clears us between 17 and 18 m.
        assert!(limit(17., RearGuard::Lane, outside) < 14.);
        assert!(limit(18., RearGuard::Lane, outside).is_infinite());
        let longer = Body {
            half_length: 5.,
            ..outside
        };
        assert!(limit(25., RearGuard::Formation, longer) < 14.);
        let turning = Body {
            yaw_rate: -0.1,
            ..outside
        };
        assert!(limit(25., RearGuard::Formation, turning) < 14.);
    }

    #[test]
    fn allow_room_for_a_second_speed_change_on_the_approach() {
        let mut car = Vehicle::rolling(17.5, 3).unwrap();
        car.place(0., 0., 0.);
        for side in [1., -1.] {
            let line =
                CircuitLine::new(&[[-25., 0.], [8., 0.], [36., side * 6.], [72., side * 18.]])
                    .unwrap();
            let hold = |gap, forward: f64, inward: f64| {
                let other = Body {
                    center: [0.1, side * gap],
                    velocity: [forward, -side * inward],
                    yaw: (-side * inward).atan2(forward),
                    ..car.body()
                };
                line.crossing_at_entry(&car, 25., other)
            };
            assert!(hold(3.4, 17., 1.));
            // Do not slow down in the path of a car that can still
            // cross behind us. Change only one measurement at a time.
            assert!(!hold(3.9, 17., 1.));
            assert!(!hold(3.4, 17., 0.7));
            assert!(!hold(3.4, 15., 1.));
            assert!(!hold(3.4, 17., -1.));
        }
    }

    #[test]
    fn distinguish_drift_from_the_turn_of_our_own_lane() {
        for side in [1., -1.] {
            let line =
                CircuitLine::new(&[[-25., 0.], [-2., 0.], [6., side * 0.24], [40., side * 7.04]])
                    .unwrap();
            let mut car = Vehicle::rolling(18., 3).unwrap();
            let [x, y] = line.point(25.);
            car.place(x, y, line.heading(25.));
            let hold = |forward: f64, across: f64| {
                let other = Body {
                    center: [x, y + side * 3.4],
                    velocity: [forward, -side * across],
                    yaw: (-side * across).atan2(forward),
                    ..car.body()
                };
                line.crossing_at_entry(&car, 25., other)
            };
            assert!(!hold(17.5, 0.));
            assert!(!hold(17.5, 0.04));
            assert!(hold(17.5, 0.1));
            assert!(!hold(16.4, 0.1));
            assert!(hold(16.4, 1.));
        }
    }

    #[test]
    fn check_the_inside_partner_only_at_the_exit_of_a_bend() {
        let mut car = Vehicle::rolling(18.6, 3).unwrap();
        car.place(0., 0., 0.);
        for side in [1., -1.] {
            let route =
                |offset| CircuitLine::new(&[[-80., offset], [-12., 0.], [120., 0.]]).unwrap();
            let exit = route(side * 10.);
            let check = |line: &CircuitLine, x, speed, forward| {
                let other = Body {
                    center: [x, side * 3.42],
                    velocity: [forward, -side * speed],
                    yaw: -side * 0.03,
                    ..car.body()
                };
                line.traffic_limit(
                    &car,
                    line.length_m() - 120.,
                    &[other],
                    PARTNER,
                    0.,
                    FormationPass::default(),
                )
            };
            let limit = |x, speed| check(&exit, x, speed, 18.);
            assert!(check(&route(0.), -0.2, 0.5, 18.).is_infinite());
            assert!(check(&route(-side * 10.), -0.2, 0.5, 18.).is_infinite());
            assert!(check(&exit, -0.2, 0.5, 15.).is_infinite());
            assert!(limit(0.001, 0.5) < 10.);
            assert!(limit(-0.001, 0.5) < 10.);
            assert!(limit(-0.2, 0.5) < 10.);
            // At 0.35 m/s it takes more than two seconds to cross
            // the gap to the lane. The driver can already see the risk.
            assert!(limit(0.1, 0.35) < 10.);
            assert!(limit(-0.2, -0.5).is_infinite());
            // At a gain of 0.6 m/s the nose drops back 0.9 m in 1.5 s.
            assert!(limit(-1.49, 0.5) < 10.);
            assert!(limit(-1.51, 0.5).is_infinite());
            assert!(limit(-3., 0.5).is_infinite());
        }
    }

    #[test]
    fn keep_the_measured_limit_for_the_driver_at_risk() {
        let line = CircuitLine::new(&[[-25., 0.], [120., 0.]]).unwrap();
        let mut car = Vehicle::rolling(19., 3).unwrap();
        car.place(0., 0., 0.);
        for side in [1., -1.] {
            let other = Body {
                center: [0.4, side * 3.5],
                velocity: [18., -side * 0.6],
                yaw: side * 0.002,
                yaw_rate: side * 0.02,
                ..car.body()
            };
            let limit = |o, partner, rate| {
                line.traffic_limit(&car, 25., &[o], partner, rate, FormationPass::default())
            };
            let measured = limit(other, PARTNER, 0.);
            assert!(measured < 10.);
            assert!(limit(other, PARTNER, side * 0.2).is_infinite());
            assert_eq!(limit(other, None, side * 0.2), measured);
            assert_eq!(limit(other, PARTNER, -side * 0.2), measured);
            let across = Body {
                yaw: -side * 0.03,
                ..other
            };
            assert!(limit(across, PARTNER, side * 0.2) < 10.);
        }
    }

    #[test]
    fn a_second_turn_must_not_hide_an_earlier_lane_crossing() {
        let mut car = Vehicle::rolling(19.4, 3).unwrap();
        car.place(0., 0., 0.);
        for side in [1., -1.] {
            let other = Body {
                center: [0.8, side * 3.5],
                velocity: [19., -side * 0.58],
                yaw: (-side * 0.58_f64).atan2(19.),
                ..car.body()
            };
            // Both roads turn away from the other car at the predicted
            // entry point. Only the first road crosses its path.
            let limit = |bend| {
                let line = CircuitLine::new(&[
                    [-25., 0.],
                    [3., 0.],
                    [18., side * bend],
                    [58., side * (bend - 8.)],
                    [108., side * (bend - 8.)],
                ])
                .unwrap();
                line.traffic_limit(&car, 25., &[other], PARTNER, 0., FormationPass::default())
            };
            assert!(limit(2.) < 10.);
            assert!(limit(-3.).is_infinite());
        }
    }

    #[test]
    fn invalid_geometry_and_assignments_cannot_start_a_car() {
        let points = [[5., 0.], [5., 100.]];
        for merge in [0., 25., f64::NAN] {
            assert!(Route::new(&points, merge, 90.).is_err());
        }
        assert!(Route::new(&[[0., 0.], [1., f64::INFINITY]], 18., 90.).is_err());
        let route = Route::new(&points, 18., 90.).unwrap();
        let mut driver = Driver::new(route);
        assert!(driver.controls(&[], 0, true).is_err());
        let mut wrong = Vehicle::default();
        assert!(driver.controls(&[wrong.clone()], 0, true).is_err());
        wrong.place(5., 0., 0.);
        assert!(driver.controls(&[wrong], 0, true).is_err());
        let mut rolling = Vehicle::rolling(1., 1).unwrap();
        rolling.place(5., 0., std::f64::consts::FRAC_PI_2);
        assert!(driver.controls(&[rolling], 0, true).is_err());
        assert!(!driver.departed());
    }
}
