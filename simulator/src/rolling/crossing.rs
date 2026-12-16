//! Keep a rear row from braking a driver into the path of a car
//! that is crossing behind it. All distances refer to vehicle centres.
use super::{Body, Lane, RollingField, OFFSET_M, ROW_M};
use crate::driver::{LANE_SPEED, STOP_GAP_M};
use crate::field::MAX_CARS;

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Clearance {
    Bend,
    CrossingBehind,
    Straight,
}

#[derive(Clone, Copy, Default)]
pub(super) struct Crossing {
    pub brake: bool,
    pub shift: f64,
    pub shift_allowed: bool,
    /// Side of a parallel pass when the row partner can cross behind.
    /// Zero keeps the normal following distance on both sides.
    pub pass_side: f64,
    behind: bool,
}

impl Crossing {
    pub fn bend(self, brake: f64) -> Option<Clearance> {
        if self.behind && brake < 0.01 {
            Some(Clearance::CrossingBehind)
        } else if brake >= 0.999 {
            Some(Clearance::Bend)
        } else {
            None
        }
    }
}

impl Lane {
    // Allow about three seconds on each side at the formation speed.
    // A car can still cross behind us after the exit of a bend.
    // Check every segment, including short bends
    // that end parallel to the original heading. Allow 1 cm per metre.
    fn straight(&self, s: f64, sin: f64, cos: f64) -> bool {
        self.straight_for(s, sin, cos, 62.)
    }

    fn straight_for(&self, s: f64, sin: f64, cos: f64, look_m: f64) -> bool {
        let end = s + look_m;
        if s < look_m || end > self.line.length_m() {
            return false;
        }
        let path = self.line.path();
        let start = path
            .partition_point(|p| p.s <= s - look_m)
            .saturating_sub(1);
        path[start..]
            .windows(2)
            .take_while(|p| p[0].s < end)
            .all(|p| {
                let dx = p[1].x - p[0].x;
                let dy = p[1].y - p[0].y;
                (dy * cos - dx * sin).abs() <= 0.01 * (dx * cos + dy * sin)
            })
    }
}

pub(super) struct FrontRows {
    last_row_m: f64,
    request: f64,
    correction: f64,
}

impl FrontRows {
    // Keep the speed limits and the relative spacing of the front rows.
    // Only the demand to wait for a row behind the crossing can change.
    pub fn limit(&mut self, row_m: f64, cap: f64, correction: f64) {
        if row_m <= self.last_row_m {
            self.request = self.request.min(cap);
            self.correction = self.correction.min(correction);
        }
    }

    pub fn target(&self, row_m: f64, correction: f64, approach: f64) -> f64 {
        if row_m > self.last_row_m {
            return 0.;
        }
        self.request.min(approach) - (correction - self.correction)
    }
}

impl RollingField {
    pub(super) fn lateral_space(&self, i: usize, traffic: &[Body], mode: Clearance) -> f64 {
        let pos = &self.positions[i];
        let local = self
            .field
            .cars()
            .iter()
            .enumerate()
            .filter(|(j, _)| *j != i)
            .map(|(_, v)| v.body());
        self.lanes[pos.lane].clearance(
            pos.s,
            if pos.lane == 0 { -1. } else { 1. },
            self.field.cars()[i].state().speed_mps,
            traffic,
            local,
            mode,
        )
    }

    pub(super) fn crossing_rows(
        &self,
        traffic: &[Body],
        crossings: &mut [Crossing; MAX_CARS],
    ) -> Option<FrontRows> {
        let plan = self.schedule.as_ref()?;
        if traffic.is_empty() {
            return None;
        }
        // Extra braking changes when a third car catches this row.
        // Use the longer yield only for a single observed row partner.
        // The field still checks every car under local control.
        let only_partner = traffic.len() == 1;
        let last = self.positions.iter().map(|p| p.row_m).fold(0., f64::max);
        let mut front: Option<FrontRows> = None;
        for (i, pos) in self.positions.iter().enumerate() {
            let Some(report) = plan.partner_report(self.samples()[i].slot) else {
                continue;
            };
            let car = &self.field.cars()[i];
            let speed = car.state().speed_mps;
            let body = car.body();
            let other = traffic[report.index];
            let lane = &self.lanes[pos.lane];
            let progress = lane.distance(pos.s);
            let heading = lane.line.heading(progress);
            let (sin, cos) = heading.sin_cos();
            let dx = body.center[0] - other.center[0];
            let dy = body.center[1] - other.center[1];
            let side = if pos.lane == 0 { -1. } else { 1. };
            let lead = dx * cos + dy * sin;
            let lateral = side * (dx * sin - dy * cos);
            let forward = other.velocity[0] * cos + other.velocity[1] * sin;
            let closing = side * (other.velocity[0] * sin - other.velocity[1] * cos);
            if forward <= 5. {
                continue;
            }

            // Ignore small lateral motion and a car that turns away.
            // The physical gap controls the row. The steering target and
            // brake decision use the lane centre so that a steering correction
            // cannot itself turn the brake on and off.
            let mut pass = false;
            let approaching = closing > 0.15
                && side * other.yaw_rate <= 0.
                && speed > 5.
                && (-1.0..STOP_GAP_M).contains(&lead);
            let straight = approaching && lane.straight(progress, sin, cos);
            // The look-ahead can reach a bend while we are still
            // yielding to a faster car. Continue braking if we have
            // two seconds of straight road at the other car's speed.
            // A new manoeuvre still needs the full 62 m on each side.
            if straight
                || (only_partner
                    && approaching
                    && pos.yielding
                    && forward > LANE_SPEED
                    && speed < forward
                    && lane.straight_for(progress, sin, cos, 2. * forward))
            {
                let length = body.half_length + other.half_length;
                let width = body.half_width + other.half_width;
                // At 0.65 m/s it takes about two seconds to close the
                // normal gap. Keep the regular controls below this rate.
                let [x, y] = lane.line.point(progress);
                let dx = x - other.center[0];
                let dy = y - other.center[1];
                let ahead = dx * cos + dy * sin;
                let across = side * (dx * sin - dy * cos);
                // Project the lead to the time the other car reaches
                // our lane centre. Multiply by the positive closing speed
                // to compare distances without division.
                let gain = speed - forward;
                // When the cars run at almost the same speed, keep the
                // normal controls for a car that only passes the tail.
                // A brake or a return from a steering correction can
                // bring the tail into its path. Reserve 0.75 m for this
                // motion. A car falling back quickly can still need room.
                let near_tail = ahead >= body.half_length
                    && gain <= 0.6 * closing
                    && gain * across >= (length - ahead - 0.75) * closing;
                // A short change of the steering target can swing our
                // tail back towards the nose of a car behind us. Check
                // the lead at normal row spacing before we start to move.
                let initial_lead = ahead - gain * (2. * OFFSET_M - across) / closing;
                let passes_behind = || {
                    // At first possible side contact, project the distance
                    // between the centres onto the other car's forward
                    // axis. Include the angle of both rectangular bodies.
                    let angle = other.yaw - heading;
                    let sin = angle.sin().abs();
                    let cos = angle.cos().abs();
                    let side_at =
                        body.half_width + other.half_width * cos + other.half_length * sin;
                    let front = other.half_length + body.half_length * cos + body.half_width * sin;
                    let ahead_at = ahead + (across - side_at) * gain / closing;
                    // A small change of speed can move the projected nose
                    // past the tail. Keep the usual controls for a close
                    // pass if the distance is increasing. Allow more
                    // movement when the other car already started behind.
                    let margin = if initial_lead > 1.55 { 0.30 } else { 0.06 };
                    gain * cos > closing * sin && ahead_at * cos + side_at * sin >= front - margin
                };
                // Braking for a faster car on the other side can put our
                // tail in the path of the row partner. Keep the pace only
                // if both body projections clear. Reserve 0.30 m in both
                // directions for a change of heading. Do not interrupt
                // an existing brake request.
                let behind = passes_behind();
                // Estimate the turn rate at the local pace. Assume that
                // the partner follows its velocity and has a constant
                // acceleration vector. Then yaw rate times speed squared
                // stays constant even as the partner slows down. Limit
                // the estimated swing of the nose over one second.
                let turn = other.yaw_rate.abs() * (forward * forward + closing * closing);
                if straight
                    && self.commands[i].brake == 0.
                    && ahead > 0.
                    && turn * other.half_length <= 0.30 * speed * speed
                    && behind
                    && gain * (across - width - 0.30) > (length + 0.30 - ahead) * closing
                {
                    crossings[i].pass_side = -side;
                }
                const MIN_CLOSING_MPS: f64 = 0.65;
                let crossing = closing > MIN_CLOSING_MPS
                    && forward > 10.
                    && (-1.0..STOP_GAP_M - 0.5).contains(&ahead)
                    && !near_tail
                    && !behind
                    && (1.0..2. * OFFSET_M - 0.01).contains(&across);
                // A late steering input can move the tail into the path
                // of the other car. Start with 0.7 m of side clearance.
                // During braking, require a gain of more than 2.5 m
                // for each metre the other car moves towards us.
                let braking = self.commands[i].brake > 0.;
                // Moving before the centres draw level can release
                // the brake while the other car still crosses in front.
                let can_start = ahead >= 0.
                    && across > width + 0.7
                    && initial_lead >= -1.
                    && (!braking || gain > 2.5 * closing);
                // An outside car can block the move. When it passes,
                // apply the start checks again before moving the tail.
                let space = if crossing && straight {
                    self.lateral_space(i, traffic, Clearance::Straight)
                } else {
                    0.
                };
                let can_shift = space != 0. && (pos.shift_allowed || can_start);
                crossings[i].shift_allowed = can_shift;
                if can_shift && across < 2. * OFFSET_M - 0.1 {
                    crossings[i].shift = space;
                }
                // Reserve part of the shift for steering delay. The actual
                // separation already includes any completed movement.
                let allowance = crossings[i].shift.abs().min(0.6);
                let remaining = (allowance - (lateral - across).max(0.)).max(0.);
                let clear = |ahead: f64, room: f64| {
                    let time = (room - width).max(0.) / closing;
                    ahead + (speed - forward) * time >= length
                };
                // A driver already on the brake must draw level before
                // we can release it from the pace of the rear row.
                pass = straight
                    && (lead >= 0. || (!braking && lead >= -0.5))
                    && lateral > 0.5
                    && clear(lead, lateral + remaining);
                if crossing {
                    // With a free path, let the usual brake control finish
                    // its stop or release as the other car falls behind.
                    // Do not start a second brake request at low speed.
                    // A rear row or a blocked outside limits that choice.
                    let constrained = pos.row_m < last || space == 0.;
                    let yield_now = constrained || pos.yielding || forward > LANE_SPEED;
                    // End this brake request when the tail is clear.
                    // Keep a lead above 1.55 m unless we gain less than
                    // 0.6 m per metre of side travel. At almost equal
                    // speeds the other car can still reach our tail.
                    // If there is space on the outside, the last row
                    // can keep moving when the other car will pass
                    // behind it. Check 0.7 m before the lane centre.
                    // A rear row can limit this gain.
                    // If it is too late to steer, compare our forward
                    // gain with the speed at which the side gap closes.
                    // Continue a yield only on straight road through the
                    // first possible contact. Allow for rounding at the
                    // minimum closing speed between reports.
                    let finish_yield = || {
                        only_partner
                            && pos.yielding
                            && !can_shift
                            && across <= width + 0.7
                            && forward > LANE_SPEED
                            && gain <= closing
                            && closing > MIN_CLOSING_MPS + 1e-6
                            && lane.straight(
                                progress + speed * (across - width).max(0.) / closing,
                                sin,
                                cos,
                            )
                    };
                    crossings[i].brake = yield_now
                        && ahead < length
                        && (ahead <= 1.55 || gain < 0.6 * closing || finish_yield())
                        && (pos.row_m < last
                            || (!can_shift && forward > LANE_SPEED)
                            || gain * (across - 0.7) < (length - ahead) * closing)
                        && !clear(ahead, across + allowance);
                }
            }
            if self.positions.len() < 2 || lateral.abs() >= 2. * OFFSET_M {
                continue;
            }

            // Even in the last row the tail can touch a car that turns
            // across the lane. Lane::clearance checks the outside space.
            crossings[i].behind = (1.0..STOP_GAP_M).contains(&lead)
                && (0.5..2. * OFFSET_M - 0.1).contains(&lateral)
                && closing > 0.5
                && forward + 5. < speed
                && speed > LANE_SPEED;

            if pos.row_m >= last || front.as_ref().is_some_and(|f| pos.row_m <= f.last_row_m) {
                continue;
            }
            // If the other car will fall a full stop gap behind within
            // one second, do not wait for the rear driver to catch up.
            let clear = lead > 0.
                && (lead + (speed - forward) > STOP_GAP_M
                    || lead > body.half_length + other.half_length)
                && (closing > 0.3 || lateral.abs() < body.half_width + other.half_width + 0.5)
                && lateral.abs() < 2. * OFFSET_M - 0.1;

            // The car directly behind the other driver can brake before
            // the gap opens. Allow for a sudden stop or for a car that
            // falls behind with little sideways movement.
            let early = lead < 3.
                && speed > LANE_SPEED
                && forward < speed - 0.6
                && ((report.slowing && closing > 0. && lead > -0.25)
                    || (lead > 0.25
                        // Overlap the 0.3 m/s test above. The turn of
                        // the road can raise the measured closing speed
                        // before the longitudinal gap reaches 6 m.
                        && closing.abs() < 0.5
                        && other.yaw_rate.abs() < 0.08
                        && forward < LANE_SPEED))
                && self
                    .positions
                    .iter()
                    .any(|p| p.row_m == pos.row_m + ROW_M && p.lane != pos.lane);

            // Let normal row correction resume as the gap opens. Request
            // only the speed needed for a stop gap 0.2 seconds from now.
            let request = forward + (STOP_GAP_M - lead) / 0.2;
            if (clear || early || pass) && request > 0. {
                front = Some(FrontRows {
                    last_row_m: pos.row_m,
                    request,
                    correction: f64::INFINITY,
                });
            }
        }
        front
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{driver::CircuitLine, dynamics::Vehicle};

    #[test]
    fn check_the_full_straight() {
        let line = CircuitLine::new(&[[0., 0.], [200., 0.]]).unwrap();
        let lane = Lane::new(&line, 0.).unwrap();
        assert!(lane.straight(80., 0., 1.));
        assert!(!lane.straight(60., 0., 1.));
        assert!(!lane.straight(140., 0., 1.));
        // The short bend can be ahead of the car or behind it.
        let curve =
            CircuitLine::new(&[[0., 0.], [84., 0.], [86., 0.4], [88., 0.], [240., 0.]]).unwrap();
        let lane = Lane::new(&curve, 0.).unwrap();
        assert!(!lane.straight(70., 0., 1.));
        assert!(!lane.straight(105., 0., 1.));
        assert!(lane.straight(160., 0., 1.));
    }

    #[test]
    fn outside_car_blocks_the_shift_in_either_lane() {
        let line = CircuitLine::new(&[[0., 0.], [120., 0.]]).unwrap();
        for side in [-1., 1.] {
            let lane = Lane::new(&line, -side * OFFSET_M).unwrap();
            let shift = |traffic: &[Body], local: &[Body]| {
                lane.clearance(
                    30.,
                    side,
                    18.,
                    traffic,
                    local.iter().copied(),
                    Clearance::Straight,
                )
            };
            assert_eq!(shift(&[], &[]), -side * 0.74);
            for (gap, speed) in [(0., 18.), (-8., 27.)] {
                let car = Body {
                    center: [30. + gap, -side * (OFFSET_M + 2.4)],
                    velocity: [speed, 0.],
                    ..Vehicle::default().body()
                };
                assert_eq!(shift(&[car], &[]), 0.);
                assert_eq!(shift(&[], &[car]), 0.);
            }
        }
    }
}
