//! Allow space for the tail of a fast car before it turns away.
//! This correction changes only the steering target on a straight.

use super::{
    crossing::{clears_before_braking, turn_clearance, CROSSING_GAIN_MPS, PACE, REPORT_S},
    Body, Clearance, RollingField, COAST_MARGIN_MPS, ROW_M, STOP_GAP_M, TARGET_KMH,
};
use crate::driver::{
    room_for_tail, CROSSING_TIME_S, FAST_PASS_MPS, LANE_SPEED, PARALLEL_CLEARANCE_M,
};
use crate::dynamics::HZ;

pub(super) const ROOM_M: f64 = 0.06;
const STEER_S: f64 = 0.30;
const PREVIEW_S: f64 = 0.5;
const PARALLEL: f64 = 1e-6;

#[derive(Debug, PartialEq)]
pub(super) struct SideInput {
    pub number: u16,
    pub offset: f64,
    pub pair_tick: Option<u64>,
    pub recovery: Option<Recovery>,
}

// A missing outside report cancels the pass. Keep only the source
// identities and the time limit for the return to the lane centre.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Recovery {
    inside: (u16, u16),
    outside: (u16, u16),
    last: u64,
}

impl Recovery {
    fn remaining(self, tick: u64) -> Option<f64> {
        // The first missing step follows the last step with both cars.
        let elapsed = tick.checked_sub(self.last)?.checked_sub(1)?;
        let remaining = REPORT_S - elapsed as f64 / f64::from(HZ);
        (remaining >= 0.).then_some(remaining)
    }

    fn matches(self, sources: &[(u16, u16)], tick: u64) -> bool {
        self.remaining(tick).is_some()
            && sources.len() == 2
            && sources.contains(&self.inside)
            && sources.contains(&self.outside)
    }
}

struct Approach {
    gap: f64,
    inside: f64,
    gain: f64,
    closing: f64,
    width: f64,
}

impl Approach {
    fn relative(
        other: &Body,
        [x, y]: [f64; 2],
        (sin, cos): (f64, f64),
        side: f64,
        speed: f64,
        width: f64,
    ) -> Self {
        let dx = other.center[0] - x;
        let dy = other.center[1] - y;
        Self {
            gap: dx * cos + dy * sin,
            inside: side * (dy * cos - dx * sin),
            gain: other.velocity[0] * cos + other.velocity[1] * sin - speed,
            closing: side * (other.velocity[0] * sin - other.velocity[1] * cos),
            width: width + other.half_width,
        }
    }

    fn tight_outside(&self) -> bool {
        // Do not use the diagonal check at the boundary. Allow for
        // rounding when projecting the position onto the lane.
        -self.inside + 1e-9 < self.width + ROOM_M * 0.5
    }

    // Keep the stop gap through the next report. If the side gap
    // opens, the tail must already have room to turn. Otherwise,
    // keep the full steering offset for the entire interval.
    fn can_start_late(&self, other: Body, speed: f64, space: f64, lateral: f64) -> bool {
        // The outside car has a negative lateral coordinate. Its
        // velocity along that axis is the negative of closing.
        let opening = lateral + self.closing;
        self.gap + REPORT_S * (self.gain + COAST_MARGIN_MPS) < -STOP_GAP_M
            && room_for_tail(other, speed + self.gain, space)
            && (opening > PARALLEL || space + opening.min(0.) * REPORT_S >= ROOM_M)
    }

    // Allow the shorter projection only while the side gap opens.
    // Require space for the tail at the next report and the full
    // offset before the outside car gets within the stop gap.
    fn opens_in_time(&self, other: Body, speed: f64, margin: f64, lateral: f64) -> bool {
        let opening = lateral + self.closing;
        let rate = self.gain + COAST_MARGIN_MPS;
        margin > 0.
            && opening > PARALLEL
            && rate > 0.
            && self.gap + rate * REPORT_S < -STOP_GAP_M
            && room_for_tail(other, speed + self.gain, margin + opening * REPORT_S)
            && margin + opening * ((-STOP_GAP_M - self.gap) / rate).min(PREVIEW_S) >= ROOM_M
    }

    // Before the outside car reaches the stop gap, the inside car
    // must fall at least one stop gap behind at the current speeds.
    fn opens_gap_before(&self, outside: &Approach, speed: f64, length: f64) -> bool {
        if outside.gain <= 2. || outside.inside >= 0. {
            return false;
        }
        let time = (-STOP_GAP_M - outside.gap).max(0.) / outside.gain;
        if self.gap + self.gain * time >= -STOP_GAP_M {
            return false;
        }
        let delta = PACE - speed;
        let gain_at_pace = outside.gain - delta;
        if gain_at_pace <= 2. {
            return false;
        }
        let level = (-outside.gap).max(0.) / gain_at_pace;
        // For a slower pass, the inside car can enter before we
        // have the full row. Use the same check as the speed plan.
        let forward = speed + self.gain;
        self.gap + (self.gain - delta) * level > -ROW_M
            || (gain_at_pace < FAST_PASS_MPS
                && forward < LANE_SPEED
                && clears_before_braking(length, forward, PACE))
    }

    // If the usual check fails, we can still prepare for a slower
    // pass. Start before the tail clears. Allow one report interval
    // to begin the correction, then keep it only for the same car.
    // For a fast crossing behind us, use the full gap check below.
    // The speed plan must check both leads again before coasting.
    fn can_prepare_gap(
        &self,
        outside: &Approach,
        speed: f64,
        length: f64,
        active: bool,
        crossing: bool,
    ) -> bool {
        let forward = speed + self.gain;
        let gain = outside.gain + speed - PACE;
        if outside.inside >= 0.
            || outside.gain <= 2.
            || gain <= 2.
            || gain >= FAST_PASS_MPS
            || forward >= LANE_SPEED
            || (!active && self.gap + self.gain * REPORT_S <= -length)
            || (!crossing && !clears_before_braking(length, forward, PACE - COAST_MARGIN_MPS))
        {
            return false;
        }
        // Allow for the local car to lose speed. The inside car
        // must be more than 6 m behind before the outside car gets
        // within 6 m. This also gives enough room at current speed.
        let time = (-STOP_GAP_M - outside.gap).max(0.) / (outside.gain + COAST_MARGIN_MPS);
        self.gap + (self.gain + COAST_MARGIN_MPS) * time < -STOP_GAP_M
    }

    // The inside car can clear the tail before it opens a full stop
    // gap. Check both ends of the pass at the lower speed. The speed
    // controller must still check the actual gap at lane entry.
    fn clears_during_pass(
        &self,
        outside: &Approach,
        speed: f64,
        length: f64,
        turn_gap: f64,
        in_position: bool,
    ) -> bool {
        let forward = speed + self.gain;
        let coast = speed.min(PACE) - COAST_MARGIN_MPS;
        let gain = coast - forward;
        let passing = speed + outside.gain - PACE;
        // Partial braking can hide a fast crossing in the steering
        // mode. Always check the speed difference directly.
        if speed < PACE - COAST_MARGIN_MPS
            || forward + CROSSING_GAIN_MPS < speed
            || !(STOP_GAP_M..FAST_PASS_MPS).contains(&passing)
            || outside.inside >= 0.
            || forward >= LANE_SPEED
            || gain <= 0.
            || !clears_before_braking(length, forward, PACE - COAST_MARGIN_MPS)
        {
            return false;
        }
        if !in_position {
            // Check beyond the usual preview before the first input.
            // Allow for a change of one steering offset during the
            // first input and one report interval of speed loss.
            let time = (turn_gap + ROOM_M + self.gap + COAST_MARGIN_MPS * REPORT_S) / -self.gain;
            if self.gap + self.gain * REPORT_S <= -length
                || self.inside - self.closing * time <= self.width + 0.30
            {
                return false;
            }
        }
        let rate = speed + outside.gain - coast;
        let lead = |at: f64| gain * (at - outside.gap).max(0.) / rate - self.gap;
        lead(-STOP_GAP_M) > length + 0.30 && lead(0.) > STOP_GAP_M && lead(STOP_GAP_M) > ROW_M
    }

    // On a straight we control our own steering. Use the current
    // projection plus one steering offset and the corner travel at
    // the current yaw rate. Keep the full radius for the other car.
    fn straight_gap(&self, local: &Body, other: &Body, heading: f64) -> f64 {
        let full = turn_clearance(local, other);
        if self.gain >= 0. {
            return full;
        }
        let radius = local.half_length.hypot(local.half_width);
        let time = ((full + self.gap + COAST_MARGIN_MPS * REPORT_S) / -self.gain).max(PREVIEW_S);
        let swing = radius * local.yaw_rate.abs() * time;
        let extent = local.extent_along(heading) + ROOM_M + swing;
        full - (radius - extent).max(0.)
    }

    // When the outside car leaves less than half the steering offset,
    // check the diagonal distance to the inside car. Keep its full
    // corner radius. Use the lane centre for both steering checks.
    fn corner_gap(&self, local: &Body, other: &Body, heading: f64, gap: f64, opening: bool) -> f64 {
        if self.closing <= PARALLEL || self.gain >= 0. || self.inside <= self.width + 0.30 {
            return gap;
        }
        // Include the first steering input in the time for the yaw estimate.
        let time =
            ((turn_clearance(local, other) + self.gap + ROOM_M + COAST_MARGIN_MPS * REPORT_S)
                / -self.gain)
                .max(PREVIEW_S);
        let radius = local.half_length.hypot(local.half_width);
        let swing = radius * local.yaw_rate.abs() * time;
        let across = heading + std::f64::consts::FRAC_PI_2;
        // At 0.30 m of side clearance, the inside car must already
        // clear the rear corner. Allow for steering on both axes.
        let transverse = local.extent_along(across);
        let lateral = self.width + 0.30 - transverse - ROOM_M - swing;
        let bound = other.half_length.hypot(other.half_width) + 0.30;
        if !(0.0..bound).contains(&lateral) {
            return gap;
        }
        let along = (bound.powi(2) - lateral.powi(2)).sqrt();
        // At constant relative velocity the squared distance is convex.
        // Require it to increase from the point of minimum clearance.
        if -self.gain * along <= self.closing * lateral {
            return gap;
        }
        // For a rotation by angle a, |x'| <= |x| + |y| * |a|.
        // The transverse extent bounds the increase along the road
        // per radian. Keep the full radius for sideways motion.
        let forward = if opening {
            transverse * local.yaw_rate.abs() * time
        } else {
            swing
        };
        gap.min(local.extent_along(heading) + ROOM_M + forward + along)
    }

    // At the instant the side clearance reaches 0.30 m, two circles
    // can give a tighter bound than independent corner projections.
    // Allow for both steering offsets and one report of speed loss
    // across the lane. clears_during_pass adds the initial allowances
    // along the road. Leave one physics step for the first input.
    fn circle_gap(&self, local: &Body, other: &Body, gap: f64) -> f64 {
        let lateral = self.width + 0.30 - 2. * ROOM_M - COAST_MARGIN_MPS * REPORT_S;
        let radius = turn_clearance(local, other);
        if !(0.0..radius).contains(&lateral) || self.gain >= 0. || self.closing <= PARALLEL {
            return gap;
        }
        let along = (radius.powi(2) - lateral.powi(2)).sqrt();
        if -self.gain * along <= self.closing * lateral {
            return gap;
        }
        gap.min(along - self.gain / f64::from(HZ))
    }

    // Keep the offset if the inside car falls behind during the pass.
    // Subtract one steering offset on each axis and allow for speed
    // loss through the next report. Use both full corner radii.
    fn separates(&self, local: &Body, other: &Body) -> bool {
        let gain = -self.gain - COAST_MARGIN_MPS;
        let along = -self.gap - ROOM_M - COAST_MARGIN_MPS * REPORT_S;
        let lateral = self.inside - ROOM_M;
        // At constant relative velocity the squared distance is convex.
        // Its derivative must already be positive at the reduced gaps.
        self.gap < -local.half_length - other.half_length
            && gain > 0.
            && lateral > 0.
            && self.closing >= -PARALLEL
            && along.hypot(lateral) > turn_clearance(local, other)
            && gain * along > self.closing * lateral
    }

    // A slower car can move towards the lane as it falls behind.
    // Check the side gap until the two cars can turn without contact.
    // Use the full preview if they do not separate in that time.
    fn clears_behind(&self, local: &Body, other: &Body, heading: f64) -> bool {
        self.clears_to(local, other, heading, turn_clearance(local, other))
    }

    fn clears_to(&self, local: &Body, other: &Body, heading: f64, clearance: f64) -> bool {
        if self.gap >= 0. || self.inside <= 0. || self.gain > 0. || self.closing <= PARALLEL {
            return false;
        }
        let remaining = self.gap + clearance;
        if remaining < 0. {
            return true;
        }
        let time = if self.gain < 0. {
            (remaining / -self.gain).min(PREVIEW_S)
        } else {
            PREVIEW_S
        };
        self.side_clearance(local, other, heading, time, 0.)
    }

    fn side_clearance(
        &self,
        local: &Body,
        other: &Body,
        heading: f64,
        time: f64,
        local_swing: f64,
    ) -> bool {
        let swing = other.half_length.hypot(other.half_width) * other.yaw_rate.abs() * time;
        // Allow for the present angle of both cars. Keep at least two
        // steering offsets between the corners during the correction.
        let across = heading + std::f64::consts::FRAC_PI_2;
        let corners = local.extent_along(across) + other.extent_along(across);
        let required = (self.width + 0.30).max(corners + 2. * ROOM_M);
        self.inside - self.closing.max(0.) * time > required + swing + local_swing
    }

    // Use the range of the bend check. A distant car or a car moving
    // away from the lane must not cancel the gap during full braking.
    fn crosses_ahead(&self, speed: f64, other: &Body) -> bool {
        if self.gap < STOP_GAP_M || self.closing < PARALLEL || self.inside < 0. {
            return false;
        }
        let range = STOP_GAP_M + PREVIEW_S * (speed + other.velocity[0].hypot(other.velocity[1]));
        self.gap <= range && self.inside <= range
    }

    // Other traffic must stay clear during the steering input.
    // On the inside, also allow for rotation of the body.
    fn clear(&self, other: &Body) -> bool {
        let end = self.gap + PREVIEW_S * self.gain;
        if self.gap.min(end) >= STOP_GAP_M || self.gap.max(end) <= -STOP_GAP_M {
            return true;
        }
        let swing = other.half_length.hypot(other.half_width) * other.yaw_rate.abs() * PREVIEW_S;
        let side = self.inside - PREVIEW_S * self.closing.max(0.);
        side > self.width + 0.30 + swing
    }

    // Do not move towards a car beside us. A car behind the stop gap
    // can already be in our lane or still be moving into it.
    fn in_line(&self, forward: f64, rate: f64, half_length: f64) -> bool {
        if self.gap >= STOP_GAP_M {
            return true;
        }
        if self.gap >= -STOP_GAP_M {
            return false;
        }
        let limit = self.width - PARALLEL_CLEARANCE_M;
        if self.inside.abs() < limit {
            return true;
        }
        // For a small overlap or an entry, keep the stop gap now and
        // require an extra quarter of a car length after we steer. If
        // the gap decreases, check it at the end of the longer preview.
        let time = if self.gain > 0. { PREVIEW_S } else { STEER_S };
        if self.gap + time * self.gain >= -STOP_GAP_M - half_length * 0.5
            || self.inside <= 0.
            || forward <= 0.
        {
            return false;
        }
        // The car can straighten with only part of its width in our
        // lane. Keep the space unless it moves away from the lane.
        if self.inside < self.width && self.closing >= -PARALLEL {
            return true;
        }
        if self.gain > 0. || self.closing <= 0. || rate <= 0. {
            return false;
        }

        // At constant speed and turn rate the lateral travel until the
        // heading is parallel is (speed - forward) / rate. The other
        // car must enter within the steering time and stay in our lane
        // when it straightens. Stop the prediction at that heading.
        let speed = forward.hypot(self.closing);
        let travel = self.closing.powi(2) / ((speed + forward) * rate);
        let turn = (rate * STEER_S).min(self.closing.atan2(forward));
        let entry = (self.closing * turn.sin() - 2. * forward * (turn * 0.5).sin().powi(2)) / rate;
        self.inside - entry < self.width && (self.inside - travel).abs() < self.width
    }
}

impl RollingField {
    // Hold the actual offset for one missing outside report. Never
    // increase the target or renew the timer with only one car.
    pub(super) fn hold_offset(&self, i: usize, traffic: &[Body]) -> Option<(f64, Recovery)> {
        let pos = &self.positions[i];
        let previous = pos.recovery?;
        let [other] = traffic else { return None };
        let remaining = previous.remaining(self.samples()[i].tick)?;
        if remaining <= 0. || self.relay_sources != [previous.inside] {
            return None;
        }
        let local = self.field.cars()[i].body();
        let lane = &self.lanes[pos.lane];
        let progress = lane.distance(pos.s);
        let heading = lane.line.heading(progress);
        let (sin, cos) = heading.sin_cos();
        let [x, y] = lane.line.point(progress);
        let offset = (local.center[1] - y) * cos - (local.center[0] - x) * sin;
        let side = if pos.lane == 0 { -1. } else { 1. };
        let speed = self.field.cars()[i].state().speed_mps;
        let partner = Approach::relative(other, [x, y], (sin, cos), side, speed, local.half_width);
        if !(0.0..=ROOM_M).contains(&(side * offset))
            || !lane.straight_for(progress, sin, cos, speed * STEER_S)
            || partner.gap >= 0.
            || partner.gain >= 0.
            || !partner.side_clearance(
                &local,
                other,
                heading,
                remaining,
                local.half_length.hypot(local.half_width) * local.yaw_rate.abs() * remaining,
            )
        {
            return None;
        }
        Some((offset, previous))
    }

    pub(super) fn side_room(
        &self,
        i: usize,
        traffic: &[Body],
        numbers: &[u16],
        mode: Option<Clearance>,
    ) -> Option<SideInput> {
        let braking = mode == Some(Clearance::Bend);
        let crossing = mode == Some(Clearance::CrossingBehind);
        let pos = &self.positions[i];
        let car = &self.field.cars()[i];
        let speed = car.state().speed_mps;
        if speed < 5. || traffic.len() != numbers.len() || (braking && pos.side_pass.is_none()) {
            return None;
        }

        // Measure from the lane centre. Using the car position here
        // would reduce the correction as soon as the driver moves.
        let lane = &self.lanes[pos.lane];
        let progress = lane.distance(pos.s);
        let heading = lane.line.heading(progress);
        let (sin, cos) = heading.sin_cos();
        let [x, y] = lane.line.point(progress);
        let side = if pos.lane == 0 { -1. } else { 1. };
        let width = car.body().half_width;
        let relative =
            |other: &Body| Approach::relative(other, [x, y], (sin, cos), side, speed, width);
        let pair = pos.rear_reserve.and_then(|plan| plan.relay_pair(numbers));
        let tick = self.samples()[i].tick;
        let previous = pos
            .recovery
            .filter(|p| p.matches(&self.relay_sources, tick));
        let mut first_input = false;
        let mut pass = None;
        let mut need_fresh_pair = false;
        let mut prepare_gap = false;
        let mut pair_tick = None;
        let mut crossing_ahead = false;
        let mut clears_gap = false;
        for (index, (other, &number)) in traffic.iter().zip(numbers).enumerate() {
            let a = relative(other);
            let margin = -a.inside - a.width;
            if !(0.0..ROOM_M).contains(&margin)
                || a.gain <= 2.
                || a.gain + speed <= TARGET_KMH / 3.6 + 2.
                || a.gap >= STOP_GAP_M
                || a.gap + a.gain * CROSSING_TIME_S <= -STOP_GAP_M
                || a.closing.abs() >= PARALLEL
                || other.yaw_rate != 0.
                || (other.yaw - heading).sin().abs() >= PARALLEL
                || (other.yaw - heading).cos() <= 0.
            {
                if braking && a.crosses_ahead(speed, other) {
                    if a.inside < a.width - PARALLEL_CLEARANCE_M {
                        return None;
                    }
                    crossing_ahead = true;
                }
                // The relay estimate already predicts the lane entry.
                // Require the full stop gap for the entire preview.
                if pair.is_some_and(|(partner, _)| partner == number)
                    && a.inside > 0.
                    && a.closing >= -PARALLEL
                    && a.gap + a.gain.max(0.) * PREVIEW_S < -STOP_GAP_M
                {
                    // The inside car has cleared the row. Use the full
                    // offset if its corners continue to move away and
                    // the outside car still leaves less than half of it.
                    if traffic.len() == 2
                        && !crossing
                        && !braking
                        && relative(&traffic[1 - index]).tight_outside()
                        && a.separates(&car.body(), other)
                    {
                        prepare_gap = true;
                    }
                    continue;
                }
                // Both cars must still be in the same relay pair. Do not
                // start a correction or override a brake correction here.
                if !braking
                    && !crossing
                    && pos.side_pair_tick.is_some()
                    && pair.is_some_and(|(partner, outside)| {
                        partner == number && pos.side_pass == Some(outside)
                    })
                    && a.separates(&car.body(), other)
                {
                    prepare_gap = true;
                    pair_tick = pos.side_pair_tick;
                    continue;
                }
                // Keep the steering offset during an existing pass if
                // the inside car stops its move with space to spare.
                if traffic.len() == 2
                    && pos.side_pass == Some(numbers[1 - index])
                    && pos.side_pair_tick.is_some()
                    && a.gap < -car.body().half_length - other.half_length
                    && a.inside > 0.
                    && a.closing >= -PARALLEL
                    && {
                        let across = heading + std::f64::consts::FRAC_PI_2;
                        let corners = car.body().extent_along(across) + other.extent_along(across);
                        let swing = other.half_length.hypot(other.half_width)
                            * other.yaw_rate.abs()
                            * PREVIEW_S;
                        a.inside - PREVIEW_S * a.closing.max(0.)
                            > (a.width + 0.30).max(corners + 2. * ROOM_M) + swing
                    }
                {
                    prepare_gap = true;
                    pair_tick = pos.side_pair_tick;
                    continue;
                }
                if traffic.len() == 2
                    && speed + a.gain > 0.
                    && self.relay_sources.len() == 2
                    && self.relay_sources.iter().all(|(n, _)| numbers.contains(n))
                    && self
                        .schedule
                        .as_ref()
                        .and_then(|plan| plan.partner_report(self.samples()[i].slot))
                        .is_some_and(|report| {
                            report.index == index
                                && (pos.side_pass == Some(numbers[1 - index])
                                    || (report.measured && report.entry_turn.rate_rps == 0.))
                        })
                {
                    let outside = relative(&traffic[1 - index]);
                    let local = car.body();
                    let length = local.half_length + other.half_length;
                    let active = pos.side_pass == Some(numbers[1 - index]);
                    if a.clears_behind(&local, other, heading) {
                        if a.opens_gap_before(&outside, speed, length) {
                            continue;
                        }
                        if a.can_prepare_gap(&outside, speed, length, active, crossing) {
                            prepare_gap = true;
                            continue;
                        }
                    }
                    // When both reports return, use the actual offset.
                    // The previous steering target can be out of date.
                    let [cx, cy] = car.body().center;
                    let offset = side * ((cy - y) * cos - (cx - x) * sin);
                    let margin = -outside.inside - outside.width + offset;
                    let room = room_for_tail(traffic[1 - index], speed + outside.gain, margin);
                    let straight = a.straight_gap(&local, other, heading);
                    let clearance = if outside.tight_outside() {
                        let lateral = side * (local.velocity[1] * cos - local.velocity[0] * sin);
                        let opening = !active
                            && !room
                            && outside.opens_in_time(traffic[1 - index], speed, margin, lateral);
                        a.corner_gap(&local, other, heading, straight, opening)
                    } else {
                        straight
                    };
                    if !crossing && a.clears_to(&local, other, heading, clearance) {
                        let pass = a.clears_during_pass(
                            &outside,
                            speed,
                            length,
                            clearance,
                            active || room,
                        );
                        // The first input needs a full preview plus a lost
                        // report and its replacement. Only the same pair
                        // can resume the input during that interval.
                        let ready = previous.is_some()
                            || (offset.abs() < PARALLEL
                                && a.inside - a.closing * (PREVIEW_S + 2. * REPORT_S)
                                    > a.width + 0.30);
                        // Reserve at least one report's fraction of the
                        // tail swing before starting the correction.
                        let initial = !pass
                            && !active
                            && !room
                            && clearance < straight
                            && ready
                            && outside.gap + REPORT_S * (outside.gain + COAST_MARGIN_MPS)
                                < -STOP_GAP_M
                            && room_for_tail(
                                traffic[1 - index],
                                speed + outside.gain,
                                ((-outside.inside - outside.width) * PREVIEW_S / REPORT_S)
                                    .min(PARALLEL_CLEARANCE_M),
                            )
                            && a.clears_during_pass(
                                &outside,
                                speed,
                                length,
                                a.circle_gap(&local, other, clearance),
                                false,
                            );
                        if pass || initial {
                            first_input = initial;
                            prepare_gap = true;
                            pair_tick = Some(tick);
                            continue;
                        }
                    }
                }
                if !a.in_line(speed + a.gain, side * other.yaw_rate, other.half_length)
                    || !a.clear(other)
                {
                    return None;
                }
                continue;
            }
            // The first steering input moves our tail out. For a
            // confirmed pair, require the stop gap now and two steering
            // offsets between the bumpers after one report interval.
            let late = a.gap + STEER_S * a.gain >= -STOP_GAP_M;
            let room = pair.is_some_and(|(_, outside)| outside == number)
                && a.gap < -STOP_GAP_M
                && a.gap + 0.1 * a.gain < -car.body().half_length - other.half_length - 2. * ROOM_M;
            // Check the actual space again when both cars return.
            // Only an early entry can resume within the stop gap.
            // The outside nose must stay behind our centre for 100 ms.
            let resume = pair.is_some_and(|(_, outside)| outside == number)
                && (a.gap < -STOP_GAP_M || pos.rear_reserve.is_some_and(|v| v.early_entry()))
                && a.gap + 0.1 * a.gain < -other.half_length
                && speed + a.gain - TARGET_KMH / 3.6 < FAST_PASS_MPS
                && {
                    let [cx, cy] = car.body().center;
                    let offset = side * ((cy - y) * cos - (cx - x) * sin);
                    room_for_tail(*other, speed + a.gain, margin + offset)
                };
            if pass.is_some() || (braking && pos.side_pass != Some(number)) {
                return None;
            }
            if late && !room && !resume && pos.side_pass != Some(number) {
                // The outside report can return after steering stops.
                // Allow for speed loss before the next report.
                let body = car.body();
                let [cx, cy] = body.center;
                let offset = side * ((cy - y) * cos - (cx - x) * sin);
                let lateral = side * (body.velocity[1] * cos - body.velocity[0] * sin);
                if !a.can_start_late(*other, speed, margin + offset, lateral)
                    && !(previous.is_some_and(|p| p.outside.0 == number)
                        && a.opens_in_time(*other, speed, margin + offset, lateral))
                {
                    return None;
                }
                need_fresh_pair = true;
            }
            clears_gap = a.gap + PREVIEW_S * a.gain >= STOP_GAP_M;
            pass = Some((number, side * (ROOM_M - margin)));
        }
        // Never steer towards a car crossing behind us on the
        // basis of the outside car alone. Require both reports
        // and the checks for corner clearance and time to steer.
        if crossing && !prepare_gap {
            return None;
        }
        // Check this after both cars, in either report order. A new
        // input needs a measured partner and a clear path past it.
        if need_fresh_pair && pair_tick != Some(self.samples()[i].tick) {
            return None;
        }
        // Use the full steering offset to prepare the gap. Do this
        // after both checks so that report order cannot change it.
        let (number, offset) = pass?;
        let recovery = if first_input {
            let sources = &self.relay_sources;
            Some(Recovery {
                inside: *sources.iter().find(|v| v.0 != number)?,
                outside: *sources.iter().find(|v| v.0 == number)?,
                last: tick,
            })
        } else {
            previous
                .filter(|p| {
                    pair_tick.is_some() && p.outside.0 == number && pos.side_pass == Some(number)
                })
                .map(|p| Recovery { last: tick, ..p })
        };
        let input = SideInput {
            recovery,
            number,
            offset: if prepare_gap { side * ROOM_M } else { offset },
            pair_tick,
        };
        // Do not keep steering towards a crossing car if the outside
        // car needs more than the preview time to complete the pass.
        if crossing_ahead && !clears_gap {
            return None;
        }
        // Do not steer back into the tail of the same car before
        // the bend. Keep at least the full crossing time on the straight.
        let continuing =
            pair.is_some_and(|(_, outside)| outside == number && pos.side_pass == Some(outside));
        let preview = if continuing { CROSSING_TIME_S } else { 2. };
        if !lane.straight_for(progress, sin, cos, preview * speed) {
            return None;
        }
        self.field
            .cars()
            .iter()
            .enumerate()
            .all(|(j, other)| {
                if i == j {
                    return true;
                }
                let body = other.body();
                relative(&body).clear(&body)
            })
            .then_some(input)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rolling::{Phase, Road};

    #[test]
    fn keep_the_offset_for_one_report_only_for_the_same_cars() {
        let line = [[0., 0.], [500., 0.]];
        let road = Road::new(&line, 6.).unwrap();
        for (slot, side) in [(1, -1.), (2, 1.)] {
            let mut field = RollingField::new(&[slot], &line, 120., &road).unwrap();
            for _ in 0..3 * HZ {
                field.step(Phase::Formation).unwrap();
            }
            let now = field.samples()[0].tick;
            let interval = (REPORT_S * f64::from(HZ)) as u64;
            let id = Recovery {
                inside: (13, 4),
                outside: (17, 7),
                last: now - interval,
            };
            let same = [id.outside, id.inside];
            assert!(id.matches(&same, now + 1));
            assert!(!id.matches(&same, now + 2));
            assert!(!id.matches(&same, id.last));
            assert!(!id.matches(&[(13, 5), id.outside], now));
            assert!(!id.matches(&[id.inside, (17, 8)], now));
            let car = field.field.cars()[0].body();
            let partner = Body {
                center: [car.center[0] - 2., car.center[1] + side * 3.],
                velocity: [car.velocity[0] - 3., -side * 0.8],
                ..car
            };
            field.positions[0].recovery = Some(id);
            field.relay_sources = vec![id.inside];
            let (offset, saved) = field.hold_offset(0, &[partner]).unwrap();
            assert!(offset.abs() < PARALLEL);
            assert_eq!(saved, id);
            assert!(field
                .hold_offset(
                    0,
                    &[Body {
                        velocity: car.velocity,
                        ..partner
                    }]
                )
                .is_none());
            field.relay_sources = vec![(13, 5)];
            assert!(field.hold_offset(0, &[partner]).is_none());
            field.relay_sources = vec![id.inside];
            field.positions[0].recovery = Some(Recovery {
                last: id.last - 1,
                ..id
            });
            assert!(field.hold_offset(0, &[partner]).is_none());

            // The centres have enough space. An angled front corner or
            // a turn during the missing report can close the side gap.
            field.positions[0].recovery = Some(Recovery {
                last: now - 1,
                ..id
            });
            let near = Body {
                center: [car.center[0] - 3.9, car.center[1] + side * 2.395],
                velocity: [car.velocity[0] - 3.86, -side * 0.8],
                ..partner
            };
            assert!(field.hold_offset(0, &[near]).is_some());
            for hazard in [
                Body {
                    yaw: -side * 0.134,
                    ..near
                },
                Body {
                    yaw: -side * 0.16,
                    ..near
                },
                Body {
                    yaw_rate: -side * 0.1,
                    ..near
                },
            ] {
                assert!(field.hold_offset(0, &[hazard]).is_none());
            }
        }
    }

    #[test]
    fn start_only_with_clear_space_and_continue_only_for_the_same_car() {
        let line = [[0., 0.], [500., 0.]];
        let road = Road::new(&line, 6.).unwrap();
        for (slot, side) in [(1, -1.), (2, 1.)] {
            let mut field = RollingField::new(&[slot], &line, 120., &road).unwrap();
            for _ in 0..3 * crate::dynamics::HZ {
                field.step(Phase::Formation).unwrap();
            }
            let car = field.field.cars()[0].body();
            let at = |gap: f64, offset: f64| Body {
                center: [car.center[0] + gap, car.center[1] + side * offset],
                velocity: [27., 0.],
                ..car
            };
            let far = at(-10. - 0.5 * (27. - car.velocity[0]), -2.02);
            let near = at(-6.1, -2.02);
            let beside = at(1., -2.02);
            let inside = at(0., 2.1);
            let front = at(12., 1.);
            let check = |f: &RollingField, b: Body, n: u16| f.side_room(0, &[b], &[n], None);
            let input = check(&field, far, 20).unwrap();
            assert_eq!(input.number, 20);
            assert!((input.offset - side * 0.04).abs() < 1e-9);
            assert_eq!(input.pair_tick, None);
            // The outside report alone must not cause a correction
            // towards a car that crosses behind us.
            assert!(field
                .side_room(0, &[far], &[20], Some(Clearance::CrossingBehind))
                .is_none());
            assert!(check(&field, near, 20).is_none());
            assert!(check(&field, beside, 20).is_none());
            field.positions[0].side_pass = Some(20);
            assert!(check(&field, near, 20).is_some());
            assert!(check(&field, beside, 21).is_none());
            assert!(field
                .side_room(0, &[beside, inside], &[20, 30], None)
                .is_none());
            assert!(field
                .side_room(0, &[beside, far], &[20, 21], None)
                .is_none());
            assert!(field
                .side_room(0, &[front, beside], &[30, 20], None)
                .is_some());
            assert!(check(&field, at(6.1, -2.02), 20).is_none());
            assert!(check(&field, at(1., -2.09), 20).is_none());
            assert!(check(
                &field,
                Body {
                    yaw_rate: 0.2,
                    ..beside
                },
                20
            )
            .is_none());
            assert!(check(
                &field,
                Body {
                    velocity: [27., 0.5],
                    ..beside
                },
                20
            )
            .is_none());
            field.step(Phase::Formation).unwrap();
            assert_eq!(field.positions[0].side_pass, None);
        }
    }

    #[test]
    fn hold_the_gap_under_braking_only_for_a_pass_that_can_finish_in_time() {
        let line = [[0., 0.], [500., 0.]];
        let road = Road::new(&line, 6.).unwrap();
        for (slot, side) in [(1, -1.), (2, 1.)] {
            let mut field = RollingField::new(&[slot], &line, 120., &road).unwrap();
            for _ in 0..3 * crate::dynamics::HZ {
                field.step(Phase::Formation).unwrap();
            }
            let car = field.field.cars()[0].body();
            let outside = |gap: f64| Body {
                center: [car.center[0] + gap, car.center[1] - side * 2.02],
                velocity: [car.velocity[0] + 14., 0.],
                ..car
            };
            let crossing = |offset: f64| Body {
                center: [car.center[0] + 8., car.center[1] + side * offset],
                velocity: [car.velocity[0], -side * 0.5],
                ..car
            };
            let far = outside(-12.);
            assert!(field.side_room(0, &[far], &[20], None).is_some());
            assert!(field
                .side_room(0, &[far], &[20], Some(Clearance::Bend))
                .is_none());
            field.positions[0].side_pass = Some(20);
            assert!(field
                .side_room(0, &[far], &[21], Some(Clearance::Bend))
                .is_none());
            let distant = Body {
                center: [car.center[0] + 100., car.center[1] + side * 1.8],
                ..crossing(1.8)
            };
            let slow_pass = outside(-1.01);
            for other in [distant, crossing(100.), crossing(-1.8)] {
                assert!(field
                    .side_room(0, &[slow_pass, other], &[20, 30], Some(Clearance::Bend))
                    .is_some());
            }
            for (gap, offset, hold) in
                [(-0.99, 2.3, true), (-1.01, 2.3, false), (-0.99, 1.8, false)]
            {
                let a = outside(gap);
                let b = crossing(offset);
                let result = field.side_room(0, &[a, b], &[20, 30], Some(Clearance::Bend));
                assert_eq!(result.is_some(), hold);
                assert_eq!(
                    result,
                    field.side_room(0, &[b, a], &[30, 20], Some(Clearance::Bend))
                );
            }
        }
    }

    #[test]
    fn require_the_rear_gap_by_the_time_the_pass_starts() {
        let mut inside = Approach {
            gap: -4.,
            gain: -4.,
            closing: 0.5,
            width: 2.,
            inside: 3.,
        };
        let mut outside = Approach {
            gap: -11.,
            gain: 10.,
            closing: 0.,
            width: 2.,
            inside: -2.02,
        };
        assert!(!inside.opens_gap_before(&outside, TARGET_KMH / 3.6, 4.8));
        inside.gap = -4.01;
        assert!(inside.opens_gap_before(&outside, TARGET_KMH / 3.6, 4.8));
        inside.gap = -5.;
        assert!(!inside.opens_gap_before(&outside, TARGET_KMH / 3.6, 4.8));
        // A slower pass can leave the full row later. The same
        // manoeuvre with a longer body would leave too little room.
        outside.gain = 9.5;
        assert!(inside.opens_gap_before(&outside, TARGET_KMH / 3.6, 4.8));
        assert!(!inside.opens_gap_before(&outside, TARGET_KMH / 3.6, 5.));
        outside.gap = -5.;
        assert!(!inside.opens_gap_before(&outside, TARGET_KMH / 3.6, 4.8));
        inside.gap = -6.01;
        assert!(inside.opens_gap_before(&outside, TARGET_KMH / 3.6, 4.8));
        outside.inside = 2.02;
        assert!(!inside.opens_gap_before(&outside, TARGET_KMH / 3.6, 4.8));
    }

    #[test]
    fn allow_time_to_steer_and_check_the_gap_at_the_lower_speed() {
        let mut inside = Approach {
            gap: -4.,
            gain: 14.5 - PACE,
            closing: 0.8,
            width: 2.,
            inside: 3.,
        };
        let mut outside = Approach {
            gap: -10.,
            gain: 9.5,
            closing: 0.,
            width: 2.,
            inside: -2.02,
        };
        // At the current speed the lead reaches 6 m. When we allow
        // for coasting, the lead is less than 6 m.
        assert!(!inside.can_prepare_gap(&outside, PACE, 4.8, false, false));
        outside.gap = -11.;
        assert!(inside.can_prepare_gap(&outside, PACE, 4.8, false, false));
        inside.gap = -4.4;
        assert!(!inside.can_prepare_gap(&outside, PACE, 4.8, false, false));
        assert!(inside.can_prepare_gap(&outside, PACE, 4.8, true, false));
        inside.gain = 14.3 - PACE;
        assert!(!inside.can_prepare_gap(&outside, PACE, 4.8, true, false));
        assert!(inside.can_prepare_gap(&outside, PACE, 4.8, true, true));
        outside.gain = FAST_PASS_MPS;
        assert!(!inside.can_prepare_gap(&outside, PACE, 4.8, true, true));
        assert!(!inside.can_prepare_gap(&outside, PACE, 4.8, true, false));
    }

    #[test]
    fn reject_a_fast_crossing_even_if_partial_braking_changes_the_mode() {
        let inside = Approach {
            gap: -2.5,
            gain: 14.4 - PACE,
            closing: 0.8,
            width: 2.,
            inside: 3.,
        };
        let outside = Approach {
            gap: -12.,
            gain: 28.92 - PACE,
            closing: 0.,
            width: 2.,
            inside: -2.017,
        };
        // At a brake input of 0.02 the steering mode does not
        // indicate a crossing. The relative speed still exceeds 5 m/s.
        assert!(!inside.opens_gap_before(&outside, PACE, 4.8));
        assert!(!inside.can_prepare_gap(&outside, PACE, 4.8, false, false));
        for active in [false, true] {
            assert!(!inside.clears_during_pass(&outside, PACE, 4.8, 5.5, active));
        }
    }

    #[test]
    fn check_the_inside_car_beyond_the_first_half_second() {
        let mut inside = Approach {
            gap: -2.,
            gain: 15.2 - PACE,
            closing: 0.82,
            width: 2.,
            inside: 3.02,
        };
        let mut outside = Approach {
            gap: -14.9,
            gain: 28.92 - PACE,
            closing: 0.,
            width: 2.,
            inside: -2.02,
        };
        let body = crate::dynamics::Vehicle::default().body();
        let check = |a: &Approach, b: &Approach| {
            a.clears_during_pass(b, PACE, 4.8, turn_clearance(&body, &body), false)
        };
        assert!(!inside.opens_gap_before(&outside, PACE, 4.8));
        assert!(check(&inside, &outside));
        // The first half second is clear in both cases. With less
        // space, the corner can reach the lane before the tail clears.
        inside.inside = 2.95;
        assert!(inside.clears_behind(&body, &body, 0.));
        assert!(!check(&inside, &outside));
        inside.inside = 3.02;
        outside.gap = -13.;
        assert!(!check(&inside, &outside));
        outside.gap = -14.9;
        outside.gain = FAST_PASS_MPS;
        assert!(!check(&inside, &outside));
    }

    #[test]
    fn reserve_the_full_radius_for_the_other_car_on_a_straight() {
        let local = crate::dynamics::Vehicle::default().body();
        let a = Approach {
            gap: -3.6,
            inside: 2.67,
            gain: -4.,
            closing: 0.8,
            width: 2.,
        };
        for angle in [0., 0.25, -0.4] {
            let other = Body {
                yaw: angle,
                ..local
            };
            let gap = a.straight_gap(&local, &other, 0.);
            // Local projection 2.4 m, offset 0.06 m, other radius
            // 2.6 m and clearance 0.30 m.
            assert!((gap - 5.36).abs() < 1e-9);
            assert_eq!(a.clears_to(&local, &other, 0., gap), angle == 0.);
            assert!(!a.clears_behind(&local, &other, 0.));
            for rate in [-0.2, 0.2] {
                let turning = Body {
                    yaw_rate: rate,
                    ..local
                };
                assert_eq!(
                    a.straight_gap(&turning, &other, 0.),
                    turn_clearance(&turning, &other)
                );
            }
        }
    }

    #[test]
    fn keep_the_straight_check_at_three_centimetres() {
        let mut outside = Approach {
            gap: -10.,
            inside: -2.03,
            gain: 9.,
            closing: 0.,
            width: 2.,
        };
        assert!(!outside.tight_outside());
        outside.inside += 1e-12;
        assert!(!outside.tight_outside());
        outside.inside = -2.02999;
        assert!(outside.tight_outside());
        outside.inside = -2.03001;
        assert!(!outside.tight_outside());
    }

    #[test]
    fn keep_the_full_radius_and_require_an_increasing_corner_distance() {
        let local = crate::dynamics::Vehicle::default().body();
        let a = Approach {
            gap: -3.6,
            inside: 2.67,
            gain: -4.,
            closing: 0.8,
            width: 2.,
        };
        let check = |v: &Approach, car: &Body, angle: f64| {
            let other = Body {
                yaw: angle,
                ..local
            };
            let straight = v.straight_gap(car, &other, 0.);
            v.corner_gap(car, &other, 0., straight, false)
        };
        for angle in [0., 0.25, -0.4] {
            let gap = check(&a, &local, angle);
            assert!(gap < 5.36);
            // One steering offset on each axis. Require 0.30 m
            // outside the 2.60 m radius, at any partner heading.
            let along = gap - 2.4 - ROOM_M;
            let lateral = 2.30 - 1.0 - ROOM_M;
            assert!((along.hypot(lateral) - 2.90).abs() < 1e-9);
            let turning = Body {
                yaw_rate: 0.4,
                ..local
            };
            assert_eq!(check(&a, &turning, angle), turn_clearance(&turning, &local));
        }
        for other in [
            Approach { inside: 2.30, ..a },
            Approach { closing: 0., ..a },
            Approach { gain: -0.1, ..a },
            Approach { gain: 0., ..a },
        ] {
            assert_eq!(
                check(&other, &local, 0.),
                other.straight_gap(&local, &local, 0.)
            );
        }
    }

    #[test]
    fn bound_the_rotated_rear_corner_on_both_sides_of_a_straight() {
        let inside = Approach {
            gap: -4.,
            inside: 2.55,
            gain: -4.,
            closing: 0.82,
            width: 2.,
        };
        let other = crate::dynamics::Vehicle::default().body();
        for rate in [-0.04, 0.04] {
            let local = Body {
                yaw: 0.4,
                yaw_rate: rate,
                ..other
            };
            let straight = inside.straight_gap(&local, &other, local.yaw);
            let check = |opening| inside.corner_gap(&local, &other, local.yaw, straight, opening);
            let lead = check(true);
            assert!(lead < check(false));
            // The preview lasts 0.5 s. Check the entire turn at
            // 0.01 s intervals with one steering offset on each axis.
            for step in 0..=50 {
                let heading = local.yaw + rate * f64::from(step) * 0.01;
                let along = lead - local.extent_along(heading) - ROOM_M;
                let across = heading + std::f64::consts::FRAC_PI_2;
                let side = 2.30 - local.extent_along(across) - ROOM_M;
                assert!(along.hypot(side) >= 2.90);
            }
        }
    }

    #[test]
    fn allow_time_for_side_clearance_before_the_outside_car_arrives() {
        let body = crate::dynamics::Vehicle::default().body();
        let outside = Approach {
            gap: -10.,
            inside: -2.011,
            gain: 10.,
            closing: 0.,
            width: 2.,
        };
        let check = |a: &Approach, margin, speed| a.opens_in_time(body, 19., margin, speed);
        // The tail needs 48.23 mm at 29 m/s. There are 0.388 s
        // to get 60 mm before the longitudinal gap decreases to 6 m.
        assert!(check(&outside, 0.045, 0.04));
        assert!(!check(&outside, 0.043, 0.05));
        assert!(!check(&outside, 0.045, 0.038));
        assert!(!check(&outside, 0., 0.6));
        assert!(!check(&outside, 0.06, PARALLEL));
        assert!(!check(&outside, 0.06, -0.001));
        // At the measured speed the car stays outside the stop gap
        // for a report interval. With the speed allowance it does not.
        assert!(!check(
            &Approach {
                gap: -7.015,
                ..outside
            },
            0.059,
            0.04
        ));
        // Limit the estimate to half a second.
        assert!(!check(
            &Approach {
                gap: -15.,
                ..outside
            },
            0.05,
            0.015
        ));
    }

    #[test]
    fn require_space_for_the_tail_before_a_late_steering_input() {
        let body = crate::dynamics::Vehicle::default().body();
        let mut outside = Approach {
            gap: -8.,
            inside: -2.01,
            gain: 10.,
            closing: 0.,
            width: 2.,
        };
        let check = |a: &Approach, space, lateral| a.can_start_late(body, 19., space, lateral);
        // Do not use a future gain to clear the tail.
        assert!(!check(&outside, 0.04, 0.3));
        assert!(check(&outside, 0.055, 0.02));
        assert!(!check(&outside, 0.055, 0.));
        // Rounding on a rotated straight can give a small positive
        // projection. The outside car can also move in the same direction.
        assert!(!check(&outside, 0.055, f64::EPSILON * 4.));
        assert!(!check(&outside, 0.055, PARALLEL));
        outside.closing = -0.75 * PARALLEL;
        assert!(!check(&outside, 0.055, 1.5 * PARALLEL));
        outside.closing = 0.;
        assert!(check(&outside, ROOM_M, 0.));
        assert!(!check(&outside, ROOM_M, -0.001));
        assert!(check(&outside, 0.065, -0.04));
        assert!(!check(&outside, 0.065, -0.06));
        outside.gap = -STOP_GAP_M - REPORT_S * outside.gain;
        assert!(!check(&outside, ROOM_M, 0.1));
    }

    #[test]
    fn keep_the_offset_only_if_the_two_corner_circles_separate() {
        let body = crate::dynamics::Vehicle::default().body();
        let mut a = Approach {
            gap: -5.18,
            inside: 2.30,
            gain: -3.86,
            closing: 0.76,
            width: 2.,
        };
        let check = |v: &Approach| v.separates(&body, &body);
        assert!(check(&a));
        // The clearance includes 0.30 m between the two corner circles.
        // Check both sides of the boundary after the two allowances.
        let radius = turn_clearance(&body, &body);
        let limit = (radius.powi(2) - (a.inside - ROOM_M).powi(2)).sqrt()
            + ROOM_M
            + COAST_MARGIN_MPS * REPORT_S;
        a.gap = -limit + 0.001;
        assert!(!check(&a));
        a.gap = -limit - 0.001;
        assert!(check(&a));
        // The initial distance alone does not guarantee separation.
        a.gain = -0.5;
        assert!(!check(&a));
        a.closing = 0.;
        assert!(check(&a));
        a.gain = -COAST_MARGIN_MPS;
        assert!(!check(&a));
        a.gain = -4.;
        a.inside = -2.3;
        assert!(!check(&a));
        a.inside = 3.5;
        a.gap = -2. * body.half_length;
        assert!(!check(&a));
    }

    #[test]
    fn check_the_corners_until_the_slower_car_falls_behind() {
        let body = crate::dynamics::Vehicle::default().body();
        let mut a = Approach {
            gap: -4.5,
            inside: 2.56,
            gain: -4.,
            closing: 1.,
            width: 2.,
        };
        // The centres reach 5.5 m of separation in 0.25 s.
        assert!(a.clears_behind(&body, &body, 0.));
        a.inside = 2.54;
        assert!(!a.clears_behind(&body, &body, 0.));
        a.inside = 2.56;
        let mut other = body;
        other.yaw = 0.2;
        assert!(!a.clears_behind(&body, &other, 0.));
        other.yaw = 0.;
        other.yaw_rate = -0.1;
        assert!(!a.clears_behind(&body, &other, 0.));
        for gain in [-0.1, 0., 1.] {
            a.gain = gain;
            assert!(!a.clears_behind(&body, &body, 0.));
        }
        a.gain = -4.;
        a.gap = 1.;
        assert!(!a.clears_behind(&body, &body, 0.));
    }

    #[test]
    fn check_the_gap_and_the_end_of_a_lane_entry() {
        let mut car = Approach {
            gap: -8.,
            inside: 2.05,
            gain: -3.,
            closing: 0.6,
            width: 2.,
        };
        // A 0.05 rad/s turn gives about 0.24 m of lateral travel.
        assert!(car.in_line(15., 0.05, 2.4));
        assert!(!car.in_line(15., -0.05, 2.4));
        assert!(!car.in_line(15., 0., 2.4));
        // A faster turn keeps the car outside the lane.
        assert!(!car.in_line(15., 0.3, 2.4));
        // At 0.02 rad/s the car moves 0.1665 m in 0.30 s.
        car.inside = 2.16;
        assert!(car.in_line(15., 0.02, 2.4));
        car.inside = 2.17;
        assert!(!car.in_line(15., 0.02, 2.4));
        car.inside = 2.05;
        car.gain = 0.1;
        assert!(!car.in_line(15., 0.05, 2.4));
        car.gain = -3.;
        car.gap = -7.2;
        // The gap grows to 8.1 m during the steering input.
        assert!(car.in_line(15., 0.05, 2.4));
        car.gap = -6.29;
        assert!(!car.in_line(15., 0.05, 2.4));
        car.gap = -6.31;
        assert!(car.in_line(15., 0.05, 2.4));
    }

    #[test]
    fn require_extra_space_for_a_small_overlap_behind_the_row() {
        let mut car = Approach {
            gap: -8.,
            inside: 1.96,
            gain: 0.,
            closing: 0.,
            width: 2.,
        };
        assert!(car.in_line(15., 0., 2.4));
        car.closing = -0.01;
        assert!(!car.in_line(15., 0., 2.4));
        car.closing = 0.;
        car.inside = -1.96;
        assert!(!car.in_line(15., 0., 2.4));
        car.inside = 1.96;
        // A car that gains on us must keep 7.2 m for the full 0.5 s.
        car.gain = 1.59;
        assert!(car.in_line(15., 0., 2.4));
        car.gain = 1.61;
        assert!(!car.in_line(15., 0., 2.4));
        car.gain = -5.;
        car.gap = -6.;
        assert!(!car.in_line(15., 0., 2.4));
        car.gap = -6.01;
        assert!(car.in_line(15., 0., 2.4));
        // The car must enter the lane and still overlap it when straight.
        car.inside = 2.05;
        car.closing = 0.6;
        assert!(car.in_line(15., 0.12, 2.4));
        assert!(!car.in_line(15., 0.25, 2.4));
    }

    #[test]
    fn do_not_start_again_at_close_range_after_a_missing_report_or_id_change() {
        use crate::dynamics::HZ;
        use crate::rolling::{schedule::Schedule, Circuit, TrafficStep};
        let line = [[0., 0.], [500., 0.]];
        let road = Road::new(&line, 6.).unwrap();
        for (slot, side) in [(1, -1.), (2, 1.)] {
            for (lost, relay, replaced) in [
                (false, false, false),
                (true, false, false),
                (false, true, false),
                (false, true, true),
            ] {
                let mut field = RollingField::new(&[slot], &line, 120., &road).unwrap();
                field.schedule = Some(Schedule::new(
                    None,
                    Circuit {
                        shift_at_m: 480.,
                        lap_m: 240.,
                    },
                    field.samples(),
                    &field.lanes,
                    Some(220.),
                    0.,
                ));
                for _ in 0..3 * HZ {
                    field.step(Phase::Formation).unwrap();
                }
                let base = field.field.cars()[0].body();
                let mut reached = false;
                let mut checked = false;
                for tick in 0..3 * HZ {
                    let other = Body {
                        center: [
                            base.center[0] - 16. + 27. * f64::from(tick) / f64::from(HZ),
                            base.center[1] - side * 2.02,
                        ],
                        velocity: [27., 0.],
                        yaw: 0.,
                        yaw_rate: 0.,
                        ..base
                    };
                    let gap = other.center[0] - field.field.cars()[0].body().center[0];
                    let first = gap > -7. && !reached;
                    if first {
                        assert_eq!(field.positions[0].side_pass, Some(20));
                        reached = true;
                    }
                    if lost && first {
                        field.step(Phase::Formation).unwrap();
                    } else {
                        let report = [crate::rolling::EntryTurn {
                            server_id: if replaced && reached { 42 } else { 21 },
                            ..Default::default()
                        }];
                        let step = if relay {
                            TrafficStep::Relay(&[], &report)
                        } else {
                            TrafficStep::Measured(&[0.])
                        };
                        field
                            .step_with(Phase::Formation, None, &[other], &[20], step)
                            .unwrap();
                    }
                    if reached {
                        assert_eq!(
                            field.positions[0].side_pass,
                            (!lost && !replaced).then_some(20)
                        );
                        if gap >= -5. {
                            checked = true;
                            break;
                        }
                    }
                }
                assert!(checked);
            }
        }
    }
    #[test]
    fn keep_the_gap_with_parallel_traffic_on_a_rotated_straight() {
        let yaw = 0.4_f64;
        let (sin, cos) = yaw.sin_cos();
        let line = [[0., 0.], [500. * cos, 500. * sin]];
        let road = Road::new(&line, 6.).unwrap();
        for (slot, side) in [(1, -1.), (2, 1.)] {
            let mut field = RollingField::new(&[slot], &line, 120., &road).unwrap();
            for _ in 0..3 * crate::dynamics::HZ {
                field.step(Phase::Formation).unwrap();
            }
            field.positions[0].side_pass = Some(20);
            let car = field.field.cars()[0].body();
            let at = |gap: f64, offset: f64, speed: f64| Body {
                center: [
                    car.center[0] + gap * cos - side * offset * sin,
                    car.center[1] + gap * sin + side * offset * cos,
                ],
                velocity: [speed * cos, speed * sin],
                yaw,
                yaw_rate: 0.,
                ..car
            };
            let outside = at(0., -2.02, 27.);
            assert!(field
                .side_room(0, &[outside], &[20], Some(Clearance::Bend))
                .is_some());
            for speed in 18..=25 {
                let ahead = at(10., 1.8, f64::from(speed));
                assert!(
                    field
                        .side_room(0, &[outside, ahead], &[20, 30], Some(Clearance::Bend))
                        .is_some(),
                    "slot {slot} speed {speed}"
                );
            }
        }
    }
}
