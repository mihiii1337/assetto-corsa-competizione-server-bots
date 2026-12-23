//! Keep a rear row from braking a driver into the path of a car
//! that is crossing behind it. All distances refer to vehicle centres.
use super::{Body, Lane, RollingField, COAST_MARGIN_MPS, OFFSET_M, ROW_M, TARGET_KMH};
use crate::driver::{
    close_pass_offset, room_for_tail, FormationPass, RearGuard, BOX_SPEED, CROSSING_TIME_S,
    FAST_PASS_MPS, LANE_SPEED, PARALLEL_CLEARANCE_M, STOP_GAP_M, YIELD_SPEED,
};
use crate::dynamics::HZ;
use crate::field::MAX_CARS;

// At this speed it takes about two seconds to close the normal side gap.
const MIN_CLOSING_MPS: f64 = 0.65;
pub(super) const CROSSING_GAIN_MPS: f64 = 5.;
pub(super) const PACE: f64 = TARGET_KMH / 3.6;
const STRAIGHT_M: f64 = 62.;
const RESPONSE_S: f64 = 0.2;
const MATCH_ACCEL_MPS2: f64 = 6.;
const PARALLEL_MPS: f64 = 1e-6;
const MAX_TURN_AGE_S: f64 = 0.07;
pub(super) const REPORT_S: f64 = 0.1;

// The row controller starts braking when the lead exceeds the stop
// gap minus the gain during one response interval. Use the specified speed to
// check the clearance at the start of this brake input.
pub(super) fn clears_before_braking(length: f64, forward: f64, speed: f64) -> bool {
    let gain = (speed - forward - COAST_MARGIN_MPS).max(0.);
    STOP_GAP_M - gain * RESPONSE_S > length + 0.30
}

// The relay projects position along a tangent. Integrate lateral speed
// from measurement through the outside pass. Stop at the first parallel
// heading. Compare with the original gap before division by the turn rate.
fn enters_during_pass(
    initial: f64,
    forward: f64,
    closing: f64,
    rate: f64,
    age: f64,
    pass_time: f64,
) -> bool {
    if closing <= 0. || rate <= 0. || !(0.0..=MAX_TURN_AGE_S).contains(&age) {
        return false;
    }
    let angle = (rate * (age + pass_time)).min(closing.atan2(forward));
    let travel = closing * angle.sin() - 2. * forward * (0.5 * angle).sin().powi(2);
    travel > rate * initial
}

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub(super) enum OutsidePass {
    #[default]
    None,
    Blocked(u16),
    Resuming,
}

// Check if one more step of hard braking can use the space to
// match the partner speed. Include one report interval in both checks.
fn last_brake_step(space: f64, gain: f64) -> bool {
    let step = 1. / f64::from(HZ);
    let next_gain = gain - super::schedule::HARD_BRAKING_MPS2 * step;
    space + next_gain * (REPORT_S + step) <= next_gain.min(0.).powi(2) / (2. * MATCH_ACCEL_MPS2)
}

// A relay projects the position at the last velocity. A partner
// that straightens during the delay can now move across the road
// more slowly. Only use the measured delay. Do not assume that the
// turn continues after receipt or that the partner moves away.
fn closing_after_delay(
    forward: f64,
    closing: f64,
    angle: f64,
    side: f64,
    turn: super::EntryTurn,
) -> f64 {
    let rate = side * turn.rate_rps;
    let (sin, cos) = angle.sin_cos();
    // Require forward travel without slip. A change in body heading
    // alone does not give a new direction of travel.
    if rate <= 0.
        || closing <= 0.
        || side * sin >= 0.
        || forward * cos - side * closing * sin <= 0.
        || (forward * sin + side * closing * cos).abs() > 1e-5
    {
        return closing;
    }
    let (sin, cos) = (rate * turn.age_s).sin_cos();
    (closing * cos - forward * sin).max(0.)
}

// Only the same two cars can continue a pass when the row partner
// stops moving across the lane. Use numbers because report order can change.
#[derive(Clone, Copy, PartialEq)]
struct PassingPair {
    partner: u16,
    outside: u16,
}

// Keep the two numbers for one response interval. The tick changes
// only when both cars are present. Alternating omissions cannot
// extend the interval.
#[derive(Clone, Copy)]
pub(super) struct PassRecord {
    sources: Option<(u16, u16)>,
    close: bool,
    pair: PassingPair,
    tick: u64,
}

impl PassRecord {
    // Do not use a previous steering decision after a missing report
    // or if a different car now uses the same number.
    fn consecutive(self, pair: PassingPair, sources: Option<(u16, u16)>, tick: u64) -> bool {
        self.pair == pair
            && sources.is_some()
            && self.sources == sources
            && tick.checked_sub(self.tick) == Some(1)
    }

    fn keep(self, numbers: &[u16], tick: u64) -> bool {
        matches!(numbers, [n] if *n == self.pair.partner || *n == self.pair.outside)
            && tick
                .checked_sub(self.tick)
                .is_some_and(|age| age as f64 <= RESPONSE_S * f64::from(HZ))
    }
}

#[derive(Clone, Copy, PartialEq)]
enum GapMode {
    FullRow,
    RelayEntry,
    LimitedRelay(f64),
    EarlyEntry,
}

impl GapMode {
    fn is_relay(self) -> bool {
        matches!(self, Self::RelayEntry | Self::LimitedRelay(_))
    }
}

// Keep the pair, its mode and any matched speed for up to 0.2 s if one report stops.
// A single report cannot increase the target gap.
#[derive(Clone, Copy)]
pub(super) struct RearReserve {
    // Partner first, outside car second. A relay can reuse a race
    // number before the 200 ms allowance for missing reports ends.
    server_ids: Option<[u16; 2]>,
    matched_speed: Option<f64>,
    coast: bool,
    mode: GapMode,
    pair: PassingPair,
    until: u64,
}

impl RearReserve {
    // An early entry can start from two parallel relay reports.
    // Keep the rear gap if the same outside car then turns away.
    fn allow_relay_turn(&self) -> bool {
        self.mode.is_relay() || (self.mode == GapMode::EarlyEntry && self.server_ids.is_some())
    }

    // A missing report can preserve the speed limit. It cannot
    // supply a missing position for a steering correction.
    pub(super) fn relay_pair(&self, numbers: &[u16]) -> Option<(u16, u16)> {
        let PassingPair { partner, outside } = self.pair;
        (self.allow_relay_turn()
            && self.server_ids.is_some()
            && numbers.len() == 2
            && numbers.contains(&partner)
            && numbers.contains(&outside))
        .then_some((partner, outside))
    }

    pub(super) fn early_entry(&self) -> bool {
        self.mode == GapMode::EarlyEntry
    }

    pub(super) fn same_sources(&self, sources: &[(u16, u16)]) -> bool {
        let Some([partner, outside]) = self.server_ids else {
            return sources.is_empty();
        };
        !sources.is_empty()
            && sources.iter().all(|&(number, id)| {
                (number != self.pair.partner || id == partner)
                    && (number != self.pair.outside || id == outside)
            })
    }

    pub(super) fn record_sources(&mut self, sources: &[(u16, u16)]) {
        let id = |number| sources.iter().find(|p| p.0 == number).map(|p| p.1);
        if let (Some(partner), Some(outside)) = (id(self.pair.partner), id(self.pair.outside)) {
            self.server_ids = Some([partner, outside]);
        }
    }

    // The outside car must be able to draw level within one response
    // interval plus the maximum time between reports (100 ms).
    // The driver must already have the row gap at the partner speed.
    fn match_pace(&mut self, car: &OutsideCar, lead: f64, speed: f64, forward: f64) {
        // Allow for the loss of speed while the driver coasts.
        let gain = car.speed - (speed - COAST_MARGIN_MPS);
        let level = car.gap + gain * (RESPONSE_S + 0.1);
        self.matched_speed = (car.gap < 0.
            && level >= 0.
            && (lead - ROW_M).abs() <= RESPONSE_S * COAST_MARGIN_MPS
            && (speed - forward).abs() <= COAST_MARGIN_MPS)
            .then_some(forward);
    }

    // If the partner is still visible, use its current speed as an
    // additional limit. Allow for one interval of relative travel.
    fn partner_limit(&self, number: u16, lead: f64, speed: f64, forward: f64) -> Option<f64> {
        let limit = self.matched_speed?;
        (self.pair.partner == number
            && (lead - ROW_M).abs() <= 2. * RESPONSE_S * COAST_MARGIN_MPS
            && (speed - forward).abs() <= COAST_MARGIN_MPS)
            .then_some(limit.min(forward))
    }

    // Allow for the distance we gain as we match the partner speed
    // over one response interval.
    fn target_gap(self, gap: f64, gain: f64) -> f64 {
        match self.mode {
            GapMode::FullRow | GapMode::RelayEntry | GapMode::LimitedRelay(_) => ROW_M,
            GapMode::EarlyEntry => gap.max(ROW_M - gain.max(0.) * RESPONSE_S * 0.5),
        }
    }

    // A turn can end the parallel approach before the car passes.
    // Keep the extra row gap only while both cars are in the report.
    // Do not use the previous speed or give permission to pass.
    fn during_turn(self, car: &OutsideCar, partner: u16, tick: u64) -> Option<Self> {
        (self.pair.partner == partner
            && self.pair.outside == car.number
            && tick <= self.until
            && car.can_cause_braking()
            && car.gap > -2. * (car.speed - PACE)
            && car.gap < STOP_GAP_M)
            .then_some(Self {
                matched_speed: None,
                coast: false,
                until: tick.saturating_add(1),
                ..self
            })
    }

    // After the pass, reduce the extra gap only for the same pair.
    // Stop when the outside car gains one second of travel beyond
    // the stop gap. Require both reports on each subsequent step.
    fn release(self, car: &OutsideCar, partner: u16, tick: u64) -> Option<Self> {
        (self.mode == GapMode::EarlyEntry
            && self.pair.partner == partner
            && self.pair.outside == car.number
            && tick <= self.until
            && car.gap >= STOP_GAP_M
            && car.gap < STOP_GAP_M + car.speed
            && car.margin <= PARALLEL_CLEARANCE_M
            && car.can_cause_braking())
        .then_some(Self {
            until: tick.saturating_add(1),
            ..self
        })
    }

    fn keep(self, numbers: &[u16], tick: u64) -> bool {
        matches!(numbers, [n] if *n == self.pair.partner || *n == self.pair.outside)
            && tick < self.until
    }
}

// At constant velocity the smallest lead occurs at one end of the pass.
// Only motion along the straight changes the lead.
fn minimum_lead(
    driver: &Body,
    partner: &Body,
    (sin, cos): (f64, f64),
    lead: f64,
    time: f64,
) -> f64 {
    let dx = driver.velocity[0] - partner.velocity[0];
    let dy = driver.velocity[1] - partner.velocity[1];
    lead + (dx * cos + dy * sin).min(0.) * time
}

// The radius from each centre to the farthest corner allows any heading.
pub(super) fn turn_clearance(driver: &Body, partner: &Body) -> f64 {
    let radius = |car: &Body| car.half_length.hypot(car.half_width);
    radius(driver) + radius(partner) + 0.30
}

impl PassingPair {
    fn can_straighten(
        self,
        previous: Option<Self>,
        (driver, partner): (&Body, &Body),
        side: f64,
        closing: f64,
        time: f64,
        min_lead: f64,
    ) -> bool {
        // Reject a turn towards our path. A steady heading can continue.
        // For more than 0.30 m of nose movement, check the space for
        // both cars at any heading.
        previous == Some(self)
            // Projection can give parallel motion a small negative speed.
            && closing >= -PARALLEL_MPS
            && side * partner.yaw_rate >= 0.
            && (partner.half_length * partner.yaw_rate.abs() * time <= 0.30
                || min_lead > turn_clearance(driver, partner))
    }
}

// A missing partner report can leave a rear row in control of the
// brakes just before the nose of the partner reaches the local tail.
// Only the same outside car can keep the previous speed request.
#[derive(Clone, Copy)]
pub(super) struct ApproachCoast {
    number: u16,
    server_id: u16,
    tick: u64,
}

impl ApproachCoast {
    fn current(self, numbers: &[u16], source: Option<u16>, tick: u64) -> bool {
        numbers == [self.number]
            && source == Some(self.server_id)
            && tick
                .checked_sub(self.tick)
                .is_some_and(|age| age <= u64::from(HZ) / 5)
    }
}

// A parallel car on the side opposite the crossing. The gap is
// positive in front. The margin is the distance between the sides.
struct OutsideCar {
    number: u16,
    gap: f64,
    margin: f64,
    offset: f64,
    speed: f64,
}

impl OutsideCar {
    // Signed distance from the local centre to the outside tail.
    fn tail_gap(&self, outside: &Body, heading: f64) -> f64 {
        self.gap - outside.extent_along(heading)
    }

    fn parallel(
        body: &Body,
        other: &Body,
        number: u16,
        side: f64,
        heading: f64,
        (sin, cos): (f64, f64),
    ) -> Option<Self> {
        if other.yaw_rate != 0.
            || (other.velocity[0] * sin - other.velocity[1] * cos).abs() > PARALLEL_MPS
            || (other.yaw - heading).sin().abs() > 1e-6
        {
            return None;
        }
        Self::relative(body, other, number, side, (sin, cos))
    }

    fn turning_away(
        allow_relay_turn: bool,
        body: &Body,
        other: &Body,
        number: u16,
        side: f64,
        heading: f64,
        (sin, cos): (f64, f64),
    ) -> Option<Self> {
        // Check the heading and velocity independently. A car can slide.
        let (across, along) = (other.yaw - heading).sin_cos();
        let outward = side * (other.velocity[0] * sin - other.velocity[1] * cos);
        // A relay has no measured rate. Both directions must be
        // outside the tolerance for a parallel car.
        let relay = allow_relay_turn
            && other.yaw_rate == 0.
            && across.abs() > 1e-6
            && outward > PARALLEL_MPS;
        if (!relay && side * other.yaw_rate >= 0.)
            || side * across >= 0.
            || along <= 0.
            || outward <= 0.
        {
            return None;
        }
        Self::relative(body, other, number, side, (sin, cos))
    }

    fn relative(
        body: &Body,
        other: &Body,
        number: u16,
        side: f64,
        (sin, cos): (f64, f64),
    ) -> Option<Self> {
        let x = other.center[0] - body.center[0];
        let y = other.center[1] - body.center[1];
        let offset = side * (x * sin - y * cos);
        let margin = offset - body.half_width - other.half_width;
        (margin >= 1e-6).then_some(Self {
            number,
            gap: x * cos + y * sin,
            margin,
            offset,
            speed: other.velocity[0] * cos + other.velocity[1] * sin,
        })
    }

    fn can_cause_braking(&self) -> bool {
        self.speed > PACE + 2. && self.offset < crate::driver::FORMATION_REACH_M
    }

    fn passing(&self, speed: f64) -> bool {
        self.speed > speed + 2. && self.margin < 0.5
    }

    fn blocks_move(&self, speed: f64) -> bool {
        self.passing(speed) && (0.0..STOP_GAP_M).contains(&self.gap)
    }

    fn just_passed(&self, speed: f64, previous: OutsidePass) -> bool {
        // Allow up to 100 ms between position reports. An unrelated
        // car further ahead must not release the brake.
        previous == OutsidePass::Blocked(self.number)
            && self.passing(speed)
            && (STOP_GAP_M..STOP_GAP_M + 0.1 * (self.speed - speed)).contains(&self.gap)
    }

    // Check a pass on the straight before a bend. Use the lane centre
    // for side clearance, even after a steering correction.
    fn needs_room_at_bend(&self, speed: f64, shift: f64, straight: impl Fn(f64) -> bool) -> bool {
        if self.gap >= 0.
            || self.speed <= PACE + 2.
            || self.margin + shift < 0.30
            || self.offset + shift >= 2. * OFFSET_M
        {
            return false;
        }
        // Check that the outside car can pass our current position
        // before we reach the bend. Allow one stop gap. Keep a low
        // speed if a return to full speed would delay the pass.
        straight(speed * self.clear_time())
            && !straight(PACE * (STOP_GAP_M - self.gap) / (self.speed - PACE))
    }

    // Estimate the time to a stop gap ahead if the driver matches
    // the partner speed. Only extend the check if we can open the
    // full row at level. Otherwise a relay plan that cannot start
    // could replace the later deadline for an early lane entry.
    fn pass_time(&self, lead: f64, forward: f64) -> f64 {
        if self.can_cause_braking()
            && self.gap < -STOP_GAP_M
            && self.speed > forward
            && self.can_open_row(lead, forward, 0., PACE)
        {
            (STOP_GAP_M - self.gap) / (self.speed - forward)
        } else {
            0.
        }
    }

    fn clear_time(&self) -> f64 {
        (STOP_GAP_M - self.gap) / self.speed
    }

    fn pass_order(&self, other: &Self) -> std::cmp::Ordering {
        self.clear_time()
            .total_cmp(&other.clear_time())
            .then(self.number.cmp(&other.number))
    }

    fn fallback_until(&self, tick: u64) -> u64 {
        // Our car can move at BOX_SPEED after the row partner clears
        // us. Allow for this motion if the outside report stops.
        // Only cars faster than PACE + 2 m/s qualify for this pass.
        let time = ((STOP_GAP_M - self.gap) / (self.speed - BOX_SPEED)).min(3.);
        tick.saturating_add((time * f64::from(HZ)).ceil() as u64)
    }

    // The outside car must draw level before the partner enters
    // our lane. Use the formation speed for the latest time to draw
    // level. At the partner speed, check for lane entry before the
    // end of the pass or in the response interval that follows.
    fn overlaps_entry(&self, forward: f64, space: f64, closing: f64) -> bool {
        if self.gap >= 0. || !self.can_cause_braking() || forward >= LANE_SPEED {
            return false;
        }
        // Reserve at most one second of the two-second preview
        // for the pass from one stop gap behind to one ahead.
        let gain = self.speed - PACE;
        if 2. * STOP_GAP_M / gain > 1. {
            return false;
        }
        let level = -self.gap / gain;
        let finish = (STOP_GAP_M - self.gap) / (self.speed - forward);
        level * closing < space && space < (finish + RESPONSE_S) * closing
    }

    // Estimate the lead at constant speed when the outside car
    // reaches a specified distance ahead of us.
    fn can_open_row(&self, lead: f64, forward: f64, ahead: f64, speed: f64) -> bool {
        if self.speed <= speed {
            return false;
        }
        let time = (ahead - self.gap) / (self.speed - speed);
        lead + (speed - forward) * time >= ROW_M
    }

    // The outside car will be within one stop gap in at most
    // one response interval. Stop coasting when it draws level.
    fn close_approach(&self, speed: f64) -> bool {
        speed >= PACE - 2. * COAST_MARGIN_MPS
            && self.can_cause_braking()
            && self.speed - PACE >= FAST_PASS_MPS
            && self.margin <= PARALLEL_CLEARANCE_M
            && self.gap < 0.
            && self.gap + (self.speed - speed) * RESPONSE_S >= -STOP_GAP_M
    }

    // Check the specified lead at level and a stop gap when
    // the outside car has a stop gap ahead. Use the lower speed
    // while coasting to calculate the earliest time at each point.
    fn room_to_coast(&self, speed: f64, lead: f64, required: f64, gain: f64) -> bool {
        if !self.close_approach(speed) || self.gap < -STOP_GAP_M || gain <= 0. {
            return false;
        }
        let rate = self.speed - (speed - COAST_MARGIN_MPS);
        let level = -self.gap / rate;
        lead + gain * level > required && lead + gain * (level + STOP_GAP_M / rate) > STOP_GAP_M
    }

    // Allow for speed loss while coasting. Require the normal tail
    // clearance before the outside car is one stop gap behind and
    // a full row of clearance when it is one stop gap ahead.
    fn can_coast(&self, lead: f64, length: f64, speed: f64, forward: f64) -> bool {
        let coast = speed - COAST_MARGIN_MPS;
        if speed < PACE - COAST_MARGIN_MPS
            || !self.close_approach(speed)
            || self.gap >= -STOP_GAP_M
            || coast <= forward
            || self.speed <= coast
        {
            return false;
        }
        let time = (-STOP_GAP_M - self.gap) / (self.speed - coast);
        lead + (coast - forward) * time > length + 0.30
            && self.can_open_row(lead, forward, STOP_GAP_M, coast)
    }

    // If our partner falls behind quickly, full braking can start
    // between two reports. Check both ends of a slower outside pass
    // before braking. Require a full stop gap at the first point.
    fn opens_while_coasting(&self, lead: f64, speed: f64, forward: f64) -> bool {
        let coast = speed.min(PACE) - COAST_MARGIN_MPS;
        if speed < PACE - COAST_MARGIN_MPS
            || speed <= forward + CROSSING_GAIN_MPS
            || !(STOP_GAP_M..FAST_PASS_MPS).contains(&(self.speed - PACE))
            || self.gap >= -STOP_GAP_M
        {
            return false;
        }
        let time = (-STOP_GAP_M - self.gap) / (self.speed - coast);
        lead + (coast - forward) * time > STOP_GAP_M
            && self.can_open_row(lead, forward, STOP_GAP_M, coast)
    }

    // While we steer away, allow one report interval for the side
    // gap to open at the current lateral speed. The outside car must
    // stay more than a stop gap behind for two response intervals.
    fn room_is_opening(&self, outside: Body, along: f64, across: f64) -> bool {
        self.margin > 0.
            && across > 0.
            && self.gap + (self.speed - along + COAST_MARGIN_MPS) * (2. * RESPONSE_S) < -STOP_GAP_M
            && room_for_tail(outside, self.speed, self.margin + across * REPORT_S)
    }

    // When the partner turns back towards a parallel heading, its
    // forward speed can increase. Use its full speed to estimate how
    // long we need to get one stop gap ahead. Do not assume that the
    // local car will accelerate.
    fn opens_before_entry(
        &self,
        lead: f64,
        along: f64,
        forward: f64,
        space: f64,
        closing: f64,
        rate: f64,
    ) -> bool {
        let gain = along - forward.hypot(closing);
        if gain <= 0. || closing <= 0. || rate <= 0. || space <= 0. || lead >= STOP_GAP_M {
            return false;
        }
        let time = (STOP_GAP_M - lead) / gain;
        // At constant turn rate, the lateral speed decreases at
        // least as fast as forward * rate until the cars are parallel.
        time <= RESPONSE_S + REPORT_S
            && time * rate <= closing.atan2(forward)
            && (closing - 0.5 * forward * rate * time) * time < space
            && self.gap + (self.speed - along) * time.max(RESPONSE_S) < -STOP_GAP_M
    }

    // The cars can separate between reports, just before the inside
    // car starts to straighten. Require the full tail clearance by
    // the next report or the start of the pass, whichever comes first.
    fn clears_on_approach(
        &self,
        lead: f64,
        length: f64,
        speed: f64,
        forward: f64,
        entry: f64,
    ) -> bool {
        let coast = speed.min(PACE) - COAST_MARGIN_MPS;
        if self.gap >= -STOP_GAP_M
            || !(STOP_GAP_M..FAST_PASS_MPS).contains(&(self.speed - PACE))
            || speed < PACE - COAST_MARGIN_MPS
            || speed > forward + CROSSING_GAIN_MPS
            || coast <= forward
            || lead <= length
        {
            return false;
        }
        let rate = self.speed - coast;
        let time = ((-STOP_GAP_M - self.gap) / rate).min(REPORT_S);
        let gain = coast - forward;
        lead + gain * time > length + 0.30
            && entry * rate < -self.gap
            && lead + gain * entry > STOP_GAP_M
            && self.can_open_row(lead, forward, STOP_GAP_M, coast)
    }

    // At the partner speed, allow one second for the outside car to
    // pass from one stop gap behind to one ahead. Require the same
    // pass within two seconds at the formation speed.
    fn enters_first(
        &self,
        lead: f64,
        forward: f64,
        space: f64,
        closing: f64,
        length: f64,
        approach_speed: Option<f64>,
    ) -> bool {
        let gain = self.speed - forward;
        if gain < 2. * STOP_GAP_M || self.speed - PACE < STOP_GAP_M || closing <= 0. {
            return false;
        }
        let entry = space / closing;
        let finish = (STOP_GAP_M - self.gap) / gain;
        if entry >= finish + RESPONSE_S {
            return false;
        }
        if self.can_open_row(lead, forward, 0., PACE) {
            if lead + (PACE - forward) * entry > ROW_M {
                return true;
            }
            // The partner can enter before the outside car draws level.
            // The lower speed check needs the actual clearance.
            // Before the tail clears, a fast crossing also permits
            // the separate coast check. It cannot cancel a brake.
            let clear = clears_before_braking(length, forward, PACE)
                || (lead > length + 0.30
                    && clears_before_braking(length, forward, PACE - COAST_MARGIN_MPS))
                || (lead <= length + 0.30
                    && approach_speed.is_some_and(|v| self.opens_while_coasting(lead, v, forward)));
            if self.speed - PACE >= FAST_PASS_MPS || !clear {
                return false;
            }
        }
        approach_speed.is_some_and(|speed| {
            // If the outside car needs more than 0.6 s to gain 6 m,
            // require the whole remaining pass within the 2 s preview.
            // With the coast margin, the partner must enter before the
            // outside car draws level. Check both leads at this speed.
            if self.speed - PACE < FAST_PASS_MPS {
                let coast = speed.min(PACE) - COAST_MARGIN_MPS;
                return STOP_GAP_M - self.gap <= 2. * (self.speed - PACE)
                    && coast > forward
                    && entry * (self.speed - coast) < -self.gap
                    && lead + (coast - forward) * entry > STOP_GAP_M
                    && self.can_open_row(lead, forward, STOP_GAP_M, coast);
            }
            // A missing report can cause a short brake input. When
            // both cars are visible again, use the actual speed
            // below the coast margin. Do not assume acceleration.
            let at_pace = speed >= PACE - COAST_MARGIN_MPS;
            lead + (speed - forward) * entry > STOP_GAP_M
                && (at_pace
                    || (speed > forward && self.can_open_row(lead, forward, STOP_GAP_M, speed)))
        })
    }

    // Try to get a full row gap when the outside car draws level.
    // If the road is too short, try to get the gap when the outside
    // car is one stop gap ahead. For this later target, require the
    // outside car to pass the partner from 6 m behind to 6 m ahead
    // in one second or less, as for an early lane entry.
    fn pass_limit(
        &self,
        speed: f64,
        lead: f64,
        forward: f64,
        straight: impl Fn(f64) -> bool,
    ) -> Option<f64> {
        if !self.can_cause_braking()
            || self.gap >= -STOP_GAP_M
            || lead < STOP_GAP_M
            || forward >= LANE_SPEED
        {
            return None;
        }
        let missing = (ROW_M - lead).max(0.);
        let gain = self.speed - forward;
        let limit_at = |ahead: f64| {
            let time = (missing + ahead - self.gap) / gain;
            let target = forward + missing / time;
            // Do not start this correction with a new brake demand.
            let limit = target.max(speed).max(LANE_SPEED - COAST_MARGIN_MPS);
            let check_speed = limit + COAST_MARGIN_MPS;
            (check_speed < PACE && straight(check_speed)).then_some(limit)
        };
        limit_at(0.).or_else(|| {
            if gain >= 2. * STOP_GAP_M {
                limit_at(STOP_GAP_M)
            } else {
                None
            }
        })
    }

    // Start only if we can open the row gap by the time the outside
    // car draws level. For an early entry, allow until it is one
    // stop gap ahead. Check both cars on each subsequent step.
    fn rear_reserve(
        &self,
        partner: u16,
        lead: f64,
        forward: f64,
        start: Option<GapMode>,
        previous: Option<RearReserve>,
        tick: u64,
    ) -> Option<RearReserve> {
        // Look two seconds ahead. Stop after the car gains a stop gap
        // and travels for two response intervals.
        if !self.can_cause_braking()
            || self.margin > PARALLEL_CLEARANCE_M
            || self.gap >= STOP_GAP_M + 2. * RESPONSE_S * self.speed
            || self.gap <= -2. * (self.speed - PACE)
        {
            return None;
        }
        let pair = PassingPair {
            partner,
            outside: self.number,
        };
        let mode = match previous {
            Some(old) if old.pair == pair && tick <= old.until => old.mode,
            _ if self.gap < -STOP_GAP_M => {
                let mode = start?;
                let ahead = if mode == GapMode::EarlyEntry {
                    STOP_GAP_M
                } else {
                    0.
                };
                self.can_open_row(lead, forward, ahead, PACE)
                    .then_some(mode)?
            }
            _ => return None,
        };
        Some(RearReserve {
            server_ids: None,
            matched_speed: None,
            coast: false,
            pair,
            mode,
            // Count missing steps from the next step. At 400 Hz the
            // pair can return after 80 consecutive missing steps.
            until: tick.saturating_add(1 + u64::from(HZ) / 5),
        })
    }

    fn passes_during_correction(&self, restore_s: f64) -> bool {
        if self.gap >= 0. || self.speed <= PACE || self.margin >= 0.30 {
            return false;
        }
        // Allow one second to open the gap. Keep the normal gap
        // for a pass beyond the two-second steering preview.
        let level_s = -self.gap / (self.speed - PACE);
        (1.0..=2.).contains(&(level_s - restore_s))
    }

    // Allow two seconds to draw level and 1.5 s to gain a stop gap.
    fn crossing_clearance(&self, lead: f64, forward: f64) -> Option<f64> {
        if self.margin >= 0.5
            || self.speed <= PACE + STOP_GAP_M / 1.5
            || self.gap <= -2. * (self.speed - PACE)
            || self.gap >= STOP_GAP_M
        {
            return None;
        }
        // Find the midpoint when the two observed cars are two stop
        // gaps apart. This point stays fixed as the local car brakes.
        let time = (2. * STOP_GAP_M - lead - self.gap) / (self.speed - forward);
        (time > 0.).then_some(STOP_GAP_M - lead + forward * time)
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Clearance {
    Bend,
    CrossingBehind,
    Straight,
}

// A short speed plan for an outside pass already in progress. Do
// not supply a missing position to the steering or traffic checks.
#[derive(Clone, Copy)]
pub(super) struct BendPass {
    // Race number of the passing car on the outside.
    number: u16,
    until: u64,
    // Distance the row partner must still gain for a full stop gap.
    remaining_m: f64,
}

#[derive(Clone, Copy, Default)]
pub(super) struct Crossing {
    pub brake: bool,
    pub bend_pass: Option<BendPass>,
    pub shift: f64,
    pub shift_allowed: bool,
    pub outside_pass: OutsidePass,
    pub coast: Option<ApproachCoast>,
    pub rear_reserve: Option<RearReserve>,
    pub rear_gap: Option<RearGap>,
    pub passing_pair: Option<PassRecord>,
    // Distance behind the leader to reserve for a row partner in a bend.
    pub partner_behind_m: f64,
    pub pass: FormationPass,
    behind: bool,
}

impl Crossing {
    // Keep only a speed decision when a report is incomplete. A
    // measurement of the row partner replaces the distance estimate.
    fn continue_pass(
        &mut self,
        mut pass: BendPass,
        lead: Option<f64>,
        speed: f64,
        numbers: &[u16],
    ) {
        if let Some(lead) = lead {
            pass.remaining_m = STOP_GAP_M + lead;
            if numbers.contains(&pass.number) {
                // With both reports, let the normal checks decide.
                // Keep the deadline until the partner clears the car.
                if pass.remaining_m > 0. {
                    self.bend_pass = Some(pass);
                }
                return;
            }
        } else {
            // The partner exceeded LANE_SPEED at the start of the pass.
            // Use that lower speed to estimate when to ease the brake.
            pass.remaining_m += (speed - LANE_SPEED) / f64::from(HZ);
        }
        self.brake = true;
        self.bend_pass = Some(pass);
    }

    pub fn speed_limit(&self) -> f64 {
        if !self.brake {
            // Leave room for the speed error that does not apply the brakes.
            if self.pass.rear_guard == RearGuard::Lane {
                return LANE_SPEED - COAST_MARGIN_MPS;
            }
            match self.rear_reserve.map(|plan| plan.mode) {
                Some(GapMode::LimitedRelay(limit)) => limit,
                _ => f64::INFINITY,
            }
        } else if self.bend_pass.is_some_and(|pass| pass.remaining_m <= 0.) {
            // The partner has cleared us. Leave room for the outside car.
            BOX_SPEED
        } else {
            YIELD_SPEED
        }
    }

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
        self.straight_for(s, sin, cos, STRAIGHT_M)
    }

    pub(super) fn straight_for(&self, s: f64, sin: f64, cos: f64, look_m: f64) -> bool {
        self.straight_between(s - look_m, s + look_m, sin, cos)
    }

    fn straight_for_pass(&self, finish: f64, speed: f64, sin: f64, cos: f64) -> bool {
        // At the end of the pass the outside car is one stop gap ahead.
        // Use its traffic preview if that distance is shorter than the
        // normal check. Keep the full distance behind the pair.
        let preview = STOP_GAP_M + speed * CROSSING_TIME_S;
        self.straight_between(
            finish - STRAIGHT_M,
            finish + preview.min(STRAIGHT_M),
            sin,
            cos,
        )
    }

    // A bend can enter the 62 m preview during transmission. Check
    // the full straight from the estimated position at measurement.
    // Also check the outside nose for one response after clearance.
    fn straight_at_report(
        &self,
        progress: f64,
        along: f64,
        age: f64,
        car: &OutsideCar,
        half_length: f64,
        (sin, cos): (f64, f64),
    ) -> bool {
        if age <= 0. || age > MAX_TURN_AGE_S || !car.can_cause_braking() || car.gap >= -STOP_GAP_M {
            return false;
        }
        let at = progress - along.clamp(0., PACE) * age;
        let time = (STOP_GAP_M - car.gap) / (car.speed - PACE);
        let nose = progress + PACE * time + STOP_GAP_M + RESPONSE_S * car.speed + half_length;
        self.straight_between(at - STRAIGHT_M, (at + STRAIGHT_M).max(nose), sin, cos)
    }

    // Check the straight through the pass and for 0.4 s after it.
    // The reserve can continue after this time.
    fn straight_for_reserve(
        &self,
        progress: f64,
        car: &OutsideCar,
        half_length: f64,
        sin: f64,
        cos: f64,
    ) -> bool {
        if !car.can_cause_braking() || car.gap >= -STOP_GAP_M {
            return false;
        }
        self.straight_at_speed(progress, car, half_length, PACE, (sin, cos))
    }

    // Include the nose and both response intervals at either speed.
    fn straight_at_speed(
        &self,
        progress: f64,
        car: &OutsideCar,
        half_length: f64,
        speed: f64,
        (sin, cos): (f64, f64),
    ) -> bool {
        let time = (STOP_GAP_M - car.gap) / (car.speed - speed);
        let nose = progress + speed * time + STOP_GAP_M + 2. * RESPONSE_S * car.speed + half_length;
        self.straight_between(progress - STRAIGHT_M, nose, sin, cos)
    }

    fn straight_between(&self, from: f64, end: f64, sin: f64, cos: f64) -> bool {
        if from < 0. || end > self.line.length_m() {
            return false;
        }
        let path = self.line.path();
        let start = path.partition_point(|p| p.s <= from).saturating_sub(1);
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

// When the partner stops sending reports, keep the speed correction
// for at most one response interval. Do not add a car to the traffic.
#[derive(Clone, Copy)]
pub(super) struct RearGap {
    outside: u16,
    tick: u64,
    station: f64,
    lead: f64,
    forward: f64,
    length: f64,
}

impl RearGap {
    fn lead_at(self, numbers: &[u16], tick: u64, station: f64) -> Option<f64> {
        let elapsed = tick.checked_sub(self.tick)? as f64 / f64::from(HZ);
        if numbers != [self.outside] || elapsed > RESPONSE_S {
            return None;
        }
        Some(self.lead + (station - self.station) - self.forward * elapsed)
    }

    fn request(self, lead: f64) -> f64 {
        self.forward + (STOP_GAP_M - lead).min(0.) / RESPONSE_S
    }

    // Only continue an established pass. The traffic check also requires
    // parallel motion and a straight road to the end of the pass.
    fn can_continue(self, pair: PassingPair, car: &OutsideCar, lead: f64, speed: f64) -> bool {
        if pair.outside != car.number
            || !car.can_cause_braking()
            || car.margin <= PARALLEL_CLEARANCE_M
            || !(-STOP_GAP_M..STOP_GAP_M).contains(&car.gap)
            || speed > LANE_SPEED - COAST_MARGIN_MPS
        {
            return false;
        }
        // Behind us, the car only keeps its identity. When it draws
        // level, check the lead again for the rest of the pass.
        if car.gap < 0. {
            return lead > self.length + 0.30;
        }
        let time = (STOP_GAP_M - car.gap) / (car.speed - speed);
        lead + (speed - self.forward).min(0.) * time > self.length + 0.30
    }
}

pub(super) struct FrontRows {
    last_row_m: f64,
    request: f64,
    correction: f64,
}

impl FrontRows {
    fn request(front: &mut Option<Self>, row_m: f64, request: f64) {
        if request > 0. && front.as_ref().is_none_or(|f| row_m > f.last_row_m) {
            *front = Some(Self {
                last_row_m: row_m,
                request,
                correction: f64::INFINITY,
            });
        }
    }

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
        numbers: &[u16],
        crossings: &mut [Crossing; MAX_CARS],
    ) -> Option<FrontRows> {
        let plan = self.schedule.as_ref()?;
        if traffic.is_empty() && self.positions.iter().all(|pos| pos.bend_pass.is_none()) {
            return None;
        }
        let tick = self.samples().first()?.tick;
        // Extra braking changes when a third car catches this row.
        // Check the outside pass separately when the bend comes into view.
        let only_partner = traffic.len() == 1;
        let last = self.positions.iter().map(|p| p.row_m).fold(0., f64::max);
        let source = |number| {
            self.relay_sources
                .iter()
                .find(|p| p.0 == number)
                .map(|p| p.1)
        };
        let mut front: Option<FrontRows> = None;
        for (i, pos) in self.positions.iter().enumerate() {
            let partner = plan.partner_report(self.samples()[i].slot);
            crossings[i].rear_reserve = pos.rear_reserve.filter(|plan| plan.keep(numbers, tick));
            // Keep the old limit only if the visible car still qualifies
            // on this step. An early exit cancels the limit.
            let previous = crossings[i].rear_reserve;
            if let Some(reserve) = &mut crossings[i].rear_reserve {
                reserve.matched_speed = None;
                reserve.coast = false;
            }
            let prior_pass = pos.bend_pass.filter(|pass| tick < pass.until);
            let car = &self.field.cars()[i];
            let speed = car.state().speed_mps;
            let Some(report) = partner else {
                if let Some(pass) = prior_pass {
                    crossings[i].continue_pass(pass, None, speed, numbers);
                    continue;
                }
                let side = if pos.lane == 0 { -1. } else { 1. };
                // Both checks below require one outside report.
                let outside = || {
                    let lane = &self.lanes[pos.lane];
                    let heading = lane.line.heading(lane.distance(pos.s));
                    OutsideCar::parallel(
                        &car.body(),
                        &traffic[0],
                        numbers[0],
                        side,
                        heading,
                        heading.sin_cos(),
                    )
                };
                let Some(gap) = pos.rear_gap else {
                    // The rear row can demand full braking when the partner
                    // disappears. Keep at most our speed while the same
                    // outside car passes. All traffic limits still apply.
                    if let Some(mut reserve) = previous {
                        // Only continue a speed plan. The missing car
                        // cannot supply a steering or passing target.
                        if reserve.coast
                            && numbers == [reserve.pair.outside]
                            && self.commands[i].brake == 0.
                            && outside().is_some_and(|v| v.close_approach(speed))
                        {
                            crossings[i].rear_reserve = Some(reserve);
                            FrontRows::request(&mut front, pos.row_m, speed);
                        }
                        reserve.matched_speed = reserve.matched_speed.filter(|_| {
                            numbers == [reserve.pair.outside]
                                && outside().is_some_and(|v| {
                                    v.can_cause_braking()
                                        && v.margin <= PARALLEL_CLEARANCE_M
                                        && v.gap.abs() < STOP_GAP_M
                                })
                        });
                        if let Some(limit) = reserve.matched_speed {
                            crossings[i].rear_reserve = Some(reserve);
                            FrontRows::request(&mut front, pos.row_m, speed.min(limit));
                        }
                    }
                    // Keep only the speed request. Do not use an old
                    // position for steering or extend the deadline.
                    if let Some(coast) = pos.coast {
                        if coast.current(numbers, source(coast.number), tick)
                            && self.commands[i].brake == 0.
                            && outside().is_some_and(|v| v.close_approach(speed))
                        {
                            crossings[i].coast = Some(coast);
                            FrontRows::request(&mut front, pos.row_m, speed);
                        }
                    }
                    // If the inside report stops during a steering
                    // correction, do not brake just to wait for the
                    // rear row. Check the visible car on each step.
                    if pos
                        .side_pass
                        .is_some_and(|n| numbers == [n] && source(n).is_some())
                        && pos
                            .side_pair_tick
                            .and_then(|t| tick.checked_sub(t))
                            .is_some_and(|age| age <= u64::from(HZ) / 10)
                        && self.commands[i].brake == 0.
                        && speed >= PACE - COAST_MARGIN_MPS
                        && outside().is_some_and(|v| {
                            v.gap < -STOP_GAP_M
                                && v.margin < 0.30
                                && (STOP_GAP_M..FAST_PASS_MPS).contains(&(v.speed - PACE))
                        })
                    {
                        FrontRows::request(&mut front, pos.row_m, speed);
                    }
                    // A pass record alone cannot release the brake.
                    // Check both cars again when the partner returns.
                    crossings[i].passing_pair = pos
                        .passing_pair
                        .filter(|p| numbers == [p.pair.outside] && p.keep(numbers, tick));
                    continue;
                };
                let Some(lead) = gap.lead_at(numbers, tick, self.station(pos)) else {
                    continue;
                };
                crossings[i].rear_gap = Some(gap);
                FrontRows::request(&mut front, pos.row_m, gap.request(lead));
                let Some(record) = pos.passing_pair.filter(|p| p.keep(numbers, tick)) else {
                    continue;
                };
                if let Some(outside) =
                    outside().filter(|v| gap.can_continue(record.pair, v, lead, speed))
                {
                    crossings[i].passing_pair = Some(record);
                    if outside.gap >= 0. {
                        crossings[i].pass.parallel_side = -side;
                        crossings[i].pass.rear_guard = RearGuard::Lane;
                    }
                }
                continue;
            };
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
            if let Some(pass) = prior_pass {
                crossings[i].continue_pass(pass, Some(lead), speed, numbers);
            }
            let outside_cars = || {
                traffic
                    .iter()
                    .zip(numbers)
                    .enumerate()
                    .filter(|(j, _)| *j != report.index)
                    .filter_map(|(_, (v, &number))| {
                        OutsideCar::parallel(&body, v, number, side, heading, (sin, cos))
                    })
            };

            // The physical gap controls the row. The steering target and
            // brake decision use the lane centre so that a steering correction
            // cannot itself turn the brake on and off.
            let length = body.half_length + other.half_length;
            let width = body.half_width + other.half_width;
            let angle = other.yaw - heading;
            let gain = speed - forward;
            let parallel = closing.abs() <= PARALLEL_MPS
                && other.yaw_rate == 0.
                && angle.sin().abs() <= 1e-6
                && angle.cos() > 0.;
            let centre_gaps = || {
                let [x, y] = lane.line.point(progress);
                let dx = x - other.center[0];
                let dy = y - other.center[1];
                (dx * cos + dy * sin, side * (dx * sin - dy * cos))
            };
            let contact_width = |sin: f64, cos: f64| {
                body.half_width + other.half_width * cos + other.half_length * sin
            };
            let mut pass = false;
            // If the driver has to slow below 5 m/s, let the faster
            // partner finish crossing before the driver returns.
            let yielding_at_low_speed =
                only_partner && pos.yielding && pos.shift_allowed && forward > speed;
            let approaching = closing > 0.15
                && side * other.yaw_rate <= 0.
                && (speed > 5. || yielding_at_low_speed)
                && (-1.0..STOP_GAP_M).contains(&lead);
            let straight = approaching && lane.straight(progress, sin, cos);
            // A bend can enter the preview before the crossing ends.
            // When the speeds almost match, the rear row can already
            // demand full braking. Keep that brake only for a partner
            // on a steady heading and with time to cross in front.
            let brake = self.commands[i].brake;
            let finish_brake = if speed < forward {
                pos.yielding
            } else {
                pos.row_m < last && brake >= 0.999 && other.yaw_rate == 0. && gain < 0.6 * closing
            };
            let finish_shift = !straight
                && self.positions.len() == 1
                && pos.shift_allowed
                && brake == 0.
                && speed > forward;
            // Leave two seconds of straight road at the higher speed.
            // A new manoeuvre still needs the full 62 m on each side.
            if straight
                || (only_partner
                    && approaching
                    && (finish_brake || finish_shift)
                    && forward > LANE_SPEED
                    && lane.straight_for(progress, sin, cos, 2. * speed.max(forward)))
            {
                let (ahead, across) = centre_gaps();
                let straight_at_contact = || {
                    lane.straight(
                        progress + speed * (across - width).max(0.) / closing,
                        sin,
                        cos,
                    )
                };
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
                let passes_behind = |angle: f64| {
                    // At first possible side contact, project the distance
                    // between the centres onto the other car's forward
                    // axis. Include the angle of both rectangular bodies.
                    let sin = angle.sin().abs();
                    let cos = angle.cos().abs();
                    let side_at = contact_width(sin, cos);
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
                let behind = passes_behind(angle);
                // Estimate the turn rate at the local pace. Assume that
                // the partner follows its velocity and has a constant
                // acceleration vector. Then yaw rate times speed squared
                // stays constant even as the partner slows down. Limit
                // the estimated swing of the nose over one second.
                let turn = other.yaw_rate.abs() * (forward * forward + closing * closing);
                if straight
                    && brake == 0.
                    && ahead > 0.
                    && turn * other.half_length <= 0.30 * speed * speed
                    && behind
                    && gain * (across - width - 0.30) > (length + 0.30 - ahead) * closing
                {
                    crossings[i].pass.side = -side;
                }
                let moves_in = closing > MIN_CLOSING_MPS
                    && forward > 10.
                    && (-1.0..STOP_GAP_M - 0.5).contains(&ahead)
                    && !near_tail
                    && (1.0..2. * OFFSET_M - 0.01).contains(&across);
                let crossing = moves_in && !behind;
                // The nose can turn towards the tail during the half
                // second that the driver needs to steer away. Use this
                // second heading only for the steering check.
                let nose_turns_in = moves_in
                    && behind
                    && only_partner
                    && gain > 0.
                    && !passes_behind(angle + other.yaw_rate * 0.5)
                    && straight_at_contact();
                // A late steering input can move the tail into the path
                // of the other car. Start with 0.7 m of side clearance.
                // During braking, require a gain of more than 2.5 m
                // for each metre the other car moves towards us.
                let braking = brake > 0.;
                // Moving before the centres draw level can release
                // the brake while the other car still crosses in front.
                let can_start = ahead >= 0.
                    && across > width + 0.7
                    && initial_lead >= -1.
                    && (!braking || gain > 2.5 * closing);
                // Do not pull the tail back into a closing gap. Only
                // hold an actual shift. Allow the same clearance as
                // for the parallel pass, using the current side gap.
                let hold_shift = finish_shift
                    && lateral - across > 0.10
                    && gain * (lateral - width - 0.30) > (length + 0.30 - ahead) * closing;
                let space = if (crossing || nose_turns_in) && (straight || hold_shift) {
                    self.lateral_space(i, traffic, Clearance::Straight)
                } else {
                    0.
                };
                // After an outside pass, a projected speed can keep a
                // second brake request active. Check the gap again when
                // the same car clears us. Allow half a second to steer
                // and 0.30 m for a change of heading at both ends.
                // Once we start to steer, the passing car can go out
                // of range. Keep checking the same row partner and
                // the available space until the crossing ends.
                if straight && crossing {
                    if space == 0. {
                        // Track the nearest car, independent of report order.
                        if let Some(car) = outside_cars()
                            .filter(|v| v.blocks_move(speed))
                            .min_by(|a, b| a.gap.total_cmp(&b.gap).then(a.number.cmp(&b.number)))
                        {
                            crossings[i].outside_pass = OutsidePass::Blocked(car.number);
                        }
                    } else if gain > 0.
                        && forward < LANE_SPEED
                        && lead >= 0.
                        && straight_at_contact()
                    {
                        let restart = || {
                            braking
                                && speed < LANE_SPEED
                                && !can_start
                                && !pos.shift_allowed
                                && ahead >= 0.
                                && initial_lead > 0.30
                                && gain > 0.6 * closing
                                && across > width + 0.7
                                && across
                                    > width
                                        + other.half_length * angle.sin().abs()
                                        + 0.5 * closing
                                        + 0.30
                                && outside_cars().any(|v| v.just_passed(speed, pos.outside_pass))
                        };
                        if pos.outside_pass == OutsidePass::Resuming || restart() {
                            crossings[i].outside_pass = OutsidePass::Resuming;
                        }
                    }
                }
                let resume = crossings[i].outside_pass == OutsidePass::Resuming;
                let can_shift = space != 0. && (pos.shift_allowed || can_start || resume);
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
                pass = resume
                    || straight
                        && (lead >= 0. || (!braking && lead >= -0.5))
                        && lateral > 0.5
                        && clear(lead, lateral + remaining);
                // Allow at least a second before the sides meet when
                // it was only the row behind that requested the brake.
                if crossing
                    && (straight || (finish_brake && (pos.yielding || across - width > closing)))
                {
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
                            // Include the inward speed of the nose.
                            && gain <= closing + other.half_length * other.yaw_rate.abs()
                            && closing > MIN_CLOSING_MPS + 1e-6
                            && straight_at_contact()
                    };
                    crossings[i].brake = !resume
                        && yield_now
                        && ahead < length
                        && (ahead <= 1.55 || gain < 0.6 * closing || finish_yield())
                        && (pos.row_m < last
                            || (!can_shift && forward > LANE_SPEED)
                            || gain * (across - 0.7) < (length - ahead) * closing)
                        && !clear(ahead, across + allowance);
                }
            }
            // A bend can leave too little straight road for an outside
            // pass if the driver releases the brake now. Continue only
            // if the partner's centre can still reach our tail at the
            // first side contact, even at the formation speed limit.
            if !only_partner
                && pos.yielding
                && closing > MIN_CLOSING_MPS
                && side * other.yaw_rate <= 0.
                && forward > LANE_SPEED
                && lead < body.half_length
                && lateral > -width
                && !lane.straight(progress, sin, cos)
                && lane.straight_for(progress, sin, cos, 2. * speed.max(forward))
            {
                let side_at = contact_width(angle.sin().abs(), angle.cos().abs());
                let time = (lateral - side_at).max(0.) / closing;
                if lead + (PACE - forward) * time < body.half_length {
                    let shift = lateral - centre_gaps().1;
                    let straight = |d| lane.straight_for(progress, sin, cos, d);
                    if let Some(v) = outside_cars()
                        .filter(|v| v.needs_room_at_bend(speed, shift, straight))
                        .min_by(OutsideCar::pass_order)
                    {
                        crossings[i].brake = true;
                        crossings[i].bend_pass = Some(BendPass {
                            number: v.number,
                            until: v.fallback_until(tick),
                            remaining_m: STOP_GAP_M + lead,
                        });
                    } else if prior_pass.is_some() && lead > -STOP_GAP_M {
                        // The outside car can turn away while the partner
                        // still crosses in front. Keep the original deadline.
                        crossings[i].brake = true;
                    }
                }
            }
            // Under full braking the partner can cross in front.
            // Steer away without counting this space as a reason
            // to release the brake. Stop when the partner clears us.
            if only_partner
                && crossings[i].shift == 0.
                && brake >= 0.999
                && closing > MIN_CLOSING_MPS + 1e-6
                && side * other.yaw_rate <= 0.
                // A drop below 10 m/s must not bring our nose back
                // into the path of a partner that still pulls ahead.
                && (forward > 10. || (pos.brake_shift && lead < 0. && gain < 0.))
                && lead < body.half_length
                && lead > -length
                && lane.straight(progress, sin, cos)
            {
                let (_, across) = centre_gaps();
                let nose = other.half_length * angle.sin().abs();
                // Reserve half a second for the steering input and
                // one second of extra straight road for the return.
                // If the partner is ahead, start only when we have
                // to yield below the lane speed. If the partner pulls
                // away faster than it moves across, stay in the lane.
                // A steering input can disturb the following gap.
                let pulls_ahead =
                    crossings[i].brake && forward < LANE_SPEED && gain <= 0. && gain > -closing;
                let can_start = gain <= closing
                    && (lead >= 0. || pulls_ahead)
                    && across > width + 0.5 * closing + nose
                    && lane.straight(progress + speed, sin, cos);
                if (1.0..2. * OFFSET_M - 0.1).contains(&across) && (pos.brake_shift || can_start) {
                    crossings[i].shift = self.lateral_space(i, traffic, Clearance::Straight);
                }
            }
            // A partner can cross behind us and stay on a straight
            // heading as we turn towards it. Keep the front gap open
            // until the cars are clear. Start only near the stop gap.
            // A later change can put the follower beside the partner.
            let returning = lateral < -width
                && lateral > -2. * OFFSET_M - body.half_width
                && closing <= 0.3
                && lead > length
                && lead < ROW_M
                && (lead <= STOP_GAP_M + 0.30 || pos.room_for_partner)
                && other.yaw_rate == 0.
                && side * (lane.line.heading(progress + 4.) - heading).sin() < -0.02;
            if lateral.abs() >= 2. * OFFSET_M && !returning {
                continue;
            }

            // Even in the last row the tail can touch a car that turns
            // across the lane. Lane::clearance checks the outside space.
            crossings[i].behind = (1.0..STOP_GAP_M).contains(&lead)
                && (0.5..2. * OFFSET_M - 0.1).contains(&lateral)
                && closing > 0.5
                && forward + CROSSING_GAIN_MPS < speed
                && speed > LANE_SPEED
                && (self.positions.len() > 1 || {
                    // With only the row partner, allow for the nose at
                    // the bend. Check the lead when the sides can meet.
                    let nose = other.half_length * angle.sin().abs();
                    only_partner
                        && lead >= body.half_length
                        && gain * (lateral - width - nose) >= (length - lead) * closing
                });

            if pos.row_m >= last {
                continue;
            }
            // Each follower needs its own limit, even if another row
            // already sets the speed for the front of the field.
            if returning {
                crossings[i].partner_behind_m = lead;
            }
            if front.as_ref().is_some_and(|f| pos.row_m <= f.last_row_m) {
                continue;
            }
            // If the other car will fall a full stop gap behind within
            // one second, do not wait for the rear driver to catch up.
            let clear = returning
                || (lead > 0.
                    && (lead + gain > STOP_GAP_M || lead > length)
                    && (closing > 0.3 || lateral.abs() < width + 0.5)
                    && lateral.abs() < 2. * OFFSET_M - 0.1);

            let can_pass = (0.0..2. * OFFSET_M - 0.5).contains(&lateral)
                && forward < LANE_SPEED
                && lead > length + 0.30
                && crossings[i].shift == 0.
                && !crossings[i].behind
                && !crossings[i].brake;
            // Keep only the identity while the outside report is missing.
            // A turn towards our path cancels the pass. On return, both
            // cars must pass the normal clearance and heading checks.
            if only_partner && can_pass && closing >= -PARALLEL_MPS && side * other.yaw_rate >= 0. {
                crossings[i].passing_pair = pos.passing_pair.filter(|p| p.keep(numbers, tick));
            }
            // An outside car can cause a brake demand that puts our
            // tail in the path of the other car in this row. For a
            // crossing, keep the pace if both gaps stay open until the
            // outside car clears us. Require a single outside report.
            if traffic.len() == 2 && can_pass {
                // Braking for a car that turns away can put our tail
                // in the path of the partner. Allow room to match the
                // partner speed at 6 m/s² before we change the response.
                let match_distance = gain.min(0.).powi(2) / (2. * MATCH_ACCEL_MPS2);
                if clear
                    && lateral < width + 0.5
                    && closing >= -PARALLEL_MPS
                    && (closing > PARALLEL_MPS || lateral < width)
                    && lead > length + 0.30 + match_distance
                    // Without an outside turn rate, allow one more report
                    // interval at the current closing speed before we match.
                    && (traffic[1 - report.index].yaw_rate != 0.
                        || lead + gain * REPORT_S > length + 0.30 + match_distance)
                {
                    crossings[i].pass.outward_side = -side;
                    // Only a parallel partner has a constant side offset.
                    // Keep space for the part that extends into our lane.
                    if parallel && lateral < width {
                        // The driver must be able to match the partner speed
                        // from the new limit in one response interval.
                        crossings[i].pass.parallel_partner = Some(crate::driver::ParallelPartner {
                            overlap_m: width - lateral,
                            min_speed_mps: forward - MATCH_ACCEL_MPS2 * RESPONSE_S,
                        });
                    }
                }
                // The driver can brake for a bend even if the outside car
                // has more than 0.5 m of side clearance. Track the pair
                // over the same distance that the driver checks.
                let outside = outside_cars().find(OutsideCar::can_cause_braking);
                let index = 1 - report.index;
                let pair = PassingPair {
                    partner: numbers[report.index],
                    outside: numbers[index],
                };
                let sources = source(pair.partner).zip(source(pair.outside));
                let previous = pos
                    .passing_pair
                    .filter(|r| r.consecutive(pair, sources, tick));
                let continuing = previous.is_some_and(|r| r.close);
                let record = PassRecord {
                    pair,
                    tick,
                    sources,
                    close: false,
                };
                // The gap can change during the pass. Track the same pair
                // up to half a car length beyond the normal stop gap.
                // Check the projected clearance again before we keep pace.
                let nearby = lead <= STOP_GAP_M + body.half_length;
                // Remember the pair before the outside car draws level.
                // The partner can still cross at a steady heading, turn
                // away or travel parallel to our car.
                if outside
                    .as_ref()
                    .is_some_and(|v| (-STOP_GAP_M..0.).contains(&v.gap))
                    && nearby
                    && (parallel || (closing > 0. && side * other.yaw_rate >= 0.))
                {
                    crossings[i].passing_pair = Some(record);
                }
                // Only a continuous close pass can follow an outside
                // car that starts to turn away in a relay report.
                let parallel_pass = outside.is_some();
                let outside = outside.or_else(|| {
                    if !continuing || traffic[index].yaw_rate != 0. {
                        return None;
                    }
                    OutsideCar::turning_away(
                        true,
                        &body,
                        &traffic[index],
                        pair.outside,
                        side,
                        heading,
                        (sin, cos),
                    )
                    .filter(|v| v.can_cause_braking() && v.margin < 0.5)
                });
                if let Some(car) = outside.filter(|v| (0.0..STOP_GAP_M).contains(&v.gap)) {
                    let duration = |limit| (STOP_GAP_M - car.gap) / (car.speed - limit);

                    let crossing = closing > 0.3 && other.yaw_rate == 0.;
                    let lane_time = duration(LANE_SPEED);
                    // Check for entry before the cars overlap. Use the lower
                    // speed for the earliest end of the pass. Use the speed
                    // limit for the latest end and the road length check.
                    let enters =
                        crossing && lateral <= width + duration(speed.min(forward)) * closing;
                    // At the partner speed the outside car needs this
                    // much time to gain the rest of a stop gap. If the
                    // pass takes longer, our lead must then be at least
                    // as large as it is now. Allow the shorter turn check
                    // only if that lead gives both cars room to rotate.
                    // Keep the full time for the minimum lead and road.
                    let turn_time = if lead > turn_clearance(&body, &other) {
                        duration(forward)
                    } else {
                        lane_time
                    };
                    let continues = pair.can_straighten(
                        pos.passing_pair.map(|record| record.pair),
                        (&body, &other),
                        side,
                        closing,
                        turn_time,
                        minimum_lead(&body, &other, (sin, cos), lead, lane_time),
                    );
                    let slow = |time| {
                        closing <= MIN_CLOSING_MPS && lateral > (time + CROSSING_TIME_S) * closing
                    };
                    // Keep at least 0.5 m of lateral separation between
                    // centres until the outside car clears us. A partner
                    // that crosses the lane before the bend still needs
                    // the rear gap during the pass.
                    let clear_at_finish = closing > 0. && lateral > lane_time * closing + 0.5;
                    let matched = gain.abs() <= COAST_MARGIN_MPS
                        && (lead - STOP_GAP_M).abs() <= RESPONSE_S * COAST_MARGIN_MPS;
                    // A new crossing needs a bend in view. Keep the gap
                    // for the same pair even on a longer straight. The
                    // pass must still finish on the straight.
                    let guard = if (continues
                        || (enters
                            && !lane.straight_between(
                                progress,
                                progress + STRAIGHT_M + body.half_length,
                                sin,
                                cos,
                            )))
                        && speed.max(forward) <= LANE_SPEED - COAST_MARGIN_MPS
                        && (matched || (continues && nearby))
                        && (slow(lane_time) || clear_at_finish)
                    {
                        RearGuard::Lane
                    } else if lateral <= width && slow(duration(PACE)) {
                        RearGuard::Formation
                    } else {
                        RearGuard::None
                    };
                    let time = duration(guard.speed());
                    let finish = progress + guard.speed() * time;
                    let straight = if guard != RearGuard::None {
                        // The driver also checks the nose of the outside car.
                        lane.straight_between(finish - STRAIGHT_M, finish + STOP_GAP_M, sin, cos)
                    } else {
                        lane.straight_for_pass(finish, car.speed, sin, cos)
                    };
                    // For the same pair, check the rear gap at the end of
                    // the pass. Use our current speed. If we accelerate,
                    // the outside car has to go farther to get clear. It
                    // also gains more ground on the partner in that time.
                    // Keep the longer check for a new crossing.
                    let same_pair = guard == RearGuard::Lane && continues;
                    let rear_time = if same_pair {
                        duration(speed)
                    } else {
                        time.max(CROSSING_TIME_S)
                    };
                    // A brake command on the previous step can come from
                    // the outside car. Only the same pair can keep the
                    // rear gap in this case. All other speed limits apply.
                    let new_pass =
                        brake == 0. && clear && lateral < width + 0.5 && car.margin < 0.5;
                    if (same_pair || new_pass)
                        && (crossing || guard == RearGuard::Lane)
                        && lateral > time * closing
                        && lead + rear_time * gain > length + 0.30
                        && straight
                    {
                        // When the outside tail reaches our centre, avoid
                        // braking into the partner. Check both sides from
                        // the lane centre. Allow for one report and the
                        // distance to match the speed of the partner.
                        const EDGE_M: f64 = PARALLEL_CLEARANCE_M * 0.5;
                        let centre = centre_gaps().1;
                        let margin = car.margin + lateral - centre;
                        let tail = car.tail_gap(&traffic[index], heading);
                        // Use the delay only if another brake step can
                        // prevent us from matching the partner speed.
                        let entry_closing = || {
                            if brake > 0.
                                && other.yaw_rate == 0.
                                && last_brake_step(lead - length, gain)
                            {
                                if let Some(turn) = report.recent_turn {
                                    return closing_after_delay(
                                        forward, closing, angle, side, turn,
                                    );
                                }
                            }
                            closing
                        };
                        // Check the side overlap at entry. Do not brake
                        // into the partner if it then crosses faster.
                        // Keep the rear clearance and identity checks above.
                        let close = same_pair
                            && previous.is_some()
                            && centre <= width
                            && margin > 0.
                            && gain < 0.
                            && (continuing
                                || (margin < EDGE_M
                                    && lead + gain * REPORT_S > length + match_distance
                                    && centre - entry_closing().max(0.) * duration(speed)
                                        >= width - EDGE_M))
                            && duration(speed) <= RESPONSE_S
                            && tail > 0.
                            && car.speed - PACE < FAST_PASS_MPS
                            && lane.line.straight_for_close_pass(progress, &traffic[index]);
                        if parallel_pass || close {
                            crossings[i].pass.parallel_side = -side;
                            crossings[i].pass.rear_guard = guard;
                            crossings[i].pass.close_pass = close;
                            if guard == RearGuard::Lane {
                                crossings[i].passing_pair = Some(PassRecord { close, ..record });
                            }
                            // Use the gap from the lane centre until
                            // the outside tail clears the local nose.
                            if close {
                                let nose = body.extent_along(heading);
                                if tail < nose {
                                    crossings[i].shift = side
                                        * close_pass_offset(
                                            traffic[index],
                                            car.speed,
                                            margin,
                                            tail / nose,
                                        );
                                }
                            }
                        }
                    }
                }
            }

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
                && self.samples().iter().any(|other| {
                    let slot = self.samples()[i].slot - 1;
                    other.slot - 1 == (slot ^ 1) + 2
                });

            // Compare the distance gained along the road with the time
            // for the other car to move half a car width across it.
            // Use the formation speed limit even after we start to brake.
            let mut gap = STOP_GAP_M;
            let gain_at_limit = PACE - forward;
            if !only_partner
                && clear
                && closing > 0.3
                && other.yaw_rate == 0.
                && gain_at_limit > 0.
                && lane.straight(progress, sin, cos)
            {
                if closing * STOP_GAP_M < gain_at_limit * body.half_width {
                    // A slow crossing can continue after the outside car
                    // draws level. Allow for the distance the crossing
                    // car travels during the response, up to half a car.
                    const MIN_CROSSING_SPEED_MPS: f64 = 11.;
                    if forward > MIN_CROSSING_SPEED_MPS
                        && closing > MIN_CLOSING_MPS
                        && outside_cars()
                            .filter_map(|v| v.crossing_clearance(lead, forward))
                            .any(|distance| lane.straight(progress + distance, sin, cos))
                    {
                        gap += body.half_length.min(forward * RESPONSE_S);
                    }
                } else if speed > LANE_SPEED || lead > STOP_GAP_M + body.half_length {
                    let restore_s = (STOP_GAP_M - lead) / gain_at_limit - RESPONSE_S;
                    if outside_cars().any(|v| v.passes_during_correction(restore_s)) {
                        gap = ROW_M;
                    }
                }
            }
            // A second brake demand for a close outside pass can put
            // the tail of this car in the path of the row partner.
            // Keep the extra gap for the same pair while both cars
            // approach. Continue to apply all traffic speed limits.
            let tail_clear = lead > length + 0.30;
            if traffic.len() == 2
                && clear
                && lead > length
                && forward < LANE_SPEED
                && lane.straight_for(progress, sin, cos, 2. * forward)
            {
                let near = tail_clear
                    && (width - 0.5..2. * OFFSET_M).contains(&lateral)
                    && lateral < width + closing.max(0.) * 2. * RESPONSE_S
                    && closing >= -PARALLEL_MPS
                    && side * other.yaw_rate >= 0.;
                // Keep the normal speed control for a fast lane change.
                let crossing = closing > MIN_CLOSING_MPS
                    && closing * 2. < width
                    && other.yaw_rate == 0.
                    && lateral > width;
                // Keep the same pair while the partner straightens. A turn
                // away reduces closing speed before the side gap opens.
                let straightening = tail_clear
                    && pos.rear_reserve.is_some()
                    && lateral > width
                    && closing > 0.
                    && side * other.yaw_rate > 0.;
                if tail_clear && gain < 0. && lead <= ROW_M {
                    if let Some(car) = outside_cars().find(OutsideCar::can_cause_braking) {
                        // After the pass, keep the normal gap for a parallel partner.
                        let after_pass = near
                            && closing.abs() <= PARALLEL_MPS
                            && other.yaw_rate == 0.
                            && car.gap >= STOP_GAP_M;
                        // During the pass, limit the distance the partner can
                        // travel in one response interval to half its length.
                        // Leave room to match its speed at 6 m/s².
                        let entering = forward * RESPONSE_S <= other.half_length
                            && lead > length + gain.powi(2) / (2. * MATCH_ACCEL_MPS2)
                            && (width - 0.5..2. * OFFSET_M - 0.5).contains(&lateral)
                            && side * other.yaw_rate >= 0.
                            && (near || closing > 0.3)
                            && car.margin > PARALLEL_CLEARANCE_M
                            && (-2. * STOP_GAP_M..STOP_GAP_M).contains(&car.gap);
                        if after_pass || entering {
                            crossings[i].rear_gap = Some(RearGap {
                                outside: car.number,
                                tick,
                                station: self.station(pos),
                                lead,
                                forward,
                                length,
                            });
                        }
                    }
                }
                if near || crossing || straightening {
                    let along = body.velocity[0] * cos + body.velocity[1] * sin;
                    if let Some(car) = outside_cars().next() {
                        let opening = along > forward || lead > STOP_GAP_M + body.half_length;
                        let time_to_respond =
                            car.gap + (car.speed - along) * RESPONSE_S < -STOP_GAP_M;
                        let inferred = other.yaw_rate == 0. && report.entry_turn.rate_rps != 0.;
                        let rate = side
                            * if inferred {
                                report.entry_turn.rate_rps
                            } else {
                                other.yaw_rate
                            };
                        let turns_back = near
                            && rate > 0.
                            && (brake == 0. || lead > STOP_GAP_M)
                            && (opening || (brake == 0. && lead >= STOP_GAP_M && time_to_respond));
                        let space = lateral - width;
                        let moves_across = crossing
                            && lead < ROW_M
                            && along > forward
                            && lane.straight(progress + forward * RESPONSE_S, sin, cos);
                        // A partner that starts to straighten can still
                        // enter the lane. Check that the rear gap is open
                        // or will open before entry. Check the road up to
                        // the end of the pass.
                        let predicts_entry = || {
                            // Allow 0.1 s between reports. Do not rely
                            // on the last 0.1 s of the 0.2 s response.
                            // Estimate the lateral travel in this time from
                            // the speed along the lane and the turn rate.
                            let buffer = forward * rate * REPORT_S * (RESPONSE_S - 0.5 * REPORT_S);
                            // The relay has already projected the position
                            // to this tick. Use the clearance at measurement.
                            let initial = if inferred {
                                space + closing.max(0.) * report.entry_turn.age_s
                            } else {
                                space
                            };
                            turns_back
                                && report.measured
                                && (lead >= STOP_GAP_M
                                    || (inferred
                                        && brake == 0.
                                        && (0.0..=MAX_TURN_AGE_S)
                                            .contains(&report.entry_turn.age_s)
                                        // A relay plan must open the full row by
                                        // level. Otherwise keep the later check
                                        // for an early lane entry.
                                        && car.can_open_row(lead, forward, 0., PACE)
                                        && car.opens_before_entry(
                                            lead, along, forward, space, closing, rate,
                                        )))
                                && (initial < 0.
                                    || forward.hypot(closing) - forward > rate * (initial + buffer)
                                    || (inferred
                                        && enters_during_pass(
                                            initial,
                                            forward,
                                            closing,
                                            rate,
                                            report.entry_turn.age_s,
                                            car.pass_time(lead, forward),
                                        )))
                        };
                        let half_length = traffic[1 - report.index].half_length;
                        let shorter_check = || {
                            predicts_entry()
                                && (lane.straight_for_reserve(
                                    progress,
                                    &car,
                                    half_length,
                                    sin,
                                    cos,
                                ) || (inferred
                                    && lane.straight_at_report(
                                        progress,
                                        along,
                                        report.entry_turn.age_s,
                                        &car,
                                        half_length,
                                        (sin, cos),
                                    )))
                        };
                        // Even on a long straight an inferred turn must
                        // predict entry. Keep the original crossing check.
                        let confirmed = turns_back && (!inferred || predicts_entry());
                        // The outside report can return after the first
                        // brake input. Only a new measurement of both cars
                        // can start a slower pass under partial braking.
                        // Never cancel a crossing brake or a full stop.
                        let pair_report =
                            source(car.number).is_some() && source(numbers[report.index]).is_some();
                        let slow_pass = car.speed - PACE < FAST_PASS_MPS;
                        let can_recheck = slow_pass
                            && brake < 1.
                            && !crossings[i].brake
                            && pair_report
                            && report.measured
                            && tail_clear
                            && car.can_open_row(lead, forward, 0., PACE);
                        // The gap can open between reports. Only continue
                        // the same correction on a straight projection.
                        let current = report.measured
                            || (report.straight_projection
                                && pos.side_pass == Some(car.number)
                                && pair_report);
                        let outside = traffic[1 - report.index];
                        let room = room_for_tail(outside, car.speed, car.margin);
                        let opening_side = side * (body.velocity[1] * cos - body.velocity[0] * sin);
                        let wait_for_room = slow_pass
                            && !room
                            && !tail_clear
                            && crossings[i].behind
                            && !crossings[i].brake
                            && brake == 0.
                            && pair_report
                            && pos.side_pass == Some(car.number)
                            && car.room_is_opening(outside, along, opening_side)
                            && car.opens_while_coasting(lead, along, forward);
                        // The first report after an interruption can
                        // show that the inside car starts to straighten.
                        // Use its full speed for the lead checks. Require
                        // lane entry before the outside car draws level.
                        // Before full rear clearance, keep enough space
                        // outside for the next report. Do not count an
                        // increase in space before it is measured.
                        let fresh_turn = moves_across
                            && (tail_clear
                                || car.margin + opening_side.min(0.) * REPORT_S
                                    >= super::side::ROOM_M)
                            && inferred
                            && rate > 0.
                            && along <= forward + CROSSING_GAIN_MPS
                            && brake == 0.
                            && !crossings[i].brake
                            && pair_report
                            && room
                            && car.margin >= super::side::ROOM_M
                            && report.measured
                            && car.clears_on_approach(
                                lead,
                                length,
                                along,
                                forward.hypot(closing),
                                space / closing,
                            )
                            && enters_during_pass(
                                space + closing * report.entry_turn.age_s,
                                forward,
                                closing,
                                rate,
                                report.entry_turn.age_s,
                                -car.gap / (car.speed - along.min(PACE) + COAST_MARGIN_MPS),
                            );
                        let approach = moves_across
                            && (brake == 0. || can_recheck)
                            && (!slow_pass
                                || (current && !inferred && (room || wait_for_room))
                                || fresh_turn);
                        let start = if !(confirmed || moves_across) {
                            None
                        } else if !(lane.straight(progress, sin, cos) || shorter_check()) {
                            // A lower speed can let the outside car pass
                            // before the bend. Keep this limit for the
                            // same pair. Do not change an existing plan.
                            if confirmed && inferred && pos.rear_reserve.is_none() {
                                car.pass_limit(speed, lead, forward, |check_speed| {
                                    lane.straight_at_speed(
                                        progress,
                                        &car,
                                        half_length,
                                        check_speed,
                                        (sin, cos),
                                    )
                                })
                                .map(GapMode::LimitedRelay)
                            } else {
                                None
                            }
                        } else if confirmed && inferred {
                            Some(GapMode::RelayEntry)
                        } else if confirmed || car.overlaps_entry(forward, space, closing) {
                            Some(GapMode::FullRow)
                        } else if car.enters_first(
                            lead,
                            forward,
                            space,
                            closing,
                            length,
                            approach.then_some(along),
                        ) {
                            Some(GapMode::EarlyEntry)
                        } else {
                            None
                        };
                        let reserve = car.rear_reserve(
                            numbers[report.index],
                            lead,
                            forward,
                            start,
                            pos.rear_reserve,
                            tick,
                        );
                        // A fast pass can require a decision just before
                        // the tail clears. Check both distances at the
                        // lower speed before we allow this early start.
                        let coast = start == Some(GapMode::EarlyEntry)
                            && moves_across
                            && brake == 0.
                            && car.can_coast(lead, length, along, forward);
                        // Do not extend this slower pass to a missing
                        // report. Keep the fast pass coast flag separate.
                        let prepare = !tail_clear
                            && crossings[i].behind
                            && !crossings[i].brake
                            && brake == 0.
                            && approach
                            && pair_report
                            && start == Some(GapMode::EarlyEntry)
                            && car.opens_while_coasting(lead, along, forward);
                        // The last straight report can arrive before
                        // the full tail clearance. Keep the same plan
                        // while the partner straightens. Check the
                        // actual space and both leads on each step.
                        let continuing = pos.rear_reserve.is_some_and(|old| {
                            old.early_entry()
                                && tick <= old.until
                                && old.relay_pair(numbers)
                                    == Some((numbers[report.index], car.number))
                        });
                        let early = !tail_clear
                            && !crossings[i].behind
                            && !crossings[i].brake
                            && brake == 0.
                            && moves_across
                            && along <= forward + CROSSING_GAIN_MPS
                            && pair_report
                            && room
                            && ((approach && start == Some(GapMode::EarlyEntry))
                                || (continuing && rate >= 0.))
                            && ((pos.side_pair_tick.is_some()
                                && pos.side_pass == Some(car.number))
                                || ((report.measured || continuing)
                                    && car.margin >= super::side::ROOM_M))
                            && car.clears_on_approach(
                                lead,
                                length,
                                along,
                                if inferred {
                                    forward.hypot(closing)
                                } else {
                                    forward
                                },
                                space / closing,
                            );
                        if wait_for_room
                            && prepare
                            && reserve.is_some_and(|p| p.mode == GapMode::EarlyEntry)
                        {
                            // Limit the change in the row request to
                            // our current speed. Check again on the next
                            // step. Do not store a new plan until we
                            // have the actual space for the outside tail.
                            gap = gap.max(lead + gain * RESPONSE_S);
                        } else if let Some(mut plan) = reserve.filter(|p| {
                            tail_clear
                                || ((coast || prepare || early) && p.mode == GapMode::EarlyEntry)
                        }) {
                            plan.coast = coast && plan.mode == GapMode::EarlyEntry;
                            gap = plan.target_gap(gap, gain);
                            if parallel && brake == 0. {
                                plan.match_pace(&car, lead, speed, forward);
                            }
                            crossings[i].rear_reserve = Some(plan);
                        } else if other.yaw_rate == 0.
                            && closing.abs() <= PARALLEL_MPS
                            && lateral < width
                        {
                            // Both cars now travel along the lane. A sudden
                            // return to the normal gap can cause too much
                            // braking. Allow for 0.3 s of closing distance.
                            let release = pos
                                .rear_reserve
                                .and_then(|old| old.release(&car, numbers[report.index], tick));
                            if release.is_some() && lead > gap && gain < 0. {
                                gap += (-gain * RESPONSE_S * 1.5).min(lead - gap);
                            }
                            crossings[i].rear_reserve = release;
                        }
                    } else if let Some(old) = pos.rear_reserve.filter(|_| {
                        if !tail_clear {
                            return false;
                        }
                        // At the current turn rate the partner can move across
                        // by (speed - forward) / rate before it straightens.
                        let rate = side * other.yaw_rate;
                        lateral < width
                            || (closing > 0.
                                && forward.hypot(closing) - forward > rate * (lateral - width))
                    }) {
                        // There are exactly two cars. Keep the row gap
                        // separate from the clearance and brake checks.
                        let outside = 1 - report.index;
                        let turning = OutsideCar::turning_away(
                            old.allow_relay_turn(),
                            &body,
                            &traffic[outside],
                            numbers[outside],
                            side,
                            heading,
                            (sin, cos),
                        );
                        if let Some(plan) =
                            turning.and_then(|v| old.during_turn(&v, numbers[report.index], tick))
                        {
                            let target = plan.target_gap(gap, gain);
                            // Do not accelerate to make a larger gap.
                            // Limit this correction to the higher of the
                            // two current speeds.
                            gap = gap.max(target.min(lead + gain.max(0.) * RESPONSE_S));
                            crossings[i].rear_reserve = Some(plan);
                        }
                    }
                }
            }
            // The rear row can request full braking if the next report
            // omits the partner. Check both cars before this can occur.
            if traffic.len() == 2
                && pos.row_m < last
                && straight
                && pass
                && brake == 0.
                && !crossings[i].brake
                && crossings[i].shift == 0.
                && lead > body.half_length
                && lead < length
                && other.yaw_rate == 0.
                && forward < LANE_SPEED
            {
                if let Some(turn) = report.recent_turn.filter(|t| side * t.rate_rps > 0.) {
                    let (a, b) = angle.sin_cos();
                    let time = (lateral - contact_width(a.abs(), b.abs())) / closing;
                    let nose =
                        body.half_length + other.half_length * b.abs() + other.half_width * a.abs();
                    let coast_gain = speed - COAST_MARGIN_MPS - forward.hypot(closing);
                    // For an earlier entry, require one report interval
                    // plus the delay. Check the projected nose at the
                    // lower speed and reserve space for the outside tail.
                    let early = time <= RESPONSE_S + turn.age_s;
                    let entry_gain = if early { coast_gain } else { gain };
                    if time > REPORT_S + turn.age_s
                        && time <= RESPONSE_S + REPORT_S
                        && lead + coast_gain * time > nose
                        && lead + entry_gain * time < nose + PARALLEL_CLEARANCE_M
                        && b > 0.
                        && a * side < 0.
                    {
                        crossings[i].coast = outside_cars()
                            .find(|v| {
                                let required = if early {
                                    let outside = traffic[1 - report.index];
                                    if !room_for_tail(outside, v.speed, v.margin) {
                                        return false;
                                    }
                                    nose + PARALLEL_CLEARANCE_M
                                } else {
                                    length + 0.30
                                };
                                v.room_to_coast(speed, lead, required, coast_gain)
                            })
                            .and_then(|v| {
                                Some(ApproachCoast {
                                    number: v.number,
                                    server_id: source(v.number)?,
                                    tick,
                                })
                            });
                    }
                }
            }
            let mut request = forward + (gap - lead) / RESPONSE_S;
            if only_partner && parallel {
                if let Some(reserve) = previous {
                    if let Some(limit) =
                        reserve.partner_limit(numbers[report.index], lead, speed, forward)
                    {
                        crossings[i].rear_reserve = Some(reserve);
                        request = request.max(limit);
                    }
                }
            }
            // A slower partner can stay on the inside after it cancels
            // a lane change. On a straight, waiting for a speed advantage
            // can keep the cars side by side up to the bend. Start to open
            // the gap when the speeds almost match. Require a straight
            // section and no fast outside car within one stop gap for
            // this early start. Otherwise, require a speed advantage
            // or a clear tail.
            let inner = lead > 0.25
                && forward < LANE_SPEED
                && (speed > forward + COAST_MARGIN_MPS
                    || lead > length
                    || (speed + COAST_MARGIN_MPS >= forward
                        && lane.straight_for(progress, sin, cos, STOP_GAP_M)
                        && !outside_cars()
                            .any(|car| car.gap.abs() < STOP_GAP_M && car.can_cause_braking())))
                && (width..2. * OFFSET_M - 0.5).contains(&lateral)
                && other.yaw_rate == 0.
                && (closing.abs() <= PARALLEL_MPS || (lead > length && closing > 0.))
                && progress + STRAIGHT_M + 1. <= lane.line.length_m()
                && side * (lane.line.heading(progress + STRAIGHT_M) - heading).sin() > 0.02;
            if clear || early || pass || inner {
                FrontRows::request(&mut front, pos.row_m, request);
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
    fn limit_the_gap_correction_to_the_same_pass_and_one_response_interval() {
        let gap = RearGap {
            outside: 200,
            tick: 100,
            station: 120.,
            lead: 8.,
            forward: 13.,
            length: 4.8,
        };
        // We travel 0.7 m while the partner gains 0.6 m on us.
        let request = gap.request(gap.lead_at(&[200], 140, 120.7).unwrap());
        assert!((request - 6.).abs() < 1e-9);
        // Even if the partner closes the gap, do not exceed its speed.
        assert_eq!(gap.request(gap.lead_at(&[200], 180, 120.5).unwrap()), 13.);
        assert_eq!(gap.lead_at(&[200], 181, 120.5), None);
        assert_eq!(gap.lead_at(&[200], 99, 120.), None);
        for numbers in [&[][..], &[201], &[100, 200]] {
            assert_eq!(gap.lead_at(numbers, 140, 120.7), None);
        }
    }

    #[test]
    fn check_the_outside_car_and_the_projected_lead_when_the_partner_is_missing() {
        let gap = RearGap {
            outside: 200,
            tick: 100,
            station: 120.,
            lead: 6.,
            forward: 10.,
            length: 4.8,
        };
        let pair = PassingPair {
            partner: 100,
            outside: 200,
        };
        let mut car = OutsideCar {
            number: 200,
            gap: -1.,
            offset: 2.3,
            margin: 0.3,
            speed: 26.,
        };
        // The outside car has not reached us. Keep its identity.
        assert!(gap.can_continue(pair, &car, 5.4, 8.));
        car.gap = 0.;
        // At 8 m/s the partner gains two thirds of a metre during the pass.
        assert!(!gap.can_continue(pair, &car, 5.4, 8.));
        assert!(gap.can_continue(pair, &car, 6., 8.));
        assert!(!gap.can_continue(pair, &car, 6., LANE_SPEED));
        car.number = 201;
        assert!(!gap.can_continue(pair, &car, 6., 8.));
        car.number = 200;
        car.margin = PARALLEL_CLEARANCE_M;
        assert!(!gap.can_continue(pair, &car, 6., 8.));
        car.margin = 0.3;
        car.gap = STOP_GAP_M;
        assert!(!gap.can_continue(pair, &car, 6., 8.));
    }

    #[test]
    fn reserve_space_for_each_row_in_either_slot_order() {
        use crate::rolling::{schedule::Schedule, Circuit, Phase, Road, TrafficStep};
        let line = [[0., 0.], [220., 0.], [600., 30.]];
        let road = Road::new(&line, 6.).unwrap();
        let check = |slots: [u8; 3]| {
            let mut field = RollingField::new(&slots, &line, 140., &road).unwrap();
            let circuit = Circuit {
                shift_at_m: 540.,
                lap_m: 200.,
            };
            field.schedule = Some(Schedule::new(
                None,
                circuit,
                field.samples(),
                &field.lanes,
                Some(200.),
                0.,
            ));
            let report = |x, y| Body {
                center: [x, y],
                velocity: [19., 0.],
                ..Vehicle::default().body()
            };
            let update = |field: &mut RollingField, cars: &[Body]| {
                field.form_commands(&[0.; 3], cars, &[2, 4], TrafficStep::Measured(&[]));
            };
            // Identify both partners on the grid.
            update(
                &mut field,
                &[report(140., -OFFSET_M), report(140. - ROW_M, -OFFSET_M)],
            );
            let first = slots.iter().position(|&s| s == 1).unwrap();
            while field.samples()[first].center[0] < 217. {
                assert!(field.samples()[first].tick < u64::from(10 * HZ));
                field.step(Phase::Formation).unwrap();
            }
            // Slot 2 returns behind slot 1 at the bend. Slot 4 also
            // requests a gap behind slot 3 on the same step.
            let x = field.samples()[first].center[0] - STOP_GAP_M;
            let y = OFFSET_M + 3.;
            update(
                &mut field,
                &[report(x, y), report(x - ROW_M, OFFSET_M - 2.2)],
            );
            assert!(field.positions[first].room_for_partner, "{slots:?}");
            assert!(field.commands()[1].brake > 0.);
            field.commands()[1]
        };
        assert_eq!(check([1, 3, 5]), check([5, 3, 1]));
    }

    #[test]
    fn stop_steering_when_the_shorter_outside_car_clears_the_local_nose() {
        let local = Vehicle::default().body();
        let outside = Body {
            center: [local.center[0] + 4.2, local.center[1] - 2.017],
            half_length: 2.,
            ..local
        };
        let mut car = OutsideCar::relative(&local, &outside, 32, 1., (0., 1.)).unwrap();
        assert!(car.tail_gap(&outside, 0.) > 0.);
        assert!(car.tail_gap(&outside, 0.) < local.half_length);
        car.gap = 4.5;
        assert!(car.tail_gap(&outside, 0.) > local.half_length);
        car.gap = 1.9;
        assert!(car.tail_gap(&outside, 0.) < 0.);
    }

    #[test]
    fn allow_one_more_brake_step_only_if_the_rear_gap_permits_it() {
        // At a 3 m/s speed difference, the car needs 0.30 m for a
        // report and 0.75 m to match the speed of the other car.
        assert!(last_brake_step(1.06, -3.));
        assert!(!last_brake_step(1.10, -3.));
    }

    #[test]
    fn correct_only_a_measured_turn_towards_a_parallel_heading() {
        for side in [-1., 1.] {
            let angle = -side * 0.02_f64;
            let forward = 15. * angle.cos();
            let closing = -side * 15. * angle.sin();
            let estimate = |heading, rate, age_s| {
                let turn = crate::rolling::EntryTurn {
                    server_id: 1,
                    rate_rps: side * rate,
                    age_s,
                };
                closing_after_delay(forward, closing, heading, side, turn)
            };
            assert!((estimate(angle, 0.2, 0.05) - 15. * 0.01_f64.sin()).abs() < 1e-10);
            assert_eq!(estimate(angle, 0.5, 0.05), 0.);
            assert_eq!(estimate(angle, -0.2, 0.05), closing);
            assert_eq!(estimate(angle, 0.2, 0.), closing);
            assert_eq!(estimate(angle * 0.5, 0.2, 0.05), closing);
            assert_eq!(estimate(-angle, 0.2, 0.05), closing);
        }
    }

    #[test]
    fn close_pass_needs_the_same_two_sources_on_consecutive_steps() {
        let pair = PassingPair {
            partner: 21,
            outside: 32,
        };
        let sources = Some((92, 73));
        let pass = PassRecord {
            pair,
            tick: 100,
            sources,
            close: true,
        };
        assert!(pass.consecutive(pair, sources, 101));
        for tick in [99, 100, 102, 180] {
            assert!(!pass.consecutive(pair, sources, tick));
        }
        for ids in [None, Some((92, 74)), Some((91, 73)), Some((73, 92))] {
            assert!(!pass.consecutive(pair, ids, 101));
        }
        for changed in [
            PassingPair {
                partner: 20,
                ..pair
            },
            PassingPair {
                outside: 33,
                ..pair
            },
        ] {
            assert!(!pass.consecutive(changed, sources, 101));
        }
        let unverified = PassRecord {
            sources: None,
            ..pass
        };
        assert!(!unverified.consecutive(pair, None, 101));
    }

    #[test]
    fn one_report_cannot_extend_the_pass_or_change_the_pair() {
        let pass = PassRecord {
            sources: None,
            close: false,
            pair: PassingPair {
                partner: 21,
                outside: 32,
            },
            tick: 100,
        };
        for age in 1..=80 {
            let number = if age % 2 == 0 { 32 } else { 21 };
            assert!(pass.keep(&[number], pass.tick + age));
        }
        for number in [21, 32] {
            assert!(!pass.keep(&[number], 181));
            assert!(!pass.keep(&[number], 99));
        }
        for reports in [&[][..], &[30], &[21, 30], &[30, 32], &[32, 21]] {
            assert!(!pass.keep(reports, 120));
        }
    }

    #[test]
    fn only_continue_the_same_pass_while_the_partner_straightens() {
        let pair = PassingPair {
            partner: 21,
            outside: 32,
        };
        let allow = |previous, side, turn, closing| {
            let body = Body {
                yaw_rate: turn,
                ..Vehicle::default().body()
            };
            pair.can_straighten(previous, (&body, &body), side, closing, 1., 0.)
        };
        for side in [1., -1.] {
            let turn = 0.06 * side;
            assert!(allow(Some(pair), side, turn, 0.1));
            assert!(!allow(None, side, turn, 0.1));
            assert!(!allow(
                Some(PassingPair {
                    partner: 22,
                    ..pair
                }),
                side,
                turn,
                0.1
            ));
            assert!(!allow(
                Some(PassingPair {
                    outside: 33,
                    ..pair
                }),
                side,
                turn,
                0.1
            ));
            assert!(!allow(Some(pair), side, -turn, 0.1));
            assert!(allow(Some(pair), side, 0., -1e-12));
            assert!(allow(Some(pair), side, 0., -PARALLEL_MPS));
            assert!(!allow(Some(pair), side, 0., (-PARALLEL_MPS).next_down()));
            assert!(!allow(Some(pair), side, turn, -0.1));
            assert!(!allow(Some(pair), side, 0.2 * side, 0.1));
        }
    }

    #[test]
    fn lateral_motion_cannot_increase_the_rear_gap() {
        let a = Body {
            velocity: [12., 0.5],
            ..Vehicle::default().body()
        };
        let b = Body {
            velocity: [12.01, 0.],
            ..a
        };
        // The driver has the higher total speed. The partner gains
        // 5 mm along the straight during the next half second.
        let gap = minimum_lead(&a, &b, (0., 1.), 5.502, 0.5);
        assert!((gap - 5.497).abs() < 1e-9);
        assert_eq!(minimum_lead(&b, &a, (0., 1.), 5.502, 0.5), 5.502);
        assert_eq!(minimum_lead(&b, &a, (1., 0.), 6., 0.5), 5.75);
    }

    #[test]
    fn a_fast_turn_needs_space_for_both_cars_and_the_same_pair() {
        let pair = PassingPair {
            partner: 21,
            outside: 32,
        };
        let driver = Vehicle::default().body();
        let partner = Body {
            half_length: 3.,
            half_width: 1.1,
            yaw_rate: 0.4,
            ..driver
        };
        let limit = driver.half_length.hypot(driver.half_width)
            + partner.half_length.hypot(partner.half_width)
            + 0.30;
        let allow = |previous, side, closing, lead| {
            pair.can_straighten(previous, (&driver, &partner), side, closing, 0.5, lead)
        };
        assert!(!allow(Some(pair), 1., 0.2, limit));
        assert!(allow(Some(pair), 1., 0.2, limit.next_up()));
        assert!(!allow(None, 1., 0.2, limit + 1.));
        assert!(!allow(Some(pair), -1., 0.2, limit + 1.));
        assert!(!allow(Some(pair), 1., -0.1, limit + 1.));
    }

    #[test]
    fn reserve_the_coast_margin_only_for_the_low_speed_pass() {
        let mut crossing = Crossing::default();
        crossing.pass.rear_guard = RearGuard::Formation;
        assert!(crossing.speed_limit().is_infinite());
        crossing.pass.rear_guard = RearGuard::Lane;
        assert_eq!(crossing.speed_limit(), LANE_SPEED - COAST_MARGIN_MPS);
        crossing.brake = true;
        assert_eq!(crossing.speed_limit(), YIELD_SPEED);
    }

    #[test]
    fn choose_the_first_car_to_clear_in_either_report_order() {
        let car = |number, gap, speed| OutsideCar {
            number,
            gap,
            speed,
            margin: 0.5,
            offset: 2.5,
        };
        let near = car(200, -54., 24.);
        for (speed, expected) in [(34., 201), (32., 200)] {
            // At 32 m/s both cars take 2.5 s to clear the gap.
            let far = car(201, -74., speed);
            for cars in [[&near, &far], [&far, &near]] {
                let first = cars.into_iter().min_by(|a, b| a.pass_order(b)).unwrap();
                assert_eq!(first.number, expected);
            }
        }
    }

    #[test]
    fn reserve_space_only_for_an_entry_during_the_outside_pass() {
        let mut car = OutsideCar {
            number: 20,
            speed: PACE + 12.,
            gap: -9.,
            margin: 0.06,
            offset: 2.06,
        };
        let forward = 13.;
        let finish = 15. / (car.speed - forward) + RESPONSE_S;
        // The partner closes at 1 m/s. The outside car can take
        // 0.75 s to draw level. Keep both time limits exclusive.
        assert!(!car.overlaps_entry(forward, 0.75, 1.));
        assert!(car.overlaps_entry(forward, 0.75_f64.next_up(), 1.));
        assert!(car.overlaps_entry(forward, finish.next_down(), 1.));
        assert!(!car.overlaps_entry(forward, finish, 1.));
        assert!(!car.overlaps_entry(forward, 0.80, 0.));
        assert!(!car.overlaps_entry(forward, 0.80, 2.));
        car.speed = car.speed.next_down();
        assert!(!car.overlaps_entry(forward, 0.80, 1.));
        car.speed = PACE + 12.;
        car.gap = 0.;
        assert!(!car.overlaps_entry(forward, 0.2, 1.));
    }

    #[test]
    fn allow_time_for_the_rear_gap_and_for_the_outside_pass() {
        let mut car = OutsideCar {
            number: 20,
            speed: PACE + STOP_GAP_M,
            gap: -10.,
            margin: 0.06,
            offset: 2.06,
        };
        // At the formation speed we can gain 4 m before entry.
        // The outside car needs 1 s to gain two stop gaps at the partner speed.
        let speed = car.speed - 2. * STOP_GAP_M;
        assert!(car.enters_first(6., speed, 0.6, 0.9, 4.8, None));
        assert!(!car.enters_first(6., speed, 0.4, 0.9, 4.8, None));
        assert!(!car.enters_first(6., speed, 1.5, 0.9, 4.8, None));
        assert!(!car.enters_first(6., speed, 0.6, 0., 4.8, None));
        assert!(!car.enters_first(6., speed + 0.1, 0.6, 0.9, 4.8, None));
        car.speed = car.speed.next_down();
        assert!(!car.enters_first(6., speed - 1., 0.6, 0.9, 4.8, None));
    }

    #[test]
    fn require_room_at_lane_entry_and_at_the_end_of_a_fast_pass() {
        let mut car = OutsideCar {
            number: 20,
            speed: PACE + 10.,
            gap: -7.,
            margin: 0.03,
            offset: 2.03,
        };
        let forward = PACE - 4.;
        // The lead is 8 m at 0.7 s and 10.4 m at 1.3 s.
        assert!(!car.can_open_row(5.2, forward, 0., PACE));
        assert!(car.can_open_row(5.2, forward, STOP_GAP_M, PACE));
        let entry = |space, speed| car.enters_first(5.2, forward, space, 0.8, 4.8, speed);
        assert!(entry(0.4, Some(PACE - COAST_MARGIN_MPS)));
        assert!(entry(0.4, Some(PACE - COAST_MARGIN_MPS - 0.01)));
        assert!(!entry(0.4, Some(PACE - 0.9)));
        assert!(!entry(0.4, None));
        assert!(!entry(0.15, Some(PACE)));
        assert!(!entry(1., Some(PACE)));

        let reserve = |mode, speed| car.rear_reserve(10, 5.2, speed, Some(mode), None, 1);
        assert!(reserve(GapMode::EarlyEntry, forward).is_some());
        assert!(reserve(GapMode::FullRow, forward).is_none());
        assert!(reserve(GapMode::RelayEntry, forward).is_none());
        assert!(reserve(GapMode::EarlyEntry, PACE - 2.5).is_none());
        // With a slower pass, entry after the cars draw level is too late.
        assert!(car.enters_first(5.2, forward, 0.6, 0.8, 4.8, Some(PACE)));
        car.speed -= 0.01;
        assert!(!car.enters_first(5.2, forward, 0.6, 0.8, 4.8, Some(PACE)));
        assert!(car.enters_first(5.2, forward, 0.4, 0.8, 4.8, Some(PACE)));
    }

    #[test]
    fn check_tail_clearance_before_the_first_brake_input() {
        let car = OutsideCar {
            number: 20,
            speed: PACE + 9.5,
            gap: -9.,
            margin: 0.06,
            offset: 2.06,
        };
        // At formation pace the lead reaches 9 m before the cars
        // draw level, but it is only 7.45 m at lane entry.
        let forward = PACE - 4.7;
        assert!(car.can_open_row(5.1, forward, 0., PACE));
        let entry = |length, speed| car.enters_first(5.1, forward, 0.4, 0.8, length, speed);
        // The normal brake input starts at a lead of 5.12 m.
        assert!(entry(4.8, Some(PACE)));
        assert!(!entry(4.83, Some(PACE)));
        assert!(!entry(4.8, None));
        assert!(!entry(4.8, Some(forward)));
    }

    #[test]
    fn require_the_current_lead_if_only_the_lower_speed_gives_clearance() {
        let car = OutsideCar {
            number: 20,
            speed: PACE + 9.5,
            gap: -9.,
            margin: 0.06,
            offset: 2.06,
        };
        let entry = |lead, forward| car.enters_first(lead, forward, 0.4, 0.8, 4.8, Some(PACE));
        assert!(!clears_before_braking(4.8, 14.5, PACE));
        assert!(clears_before_braking(4.8, 14.5, PACE - COAST_MARGIN_MPS));
        assert!(!entry(4.8 + 0.30, 14.5));
        assert!(entry(5.11, 14.5));
        assert!(!entry(5.11, 14.3));
    }

    #[test]
    fn wait_for_side_clearance_only_if_the_outside_car_is_far_enough_behind() {
        let body = crate::dynamics::Vehicle::default().body();
        let mut car = OutsideCar {
            number: 20,
            speed: PACE + 9.5,
            gap: -10.,
            margin: 0.045,
            offset: 2.045,
        };
        assert!(!room_for_tail(body, car.speed, car.margin));
        assert!(car.room_is_opening(body, PACE, 0.08));
        assert!(!car.room_is_opening(body, PACE, 0.01));
        assert!(!car.room_is_opening(body, PACE, -0.08));
        car.gap = -9.9;
        assert!(!car.room_is_opening(body, PACE, 0.08));
    }

    #[test]
    fn check_the_stop_gap_before_coasting_for_a_fast_crossing() {
        let mut car = OutsideCar {
            number: 20,
            speed: PACE + 9.5,
            gap: -9.,
            margin: 0.06,
            offset: 2.06,
        };
        let forward = PACE - 5.1;
        let check = |car: &OutsideCar, speed| car.enters_first(4.9, forward, 0.4, 0.8, 4.8, speed);
        assert!(!check(&car, None));
        assert!(check(&car, Some(PACE)));
        assert!(!car.opens_while_coasting(4.9, PACE, PACE - 5.));
        assert!(!car.opens_while_coasting(4.9, PACE - 0.31, 14.));
        // At a gain of 4.8 m/s the lead reaches 6.37 m with
        // 3 m to close. With only 2 m to close it reaches 5.88 m.
        car.gap = -8.;
        assert!(!check(&car, Some(PACE)));
        car.gap = -9.;
        car.speed = PACE + FAST_PASS_MPS;
        assert!(!car.opens_while_coasting(4.9, PACE, forward));
    }

    #[test]
    fn check_both_gaps_before_a_slower_outside_pass() {
        let car = OutsideCar {
            number: 20,
            speed: PACE + 9.5,
            gap: -13.,
            margin: 0.03,
            offset: 2.03,
        };
        let forward = PACE - 2.5;
        // At the formation limit the outside car needs 2 s to get
        // 6 m ahead. The lead at level is less than 9 m.
        assert!(!car.can_open_row(5.2, forward, 0., PACE));
        let entry =
            |car: &OutsideCar, space, speed| car.enters_first(5.2, forward, space, 0.8, 4.8, speed);
        assert!(entry(&car, 0.4, Some(PACE)));
        assert!(!entry(&car, 0.4, None));
        assert!(!entry(&OutsideCar { gap: -13.01, ..car }, 0.4, Some(PACE)));
        // At the lower speed we gain 2.2 m/s. After 0.35 s the
        // lead is only 5.97 m. At 1.35 s the outside car has passed.
        assert!(!entry(&car, 0.28, Some(PACE)));
        assert!(!entry(&car, 1.08, Some(PACE)));
        // A loss of 0.3 m/s still gives 6.15 m at entry after
        // 0.5 s, but less than 9 m at the end of the pass.
        assert!(!entry(&car, 0.4, Some(PACE - 0.3)));
    }

    #[test]
    fn do_not_count_on_acceleration_after_braking_for_a_missing_report() {
        let car = OutsideCar {
            number: 20,
            speed: 30.,
            gap: -7.75,
            margin: 0.03,
            offset: 2.03,
        };
        // At 19 m/s the outside car reaches 6 m ahead in 1.25 s.
        // We gain exactly the missing 3.75 m on the partner.
        let entry = |space, speed| car.enters_first(5.25, 16., space, 0.8, 4.8, speed);
        assert!(entry(0.4, Some(19.)));
        assert!(!entry(0.4, Some(18.99)));
        assert!(!entry(0.4, None));
        // At entry after 0.25 s the lead must exceed 6 m.
        assert!(!entry(0.2, Some(19.)));
        assert!(!car.can_open_row(5.25, 16., STOP_GAP_M, car.speed));
    }

    #[test]
    fn require_outward_motion_and_both_reports_on_each_turn_step() {
        let body = Vehicle::default().body();
        let plan = RearReserve {
            server_ids: None,
            pair: PassingPair {
                partner: 10,
                outside: 20,
            },
            mode: GapMode::FullRow,
            matched_speed: Some(15.),
            coast: false,
            until: 180,
        };
        let mut early = RearReserve {
            mode: GapMode::EarlyEntry,
            ..plan
        };
        assert!(!early.allow_relay_turn());
        assert!(early.relay_pair(&[10, 20]).is_none());
        early.record_sources(&[(10, 1), (20, 2)]);
        assert!(early.allow_relay_turn());
        assert_eq!(early.relay_pair(&[20, 10]), Some((10, 20)));
        assert!(early.relay_pair(&[20]).is_none());
        assert!(early.relay_pair(&[10, 30]).is_none());
        assert!(early.same_sources(&[(20, 2), (10, 1)]));
        assert!(!early.same_sources(&[(10, 1), (20, 3)]));
        assert!(!early.same_sources(&[(10, 3), (20, 2)]));
        for side in [-1., 1.] {
            let mut other = Body {
                center: [body.center[0] - 3., body.center[1] - side * 2.065],
                velocity: [27., -side * 0.27],
                yaw: -side * 0.01,
                yaw_rate: -side * 0.12,
                ..body
            };
            let turn =
                |car: &Body| OutsideCar::turning_away(false, &body, car, 20, side, 0., (0., 1.));
            let mut car = turn(&other).unwrap();
            let next = plan.during_turn(&car, 10, 110).unwrap();
            assert_eq!(next.matched_speed, None);
            assert!(!next.keep(&[10], 111));
            assert!(!next.keep(&[20], 111));
            assert!(next.during_turn(&car, 10, 111).is_some());
            assert!(next.during_turn(&car, 10, 112).is_none());
            assert!(plan.during_turn(&car, 11, 110).is_none());
            car.number = 21;
            assert!(plan.during_turn(&car, 10, 110).is_none());
            car.number = 20;
            car.gap = STOP_GAP_M;
            assert!(plan.during_turn(&car, 10, 110).is_none());
            other.velocity[1] *= -1.;
            assert!(turn(&other).is_none());
            other.velocity[1] *= -1.;
            other.yaw *= -1.;
            assert!(turn(&other).is_none());
            other.yaw *= -1.;
            other.yaw_rate = 0.;
            assert!(turn(&other).is_none());
            let relay =
                |car: &Body| OutsideCar::turning_away(true, &body, car, 20, side, 0., (0., 1.));
            assert!(relay(&other).is_some());
            assert!(relay(&Body { yaw: 0., ..other }).is_none());
            assert!(relay(&Body {
                velocity: [27., side * 0.27],
                ..other
            })
            .is_none());
            assert!(relay(&Body {
                yaw_rate: side * 0.12,
                ..other
            })
            .is_none());
            other.yaw_rate = side * 0.12;
            assert!(turn(&other).is_none());
        }
    }

    #[test]
    fn keep_a_matched_speed_only_for_the_same_close_pass() {
        let mut car = OutsideCar {
            number: 20,
            speed: 28.,
            gap: -3.,
            margin: 0.06,
            offset: 2.06,
        };
        let mut plan = RearReserve {
            server_ids: None,
            mode: GapMode::FullRow,
            pair: PassingPair {
                partner: 10,
                outside: 20,
            },
            until: 181,
            matched_speed: None,
            coast: false,
        };
        plan.match_pace(&car, ROW_M, 15., 15.);
        assert_eq!(plan.partner_limit(10, ROW_M, 15., 15.1), Some(15.));
        assert_eq!(plan.partner_limit(10, ROW_M, 15., 14.9), Some(14.9));
        assert_eq!(plan.partner_limit(11, ROW_M, 15., 15.), None);
        assert_eq!(plan.partner_limit(10, ROW_M - 0.2, 15., 15.), None);
        assert_eq!(plan.partner_limit(10, ROW_M, 15., 14.), None);
        for number in [10, 20] {
            assert!(plan.keep(&[number], 180));
            assert!(!plan.keep(&[number], 181));
        }
        assert!(!plan.keep(&[21], 110));
        assert!(!plan.keep(&[10, 20], 110));
        assert!(!plan.keep(&[], 110));

        plan.match_pace(&car, ROW_M - 0.1, 15., 15.);
        assert_eq!(plan.matched_speed, None);
        plan.match_pace(&car, ROW_M, 14., 15.);
        assert_eq!(plan.matched_speed, None);
        for gap in [-5., 0., 1.] {
            car.gap = gap;
            plan.match_pace(&car, ROW_M, 15., 15.);
            assert_eq!(plan.matched_speed, None);
        }
    }

    #[test]
    fn check_the_time_to_open_the_stop_gap_before_lane_entry() {
        let mut car = OutsideCar {
            number: 20,
            speed: 26.,
            gap: -10.,
            margin: 0.07,
            offset: 2.07,
        };
        // Gain 0.2 m/s at the full speed of the other car. A lead
        // of 5.95 m requires 0.25 s. The side travel is at most
        // 0.6 * 0.25 - 0.5 * 14 * 0.04 * 0.25^2 = 0.1325 m.
        let along = 14_f64.hypot(0.6) + 0.2;
        let check = |car: &OutsideCar, lead, space| {
            car.opens_before_entry(lead, along, 14., space, 0.6, 0.04)
        };
        assert!(check(&car, 5.95, 0.133));
        assert!(!check(&car, 5.95, 0.132));
        assert!(!check(&car, 5.939, 0.3));
        assert!(!car.opens_before_entry(5.95, 14.01, 14., 0.3, 0.6, 0.04));
        assert!(!car.opens_before_entry(5.95, along, 14., 0.3, 0.6, 0.2));
        assert!(!car.opens_before_entry(5.95, along, 14., 0.3, 0.6, 0.));
        // The outside car would reach the stop gap too soon.
        car.gap = -8.8;
        assert!(!check(&car, 5.95, 0.133));
        // Even a small deficit needs a full response interval.
        car.gap = -8.;
        assert!(!check(&car, 5.99, 0.133));
    }

    #[test]
    fn require_both_distances_before_coasting_for_a_fast_pass() {
        let mut car = OutsideCar {
            number: 20,
            speed: 30.,
            gap: -7.4,
            margin: PARALLEL_CLEARANCE_M,
            offset: 2.05,
        };
        let coast = |car: &OutsideCar, partner| car.can_coast(4.9, 4.8, 19.4, partner);
        assert!(coast(&car, 15.4));
        // The tail clears, but the lead stays below 9 m.
        assert!(!coast(&car, 16.));
        // The lead reaches 9 m, but the tail clears too late.
        car.gap = -6.4;
        assert!(!coast(&car, 15.4));
        car.gap = -8.2;
        assert!(!coast(&car, 15.4));
        // Only continue an existing plan inside the stop gap.
        car.gap = -5.;
        assert!(!coast(&car, 15.4));
        assert!(car.close_approach(19.3));
        assert!(!car.close_approach(18.8));
        car.margin += 0.01;
        assert!(!car.close_approach(19.3));
        car.margin = PARALLEL_CLEARANCE_M;
        car.speed = 29.;
        assert!(!car.close_approach(19.3));
        car.speed = 30.;
        car.gap = 0.;
        assert!(!car.close_approach(19.3));
    }

    #[test]
    fn keep_the_rear_reserve_only_for_the_same_close_pass() {
        let mut car = OutsideCar {
            number: 20,
            gap: -8.,
            margin: PARALLEL_CLEARANCE_M,
            offset: 2.1,
            speed: PACE + 8.,
        };
        // The first partner leaves too little time to open a full row gap.
        assert!(car
            .rear_reserve(10, 5.5, 16.4, Some(GapMode::FullRow), None, 100)
            .is_none());
        assert!(car.rear_reserve(10, 5.5, 15., None, None, 100).is_none());
        let plan = car
            .rear_reserve(10, 5.5, 15., Some(GapMode::FullRow), None, 100)
            .unwrap();
        assert!(plan.keep(&[10], 179));
        assert!(plan.keep(&[20], 179));
        assert!(plan.keep(&[10], 180));
        assert!(!plan.keep(&[10], 181));
        assert!(!plan.keep(&[30], 110));
        assert!(!plan.keep(&[], 110));
        assert!(!plan.keep(&[20, 10], 110));

        car.gap = -STOP_GAP_M;
        let keep = |outside: &OutsideCar, partner, tick| {
            outside
                .rear_reserve(partner, 6.5, 15., None, Some(plan), tick)
                .is_some()
        };
        assert!(keep(&car, 10, 180));
        assert!(keep(&car, 10, 181));
        assert!(!keep(&car, 10, 182));
        assert!(!keep(&car, 11, 160));
        car.number = 21;
        assert!(!keep(&car, 10, 160));
        car.number = 20;
        car.margin += 0.001;
        assert!(!keep(&car, 10, 160));
    }

    #[test]
    fn release_the_gap_only_while_both_reports_confirm_the_same_pass() {
        let mut car = OutsideCar {
            number: 20,
            speed: PACE + 8.,
            gap: -8.,
            margin: PARALLEL_CLEARANCE_M,
            offset: 2.1,
        };
        let plan = car
            .rear_reserve(10, 5.5, 15., Some(GapMode::EarlyEntry), None, 100)
            .unwrap();
        assert!(plan.release(&car, 10, 110).is_none());
        car.gap = STOP_GAP_M + 0.5 * car.speed;
        let release = plan.release(&car, 10, 110).unwrap();
        assert!(!release.keep(&[10], 111));
        assert!(release.release(&car, 10, 111).is_some());
        assert!(release.release(&car, 10, 112).is_none());
        assert!(release.release(&car, 11, 111).is_none());
        car.number = 21;
        assert!(release.release(&car, 10, 111).is_none());
        car.number = 20;
        car.gap = STOP_GAP_M + car.speed;
        assert!(release.release(&car, 10, 111).is_none());
    }

    #[test]
    fn limit_a_missing_outside_report_to_three_seconds() {
        let mut car = OutsideCar {
            number: 20,
            gap: -400.,
            margin: 0.4,
            offset: 2.4,
            speed: 25.,
        };
        assert_eq!(car.fallback_until(17), 17 + 3 * u64::from(HZ));
        // The outside car must gain 19.5 m at 25 - 5.5 m/s.
        car.gap = -13.5;
        assert_eq!(car.fallback_until(17), 17 + u64::from(HZ));
    }

    #[test]
    fn use_the_measured_gap_as_soon_as_the_partner_returns() {
        let pass = BendPass {
            number: 200,
            until: 800,
            remaining_m: 0.01,
        };
        let mut missing = Crossing::default();
        missing.continue_pass(pass, None, 5., &[200]);
        assert_eq!(missing.speed_limit(), BOX_SPEED);
        // The partner is closer than the estimate. A different car
        // on the outside must not cancel the speed limit.
        let mut closer = Crossing::default();
        closer.continue_pass(missing.bend_pass.unwrap(), Some(-4.), 5., &[100, 201]);
        assert_eq!(closer.speed_limit(), YIELD_SPEED);
        assert_eq!(closer.shift, 0.);
        let held = closer.bend_pass.unwrap();
        assert_eq!(held.until, 800);
        assert_eq!(held.remaining_m, 2.);
        // With both cars back in view, use the normal controls.
        let mut returned = Crossing::default();
        returned.continue_pass(held, Some(-7.), 5., &[200, 100]);
        assert!(!returned.brake);
        assert!(returned.bend_pass.is_none());
    }

    #[test]
    fn only_the_car_that_blocked_the_move_can_release_it() {
        let mut car = OutsideCar {
            number: 20,
            gap: STOP_GAP_M - 0.01,
            margin: 0.4,
            offset: 2.4,
            speed: 25.,
        };
        let blocked = OutsidePass::Blocked(car.number);
        assert!(car.blocks_move(15.));
        assert!(!car.just_passed(15., blocked));
        car.gap = STOP_GAP_M;
        assert!(!car.blocks_move(15.));
        assert!(car.just_passed(15., blocked));
        assert!(!car.just_passed(15., OutsidePass::None));
        assert!(!car.just_passed(15., OutsidePass::Blocked(21)));
        assert!(!car.just_passed(24., blocked));
        // The car cannot move this far in a single report interval.
        car.gap += 1.1;
        assert!(!car.just_passed(15., blocked));
    }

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

    fn straight_with_a_rear_row(end_m: f64) -> (RollingField, Body) {
        use crate::rolling::{schedule::Schedule, Circuit, Phase, Road, TrafficStep};
        let line = [[0., 0.], [end_m, 0.], [600., 30.]];
        let road = Road::new(&line, 6.).unwrap();
        let mut field = RollingField::new(&[1, 3, 4], &line, 140., &road).unwrap();
        field.schedule = Some(Schedule::new(
            None,
            Circuit {
                shift_at_m: 540.,
                lap_m: 200.,
            },
            field.samples(),
            &field.lanes,
            Some(200.),
            0.,
        ));
        let partner = Body {
            center: [140., -OFFSET_M],
            velocity: [15., 0.],
            ..Vehicle::default().body()
        };
        let measured = TrafficStep::Measured(&[]);
        field.form_commands(&[0.; 3], &[partner], &[2], measured);
        while field.samples()[0].center[0] < 160. {
            assert!(field.samples()[0].tick < u64::from(10 * HZ));
            field.step(Phase::Formation).unwrap();
        }
        (field, partner)
    }

    #[test]
    fn keep_the_source_ids_when_a_pass_starts_on_a_projected_step() {
        use crate::rolling::{EntryTurn, TrafficStep};
        let (mut field, mut partner) = straight_with_a_rear_row(320.);
        let [x, y] = field.samples()[0].center;
        let ids = [12, 17].map(|server_id| EntryTurn {
            server_id,
            ..EntryTurn::default()
        });
        // At this speed the outside car cannot start the earlier
        // coasting plan. The first projected step clears the tail.
        let mut outside = Body {
            center: [x - 6.15, y + 2.05],
            velocity: [29., 0.],
            ..Vehicle::default().body()
        };
        partner.center = [x - 5.08, y - 2.56];
        partner.velocity = [10.5, 0.8];
        partner.yaw = 0.8_f64.atan2(10.5);
        let command = |field: &mut RollingField, partner, outside, step| {
            field.form_commands(&[0.; 3], &[partner, outside], &[2, 200], step);
            field.positions[0].rear_reserve
        };
        assert!(command(&mut field, partner, outside, TrafficStep::Relay(&[], &ids)).is_none());
        let project = |partner: &mut Body, outside: &mut Body, dt: f64| {
            partner.center[0] += (10.5 - PACE) * dt;
            partner.center[1] += 0.8 * dt;
            outside.center[0] += (outside.velocity[0] - PACE) * dt;
        };
        project(&mut partner, &mut outside, 0.005);
        let plan = command(&mut field, partner, outside, TrafficStep::Projected).unwrap();
        assert!(plan.mode == GapMode::EarlyEntry);
        // At 30 ms the outside car is too close for a new pass.
        project(&mut partner, &mut outside, 0.025);
        assert!(command(&mut field, partner, outside, TrafficStep::Relay(&[], &ids)).is_some());
        let mut changed = ids;
        changed[1].server_id += 1;
        assert!(command(
            &mut field,
            partner,
            outside,
            TrafficStep::Relay(&[], &changed)
        )
        .is_none());
    }

    #[test]
    fn use_a_close_approach_only_for_the_same_car_and_one_response() {
        use crate::rolling::{EntryTurn, TrafficStep};
        let (mut field, mut partner) = straight_with_a_rear_row(320.);
        let [x, y] = field.samples()[0].center;
        partner.center = [x - 4.25, y - 2.277];
        partner.velocity = [16.39, 0.748];
        partner.yaw = 0.748_f64.atan2(16.39);
        let outside = Body {
            center: [x - 5.62, y + 2.01],
            velocity: [29.46, 0.],
            ..Vehicle::default().body()
        };
        let source = EntryTurn {
            server_id: 17,
            ..EntryTurn::default()
        };
        let turn = EntryTurn {
            server_id: 12,
            rate_rps: -0.04,
            age_s: 0.02,
        };
        let mut prepare = |input| {
            field.form_commands(
                &[0.; 3],
                &[outside, partner],
                &[200, 2],
                TrafficStep::Relay(&[], &[source, input]),
            );
            field.positions[0].coast
        };
        // Do not rely on a turn towards us or on an old report.
        assert!(prepare(EntryTurn {
            rate_rps: 0.04,
            ..turn
        })
        .is_none());
        assert!(prepare(EntryTurn {
            age_s: 0.05,
            ..turn
        })
        .is_none());
        let plan = prepare(turn).unwrap();
        assert!(plan.current(&[200], Some(17), plan.tick + 80));
        assert!(!plan.current(&[200], Some(17), plan.tick + 81));
        assert!(!plan.current(&[200], None, plan.tick + 1));
        assert!(!plan.current(&[200, 2], Some(17), plan.tick + 1));
        assert!(!plan.current(&[201], Some(17), plan.tick + 1));
        let report = |field: &mut RollingField, car, id| {
            field.form_commands(&[0.; 3], &[car], &[200], TrafficStep::Relay(&[], &[id]));
            field.positions[0].coast.is_some()
        };
        assert!(report(&mut field, outside, source));
        assert!(!report(&mut field, outside, turn));
        assert!(!report(&mut field, outside, source));
        field.positions[0].coast = Some(plan);
        assert!(!report(
            &mut field,
            Body {
                yaw_rate: 0.05,
                ..outside
            },
            source
        ));
        field.positions[0].coast = Some(plan);
        field.commands[0].brake = 1.;
        assert!(!report(&mut field, outside, source));
    }

    #[test]
    fn clear_the_tail_before_both_approach_deadlines() {
        let mut car = OutsideCar {
            number: 20,
            gap: -8.,
            speed: PACE + 9.5,
            margin: 0.07,
            offset: 2.07,
        };
        let forward = PACE - 4.;
        let check =
            |v: &OutsideCar, lead, entry| v.clears_on_approach(lead, 4.8, PACE, forward, entry);
        assert!(check(&car, 4.9, 0.4));
        assert!(!check(&car, 4.8, 0.4));
        assert!(!check(&car, 4.9, 0.2));
        assert!(!check(&car, 4.9, 0.9));
        // With a smaller gain, 0.1 s is too short to clear the tail.
        assert!(!car.clears_on_approach(4.81, 4.8, PACE, PACE - 3., 0.5));
        // At 6.3 m the outside car reaches 6 m before the next report.
        car.gap = -6.3;
        assert!(!check(&car, 4.9, 0.4));
        car.gap = -6.;
        assert!(!check(&car, 5.1, 0.4));
    }

    #[test]
    fn do_not_continue_the_side_offset_for_a_replacement_partner() {
        use crate::rolling::{EntryTurn, TrafficStep};
        for (new_ids, omit, keep) in [
            ([12, 17], false, true),
            ([13, 17], false, false),
            ([12, 18], false, false),
            ([12, 17], true, true),
            ([13, 17], true, false),
        ] {
            let reports = |ids: [u16; 2]| {
                ids.map(|server_id| EntryTurn {
                    server_id,
                    ..EntryTurn::default()
                })
            };
            let (mut field, mut partner) = straight_with_a_rear_row(320.);
            let [x, y] = field.samples()[0].center;
            let mut outside = Body {
                center: [x - 11., y + 2.017],
                velocity: [28.92, 0.],
                ..Vehicle::default().body()
            };
            partner.center = [x - 3.7, y - 2.7];
            partner.velocity = [15.2, 0.82];
            partner.yaw = 0.82_f64.atan2(15.2);
            field.form_commands(
                &[0.; 3],
                &[partner, outside],
                &[2, 200],
                TrafficStep::Relay(&[], &reports([12, 17])),
            );
            assert_eq!(field.positions[0].side_pass, Some(200));
            if omit {
                field.form_commands(
                    &[0.; 3],
                    &[outside],
                    &[200],
                    TrafficStep::Relay(&[], &reports([12, 17])[1..]),
                );
                assert_eq!(field.positions[0].side_partner, Some((2, 12)));
            }
            partner.center = [x - 5.18, y - 2.30];
            partner.velocity = [15.1, 0.8];
            partner.yaw = 0.8_f64.atan2(15.1);
            outside.center = [x - 6.5, y + 2.05];
            outside.velocity = [29., 0.];
            field.form_commands(
                &[0.; 3],
                &[partner, outside],
                &[2, 200],
                TrafficStep::Relay(&[], &reports(new_ids)),
            );
            assert!(field.positions[0].rear_reserve.is_some());
            assert_eq!(
                field.positions[0].side_pass,
                keep.then_some(200),
                "{new_ids:?}, omitted {omit}"
            );
        }
    }

    #[test]
    fn keep_speed_for_one_report_only_with_the_same_outside_car() {
        use crate::rolling::{EntryTurn, TrafficStep};
        let ids = [12, 17].map(|server_id| EntryTurn {
            server_id,
            ..EntryTurn::default()
        });
        for (age, id, rate, brake, hold) in [
            (40, 17, 0., 0., true),
            (41, 17, 0., 0., false),
            (1, 18, 0., 0., false),
            (1, 17, 0.1, 0., false),
            (1, 17, 0., 1., false),
        ] {
            let (mut field, mut partner) = straight_with_a_rear_row(320.);
            let [x, y] = field.samples()[0].center;
            let mut outside = Body {
                center: [x - 11., y + 2.017],
                velocity: [28.92, 0.],
                ..Vehicle::default().body()
            };
            partner.center = [x - 3.7, y - 2.7];
            partner.velocity = [15.2, 0.82];
            partner.yaw = 0.82_f64.atan2(15.2);
            field.form_commands(
                &[0.; 3],
                &[partner, outside],
                &[2, 200],
                TrafficStep::Relay(&[], &ids),
            );
            let tick = field.samples()[0].tick;
            assert_eq!(field.positions[0].side_pair_tick, Some(tick));
            field.positions[0].side_pair_tick = Some(tick - age);
            field.commands[0].brake = brake;
            outside.yaw_rate = rate;
            let source = EntryTurn {
                server_id: id,
                ..ids[1]
            };
            field.form_commands(
                &[0.; 3],
                &[outside],
                &[200],
                TrafficStep::Relay(&[], &[source]),
            );
            // Inspect the request. A rear row that keeps up does
            // not cause braking even if there is no request.
            field.commands[0].brake = brake;
            let mut crossings = [Crossing::default(); MAX_CARS];
            let front = field.crossing_rows(&[outside], &[200], &mut crossings);
            assert_eq!(
                front.is_some(),
                hold,
                "age {age}, ID {id}, rate {rate}, brake {brake}"
            );
            if hold {
                assert_eq!(field.positions[0].side_pair_tick, Some(tick - age));
            }
        }
    }

    #[test]
    fn cancel_coasting_if_the_outside_report_changes_source_or_direction() {
        use crate::rolling::{EntryTurn, TrafficStep};
        let (mut field, mut partner) = straight_with_a_rear_row(320.);
        let [x, y] = field.samples()[0].center;
        let ids = [12, 17].map(|server_id| EntryTurn {
            server_id,
            ..EntryTurn::default()
        });
        let outside = Body {
            center: [x - 6.15, y + 2.05],
            velocity: [30., 0.],
            ..Vehicle::default().body()
        };
        partner.center = [x - 5.08, y - 2.56];
        partner.velocity = [10.5, 0.8];
        partner.yaw = 0.8_f64.atan2(10.5);
        field.form_commands(
            &[0.; 3],
            &[partner, outside],
            &[2, 200],
            TrafficStep::Relay(&[], &ids),
        );
        let plan = field.positions[0].rear_reserve.unwrap();
        assert!(plan.coast);
        let check = |field: &mut RollingField, car, source| {
            field.form_commands(&[0.; 3], &[car], &[200], TrafficStep::Relay(&[], &[source]));
            field.positions[0].rear_reserve.is_some_and(|r| r.coast)
        };
        assert!(check(&mut field, outside, ids[1]));
        assert!(!check(
            &mut field,
            Body {
                yaw_rate: 0.05,
                ..outside
            },
            ids[1]
        ));
        assert!(!check(&mut field, outside, ids[1]));
        field.positions[0].rear_reserve = Some(plan);
        assert!(!check(&mut field, outside, ids[0]));
    }

    #[test]
    fn keep_the_early_entry_plan_if_the_full_row_opens_after_the_cars_draw_level() {
        use crate::rolling::{EntryTurn, TrafficStep};
        // At the speed limit the lead increases by 2.88 m at level
        // and 4.84 m when the outside car is 6 m ahead. The second
        // turn gives only 0.159 m of travel across a 0.15 m gap.
        for (lead, rate) in [(5.9, -0.05), (6.05, -0.13)] {
            let (mut field, mut partner) = straight_with_a_rear_row(320.);
            let [x, y] = field.samples()[0].center;
            partner.center = [x - lead, y - 2.15];
            partner.velocity = [15.5, 0.8];
            partner.yaw = 0.8_f64.atan2(15.5);
            let outside = Body {
                center: [x - 8.8, y + 2.05],
                velocity: [31.5, 0.],
                ..Vehicle::default().body()
            };
            let reports = [
                EntryTurn {
                    server_id: 12,
                    rate_rps: rate,
                    age_s: 0.,
                },
                EntryTurn {
                    server_id: 17,
                    ..EntryTurn::default()
                },
            ];
            field.form_commands(
                &[0.; 3],
                &[partner, outside],
                &[2, 200],
                TrafficStep::Relay(&[], &reports),
            );
            assert!(field.positions[0]
                .rear_reserve
                .is_some_and(|plan| plan.mode == GapMode::EarlyEntry));
        }
    }

    #[test]
    fn require_a_new_straight_approach_for_the_slower_pass() {
        use crate::rolling::{EntryTurn, TrafficStep};
        let starts = |step, offset| {
            let (mut field, mut partner) = straight_with_a_rear_row(320.);
            let [x, y] = field.samples()[0].center;
            partner.center = [x - 5.4, y - 2.4];
            partner.velocity = [15.1, 0.8];
            partner.yaw = 0.8_f64.atan2(15.1);
            let outside = Body {
                center: [x - 6.5, y + offset],
                velocity: [29., 0.],
                ..Vehicle::default().body()
            };
            field.form_commands(&[0.; 3], &[partner, outside], &[2, 200], step);
            field.positions[0].rear_reserve.is_some()
        };
        let estimates = |rate_rps| {
            [
                EntryTurn {
                    server_id: 12,
                    rate_rps,
                    age_s: 0.01,
                },
                EntryTurn {
                    server_id: 17,
                    ..EntryTurn::default()
                },
            ]
        };
        let straight = estimates(0.);
        let turning = estimates(-0.05);
        // At 29 m/s the outside tail can move about 0.048 m.
        assert!(starts(TrafficStep::Relay(&[], &straight), 2.05));
        assert!(!starts(TrafficStep::Relay(&[], &straight), 2.04));
        assert!(!starts(TrafficStep::Relay(&[], &turning), 2.05));
        assert!(!starts(TrafficStep::Projected, 2.05));
    }

    #[test]
    fn start_a_short_preview_only_on_a_measured_step() {
        use crate::rolling::TrafficStep;
        let (mut field, mut partner) = straight_with_a_rear_row(220.);
        let measured = TrafficStep::Measured(&[]);
        // The partner can move 0.200 m towards the lane before
        // it straightens. The initial clearance is 0.220 m.
        let [x, y] = field.samples()[0].center;
        partner.center = [x - 6.5, y - 2.220];
        partner.velocity = [15., 0.6];
        partner.yaw = 0.6_f64.atan2(15.);
        partner.yaw_rate = -0.06;
        let mut outside = Body {
            center: [x - 10., y + 2.05],
            velocity: [28., 0.],
            ..Vehicle::default().body()
        };
        let check = |field: &mut RollingField, partner, outside, step| {
            field.form_commands(&[0.; 3], &[partner, outside], &[2, 200], step);
            field.positions[0].rear_reserve.is_some()
        };
        assert!(!check(&mut field, partner, outside, measured));
        // At 60 ms the projection gives only 0.184 m of clearance.
        // The velocity still comes from the first report.
        partner.center[0] += (15. - PACE) * 0.06;
        partner.center[1] += 0.6 * 0.06;
        partner.yaw -= 0.06 * 0.06;
        outside.center[0] += (28. - PACE) * 0.06;
        assert!(!check(&mut field, partner, outside, TrafficStep::Projected));
        // A new packet can also have 60 ms of projection before the
        // first step. Use the clearance from the original measurement.
        use crate::rolling::EntryTurn;
        let relay = Body {
            yaw_rate: 0.,
            ..partner
        };
        let estimates = |age_s| {
            [
                EntryTurn {
                    server_id: 12,
                    rate_rps: -0.06,
                    age_s,
                },
                EntryTurn {
                    server_id: 17,
                    ..EntryTurn::default()
                },
            ]
        };
        let delayed = estimates(0.06);
        let current = estimates(0.);
        assert!(!check(
            &mut field,
            relay,
            outside,
            TrafficStep::Relay(&[], &delayed)
        ));
        assert!(!check(&mut field, relay, outside, measured));
        assert!(check(
            &mut field,
            relay,
            outside,
            TrafficStep::Relay(&[], &current)
        ));
        assert!(field.positions[0].rear_reserve.unwrap().mode == GapMode::RelayEntry);
        // The outside car can miss one batch. Only that car can
        // resume the pass without a new turn estimate.
        let zero = [
            EntryTurn {
                rate_rps: 0.,
                ..current[0]
            },
            current[1],
        ];
        let saved = field.positions[0].rear_reserve;
        let pair = saved.unwrap();
        assert_eq!(pair.relay_pair(&[200, 2]), Some((2, 200)));
        assert_eq!(pair.relay_pair(&[200]), None);
        assert_eq!(pair.relay_pair(&[2, 201]), None);
        for replacement in [None, Some(0), Some(1)] {
            field.positions[0].rear_reserve = saved;
            field.form_commands(
                &[0.; 3],
                &[relay],
                &[2],
                TrafficStep::Relay(&[], &zero[..1]),
            );
            assert!(field.positions[0].rear_reserve.is_some());
            let mut returned = zero;
            if let Some(i) = replacement {
                returned[i].server_id += 100;
            }
            field.form_commands(
                &[0.; 3],
                &[outside, relay],
                &[200, 2],
                TrafficStep::Relay(&[], &[returned[1], returned[0]]),
            );
            assert_eq!(
                field.positions[0].rear_reserve.is_some(),
                replacement.is_none()
            );
        }
        field.positions[0].rear_reserve = None;
        assert!(check(&mut field, partner, outside, measured));
        assert!(check(&mut field, partner, outside, TrafficStep::Projected));
    }

    #[test]
    fn set_a_temporary_limit_for_the_same_outside_pass() {
        let car = OutsideCar {
            number: 20,
            speed: 27.,
            gap: -15.,
            margin: 0.05,
            offset: 2.05,
        };
        // A speed of 17 m/s gives the missing 3 m in 1.5 s.
        let limit = car.pass_limit(16., 6., 15., |_| true).unwrap();
        assert_eq!(limit, 17.);
        assert_eq!(car.pass_limit(18., 6., 15., |_| true), Some(18.));
        assert_eq!(car.pass_limit(PACE, 6., 15., |_| true), None);
        assert_eq!(car.pass_limit(16., 5.9, 15., |_| true), None);
        assert_eq!(car.pass_limit(16., 6., LANE_SPEED, |_| true), None);

        let plan = car
            .rear_reserve(10, 6., 15., Some(GapMode::LimitedRelay(limit)), None, 10)
            .unwrap();
        let mut crossing = Crossing {
            rear_reserve: car.rear_reserve(10, 6., 15., None, Some(plan), 11),
            ..Crossing::default()
        };
        assert_eq!(crossing.speed_limit(), limit);
        crossing.pass.rear_guard = RearGuard::Lane;
        assert_eq!(crossing.speed_limit(), LANE_SPEED - COAST_MARGIN_MPS);
        crossing.brake = true;
        assert_eq!(crossing.speed_limit(), YIELD_SPEED);
        assert!(car
            .rear_reserve(11, 6., 15., None, Some(plan), 11)
            .is_none());
        assert!(car
            .rear_reserve(10, 6., 15., None, Some(plan), 92)
            .is_none());
    }

    #[test]
    fn keep_the_outside_nose_on_the_straight_at_the_lower_speed() {
        let line = CircuitLine::new(&[[0., 0.], [140., 0.], [160., 5.]]).unwrap();
        let lane = Lane::new(&line, 0.).unwrap();
        let outside = OutsideCar {
            number: 20,
            speed: 27.,
            gap: -15.,
            margin: 0.05,
            offset: 2.05,
        };
        let limit = outside.pass_limit(16., 6., 15., |_| true).unwrap();
        let clear = |s, speed| lane.straight_at_speed(s, &outside, 2.4, speed, (0., 1.));
        assert!(!clear(80., PACE));
        assert!(clear(80., limit + COAST_MARGIN_MPS));
        assert!(!clear(85., limit + COAST_MARGIN_MPS));

        // At the later target, the car gains 3 m in 2 s. The check
        // must still include the coast margin and the outside nose.
        let plan = |s| outside.pass_limit(16., 6., 15., |speed| clear(s, speed));
        assert_eq!(plan(80.), Some(17.));
        assert_eq!(plan(85.), Some(16.5));
        assert!(clear(87., 16.5));
        assert_eq!(plan(87.), None);
        assert_eq!(outside.pass_limit(17., 6., 15., |v| clear(85., v)), None);

        // A slower pass does not permit the later target.
        let slower = OutsideCar {
            speed: 26.99,
            ..outside
        };
        assert!(slower.pass_limit(16., 6., 15., |_| true).is_some());
        assert_eq!(slower.pass_limit(16., 6., 15., |v| v < 17.), None);
    }

    #[test]
    fn extend_the_check_only_for_a_fast_car_more_than_one_stop_gap_behind() {
        let mut outside = OutsideCar {
            number: 20,
            speed: 28.,
            gap: -8.,
            margin: 0.04,
            offset: 2.04,
        };
        // The outside car must gain 14 m at 14 m/s.
        assert_eq!(outside.pass_time(6., 14.), 1.);
        assert_eq!(outside.pass_time(6., 28.), 0.);
        outside.gap = -STOP_GAP_M;
        assert_eq!(outside.pass_time(6., 14.), 0.);
        outside.gap = -8.;
        outside.speed = PACE + 2.;
        assert_eq!(outside.pass_time(6., 14.), 0.);
    }

    #[test]
    fn stop_the_delayed_entry_check_at_the_parallel_heading() {
        // At 20 m/s with a turn rate of 0.1 rad/s, the initial
        // 0.1 m/s of side speed falls to zero after about 50 ms.
        let entered = |gap, age| enters_during_pass(gap, 20., 0.1, 0.1, age, 0.);
        assert!(!entered(0.002, 0.02));
        // Continued rotation would reduce the displacement to 2.1 mm.
        assert!(entered(0.0023, 0.07));
        assert!(!entered(0.003, 0.07));
        assert!(!entered(0.002, 0.071));
        // The crossing can occur after receipt but before the pass ends.
        let during = |gap, age, time| enters_during_pass(gap, 20., 0.1, 0.1, age, time);
        assert!(!during(0.0023, 0.01, 0.01));
        assert!(during(0.0023, 0.01, 0.03));
        assert!(during(0.0023, 0., 0.05));
        assert!(!during(0.003, 0., 0.5));
        assert!(!during(0.002, 0.071, 0.5));
        assert!(!enters_during_pass(0., 20., 0.1, -0.1, 0.05, 0.5));
        assert!(!enters_during_pass(0., 20., -0.1, 0.1, 0.05, 0.5));
    }

    #[test]
    fn check_the_straight_at_measurement_and_the_nose_at_clearance() {
        let line = CircuitLine::new(&[[0., 0.], [140., 0.], [160., 5.]]).unwrap();
        let lane = Lane::new(&line, 0.).unwrap();
        // Measure from the first curved segment of the sampled lane.
        let bend = lane
            .line
            .path()
            .windows(2)
            .find(|p| (p[1].y - p[0].y).abs() > 0.01 * (p[1].x - p[0].x))
            .unwrap()[0]
            .s;
        let check = |age, gap| {
            let car = OutsideCar {
                number: 20,
                speed: PACE + 8.,
                gap,
                margin: 0.05,
                offset: 2.05,
            };
            lane.straight_at_report(bend - 61., PACE, age, &car, 2.4, (0., 1.))
        };
        // The bend is 61 m away. At 65 ms the original preview fits.
        assert!(check(0.065, -10.));
        assert!(!check(0.025, -10.));
        assert!(!check(0.071, -10.));
        assert!(!check(0.065, -15.));
    }

    #[test]
    fn check_the_nose_on_the_straight_for_two_response_intervals_after_the_pass() {
        let line = CircuitLine::new(&[[0., 0.], [140., 0.], [160., 5.]]).unwrap();
        let lane = Lane::new(&line, 0.).unwrap();
        let mut car = OutsideCar {
            number: 20,
            speed: PACE + 8.,
            gap: -10.,
            margin: 0.05,
            offset: 2.05,
        };
        // At the formation speed, the pass takes 2 s. The nose needs
        // 58.27 m from our position, including 0.4 s after the pass.
        assert!(!lane.straight(80., 0., 1.));
        assert!(lane.straight_for_reserve(80., &car, 2.4, 0., 1.));
        assert!(!lane.straight_for_reserve(82., &car, 2.4, 0., 1.));
        assert!(!lane.straight_for_reserve(80., &car, 4.5, 0., 1.));
        assert!(!lane.straight_for_reserve(60., &car, 2.4, 0., 1.));
        car.gap = -STOP_GAP_M;
        assert!(!lane.straight_for_reserve(80., &car, 2.4, 0., 1.));
        car.gap = -10.;
        car.speed = PACE;
        assert!(!lane.straight_for_reserve(80., &car, 2.4, 0., 1.));
    }

    #[test]
    fn reserve_the_traffic_preview_after_a_parallel_pass() {
        let line = CircuitLine::new(&[[0., 0.], [140., 0.], [160., 5.]]).unwrap();
        let lane = Lane::new(&line, 0.).unwrap();
        // The pass ends 42 m before the bend. At 22 m/s the outside
        // car needs 39 m. At 26 m/s it needs 45 m.
        assert!(lane.straight_for_pass(98., 22., 0., 1.));
        assert!(!lane.straight_for_pass(98., 26., 0., 1.));
        assert!(!lane.straight_for_pass(60., 22., 0., 1.));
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
