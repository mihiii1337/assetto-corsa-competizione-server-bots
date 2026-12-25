//! Two-column formation on a flat reference line. Only the caller can
//! give the green signal. The field keeps the same vehicles throughout.
mod crossing;
mod lead;
mod passing;
mod schedule;
mod side;
use crate::{
    contact::Body,
    driver::{CircuitLine, Driver, STOP_GAP_M, YIELD_SPEED},
    dynamics::Controls,
    field::Field,
    formation::{Formation, Start, OFFSET_M, ROW_M, TARGET_KMH},
    guidance::{formation_steering, project, Point},
    motion::{MotionSink, Sample},
    road::Road,
    scene::start_grid,
};
use crossing::{Clearance, Crossing, OutsidePass};
pub use passing::PassingField;

const COAST_MARGIN_MPS: f64 = 0.30;
const GRID_BLEND_M: f64 = 40.;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Phase {
    Hold,
    Formation,
    Green,
}

/// Estimate from two position reports. During formation, use it to
/// open a rear gap or to check for a delayed lane entry. A zero rate
/// means that no estimate is available.
#[derive(Clone, Copy, Default)]
pub struct EntryTurn {
    /// Supply the server ID even if the turn rate is zero.
    pub server_id: u16,
    pub rate_rps: f64,
    pub age_s: f64,
}

/// Only a new report supplies speed measurements and optional turn estimates.
#[derive(Clone, Copy)]
pub(crate) enum TrafficStep<'a> {
    Measured(&'a [f64]),
    Relay(&'a [f64], &'a [EntryTurn]),
    Racing(&'a [crate::field::RemoteReport]),
    Projected,
}

struct Lane {
    // The position is on the lane. The station s is on the centre line.
    path: Vec<Point>,
    metres: Vec<f64>,
    line: CircuitLine,
}

impl Lane {
    fn new(centre: &CircuitLine, offset: f64) -> Result<Self, String> {
        Self::from_offsets(centre, |_, _, _| offset)
    }

    // Fit the grid to the bend, independently of which slots are occupied.
    // Move a fraction of the distance towards the chord of the complete
    // grid. Limit the correction so both columns stay on the road.
    fn grid(centre: &CircuitLine, offset: f64, pole: f64) -> Result<Self, String> {
        let span = GridLayout::Staggered.offset(crate::field::MAX_CARS - 1);
        let rear = pole - span;
        let a = centre.point(rear);
        let b = centre.point(pole);
        Self::from_offsets(centre, |p, sin, cos| {
            let t = ((p.s - rear) / span).clamp(0., 1.);
            let x = a[0] + (b[0] - a[0]) * t - p.x;
            let y = a[1] + (b[1] - a[1]) * t - p.y;
            let shift = ((y * cos - x * sin) / 8.).clamp(-0.85, 0.85);
            // Blend the two columns back to the regular lanes outside
            // the grid. Leave the race path and the timing gates intact.
            let outside = (rear - p.s).max(p.s - pole).max(0.);
            let u = (1. - outside / GRID_BLEND_M).max(0.);
            let width = offset.signum() * (2.5 - OFFSET_M);
            offset + (width + shift) * u * u * (3. - 2. * u)
        })
    }

    fn from_offsets(
        centre: &CircuitLine,
        lateral: impl Fn(&Point, f64, f64) -> f64,
    ) -> Result<Self, String> {
        let source = centre.path();
        let path: Vec<_> = source
            .iter()
            .map(|p| {
                let (sin, cos) = centre.heading(p.s).sin_cos();
                let offset = lateral(p, sin, cos);
                Point {
                    x: p.x - offset * sin,
                    y: p.y + offset * cos,
                    s: p.s,
                }
            })
            .collect();
        let mut metres = Vec::with_capacity(path.len());
        let mut distance = 0.;
        metres.push(distance);
        for (lane, mid) in path.windows(2).zip(source.windows(2)) {
            let dx = lane[1].x - lane[0].x;
            let dy = lane[1].y - lane[0].y;
            let length = dx.hypot(dy);
            if length < 1e-6 || dx * (mid[1].x - mid[0].x) + dy * (mid[1].y - mid[0].y) <= 0. {
                return Err("turn is too sharp for two lanes".into());
            }
            distance += length;
            metres.push(distance);
        }
        let xy: Vec<_> = path.iter().map(|p| [p.x, p.y]).collect();
        Ok(Self {
            path,
            metres,
            line: CircuitLine::new(&xy)?,
        })
    }

    // A car on the inside can open its turn while the outside car brakes
    // or passes the nose of the inside car.
    // Move the steering target within the outside lane only if it is clear.
    fn clearance(
        &self,
        s: f64,
        side: f64,
        speed: f64,
        traffic: &[Body],
        local: impl Iterator<Item = Body>,
        mode: Clearance,
    ) -> f64 {
        let progress = self.distance(s);
        let heading = self.line.heading(progress);
        if mode != Clearance::Straight
            && side * (self.line.heading(progress + 4.) - heading).sin() < 0.02
        {
            return 0.;
        }
        let [x, y] = self.line.point(progress);
        let (sin, cos) = heading.sin_cos();
        let mut offset = match mode {
            Clearance::Bend => 0.,
            Clearance::CrossingBehind => 0.8,
            Clearance::Straight => 0.74,
        };
        for (other, observed) in traffic
            .iter()
            .map(|b| (*b, true))
            .chain(local.map(|b| (b, false)))
        {
            let dx = other.center[0] - x;
            let dy = other.center[1] - y;
            let gap = dx * cos + dy * sin;
            if mode == Clearance::Straight {
                // Allow two seconds to move out and come back. At the
                // start of braking, the current speed difference can be
                // zero. Check the full range from a stop to our present
                // speed before we move into the path of a third car.
                const RETURN_S: f64 = 2.;
                let lateral = side * (dy * cos - dx * sin);
                let across = side * (other.velocity[1] * cos - other.velocity[0] * sin);
                let forward = other.velocity[0] * cos + other.velocity[1] * sin;
                if lateral < -0.5
                    && lateral.max(lateral + RETURN_S * across) > -4.
                    && gap.min(gap + RETURN_S * (forward - speed)) < 6.
                    && gap.max(gap + RETURN_S * forward) > -6.
                {
                    return 0.;
                }
            }
            // Do not project distant vehicles onto this part of the lane.
            let range = 6. + 0.5 * (speed + other.velocity[0].hypot(other.velocity[1]));
            if dx.abs() > range || dy.abs() > range {
                continue;
            }
            let [px, py] = self.line.point(progress + gap);
            let (sn, cs) = self.line.heading(progress + gap).sin_cos();
            let lateral = side * ((other.center[1] - py) * cs - (other.center[0] - px) * sn);
            let closing = side * (other.velocity[0] * sn - other.velocity[1] * cs);
            let forward = other.velocity[0] * cs + other.velocity[1] * sn;
            // Allow for a third car alongside or approaching from behind.
            let next = gap + 0.5 * (forward - speed);
            if lateral <= 0.5
                && lateral.max(lateral - 0.5 * closing) > -4.
                && gap.min(next) < 6.
                && gap.max(next) > -6.
            {
                return 0.;
            }
            if observed
                && mode == Clearance::Bend
                && (-1.0..6.0).contains(&gap)
                && (0.5..2. * OFFSET_M - 0.1).contains(&lateral)
                && closing > 0.5
                && forward > 5.
            {
                // Increase the offset over the next 0.15 m of movement.
                // Use the largest demand, independent of the report order.
                let movement = 2. * OFFSET_M - 0.1 - lateral;
                offset = f64::max(offset, (6. * movement).min(0.9));
            }
        }
        -side * offset
    }

    fn formation_speed(&self, progress: f64) -> f64 {
        0.85 * self.line.speed_at(progress)
    }

    // The outer lane is longer. The race driver needs distance along
    // the actual lane, including the completed part of this lap.
    fn distance(&self, s: f64) -> f64 {
        let j = self
            .path
            .partition_point(|p| p.s < s)
            .clamp(1, self.path.len() - 1);
        let a = self.path[j - 1].s;
        let t = ((s - a) / (self.path[j].s - a)).clamp(0., 1.);
        self.metres[j - 1] + (self.metres[j] - self.metres[j - 1]) * t
    }
}

struct Position {
    lane: usize,
    row_m: f64,
    // Index of the nearest local car ahead in this column on the grid.
    leader: Option<usize>,
    // The current crossing began with enough room to steer.
    shift_allowed: bool,
    // The last step used the separate correction under full braking.
    brake_shift: bool,
    // Only this car can continue the small correction during a close pass.
    side_pass: Option<u16>,
    side_pair_tick: Option<u64>,
    // Race number and server ID of the inside car at the pair check.
    side_partner: Option<(u16, u16)>,
    recovery: Option<side::Recovery>,
    // The straight crossing requested the brake on the previous step.
    yielding: bool,
    room_for_partner: bool,
    outside_pass: OutsidePass,
    coast: Option<crossing::ApproachCoast>,
    rear_reserve: Option<crossing::RearReserve>,
    rear_gap: Option<crossing::RearGap>,
    passing_pair: Option<crossing::PassRecord>,
    bend_pass: Option<crossing::BendPass>,
    // Local centre-line distance in the stored geometry.
    s: f64,
    // Shift count includes formation and is independent of the lap clock.
    shifts: u64,
}

#[derive(Clone, Copy)]
struct Circuit {
    shift_at_m: f64,
    lap_m: f64,
}

#[derive(Clone, Copy, Default)]
pub(crate) enum GridLayout {
    #[default]
    Paired,
    Staggered,
}

impl GridLayout {
    // Use the zero-based server slot, including any vacant positions.
    pub(crate) fn offset(self, index: usize) -> f64 {
        let row = (index / 2) as f64;
        match self {
            Self::Paired => row * ROW_M,
            // Allow for the difference between the two controllers'
            // projections of the grid in the bend at Austin.
            Self::Staggered => row * 14. + (index % 2) as f64 * 4.5,
        }
    }

    fn lane(self, index: usize) -> usize {
        (index % 2) ^ usize::from(matches!(self, Self::Staggered))
    }
}

pub struct RollingField {
    layout: GridLayout,
    repeat_from_m: f64,
    field: Field,
    motion: MotionSink,
    positions: Vec<Position>,
    // Keep the IDs for passes that start between two relay reports.
    // The turn estimate still applies only on the measured step.
    relay_sources: Vec<(u16, u16)>,
    circuit: Option<Circuit>,
    // Optional timing for controllers that share a one-lap formation.
    schedule: Option<schedule::Schedule>,
    lead: Option<lead::Lead>,
    groups: Vec<lead::Group>,
    lanes: [Lane; 2],
    drivers: Vec<Driver>,
    commands: Vec<Controls>,
    phase: Phase,
    // Some start straights have a small bend. Allow a few centimetres
    // of difference between rows on the approach to the signal.
    row_allowance_m: f64,
    stopped: bool,
}

impl RollingField {
    /// Specify the slot for each car. Give the pole distance in metres
    /// from the first centre point. Include enough line for all rows,
    /// all laps and the run after green. Road checks apply at placement.
    pub fn new(
        slots: &[u8],
        centre: &[[f64; 2]],
        pole_m: f64,
        road: &Road,
    ) -> Result<Self, String> {
        Self::with_gearing(slots, centre, pole_m, road, None, GridLayout::Paired)
    }

    fn with_gearing(
        slots: &[u8],
        centre: &[[f64; 2]],
        pole_m: f64,
        road: &Road,
        gearing: Option<crate::gearing::Calibration>,
        layout: GridLayout,
    ) -> Result<Self, String> {
        let indices: Vec<_> = slots.iter().copied().map(usize::from).collect();
        let mut cars = Formation::new(&indices)?.cars(Start::Standing)?;
        let centre = CircuitLine::new(centre)?;
        if !(0.0..centre.length_m()).contains(&pole_m) {
            return Err("pole is outside the line".into());
        }
        // Leave the launch path in place at green. A delayed driver can
        // still be on the grid. Reuse only the regular lanes on later laps.
        let (lanes, repeat_from_m) = match layout {
            GridLayout::Paired => (
                [
                    Lane::new(&centre, OFFSET_M)?,
                    Lane::new(&centre, -OFFSET_M)?,
                ],
                0.,
            ),
            GridLayout::Staggered => (
                [
                    Lane::grid(&centre, OFFSET_M, pole_m)?,
                    Lane::grid(&centre, -OFFSET_M, pole_m)?,
                ],
                // Keep another blend length behind the projection point.
                pole_m + 2. * GRID_BLEND_M,
            ),
        };
        let mut positions = Vec::with_capacity(slots.len());
        for (&slot, car) in slots.iter().zip(&mut cars) {
            if let Some(calibration) = gearing {
                car.set_gearing(calibration);
            }
            let index = usize::from(slot - 1);
            let lane = layout.lane(index);
            let row_m = layout.offset(index);
            let s = pole_m - row_m;
            if s < 0. {
                return Err(format!("insufficient space behind pole for slot {slot}"));
            }
            let lane_m = lanes[lane].distance(s);
            let line = &lanes[lane].line;
            let [x, y] = line.point(lane_m);
            car.place(x, y, line.heading(lane_m));
            positions.push(Position {
                lane,
                row_m,
                leader: slots
                    .iter()
                    .enumerate()
                    .filter(|&(_, &s)| s < slot && s % 2 == slot % 2)
                    .max_by_key(|&(_, &s)| s)
                    .map(|(i, _)| i),
                s,
                shifts: 0,
                shift_allowed: false,
                brake_shift: false,
                side_pass: None,
                side_pair_tick: None,
                side_partner: None,
                recovery: None,
                yielding: false,
                room_for_partner: false,
                outside_pass: OutsidePass::default(),
                coast: None,
                rear_reserve: None,
                rear_gap: None,
                passing_pair: None,
                bend_pass: None,
            });
        }
        let (field, motion) = start_grid(road, slots, cars)?;
        Ok(Self {
            layout,
            repeat_from_m,
            field,
            motion,
            positions,
            relay_sources: Vec::new(),
            circuit: None,
            schedule: None,
            lead: None,
            groups: Vec::new(),
            lanes,
            drivers: Vec::with_capacity(slots.len()),
            commands: vec![Controls::default(); slots.len()],
            phase: Phase::Hold,
            row_allowance_m: 0.,
            stopped: false,
        })
    }

    pub fn samples(&self) -> &[Sample] {
        self.motion.current()
    }

    pub fn commands(&self) -> &[Controls] {
        &self.commands
    }

    fn offset(&self, pos: &Position) -> f64 {
        self.circuit.map_or(0., |c| c.lap_m * pos.shifts as f64)
    }

    fn station(&self, pos: &Position) -> f64 {
        pos.s + self.offset(pos)
    }

    // Keep the repeated section clear of the grid and its transition.
    // Only the route cursors move. Keep the schedule origin unchanged.
    fn repeat_circuit(&mut self) {
        let Some(circuit) = self.circuit else { return };
        let shift_at = circuit.shift_at_m.max(self.repeat_from_m + circuit.lap_m);
        for (i, pos) in self.positions.iter_mut().enumerate() {
            if pos.s >= shift_at {
                pos.s -= circuit.lap_m;
                pos.shifts += 1;
                if let Some(driver) = self.drivers.get_mut(i) {
                    // The two lanes have different arc lengths. Use the
                    // current lane to convert the new centre-line station.
                    let lane = &self.lanes[pos.lane];
                    driver.repeat_lane(&lane.line, lane.distance(pos.s));
                }
            }
        }
    }

    /// A phase error changes no state. Stop on a simulation error.
    /// Keep the last complete set of motion samples for diagnosis.
    pub fn step(&mut self, phase: Phase) -> Result<(), String> {
        self.step_with(phase, None, &[], &[], TrafficStep::Measured(&[]))
    }

    fn step_with(
        &mut self,
        phase: Phase,
        passing: Option<&mut passing::Plan<'_>>,
        traffic: &[Body],
        numbers: &[u16],
        step: TrafficStep<'_>,
    ) -> Result<(), String> {
        if self.stopped {
            return Err("the field has stopped".into());
        }
        if self.phase != phase
            && !matches!(
                (self.phase, phase),
                (Phase::Hold, Phase::Formation) | (Phase::Formation, Phase::Green)
            )
        {
            return Err("expected a hold, a formation and then green".into());
        }
        let result = self.advance(phase, passing, traffic, numbers, step);
        self.stopped = result.is_err();
        result
    }

    fn advance(
        &mut self,
        phase: Phase,
        mut passing: Option<&mut passing::Plan<'_>>,
        traffic: &[Body],
        numbers: &[u16],
        step: TrafficStep<'_>,
    ) -> Result<(), String> {
        self.repeat_circuit();
        let mut road = crate::field::RoadSamples::default();
        let elevation = passing.as_ref().and_then(|p| p.elevation);
        if phase != Phase::Green {
            self.sample_road(elevation, &mut road);
        }
        let cars = self.field.cars();
        match phase {
            Phase::Hold => self.commands.fill(Controls {
                brake: 1.,
                ..Controls::default()
            }),
            Phase::Formation => {
                self.formation_controls(&road.grades, elevation, traffic, numbers, step)
            }
            Phase::Green => {
                if self.phase != Phase::Green {
                    for (car, pos) in cars.iter().zip(&self.positions) {
                        let lane = &self.lanes[pos.lane];
                        self.drivers.push(Driver::rolling_from_grid(
                            &lane.line,
                            lane.distance(pos.s),
                            car,
                        )?);
                    }
                }
                if let Some(plan) = passing.as_deref_mut() {
                    plan.prepare(self, traffic, numbers)?;
                    // prepare() projects each current pose onto the centre line.
                    self.sample_road(elevation, &mut road);
                }
                for (i, driver) in self.drivers.iter_mut().enumerate() {
                    let cars = self.field.cars();
                    self.commands[i] = match &passing {
                        Some(plan) => driver.drive(
                            cars,
                            i,
                            false,
                            plan.speed(i),
                            traffic,
                            self.field.recovering & (1 << i) != 0,
                        )?,
                        None => driver.controls(cars, i, false)?,
                    };
                    if driver.remaining_m() < 0.5 {
                        return Err("the race needs more line after green".into());
                    }
                }
            }
        }
        let timed = phase == Phase::Formation && self.timed_formation();
        let remote = match (step, elevation) {
            (TrafficStep::Racing(reports), Some((profile, pole_m))) if !reports.is_empty() => {
                // Project both cars to the same instant. Use the local lane
                // station, so a lateral slide does not count as a climb.
                let hz = f64::from(crate::dynamics::HZ);
                for (i, pos) in self.positions.iter().enumerate() {
                    let car = &self.field.cars()[i];
                    let mut state = car.state();
                    let [vx, vy] = car.body().velocity;
                    state.x_m += vx / hz;
                    state.y_m += vy / hz;
                    let (s, _) = project(&self.lanes[pos.lane].path, state, pos.s);
                    road.rise_m[i] = profile.sample(s - pole_m).0 - road.heights_m[i];
                }
                (traffic, reports, numbers)
            }
            _ => (&[][..], &[][..], &[][..]),
        };
        self.field
            .step_with_launch(&self.commands, &road, timed, remote)?;
        if self.field.unexpected_contact() {
            return Err("contact during the rolling start".into());
        }
        if phase == Phase::Formation {
            for (i, (pos, car)) in self.positions.iter_mut().zip(self.field.cars()).enumerate() {
                let lane = &self.lanes[pos.lane];
                let state = car.state();
                let (s, error) = project(&lane.path, state, pos.s);
                if error > 1.0
                    || !error.is_finite()
                    || s >= lane.path.last().unwrap().s
                    || state.speed_mps * 3.6 > TARGET_KMH
                {
                    return Err(format!(
                        "invalid formation step in slot {} at {s:.2} m, lane error {error:.3} m, speed {:.3} km/h",
                        self.motion.current()[i].slot,
                        state.speed_mps * 3.6
                    ));
                }
                pos.s = s;
            }
        }
        let tick = self.samples()[0]
            .tick
            .checked_add(1)
            .ok_or("tick overflow")?;
        self.motion.record(tick, self.field.cars())?;
        if let Some(plan) = passing {
            plan.check_road(self)?;
        }
        self.phase = phase;
        Ok(())
    }

    fn sample_road(
        &self,
        elevation: Option<(&crate::elevation::Elevation, f64)>,
        road: &mut crate::field::RoadSamples,
    ) {
        if let Some((profile, pole_m)) = elevation {
            for (i, pos) in self.positions.iter().enumerate() {
                (road.heights_m[i], road.grades[i]) = profile.sample(pos.s - pole_m);
            }
        }
    }

    fn timed_formation(&self) -> bool {
        self.schedule
            .as_ref()
            .is_some_and(|plan| plan.green.is_some())
    }

    #[cfg(test)]
    fn form_commands(
        &mut self,
        grades: &[f64],
        traffic: &[Body],
        numbers: &[u16],
        step: TrafficStep<'_>,
    ) {
        self.formation_controls(grades, None, traffic, numbers, step);
    }

    fn formation_controls(
        &mut self,
        grades: &[f64],
        elevation: Option<(&crate::elevation::Elevation, f64)>,
        traffic: &[Body],
        numbers: &[u16],
        step: TrafficStep<'_>,
    ) {
        // Convert each row to the station of its pole car. The least
        // advanced car sets the reference. A car that gets ahead slows
        // down. No car has to exceed the speed cap to recover its place.
        let mut pace = TARGET_KMH / 3.6;
        // A later group can wait for another controller. Do not use
        // its delay to pull the first group back into that traffic.
        let next_group = self
            .groups
            .first()
            .map(|g| self.positions[g.lead.front].row_m);
        let mut reference = self
            .positions
            .iter()
            .filter(|pos| next_group.is_none_or(|row| pos.row_m < row))
            .map(|pos| self.station(pos) + pos.row_m)
            .fold(f64::INFINITY, f64::min);
        // The least advanced row sets the pace reference. Check the
        // actual station of the first local slot for a late report.
        let first = if matches!(self.layout, GridLayout::Staggered) {
            self.positions
                .iter()
                .min_by(|a, b| a.row_m.total_cmp(&b.row_m))
                .map_or(reference, |pos| self.station(pos))
        } else {
            reference
        };
        if let Some(plan) = &mut self.schedule {
            (reference, pace) = plan.limit(&self.lanes, traffic, numbers, reference, first, step);
        }
        let rates: &[f64] = match step {
            TrafficStep::Measured(rates) | TrafficStep::Relay(rates, _) => rates,
            TrafficStep::Projected | TrafficStep::Racing(_) => &[],
        };
        let allowance = self.row_allowance_m;
        let mut reductions = [0.; crate::field::MAX_CARS];
        let mut limits = [f64::INFINITY; crate::field::MAX_CARS];
        let mut crossings = [Crossing::default(); crate::field::MAX_CARS];
        if !matches!(step, TrafficStep::Projected) {
            // A different car with the same number must pass the
            // initial steering check again.
            for pos in &mut self.positions {
                pos.side_pass = pos.side_pass.filter(|&number| {
                    let old = self
                        .relay_sources
                        .iter()
                        .find(|p| p.0 == number)
                        .map(|p| p.1);
                    let new = match step {
                        TrafficStep::Relay(_, reports) => numbers
                            .iter()
                            .position(|&n| n == number)
                            .map(|i| reports[i].server_id),
                        _ => None,
                    };
                    if old != new {
                        return false;
                    }
                    // One outside report can keep the old pair time.
                    // Check the inside source before a new rear reserve
                    // can replace the previous pair in this step.
                    if let (Some(partner), TrafficStep::Relay(_, reports)) =
                        (pos.side_partner, step)
                    {
                        return numbers == [number]
                            || (numbers.len() == 2
                                && numbers.iter().zip(reports).any(|(&n, report)| {
                                    n != number && (n, report.server_id) == partner
                                }));
                    }
                    true
                });
                if pos.side_pass.is_none() {
                    pos.side_pair_tick = None;
                    pos.side_partner = None;
                }
            }
            self.relay_sources.clear();
            if let TrafficStep::Relay(_, reports) = step {
                self.relay_sources.extend(
                    numbers
                        .iter()
                        .zip(reports)
                        .map(|(&number, report)| (number, report.server_id)),
                );
            }
            for pos in &mut self.positions {
                pos.rear_reserve = pos
                    .rear_reserve
                    .filter(|plan| plan.same_sources(&self.relay_sources));
            }
        }
        let mut front = self.crossing_rows(traffic, numbers, &mut crossings);
        // Only a committed speed plan can continue if reports stop.
        for (pos, crossing) in self.positions.iter_mut().zip(&crossings) {
            pos.shift_allowed = crossing.shift_allowed;
            pos.brake_shift = crossing.shift != 0. && !crossing.shift_allowed;
            pos.yielding = crossing.brake;
            pos.room_for_partner = crossing.partner_behind_m > 0.;
            pos.outside_pass = crossing.outside_pass;
            pos.coast = crossing.coast;
            pos.rear_reserve = crossing.rear_reserve;
            if let Some(reserve) = &mut pos.rear_reserve {
                reserve.record_sources(&self.relay_sources);
            }
            pos.rear_gap = crossing.rear_gap;
            pos.passing_pair = crossing.passing_pair;
            // A later omission must not restart a cancelled crossing.
            pos.bend_pass = crossing.bend_pass.filter(|_| crossing.brake);
        }
        let mut approach = pace;
        // Keep each consecutive group together when its first car slows.
        let mut references = [reference; crate::field::MAX_CARS];
        for group in &self.groups {
            let at = group
                .members
                .iter()
                .map(|&i| {
                    let pos = &self.positions[i];
                    self.station(pos) + pos.row_m
                })
                .fold(reference, f64::min);
            for &i in &group.members {
                references[i] = at;
            }
        }
        let row = |i: usize| usize::from((self.motion.current()[i].slot - 1) / 2);
        let mut row_limits = [f64::INFINITY; crate::field::MAX_CARS.div_ceil(2)];
        for (i, (pos, car)) in self.positions.iter().zip(self.field.cars()).enumerate() {
            // The front row can brake faster than the shared pace falls.
            // At 9 m between centres, allow up to 5 m/s of closing
            // speed. At 6 m, the follower must match the car ahead.
            // Apply the lower limit to both cars to keep the row together.
            if let Some(j) = pos.leader {
                const RESPONSE_S: f64 = 0.6;
                let gap = self.station(&self.positions[j]) - self.station(pos);
                let speed = self.field.cars()[j].state().speed_mps;
                // The partner can return between these rows. Subtract its
                // distance behind the leader from the available gap.
                let limit = speed + (gap - STOP_GAP_M - crossings[j].partner_behind_m) / RESPONSE_S;
                row_limits[row(i)] = row_limits[row(i)].min(limit);
            }
            let lane = &self.lanes[pos.lane];
            let ahead = (self.station(pos) + pos.row_m - references[i] - allowance).max(0.);
            reductions[i] = 3.0 * ahead;
            let progress = lane.distance(pos.s);
            let lane_speed = lane.formation_speed(progress);
            pace = pace.min(lane_speed);
            // The traffic limit applies to this car after row correction.
            // Convert it to a limit on the shared pace. Otherwise each
            // column applies the inside car's reduction a second time.
            let partner = self
                .schedule
                .as_ref()
                .and_then(|plan| plan.row_partner(self.samples()[i].slot));
            let traffic_limit = |rate| {
                lane.line
                    .traffic_limit(car, progress, traffic, partner, rate, crossings[i].pass)
            };
            let mut measured = traffic_limit(0.).min(crossings[i].speed_limit());
            // Only extend an existing brake command. Keep a lower
            // limit or a limit that already gives full braking.
            if self.commands[i].brake > 0.
                && measured > YIELD_SPEED
                && measured > car.state().speed_mps - (1. + COAST_MARGIN_MPS)
                && partner
                    .is_some_and(|p| lane.line.crossing_at_entry(car, progress, traffic[p.index]))
            {
                measured = YIELD_SPEED;
            }
            let estimate = partner
                .and_then(|p| rates.get(p.index))
                .copied()
                .unwrap_or(0.);
            // The car beside the possible crossing still uses the full
            // brake demand. Do not repeat that demand across all rows
            // if the observed turn keeps the other car in its lane.
            let limit = if estimate != 0. && measured >= 0.01 && measured < pace {
                limits[i] = measured;
                traffic_limit(estimate)
            } else {
                measured
            };
            if let Some(rows) = &mut front {
                rows.limit(
                    pos.row_m,
                    lane_speed.min(measured).min(limit),
                    reductions[i],
                );
            }
            if limit < 0.01 {
                pace = 0.;
                break;
            }
            pace = pace.min(limit + reductions[i]);
        }
        if let Some(plan) = &self.schedule {
            approach = approach.min(plan.approach(reference, self.samples()[0].tick));
            pace = pace.min(approach);
        }
        if let Some(lead) = &mut self.lead {
            let pos = &self.positions[lead.front];
            let cap = lead.limit(&self.lanes[pos.lane], pos.s, traffic, step);
            approach = approach.min(cap);
            pace = pace.min(cap);
        }
        for group in &mut self.groups {
            let pos = &self.positions[group.lead.front];
            let cap = group
                .lead
                .limit(&self.lanes[pos.lane], pos.s, traffic, step);
            for &i in &group.members {
                limits[i] = limits[i].min(cap);
            }
        }
        // Keep the brake on at rest, including on a slope.
        if pace < 0.01 {
            for pos in &mut self.positions {
                pos.side_pass = None;
                pos.side_pair_tick = None;
                pos.side_partner = None;
                pos.recovery = None;
            }
            self.commands.fill(Controls {
                brake: 1.,
                ..Controls::default()
            });
            return;
        }
        let mut passing = [(None, None, None); crate::field::MAX_CARS];
        for (i, ((pos, car), &grade)) in self
            .positions
            .iter()
            .zip(self.field.cars())
            .zip(grades)
            .enumerate()
        {
            // A later group can stop while the first group moves.
            // Hold the brake on a slope. A zero speed target can coast.
            if limits[i] < 0.01 {
                self.commands[i] = Controls {
                    brake: 1.,
                    ..Controls::default()
                };
                continue;
            }
            let state = car.state();
            let mut target = pace - reductions[i];
            if let Some(rows) = &front {
                target = target.max(rows.target(pos.row_m, reductions[i], approach));
            }
            // The vehicle integrates horizontal velocity. Allow for vertical
            // velocity before the car reaches a change of grade.
            let slope = elevation.map_or(grade.abs(), |(profile, pole)| {
                profile.max_abs_grade(pos.s - pole, 6., grade)
            });
            let cap = TARGET_KMH / 3.6 / (1. + slope * slope).sqrt();
            let error = target
                .min(row_limits[row(i)])
                .max(0.)
                .min(limits[i])
                .min(cap)
                - state.speed_mps;
            // Compensate for the grade with the pedals. On a 20% descent,
            // start to brake 0.02 m/s below the cap. Coasting alone can
            // still accelerate the car. Keep the original check at 70 km/h.
            let bias = 0.1 * grade;
            let margin = cap - state.speed_mps + bias;
            // During a shift the engine supplies no braking. On a descent
            // of 20%, request up to 16% brake at the cap. This exceeds
            // the downhill force even without engine braking.
            let brake_gain = if grade < 0. { 8. } else { 2. };
            let brake = (-error - COAST_MARGIN_MPS)
                .max(-brake_gain * margin)
                .clamp(0., 1.);
            let lane = &self.lanes[pos.lane];
            let clearance = if crossings[i].shift != 0. {
                crossings[i].shift
            } else if self.schedule.is_some() && !traffic.is_empty() {
                // A bend correction has priority. On a straight,
                // check both cars before we prepare a side gap.
                let mode = crossings[i].bend(brake);
                let bend = mode.map_or(0., |mode| self.lateral_space(i, traffic, mode));
                if bend != 0. {
                    bend
                } else if let Some(input) = self.side_room(i, traffic, numbers, mode) {
                    let mut tick = input.pair_tick;
                    // Keep the original time only for the same outside
                    // car. The relay ID check above can cancel side_pass.
                    if numbers == [input.number] && pos.side_pass == Some(input.number) {
                        tick = pos.side_pair_tick;
                    }
                    passing[i] = (Some(input.number), tick, input.recovery);
                    input.offset
                } else if brake == 0. && mode.is_none() {
                    self.hold_offset(i, traffic)
                        .map_or(0., |(offset, recovery)| {
                            passing[i].2 = Some(recovery);
                            offset
                        })
                } else {
                    0.
                }
            } else {
                0.
            };
            // Correct the speed response only. Keep the grade correction,
            // brake demand and all limits independent of the gear ratio.
            let gain = if self.timed_formation() {
                car.first_gear_gain()
            } else {
                1.
            };
            self.commands[i] = Controls {
                throttle: (5.0 * (error * gain + bias)).clamp(0., 1.),
                brake,
                steer: formation_steering(&lane.path, state, pos.s, clearance),
            };
        }
        for (pos, (number, tick, recovery)) in self.positions.iter_mut().zip(passing) {
            pos.recovery = recovery;
            pos.side_pass = number;
            pos.side_pair_tick = tick;
            if tick.is_none() {
                pos.side_partner = None;
            } else if self.relay_sources.len() == 2 {
                pos.side_partner = self
                    .relay_sources
                    .iter()
                    .copied()
                    .find(|&(n, _)| Some(n) != number);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamics::Vehicle;

    #[test]
    fn keep_the_even_slot_behind_a_row_on_a_different_path() {
        // Two controllers can project the same bend onto different paths.
        // The other controller puts its row up to 3.75 m farther back.
        let path: Vec<_> = (0..=600).map(|x| [f64::from(x), 0.]).collect();
        let road = Road::new(&path, 5.).unwrap();
        let first = 250.;
        let slots: Vec<_> = (2..=24).step_by(2).collect();
        let field =
            RollingField::with_gearing(&slots, &path, first, &road, None, GridLayout::Staggered)
                .unwrap();
        for car in field.samples() {
            let row = first - f64::from((car.slot - 1) / 2) * 14.;
            assert!(car.center[0] < row - 3.75, "slot {}", car.slot);
            assert!(car.center[0] > row - 14. + STOP_GAP_M);
        }
    }

    #[test]
    fn use_the_full_staggered_grid_width_for_a_partial_field() {
        let points: Vec<_> = (0..=600).map(|x| [f64::from(x), 0.]).collect();
        let road = Road::new(&points, 5.).unwrap();
        let slots = [24, 1, 2, 3];
        let make = |layout| {
            RollingField::with_gearing(&slots, &points, 250., &road, None, layout).unwrap()
        };
        let mut field = make(GridLayout::Staggered);
        for (car, [x, y]) in
            field
                .samples()
                .iter()
                .zip([[91.5, 2.5], [250., -2.5], [245.5, 2.5], [236., -2.5]])
        {
            // The line interpolates between samples at the ends of the blend.
            assert!((car.center[0] - x).hypot(car.center[1] - y) < 0.0001);
        }
        let normal = make(GridLayout::Paired);
        assert_eq!(normal.samples()[1].center, [250., OFFSET_M]);
        for _ in 0..12 * crate::dynamics::HZ {
            field.step(Phase::Formation).unwrap();
        }
        field.step(Phase::Green).unwrap();
        for (lane, original) in field.lanes.iter().zip(&normal.lanes) {
            let regular = 310.;
            let p = lane.line.point(lane.distance(regular));
            let q = original.line.point(original.distance(regular));
            assert!((p[0] - q[0]).hypot(p[1] - q[1]) < 0.001);
        }
    }

    #[test]
    fn keep_the_repeat_point_after_the_launch_path() {
        let points: Vec<_> = (0..=2100).map(|x| [f64::from(x), 0.]).collect();
        let road = Road::new(&points, 5.).unwrap();
        let mut field =
            RollingField::with_gearing(&[1], &points, 850., &road, None, GridLayout::Staggered)
                .unwrap();
        field.circuit = Some(Circuit {
            shift_at_m: 1000.,
            lap_m: 500.,
        });
        field.positions[0].s = 1350.;
        field.repeat_circuit();
        assert_eq!(field.positions[0].s, 1350.);
        field.positions[0].s = 1440.;
        field.repeat_circuit();
        let pos = &field.positions[0];
        assert_eq!(pos.s, 940.);
        assert_eq!(field.station(pos), 1440.);
        let lane = &field.lanes[pos.lane];
        assert_eq!(lane.line.point(lane.distance(pos.s))[1], -OFFSET_M);
    }

    #[test]
    fn give_green_to_a_car_that_is_still_in_the_bend_on_the_grid() {
        let points: Vec<_> = (0..=600)
            .map(|x| {
                let (sin, cos) = (f64::from(x) / 400.).sin_cos();
                [400. * sin, 400. * (1. - cos)]
            })
            .collect();
        let road = Road::new(&points, 5.).unwrap();
        let mut field =
            RollingField::with_gearing(&[12], &points, 250., &road, None, GridLayout::Staggered)
                .unwrap();
        field.step(Phase::Formation).unwrap();
        let start = field.samples()[0].center;
        field.step(Phase::Green).unwrap();
        let [x, y] = field.samples()[0].center;
        assert!((start[0] - x).hypot(start[1] - y) < 0.01);
        for _ in 0..10 * crate::dynamics::HZ {
            field.step(Phase::Green).unwrap();
            assert_eq!(
                road.surface(&field.samples()[0]).unwrap(),
                crate::road::Surface::Road
            );
        }
        // This field has no passing planner. Measure the driven arc
        // from the actual position, independently of the route cursor.
        let [x, y] = field.samples()[0].center;
        let distance = 400. * x.atan2(400. - y);
        assert!(distance > 300., "{distance}");
    }

    #[test]
    fn keep_the_grid_columns_on_the_road_in_a_bend() {
        let points: Vec<_> = (0..=600)
            .map(|x| {
                let (sin, cos) = (f64::from(x) / 400.).sin_cos();
                [400. * sin, 400. * (1. - cos)]
            })
            .collect();
        let line = CircuitLine::new(&points).unwrap();
        let midpoint = 250. - GridLayout::Staggered.offset(23) / 2.;
        let centre = line.point(midpoint);
        let (sin, cos) = line.heading(midpoint).sin_cos();
        for side in [-1., 1.] {
            let lane = Lane::grid(&line, side * OFFSET_M, 250.).unwrap();
            let [x, y] = lane.line.point(lane.distance(midpoint));
            let lateral = (y - centre[1]) * cos - (x - centre[0]) * sin;
            let shift = lateral - side * 2.5;
            assert!((0.8..0.86).contains(&shift), "{shift}");
        }
    }

    #[test]
    fn only_steer_outwards_if_there_is_room() {
        for side in [1., -1.] {
            let points: Vec<_> = (0..=100)
                .map(|i| {
                    let (sin, cos) = (0.02 * f64::from(i)).sin_cos();
                    [45. * sin, side * 45. * (1. - cos)]
                })
                .collect();
            let lane = Lane::new(&CircuitLine::new(&points).unwrap(), -side * OFFSET_M).unwrap();
            let at = |distance: f64, lateral: f64, across: f64, speed: f64| {
                let s = lane.distance(40.) + distance;
                let [x, y] = lane.line.point(s);
                let yaw = lane.line.heading(s);
                let (sin, cos) = yaw.sin_cos();
                Body {
                    center: [x - sin * lateral * side, y + cos * lateral * side],
                    yaw,
                    velocity: [
                        cos * speed - sin * side * across,
                        sin * speed + cos * side * across,
                    ],
                    ..Vehicle::default().body()
                }
            };
            let inside = at(0., 3., -1., 17.);
            let offset = |cars: &[Body]| {
                lane.clearance(40., side, 18., cars, std::iter::empty(), Clearance::Bend)
            };
            assert_eq!(offset(&[inside]), -side * 0.9);
            let behind = at(-3., 2., -1., 12.);
            assert_eq!(
                lane.clearance(
                    40.,
                    side,
                    18.,
                    &[behind],
                    std::iter::empty(),
                    Clearance::CrossingBehind
                ),
                -side * 0.8
            );
            assert_eq!(offset(&[at(0., 3.45, -1., 17.)]), 0.);
            let halfway = offset(&[at(0., 3.325, -1., 17.)]);
            assert!((halfway + side * 0.45).abs() < 1e-8);
            assert_eq!(offset(&[at(0., 3., 0., 17.)]), 0.);
            for third in [at(0., -2.4, 0., 18.), at(-8., -2.4, 0., 27.)] {
                assert_eq!(
                    lane.clearance(
                        40.,
                        side,
                        18.,
                        &[behind],
                        [third].into_iter(),
                        Clearance::CrossingBehind
                    ),
                    0.
                );
                assert_eq!(offset(&[inside, third]), 0.);
                assert_eq!(offset(&[third, inside]), 0.);
                assert_eq!(
                    lane.clearance(
                        40.,
                        side,
                        18.,
                        &[inside],
                        [third].into_iter(),
                        Clearance::Bend
                    ),
                    0.
                );
            }
        }
    }
}
