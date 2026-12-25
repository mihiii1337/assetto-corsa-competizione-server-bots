//! Optional passing on straight sections and gentle bends. One driver can
//! leave its lane. Positions and velocities come from the physics step.
mod corridor;
#[cfg(test)]
mod traffic_tests;

use super::{Phase, RollingField, TrafficStep, OFFSET_M};
use crate::{
    contact::Body,
    driver::{following_gap, CircuitLine, Driver, CRUISE},
    dynamics::{Controls, State, HZ},
    elevation::Elevation,
    guidance::project,
    motion::Sample,
    road::{Road, Surface},
};

// Below this speed, treat a car as a possible stationary obstacle.
const MIN_PASS_SPEED_MPS: f64 = 10.;

/// A rolling start with individual speed targets and two available lanes.
/// Keep the same road for every step. A local contact or a cut ends the run
/// unless the car is in recovery after an external impact.
pub struct PassingField<'a> {
    field: RollingField,
    plan: Plan<'a>,
}

impl<'a> PassingField<'a> {
    pub(crate) fn follow_grid_car(&mut self, front: usize, id: Option<u16>) {
        self.field.groups.clear();
        if matches!(self.field.layout, super::GridLayout::Staggered) {
            self.field.lead = id.map(|id| super::lead::Lead::new(id, front));
        }
    }

    pub(crate) fn follow_grid_order(&mut self, front: usize, order: &[Option<u16>]) {
        if !matches!(self.field.layout, super::GridLayout::Staggered) {
            return;
        }
        let predecessor = |slot: u8| {
            slot.checked_sub(2)
                .and_then(|i| order.get(usize::from(i)))
                .copied()
                .flatten()
        };
        self.follow_grid_car(front, predecessor(self.samples()[front].slot));
        // The local list can contain several groups in any order. Only
        // consecutive slots must follow the same external car.
        let slots = self.field.motion.current();
        let mut indices: Vec<_> = (0..slots.len()).collect();
        indices.sort_unstable_by_key(|&i| slots[i].slot);
        for group in indices
            .chunk_by(|&a, &b| slots[a].slot + 1 == slots[b].slot)
            .skip(1)
        {
            let i = group[0];
            if let Some(id) = predecessor(slots[i].slot) {
                self.field.groups.push(super::lead::Group {
                    lead: super::lead::Lead::new(id, i),
                    members: group.to_vec(),
                });
            }
        }
    }

    /// Set optional maximum speed targets in m/s by grid slot. Each
    /// specified slot must occur once. All other targets are 80 m/s.
    pub fn new(
        slots: &[u8],
        centre: &[[f64; 2]],
        pole_m: f64,
        road: &'a Road,
        limits: &[(u8, f64)],
    ) -> Result<Self, String> {
        Self::with_gearing(
            slots,
            centre,
            pole_m,
            road,
            limits,
            None,
            super::GridLayout::Paired,
        )
    }

    pub(crate) fn with_gearing(
        slots: &[u8],
        centre: &[[f64; 2]],
        pole_m: f64,
        road: &'a Road,
        limits: &[(u8, f64)],
        gearing: Option<crate::gearing::Calibration>,
        layout: super::GridLayout,
    ) -> Result<Self, String> {
        let field = RollingField::with_gearing(slots, centre, pole_m, road, gearing, layout)?;
        let mut pace = vec![None; slots.len()];
        for &(slot, limit) in limits {
            let i = slots
                .iter()
                .position(|&s| s == slot)
                .ok_or("unassigned pace slot")?;
            if !(20.0..=CRUISE).contains(&limit) || pace[i].replace(limit).is_some() {
                return Err(format!("invalid or duplicate pace for slot {slot}"));
            }
        }
        let plan = Plan {
            road,
            elevation: None,
            pace: pace.into_iter().map(|v| v.unwrap_or(CRUISE)).collect(),
            observations: vec![Pace::default(); slots.len()],
            surfaces: vec![Surface::Road; slots.len()],
            stable: vec![0; slots.len()],
            external: Vec::new(),
            active: None,
        };
        Ok(Self { field, plan })
    }

    pub fn step(&mut self, phase: Phase) -> Result<(), String> {
        self.step_with_traffic(phase, &[])
    }

    pub(crate) fn step_with_traffic(
        &mut self,
        phase: Phase,
        traffic: &[Body],
    ) -> Result<(), String> {
        self.step_numbered(phase, traffic, &[], TrafficStep::Measured(&[]))
    }

    pub(crate) fn step_numbered(
        &mut self,
        phase: Phase,
        traffic: &[Body],
        numbers: &[u16],
        step: TrafficStep<'_>,
    ) -> Result<(), String> {
        self.field
            .step_with(phase, Some(&mut self.plan), traffic, numbers, step)
    }

    // Retire between steps. Only a green field has a driver per car.
    pub(crate) fn retire(&mut self, i: usize) -> Result<(), String> {
        let f = &mut self.field;
        if f.stopped || f.phase != Phase::Green {
            return Err("The race is not running.".into());
        }
        f.field.remove(i);
        f.motion.remove(i);
        f.positions.remove(i);
        f.drivers.remove(i);
        f.commands.remove(i);
        self.plan.pace.remove(i);
        self.plan.observations.remove(i);
        self.plan.surfaces.remove(i);
        self.plan.stable.remove(i);

        // A pass stores indices in the local field. A car that moves
        // into an empty index must not inherit either role.
        if let Some(pass) = &mut self.plan.active {
            if pass.car == i {
                self.plan.active = None;
            } else {
                if pass.car > i {
                    pass.car -= 1;
                }
                if let Rival::Local { index, .. } = &mut pass.rival {
                    if *index == i {
                        pass.rival = Rival::Departed;
                    } else if *index > i {
                        *index -= 1;
                    }
                }
            }
        }
        Ok(())
    }

    pub(crate) fn use_elevation(&mut self, profile: &'a Elevation, pole_m: f64) {
        self.plan.elevation = Some((profile, pole_m));
    }

    pub(crate) fn repeat_circuit(&mut self, pole_m: f64, lap_m: f64) {
        self.field.circuit = Some(super::Circuit {
            shift_at_m: pole_m + 2. * lap_m,
            lap_m,
        });
    }

    pub(crate) fn approach_signal(&mut self) {
        self.field.row_allowance_m = 0.25;
    }

    pub(crate) fn approach_short_signal(&mut self, remaining_m: f64) {
        // The inside lane is shorter on a bend. Give the row up to
        // 25 cm more space in the last 15 m. Keep the limits from
        // the preceding car, the lane and other traffic.
        self.field.row_allowance_m = if (-5.0..=15.).contains(&remaining_m) {
            0.50
        } else {
            0.25
        };
    }

    pub(crate) fn track_formation(
        &mut self,
        short_m: Option<f64>,
        short_signal_m: f64,
        green: Option<u64>,
    ) {
        self.field.schedule = self
            .field
            .circuit
            .filter(|_| self.field.samples().len() < crate::field::MAX_CARS)
            .map(|circuit| {
                let mut schedule = super::schedule::Schedule::new(
                    green,
                    circuit,
                    self.field.samples(),
                    &self.field.lanes,
                    short_m,
                    short_signal_m,
                );
                schedule.layout = self.field.layout;
                schedule
            });
    }

    pub(crate) fn clear_formation(&mut self) {
        self.field.schedule = None;
    }

    pub(crate) fn update_green(&mut self, green: Option<u64>) {
        if let Some(plan) = &mut self.field.schedule {
            plan.green = green;
        }
    }

    pub(crate) fn set_grid_tick(&mut self, tick: u64) -> Result<(), String> {
        self.field.motion.set_grid_tick(tick)
    }
    pub fn samples(&self) -> &[Sample] {
        self.field.samples()
    }
    pub fn commands(&self) -> &[Controls] {
        self.field.commands()
    }

    // Use the same index as the motion samples and commands.
    pub(crate) fn state(&self, index: usize) -> State {
        self.field.field.cars()[index].state()
    }

    pub(crate) fn wheel_factors(&self, index: usize) -> [f64; 2] {
        self.field.field.cars()[index].wheel_factors()
    }

    pub(crate) fn rear_transfer(&self, index: usize) -> f64 {
        self.field.field.cars()[index].rear_transfer()
    }

    pub(crate) fn velocity_mps(&self, index: usize) -> [f64; 2] {
        self.field.field.cars()[index].body().velocity
    }

    pub(crate) fn surface(&self, index: usize) -> Surface {
        self.plan.surfaces[index]
    }

    #[cfg(test)]
    pub(crate) fn recovering(&self, index: usize) -> bool {
        self.field.field.recovering & (1 << index) != 0
    }

    // The planner uses the position before a physics step. Use the new
    // pose for classification. Keep the station on the same lap.
    pub(crate) fn station(&self, index: usize) -> f64 {
        let pos = &self.field.positions[index];
        if self.field.phase != Phase::Green {
            return self.field.station(pos);
        }
        let lane = &self.field.lanes[pos.lane];
        self.field.offset(pos) + project(&lane.path, self.state(index), pos.s).0
    }
}

pub(super) struct Plan<'a> {
    road: &'a Road,
    pub(super) elevation: Option<(&'a Elevation, f64)>,
    pace: Vec<f64>,
    observations: Vec<Pace>,
    surfaces: Vec<Surface>,
    stable: Vec<u32>,
    external: Vec<(u16, Pace)>,
    active: Option<Pass>,
}

// A car can match the pace of a slower leader before the next
// straight. Look at observed speed only. Do not read the other
// driver's speed target or controls.
#[derive(Default, Clone, Copy)]
struct Pace {
    previous: f64,
    steady: u8,
}

impl Pace {
    fn observe(&mut self, speed: f64) {
        self.steady = if (speed - self.previous).abs() < 0.1 {
            self.steady.saturating_add(1)
        } else {
            0
        };
        self.previous = speed;
    }
}

struct Pass {
    car: usize,
    rival: Rival,
    stage: Stage,
}

#[derive(Clone, Copy)]
enum Rival {
    // The two drivers can be on different laps of the same circuit.
    Local { index: usize, offset: f64 },
    Observed(u16),
    Departed,
}

struct Leader {
    rival: Rival,
    gap: f64,
    speed: f64,
    steady: u8,
    aligned: bool,
}

enum Stage {
    Outward(Change),
    Alongside { stalled_checks: u8 },
    Returning(Change),
}

struct Change {
    end: f64,
    limit: f64,
}

impl Plan<'_> {
    pub(super) fn check_road(&mut self, f: &mut RollingField) -> Result<(), String> {
        for i in 0..self.surfaces.len() {
            let car = &f.samples()[i];
            let surface = self.road.grid_surface(car)?;
            self.surfaces[i] = surface;
            if f.field.recovering & (1 << i) != 0 {
                let pos = &f.positions[i];
                let lane = &f.lanes[pos.lane];
                let state = f.field.cars()[i].state();
                let (s, error) = project(&lane.path, state, pos.s);
                let angle = state.yaw_rad - lane.line.heading(lane.distance(s));
                // Resume strict checks after one second on the assigned lane.
                if f.field.impact_now & (1 << i) == 0
                    && surface == Surface::Road
                    && error <= 0.5
                    && angle.cos() >= 0.99
                {
                    self.stable[i] += 1;
                    if self.stable[i] >= HZ {
                        self.stable[i] = 0;
                        f.field.recovering &= !(1 << i);
                    }
                } else {
                    self.stable[i] = 0;
                }
            } else if surface != Surface::Road {
                return Err(format!(
                    "wheel outside the circuit in slot {} at tick {}",
                    car.slot, car.tick
                ));
            }
        }
        Ok(())
    }
    pub(super) fn speed(&self, i: usize) -> f64 {
        if let Some(pass) = self.active.as_ref().filter(|p| p.car == i) {
            if let Stage::Outward(c) | Stage::Returning(c) = &pass.stage {
                return c.limit.min(self.pace[i]);
            }
        }
        self.pace[i]
    }

    pub(super) fn prepare(
        &mut self,
        f: &mut RollingField,
        traffic: &[Body],
        numbers: &[u16],
    ) -> Result<(), String> {
        // Use centre distances on both lanes. A local projection preserves
        // the lap number on circuits with repeated points.
        for (pos, car) in f.positions.iter_mut().zip(f.field.cars()) {
            pos.s = project(&f.lanes[pos.lane].path, car.state(), pos.s).0;
        }
        let decide = f.samples()[0].tick.is_multiple_of(u64::from(HZ) / 10);
        // Never transfer a speed history to the next car in a list.
        // A driver who leaves and returns starts a new observation.
        self.external.retain(|(id, _)| numbers.contains(id));
        if decide {
            for (seen, car) in self.observations.iter_mut().zip(f.samples()) {
                seen.observe(car.speed_mps);
            }
            for (&number, body) in numbers.iter().zip(traffic) {
                let speed = body.velocity[0].hypot(body.velocity[1]);
                if let Some((_, pace)) = self.external.iter_mut().find(|(n, _)| *n == number) {
                    pace.observe(speed);
                } else {
                    self.external.push((
                        number,
                        Pace {
                            previous: speed,
                            steady: 0,
                        },
                    ));
                }
            }
        }
        if self
            .active
            .as_ref()
            .is_some_and(|pass| f.field.recovering & (1 << pass.car) != 0)
        {
            let i = self.active.take().unwrap().car;
            let pos = &f.positions[i];
            let lane = &f.lanes[pos.lane];
            f.drivers[i].resume_lane(&lane.line, lane.distance(pos.s));
        }
        let Some(pass) = self.active.as_mut() else {
            if decide {
                if let Some((car, rival)) = self.select(f, traffic, numbers) {
                    let change = begin(f, car, rival)?;
                    self.active = Some(Pass {
                        car,
                        rival,
                        stage: Stage::Outward(change),
                    });
                }
            }
            return Ok(());
        };
        let i = pass.car;
        let pos = &f.positions[i];
        // Remember a departure even if it occurs between two decisions.
        // The next car with this number can be a different driver.
        let observed = match pass.rival {
            Rival::Observed(id) => numbers.iter().position(|n| *n == id).map(|j| traffic[j]),
            _ => None,
        };
        if matches!(pass.rival, Rival::Observed(_)) && observed.is_none() {
            pass.rival = Rival::Departed;
        }
        match &mut pass.stage {
            Stage::Outward(c) | Stage::Returning(c) => {
                c.limit = lane_limit(f, pos.s);
                if f.station(pos) >= c.end {
                    let next = 1 - pos.lane;
                    let lane = &f.lanes[next];
                    f.drivers[i] = Driver::rolling_from_grid(
                        &lane.line,
                        lane.distance(pos.s),
                        &f.field.cars()[i],
                    )?;
                    f.positions[i].lane = next;
                    if matches!(pass.stage, Stage::Returning(_)) {
                        self.active = None;
                    } else {
                        pass.stage = Stage::Alongside { stalled_checks: 0 };
                    }
                }
            }
            Stage::Alongside { stalled_checks } if decide => {
                // A slow car can block the passing lane. If the driver
                // gains no speed for a second, allow a safe return
                // behind the rival. Check both distances in either case.
                let frame = Frame::at(f, i);
                let relative = match pass.rival {
                    Rival::Local { index, offset } => {
                        let rival = &f.samples()[index];
                        Some((
                            f.station(&f.positions[index]) + offset - f.station(pos),
                            frame.relative(rival.center).0,
                            rival.speed_mps,
                        ))
                    }
                    Rival::Observed(_) | Rival::Departed => observed.map(|other| {
                        (
                            frame.project(f, i, other.center).x,
                            frame.relative(other.center).0,
                            other.velocity[0].hypot(other.velocity[1]),
                        )
                    }),
                };
                if let Some((gap, ahead, speed)) = relative {
                    *stalled_checks = if f.samples()[i].speed_mps <= speed + 0.1 {
                        stalled_checks.saturating_add(1)
                    } else {
                        0
                    };
                    let passed = gap < -12. && ahead < -12.;
                    let blocked = *stalled_checks >= 10 && gap > 12. && ahead > 12.;
                    if !passed && !blocked {
                        return Ok(());
                    }
                }
                // Even after a departure, check the entire current snapshot.
                if clear_lane(f, i, &frame, 0., f.samples()[i].speed_mps, traffic)
                    && corridor::room(f, i, &frame, self.road, length(f, i) + 35., pass.rival)
                {
                    pass.stage = Stage::Returning(begin(f, i, pass.rival)?);
                }
            }
            _ => {}
        }
        Ok(())
    }

    fn select(
        &self,
        f: &RollingField,
        traffic: &[Body],
        numbers: &[u16],
    ) -> Option<(usize, Rival)> {
        let mut best = None;
        for (i, car) in f.samples().iter().enumerate() {
            if car.speed_mps < MIN_PASS_SPEED_MPS || f.field.recovering & (1 << i) != 0 {
                continue;
            }
            let frame = Frame::at(f, i);
            let local = f
                .samples()
                .iter()
                .enumerate()
                .filter_map(|(j, other)| {
                    let (x, y) = frame.relative(other.center);
                    (i != j && x > 0. && y.abs() < 2.5).then_some((j, other, x))
                })
                .min_by(|a, b| a.2.total_cmp(&b.2).then(a.1.slot.cmp(&b.1.slot)))
                .map(|(index, car, gap)| Leader {
                    rival: Rival::Local {
                        index,
                        offset: f.station(&f.positions[i]) + gap - f.station(&f.positions[index]),
                    },
                    gap,
                    speed: car.speed_mps,
                    steady: self.observations[index].steady,
                    aligned: (car.yaw_rad - frame.yaw).cos() >= 0.998,
                });
            let external = numbers
                .iter()
                .copied()
                .zip(traffic)
                .filter_map(|(number, body)| {
                    let (dx, dy) = frame.relative(body.center);
                    if !(0.0..=72.).contains(&dx) || dy.abs() > 11. {
                        return None;
                    }
                    let p = frame.project(f, i, body.center);
                    (p.x > 0. && p.x <= 70. && p.y.abs() < 2.5)
                        .then_some((p.x, number, body, p.yaw))
                })
                .min_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)))
                .map(|(gap, id, body, yaw)| {
                    let [vx, vy] = body.velocity;
                    let (sin, cos) = yaw.sin_cos();
                    Leader {
                        rival: Rival::Observed(id),
                        gap,
                        speed: vx * cos + vy * sin,
                        steady: self
                            .external
                            .iter()
                            .find(|(n, _)| *n == id)
                            .map_or(0, |(_, p)| p.steady),
                        aligned: (body.yaw - yaw).cos() >= 0.998
                            && (vy * cos - vx * sin).abs() < 0.5
                            && body.yaw_rate.abs() < 0.05,
                    }
                });
            let Some(lead) = local
                .into_iter()
                .chain(external)
                .min_by(|a, b| a.gap.total_cmp(&b.gap))
            else {
                continue;
            };
            let gap = lead.gap;
            let closing = car.speed_mps - lead.speed;
            let following = gap <= following_gap(lead.speed, car.speed_mps) + 6.
                && closing >= -0.3
                && lead.steady >= 5;
            // If the two leaders hold the same speed, the passer must
            // have space to follow one and still clear the other.
            let speed = lead.speed;
            if matches!(lead.rival, Rival::Observed(_)) {
                // Brake in the current lane before pulling out. A fast
                // approach can require heavy braking during the change.
                // Keep the same 7 m/s² braking limit as the driver.
                let braking = (car.speed_mps.powi(2) - speed.powi(2)).max(0.) / 14.;
                if gap < 6. + braking {
                    continue;
                }
            } else if car.speed_mps < 19. {
                continue;
            }
            // The driver settles slightly beyond the minimum following
            // distance. Leave another 2 m for that difference.
            let room_to_return = following_gap(speed, speed) + required_gap(speed, speed) + 2.;
            // At low speed the following distance can settle below
            // 8 m. Keep the full braking check above in that case.
            let minimum = if following && matches!(lead.rival, Rival::Observed(_)) {
                following_gap(speed, speed).min(8.)
            } else {
                8.
            };
            if !(minimum..=70.).contains(&gap)
                || speed < MIN_PASS_SPEED_MPS
                || (closing < 1. && !following)
                || self.pace[i] < speed + 8.
                || !lead.aligned
                || !clear_lane(f, i, &frame, gap + room_to_return.max(30.), speed, traffic)
            {
                continue;
            }
            // Include the time to close the gap, a margin after passing,
            // the return and a margin for the next braking zone.
            let room = passing_distance(length(f, i), gap);
            if !corridor::room(f, i, &frame, self.road, room, lead.rival) {
                continue;
            }
            let priority = (gap / closing.max(1.), car.slot);
            if best.is_none_or(|(key, _, _)| priority < key) {
                best = Some((priority, i, lead.rival));
            }
        }
        best.map(|(_, i, j)| (i, j))
    }
}

fn length(f: &RollingField, i: usize) -> f64 {
    (f.samples()[i].speed_mps * 2.4).max(64.)
}

fn passing_distance(change: f64, gap: f64) -> f64 {
    change + 190. + gap * 2.
}

fn lane_limit(f: &RollingField, s: f64) -> f64 {
    f.lanes
        .iter()
        .map(|l| l.line.speed_at(l.distance(s)))
        .fold(CRUISE, f64::min)
}

// Zero slope and curvature of the lateral shift at each end.
fn progress(t: f64) -> f64 {
    let t = t.min(1.);
    t * t * t * (10. + t * (-15. + 6. * t))
}

fn begin(f: &mut RollingField, i: usize, rival: Rival) -> Result<Change, String> {
    let pos = &f.positions[i];
    let frame = Frame::at(f, i);
    let distance = length(f, i);
    // Continue along the destination lane for the steering preview.
    let path: Vec<_> = (0..=(distance + 60.).ceil() as u32)
        .map(|k| {
            let blend = progress(f64::from(k) / distance);
            if matches!(rival, Rival::Local { .. }) {
                frame.world(f64::from(k), frame.shift * blend)
            } else {
                corridor::blend(f, i, f64::from(k), blend)
            }
        })
        .collect();
    let connector = CircuitLine::new(&path)?;
    f.drivers[i] = Driver::lane_change(&connector, &f.field.cars()[i])?;
    Ok(Change {
        end: f.station(pos) + distance,
        limit: lane_limit(f, pos.s),
    })
}

struct Frame {
    origin: [f64; 2],
    yaw: f64,
    sin: f64,
    cos: f64,
    shift: f64,
}
impl Frame {
    fn at(f: &RollingField, i: usize) -> Self {
        Self::at_station(f, i, f.positions[i].s)
    }
    fn at_station(f: &RollingField, i: usize, s: f64) -> Self {
        let pos = &f.positions[i];
        let lane = &f.lanes[pos.lane];
        let distance = lane.distance(s);
        let yaw = lane.line.heading(distance);
        let (sin, cos) = yaw.sin_cos();
        Self {
            origin: lane.line.point(distance),
            yaw,
            sin,
            cos,
            shift: if pos.lane == 0 {
                -2. * OFFSET_M
            } else {
                2. * OFFSET_M
            },
        }
    }
    fn relative(&self, [x, y]: [f64; 2]) -> (f64, f64) {
        let dx = x - self.origin[0];
        let dy = y - self.origin[1];
        (dx * self.cos + dy * self.sin, dy * self.cos - dx * self.sin)
    }
    fn world(&self, x: f64, y: f64) -> [f64; 2] {
        [
            self.origin[0] + x * self.cos - y * self.sin,
            self.origin[1] + x * self.sin + y * self.cos,
        ]
    }
}

fn straight(f: &RollingField, i: usize, frame: &Frame, road: &Road, length: f64) -> bool {
    let pos = &f.positions[i];
    let sample = f.samples()[i];
    if (sample.yaw_rad - frame.yaw).cos() < 0.999 || frame.relative(sample.center).1.abs() > 0.3 {
        return false;
    }
    for (lane, offset) in [
        (&f.lanes[pos.lane], 0.),
        (&f.lanes[1 - pos.lane], frame.shift),
    ] {
        let end = pos.s + length;
        if lane.path.last().unwrap().s < end {
            return false;
        }
        let first = lane.path.partition_point(|p| p.s < pos.s);
        for p in lane.path[first..].iter().take_while(|p| p.s <= end) {
            let (x, y) = frame.relative([p.x, p.y]);
            if (x - (p.s - pos.s)).abs() > 0.05 || (y - offset).abs() > 0.05 {
                return false;
            }
        }
    }
    // Overlapping disks every 2 m cover more than 3.2 m on each
    // side of the centre. Include both axles at each end.
    (-2..=length.ceil() as i32 + 3)
        .step_by(2)
        .all(|x| road.clear_disk(frame.world(f64::from(x), frame.shift * 0.5), 3.4))
}

fn clear_lane(
    f: &RollingField,
    i: usize,
    frame: &Frame,
    ahead_needed: f64,
    leader_speed: f64,
    traffic: &[Body],
) -> bool {
    let car = &f.samples()[i];
    let change = length(f, i);
    // Use the lower speed in case the driver must first follow
    // the leader. A change at 10 m/s can take more than six seconds.
    let pace = car.speed_mps.min(leader_speed).max(1.);
    let horizon = (change / pace).max(3.);
    let enough_room = |x: f64, speed: f64| {
        let (ahead, behind, gap) = if x >= 0. {
            // Do not pull out toward a slow or stopped car. The driver
            // can reach it before there is space to return. On the
            // return, reserve the full change and a stop gap.
            if speed < MIN_PASS_SPEED_MPS
                && (ahead_needed > 0. || x <= change + following_gap(0., 0.) + 2.)
            {
                return false;
            }
            (speed, car.speed_mps, x)
        } else {
            // The passing driver can still have to match the leader
            // during the first part of the lane change.
            (car.speed_mps.min(leader_speed), speed, -x)
        };
        // The outward move also needs room beyond the leader.
        let extra = (horizon - 3.) * (behind - ahead).max(0.);
        gap > required_gap(ahead, behind) + extra && (x < 0. || x > ahead_needed)
    };
    let clear_observation = |other: &Body, x: f64, y: f64, yaw: f64| {
        let (sin, cos) = (other.yaw - yaw).sin_cos();
        let width = other.half_length * sin.abs() + other.half_width * cos.abs();
        let [vx, vy] = other.velocity;
        let (s, c) = yaw.sin_cos();
        let along = vx * c + vy * s;
        let across = vy * c - vx * s;
        // There is no guaranteed time for a return. An oncoming
        // car can reach this lane after the outward move but before
        // the driver clears the leader. Wait until it passes.
        let oncoming = x >= 0. && along < 0.;
        let lookahead = if oncoming {
            (x / -along).max(horizon)
        } else {
            horizon
        };
        let offset = y - frame.shift;
        let end = if across == 0. {
            offset
        } else {
            offset + lookahead * across
        };
        if offset.min(end) > width + 2. || offset.max(end) < -width - 2. {
            return true;
        }
        !oncoming && enough_room(x, along.max(0.))
    };
    f.samples().iter().enumerate().all(|(j, other)| {
        if i == j {
            return true;
        }
        let clear = |x, y: f64| (y - frame.shift).abs() > 3.0 || enough_room(x, other.speed_mps);
        let (x, y) = frame.relative(other.center);
        let p = frame.project(f, i, other.center);
        (x >= 0. || clear(x, y)) && clear(p.x, p.y)
    }) && traffic.iter().all(|other| {
        // Approaching traffic can follow the road or continue on
        // its present heading. Check both paths on an offset road.
        let (x, y) = frame.relative(other.center);
        let closing = other.velocity[0] * frame.cos + other.velocity[1] * frame.sin < 0.;
        if (x < 0. || closing) && !clear_observation(other, x, y, frame.yaw) {
            return false;
        }
        let p = frame.project(f, i, other.center);
        clear_observation(other, p.x, p.y, p.yaw)
            && !corridor::crosses_change(f, i, frame, other, change, horizon)
    })
}

// Reserve the distance the faster car can close in three seconds
// and the difference in braking distances at 7 m/s².
fn required_gap(ahead: f64, behind: f64) -> f64 {
    let braking =
        12. + (behind - ahead).max(0.) * 3. + (behind.powi(2) - ahead.powi(2)).max(0.) / 14.;
    braking.max(following_gap(ahead, behind) + 3.)
}

#[test]
fn a_fast_car_behind_needs_more_space_than_the_same_car_ahead() {
    // At 20 m/s closing speed, a 45 m gap disappears in 2.25 s.
    assert!(required_gap(30., 50.) > 45.);
    assert!(required_gap(50., 30.) < 45.);
    assert!(required_gap(50., 42.) > 24.);
}
