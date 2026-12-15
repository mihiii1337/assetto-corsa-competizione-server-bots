//! Optional passing on straight sections. One driver at a time can
//! leave its lane. Positions and velocities come from the physics step.
#[cfg(test)]
mod traffic_tests;

use super::{Phase, RollingField, OFFSET_M};
use crate::{
    contact::Body,
    driver::{following_gap, CircuitLine, Driver},
    dynamics::{Controls, State, HZ},
    elevation::Elevation,
    guidance::project,
    motion::Sample,
    road::{Road, Surface},
};

/// A rolling start with individual speed targets and two available lanes.
/// Keep the same road for every step. A contact or a cut ends the run.
pub struct PassingField<'a> {
    field: RollingField,
    plan: Plan<'a>,
}

impl<'a> PassingField<'a> {
    /// Set optional maximum speed targets in m/s by grid slot. Each
    /// specified slot must occur once. All other targets are 65 m/s.
    pub fn new(
        slots: &[u8],
        centre: &[[f64; 2]],
        pole_m: f64,
        road: &'a Road,
        limits: &[(u8, f64)],
    ) -> Result<Self, String> {
        let field = RollingField::new(slots, centre, pole_m, road)?;
        let mut pace = vec![None; slots.len()];
        for &(slot, limit) in limits {
            let i = slots
                .iter()
                .position(|&s| s == slot)
                .ok_or("unassigned pace slot")?;
            if !(20.0..=65.0).contains(&limit) || pace[i].replace(limit).is_some() {
                return Err(format!("invalid or duplicate pace for slot {slot}"));
            }
        }
        let plan = Plan {
            road,
            elevation: None,
            pace: pace.into_iter().map(|v| v.unwrap_or(65.)).collect(),
            observations: vec![Pace::default(); slots.len()],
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
        self.field.step_with(phase, Some(&mut self.plan), traffic)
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
        self.field.approach = true;
    }
    pub(crate) fn schedule_green(&mut self, green_tick: Option<u64>) {
        self.field.green_tick = green_tick;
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

    pub(crate) fn velocity_mps(&self, index: usize) -> [f64; 2] {
        self.field.field.cars()[index].body().velocity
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
    rival: usize,
    // Align the two starting stations with the physical gap. The
    // cars can be on the same straight on different laps.
    rival_offset: f64,
    stage: Stage,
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
    pub(super) fn check_road(&self, samples: &[Sample]) -> Result<(), String> {
        for car in samples {
            if self.road.grid_surface(car)? != Surface::Road {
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

    pub(super) fn prepare(&mut self, f: &mut RollingField, traffic: &[Body]) -> Result<(), String> {
        // Use centre distances on both lanes. A local projection preserves
        // the lap number on circuits with repeated points.
        for (pos, car) in f.positions.iter_mut().zip(f.field.cars()) {
            pos.s = project(&f.lanes[pos.lane].path, car.state(), pos.s).0;
        }
        let decide = f.samples()[0].tick.is_multiple_of(u64::from(HZ) / 10);
        if decide {
            for (seen, car) in self.observations.iter_mut().zip(f.samples()) {
                seen.observe(car.speed_mps);
            }
        }
        let Some(pass) = self.active.as_mut() else {
            if decide {
                if let Some((car, rival)) = self.select(f, traffic) {
                    let gap = Frame::at(f, car).relative(f.samples()[rival].center).0;
                    let rival_offset =
                        f.station(&f.positions[car]) + gap - f.station(&f.positions[rival]);
                    let change = begin(f, car)?;
                    self.active = Some(Pass {
                        car,
                        rival,
                        rival_offset,
                        stage: Stage::Outward(change),
                    });
                }
            }
            return Ok(());
        };
        let i = pass.car;
        let pos = &f.positions[i];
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
                let rival = &f.samples()[pass.rival];
                let gap = f.station(&f.positions[pass.rival]) + pass.rival_offset - f.station(pos);
                let ahead = frame.relative(rival.center).0;
                *stalled_checks = if f.samples()[i].speed_mps <= rival.speed_mps + 0.1 {
                    stalled_checks.saturating_add(1)
                } else {
                    0
                };
                let passed = gap < -12. && ahead < -12.;
                let blocked = *stalled_checks >= 10 && gap > 12. && ahead > 12.;
                if (passed || blocked)
                    && clear_lane(f, i, &frame, 0., traffic)
                    && straight(f, i, &frame, self.road, length(f, i) + 35.)
                {
                    pass.stage = Stage::Returning(begin(f, i)?);
                }
            }
            _ => {}
        }
        Ok(())
    }

    fn select(&self, f: &RollingField, traffic: &[Body]) -> Option<(usize, usize)> {
        let mut best = None;
        for (i, car) in f.samples().iter().enumerate() {
            if car.speed_mps < 19. {
                continue;
            }
            let frame = Frame::at(f, i);
            let Some((rival, lead, gap)) = f
                .samples()
                .iter()
                .enumerate()
                .filter_map(|(j, other)| {
                    let (x, y) = frame.relative(other.center);
                    (i != j && x > 0. && y.abs() < 2.5).then_some((j, other, x))
                })
                .min_by(|a, b| a.2.total_cmp(&b.2).then(a.1.slot.cmp(&b.1.slot)))
            else {
                continue;
            };
            let closing = car.speed_mps - lead.speed_mps;
            let following = gap <= following_gap(lead.speed_mps, car.speed_mps) + 6.
                && closing >= -0.3
                && self.observations[rival].steady >= 5;
            // If the two leaders hold the same speed, the passer must
            // have space to follow one and still clear the other.
            let speed = lead.speed_mps;
            // The driver settles slightly beyond the minimum following
            // distance. Leave another 2 m for that difference.
            let room_to_return = following_gap(speed, speed) + required_gap(speed, speed) + 2.;
            if !(8.0..=70.).contains(&gap)
                || lead.speed_mps < 10.
                || (closing < 1. && !following)
                || self.pace[i] < lead.speed_mps + 8.
                || (lead.yaw_rad - frame.yaw).cos() < 0.998
                || !clear_lane(f, i, &frame, gap + room_to_return.max(30.), traffic)
            {
                continue;
            }
            // Include the time to close the gap, a margin after passing,
            // the return and a margin for the next braking zone.
            let room = length(f, i) + 190. + gap * 2.;
            if !straight(f, i, &frame, self.road, room) {
                continue;
            }
            let candidate = (gap / closing.max(1.), car.slot, i, rival);
            if best.is_none_or(|b| candidate < b) {
                best = Some(candidate);
            }
        }
        best.map(|(_, _, i, j)| (i, j))
    }
}

fn length(f: &RollingField, i: usize) -> f64 {
    (f.samples()[i].speed_mps * 2.4).max(64.)
}

fn lane_limit(f: &RollingField, s: f64) -> f64 {
    f.lanes
        .iter()
        .map(|l| l.line.speed_at(l.distance(s)))
        .fold(65., f64::min)
}

fn begin(f: &mut RollingField, i: usize) -> Result<Change, String> {
    let pos = &f.positions[i];
    let frame = Frame::at(f, i);
    let distance = length(f, i);
    // Zero slope and curvature at each end. Add a straight section
    // for the steering preview during the transfer to the new lane.
    let path: Vec<_> = (0..=(distance + 60.).ceil() as u32)
        .map(|k| {
            let t = (f64::from(k) / distance).min(1.);
            let blend = t * t * t * (10. + t * (-15. + 6. * t));
            frame.world(f64::from(k), frame.shift * blend)
        })
        .collect();
    let connector = CircuitLine::new(&path)?;
    f.drivers[i] = Driver::rolling_from_grid(&connector, 0., &f.field.cars()[i])?;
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
        let pos = &f.positions[i];
        let lane = &f.lanes[pos.lane];
        let distance = lane.distance(pos.s);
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
    traffic: &[Body],
) -> bool {
    let car = &f.samples()[i];
    let enough_room = |x: f64, speed: f64| {
        let (ahead, behind, gap) = if x >= 0. {
            (speed, car.speed_mps, x)
        } else {
            (car.speed_mps, speed, -x)
        };
        // The outward move also needs room beyond the leader.
        gap > required_gap(ahead, behind) && (x < 0. || x > ahead_needed)
    };
    f.samples().iter().enumerate().all(|(j, other)| {
        let (x, y) = frame.relative(other.center);
        i == j || (y - frame.shift).abs() > 3.0 || enough_room(x, other.speed_mps)
    }) && traffic.iter().all(|other| {
        let (x, y) = frame.relative(other.center);
        let (sin, cos) = (other.yaw - frame.yaw).sin_cos();
        let width = other.half_length * sin.abs() + other.half_width * cos.abs();
        let [vx, vy] = other.velocity;
        let along = vx * frame.cos + vy * frame.sin;
        let across = vy * frame.cos - vx * frame.sin;
        // Include a car that can enter the target lane during the change.
        let offset = y - frame.shift;
        let end = offset + 3. * across;
        if offset.min(end) > width + 2. || offset.max(end) < -width - 2. {
            return true;
        }
        if x >= 0. && along < 0. {
            // A car moving towards us also covers ground in three seconds.
            return enough_room((x + 3. * along).max(0.), 0.);
        }
        enough_room(x, along.max(0.))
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
