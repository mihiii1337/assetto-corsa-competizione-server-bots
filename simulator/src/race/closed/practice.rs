//! Practice and qualifying use the circuit's pit layout when available.
//! The caller assigns the box. Only the controller changes at the join.
mod clearance;
pub use clearance::PitClearance;
mod lane;
mod layout;
use super::ClosedCourse;
use crate::{
    contact::Body,
    driver::{CircuitLine, Driver, Route},
    dynamics::{State, HZ},
    field::MAX_CARS,
    guidance::project_near,
    pit::{Assignment, PitField},
    race::AssignedCar,
    road::Surface,
    timing::LapClock,
};
pub use lane::PitLane;
pub(super) use layout::PreparedPits;
pub use layout::{PitLayout, PitRoute};

// Metres from the green signal. The first timing line on Mixed is at
// +100 m. Pass it on the exit route before enabling the lap clock.
const JOIN_M: i32 = 135;
const PREVIEW_M: i32 = 280;
const BOX_PITCH_M: i32 = 8;
const LIMIT_END_M: i32 = 2;
// Another controller can use the full road width. Stop while the
// exit is still more than 7 m from the centre line.
const YIELD_M: f64 = 47.;

// The distance driven on the pit route includes the turn out of the box.
// Convert it back to a station on the circuit for height and the handover.
#[derive(Clone)]
struct Exit {
    // [distance along the route, station from the green signal].
    samples: Vec<[f64; 2]>,
    // Heights relative to green at the same samples on a measured lane.
    heights: Option<Vec<f64>>,
    merge: Option<layout::Merge>,
}

impl Exit {
    fn build(line: &CircuitLine, course: &ClosedCourse, slot: u8) -> Result<(Self, Route), String> {
        let first = -22 - (i32::from(slot) - 1) * BOX_PITCH_M;
        let mut points: Vec<[f64; 2]> = Vec::new();
        let mut samples = Vec::new();
        let mut length = 0.;
        let smooth = |x: f64| {
            let t = x.clamp(0., 1.);
            t * t * (3. - 2. * t)
        };
        for m in first..=JOIN_M + PREVIEW_M {
            // Sample the preceding part of the lap even for a box behind
            // the starting grid. Average the heading over the car length.
            let s = course.pole_m + course.lap_m + f64::from(m);
            let [x, z] = line.point(s);
            let [a, b] = line.point(s - 3.);
            let [c, d] = line.point(s + 3.);
            let (sin, cos) = (d - b).atan2(c - a).sin_cos();
            let offset = 6. * (1. - smooth(f64::from(m - first) / 15.))
                + 10. * (1. - smooth(f64::from(m - 15) / 110.));
            let point = [x + sin * offset, z - cos * offset];
            if let Some([px, pz]) = points.last() {
                let (dx, dz) = (point[0] - px, point[1] - pz);
                if dx * cos + dz * sin < 1e-6 {
                    return Err(format!("turn is too sharp for pit box {slot}"));
                }
                length += dx.hypot(dz);
            }
            points.push(point);
            samples.push([length, f64::from(m)]);
        }
        // Keep the limiter active until the rear axle has cleared zero.
        let route = Route::new(&points, 18., samples[(LIMIT_END_M - first) as usize][0])?;
        Ok((
            Self {
                samples,
                heights: None,
                merge: None,
            },
            route,
        ))
    }

    fn station(&self, progress: f64) -> f64 {
        let i = self
            .samples
            .partition_point(|&[d, _]| d <= progress)
            .clamp(1, self.samples.len() - 1);
        let [start, a] = self.samples[i - 1];
        let [end, b] = self.samples[i];
        a + (b - a) * ((progress - start) / (end - start))
    }

    fn profile(&self, course: &ClosedCourse, station: f64) -> (f64, f64) {
        let Some(y) = &self.heights else {
            return course.profile_at(station);
        };
        let j = self
            .samples
            .partition_point(|p| p[1] < station)
            .clamp(1, y.len() - 1);
        let [d0, s0] = self.samples[j - 1];
        let [d1, s1] = self.samples[j];
        let rise = y[j] - y[j - 1];
        (
            y[j - 1] + rise * (station - s0) / (s1 - s0),
            rise / (d1 - d0),
        )
    }
}

struct Run {
    exit: Option<Exit>,
    shifts: u64,
    clock: LapClock,
}

/// Run practice or qualifying on a closed circuit. Each slot identifies
/// a pit box. The same vehicle and wheel samples continue on the circuit.
pub struct PracticeField<'a> {
    course: &'a ClosedCourse,
    line: CircuitLine,
    field: PitField,
    runs: Vec<Run>,
    cars: Vec<AssignedCar>,
    next: Vec<AssignedCar>,
    stopped: bool,
}

impl<'a> PracticeField<'a> {
    pub fn new_at(course: &'a ClosedCourse, slots: &[u8], tick: u64) -> Result<Self, String> {
        if !(1..=MAX_CARS).contains(&slots.len()) || tick > u64::MAX / 1000 {
            return Err("expected 1 to 24 pit slots and a valid tick".into());
        }
        let mut field = PitField::empty(vec![], 2 * HZ)?;
        field.set_initial_tick(tick)?;
        let mut session = Self {
            course,
            line: CircuitLine::new(&course.centre)?,
            field,
            runs: Vec::with_capacity(MAX_CARS),
            cars: Vec::with_capacity(MAX_CARS),
            next: Vec::with_capacity(MAX_CARS),
            stopped: false,
        };
        for &slot in slots {
            session.join(slot)?;
        }
        Ok(session)
    }

    pub fn tick(&self) -> u64 {
        self.field.tick()
    }

    pub fn cars(&self) -> &[AssignedCar] {
        &self.cars
    }

    /// Use the same index as in cars(). A timed lap can start only after
    /// a forward crossing on the circuit.
    pub fn stage(&self, index: usize) -> &'static str {
        let run = &self.runs[index];
        let end = self
            .course
            .pits
            .as_ref()
            .map_or(f64::from(LIMIT_END_M), |p| p.limit_end_m);
        if run.exit.is_some() && self.cars[index].station_m < end {
            "pit"
        } else if run.clock.start_ms().is_none() {
            "outLap"
        } else {
            "timed"
        }
    }

    fn check_active(&self) -> Result<(), String> {
        if self.stopped {
            return Err("the pit session stopped after a failed step".into());
        }
        Ok(())
    }

    pub fn join(&mut self, slot: u8) -> Result<(), String> {
        self.check_active()?;
        let clock = LapClock::new(slot, self.course.gates)?;
        if self.field.index(slot).is_some() {
            return Err(format!("pit box {slot} is already assigned"));
        }
        let (exit, route) = match &self.course.pits {
            Some(pits) => pits.exit(slot)?,
            None => Exit::build(&self.line, self.course, slot)?,
        };
        let station_m = exit.samples[0][1];
        let (elevation_m, grade) = exit.profile(self.course, station_m);
        let index = self.cars.len();
        self.field.append_with_gearing(
            Assignment {
                slot,
                route,
                stalled: false,
            },
            self.course.gearing,
        )?;
        self.cars.push(AssignedCar {
            motion: *self.field.current(index),
            velocity_mps: self.field.cars()[index].body().velocity,
            wheel_factors: self.field.cars()[index].wheel_factors(),
            rear_transfer: self.field.cars()[index].rear_transfer(),
            state: self.field.cars()[index].state(),
            controls: self.field.command(index),
            station_m,
            elevation_m,
            grade,
            crossing: None,
            lap: None,
            best: None,
            completed: 0,
        });
        self.runs.push(Run {
            exit: Some(exit),
            shifts: 0,
            clock,
        });
        Ok(())
    }

    pub fn remove(&mut self, slot: u8) -> Result<(), String> {
        self.check_active()?;
        let i = self.field.index(slot).ok_or("unassigned pit box")?;
        self.field.remove(i);
        self.runs.remove(i);
        self.cars.remove(i);
        Ok(())
    }

    // The moving traffic check projects speed along the circuit. For
    // stopped cars, check the actual route from the yield point to the
    // handover. The route and circuit use different distance scales.
    fn blocked_exit(
        &self,
        index: usize,
        exit: &Exit,
        traffic: &[Body],
        start: f64,
        end: f64,
    ) -> bool {
        // Allow small velocity changes when an observed car is at rest.
        // At 0.1 m/s it moves at most 1 cm between 100 ms reports.
        let mut stopped = traffic
            .iter()
            .filter(|b| b.velocity[0].hypot(b.velocity[1]) <= 0.1)
            .peekable();
        if stopped.peek().is_none() {
            return false;
        }
        let samples = &exit.samples;
        let from = samples.partition_point(|p| p[1] <= start).saturating_sub(1);
        let to = samples
            .partition_point(|p| p[1] < end)
            .min(samples.len() - 1);
        let driver = self.field.driver(index);
        let car = &self.field.cars()[index];
        stopped.any(|&other| driver.blocks_exit(car, other, samples[from][0], samples[to][0]))
    }

    // Check for a car approaching from behind before the two paths
    // overlap. The usual following check can see the other car only
    // after it reaches the exit path. At that point it is too late.
    fn exit_limit(&self, index: usize, exit: &Exit, traffic: &[Body]) -> f64 {
        let car = &self.cars[index];
        let s = car.station_m;
        if let Some(pits) = &self.course.pits {
            // The route already limits the car to 16.5 m/s in a 60 km/h
            // lane. For 50 km/h, reduce the target by up to 0.1 m/s on
            // descents. At a 20% grade the car can accelerate at idle.
            let limit = if s < pits.limit_end_m && pits.speed_limit_kmh == 50. {
                pits.speed_limit_kmh / 3.6 + 0.5 * car.grade.min(0.)
            } else {
                f64::INFINITY
            };
            // Check both kinds of traffic before the paths meet. Stop
            // before the yield line. Do not stop on the racing line.
            if s < pits.limit_end_m.min(pits.yield_m - 30.) - 2. || s >= pits.yield_m {
                return limit;
            }
            // Allow 0.5 m for the brake response. Reserve the earlier
            // section only for traffic that can enter the pit path.
            let stop_at = |hold: f64| (12. * (hold - 0.5 - s).max(0.)).sqrt().min(16.5).min(limit);
            if let Some((zone, plan)) = pits
                .approach
                .zip(exit.merge)
                .filter(|(p, _)| s < p.hold && !traffic.is_empty())
            {
                if self.blocked_exit(index, exit, traffic, zone.hold, zone.end)
                    || self.parallel_traffic(car, traffic, zone, plan.parallel_s)
                {
                    return stop_at(zone.hold);
                }
            }
            if self.blocked_exit(index, exit, traffic, pits.yield_m, pits.join_m)
                || self.traffic_at_exit(
                    car,
                    traffic.iter().copied(),
                    pits.yield_m,
                    pits.join_m,
                    exit.merge,
                )
                || exit
                    .merge
                    .is_some_and(|plan| self.returning_at_exit(car, plan, pits.join_m))
            {
                return stop_at(pits.yield_m);
            }
            return limit;
        }
        if !(0.0..74.0).contains(&s) {
            return f64::INFINITY;
        }
        if s < YIELD_M && self.blocked_exit(index, exit, traffic, YIELD_M, f64::from(JOIN_M)) {
            return (12. * (YIELD_M - 0.5 - s).max(0.)).sqrt().min(16.5);
        }
        if !traffic.is_empty()
            && self.traffic_at_exit(
                car,
                traffic.iter().copied(),
                YIELD_M,
                f64::from(JOIN_M),
                None,
            )
        {
            return (12. * (YIELD_M - s).max(0.)).sqrt().min(16.5);
        }
        // Estimate when the two body envelopes first overlap. Allow
        // 6 m/s² for departure and 2 m/s² on the approach straight.
        let remaining = 87. - s;
        let speed = car.motion.speed_mps;
        let time = 2. * remaining / (speed + (speed * speed + 12. * remaining).sqrt());
        for (other, run) in self.cars.iter().zip(&self.runs) {
            if run.exit.is_some() {
                continue;
            }
            let behind = (s - other.station_m + 10.).rem_euclid(self.course.lap_m) - 10.;
            let lead = time * (other.motion.speed_mps + time) - behind - remaining;
            // Leave room for a closing car to brake. A car that will
            // pass well before the merge must not hold the queue.
            if (-48.0..=16.0).contains(&lead) {
                // Stay at pit speed and allow 6 m/s² to stop where
                // the paths are still more than five metres apart.
                return (12. * (64. - s).max(0.)).sqrt().min(16.5);
            }
        }
        f64::INFINITY
    }

    // Local cars follow the same speed plan. Estimate their motion
    // through the next bend. A straight projection at approach speed
    // can keep the entire queue waiting on the inside of a turn.
    fn returning_at_exit(&self, car: &AssignedCar, plan: layout::Merge, join: f64) -> bool {
        let speed = car.motion.speed_mps;
        let s = car.station_m;
        let time = |end: f64, accel: f64| {
            ((speed * speed + 2. * accel * (end - s)).sqrt() - speed) / accel
        };
        // Estimate the earliest arrival at the shared lane at 11 m/s².
        // Use 7.5 m/s² for a slower departure or the longer trial time.
        let entry = time(plan.overlap_m, 11.);
        let end = time(join, 7.5).max(time(plan.yield_m, 7.5) + plan.duration_s);
        let pole = self.course.pole_m + self.course.lap_m;
        let window = MergeWindow {
            entry,
            end,
            overlap: plan.overlap_m,
            join,
            speed: plan.speed_mps,
        };
        for (other, run) in self.cars.iter().zip(&self.runs) {
            if run.exit.is_some() {
                continue;
            }
            let at = join + 16. - (join + 16. - other.station_m).rem_euclid(self.course.lap_m);
            let v = other.motion.speed_mps;
            if plan.overlap_m - at > end * (v + 5. * end) + 80. {
                continue;
            }
            if window.conflict(at, v, |station| self.line.speed_at(pole + station)) {
                return true;
            }
        }
        false
    }

    // External cars can use either side of the road. Reserve the first
    // approach separately. A car on the circuit follows road stations.
    fn parallel_traffic(
        &self,
        car: &AssignedCar,
        traffic: &[Body],
        zone: lane::Approach,
        duration: f64,
    ) -> bool {
        let speed = car.motion.speed_mps;
        let travel = |d: f64, a: f64| ((speed * speed + 2. * a * d).sqrt() - speed) / a;
        let d = zone.hold - car.station_m;
        let early = travel(d, 12.);
        let late = travel(zone.end - car.station_m, 6.).max(travel(d, 6.) + duration);
        let base = self.course.pole_m + self.course.lap_m;
        let end = base + zone.last + 16.;
        traffic.iter().any(|other| {
            let [vx, vz] = other.velocity;
            let reach = late * (vx.hypot(vz) + late);
            let start = (base + zone.first - 16. - reach).max(end - self.course.lap_m);
            let position = State {
                x_m: other.center[0],
                y_m: other.center[1],
                ..Default::default()
            };
            let (at, offset) = project_near(
                self.line.path(),
                position,
                (start + end) / 2.,
                (end - start) / 2.,
            );
            if offset > super::WIDTH + 1e-6 {
                return false;
            }
            let (sin, cos) = self.line.heading(at).sin_cos();
            let along = vx * cos + vz * sin;
            along > 0.
                && at + early * along <= end
                && at + late * (along + late) >= base + zone.first - 16.
        })
    }

    fn traffic_at_exit(
        &self,
        car: &AssignedCar,
        traffic: impl Iterator<Item = Body>,
        overlap_m: f64,
        join: f64,
        plan: Option<layout::Merge>,
    ) -> bool {
        const GAP_M: f64 = 16.;
        let s = car.station_m;
        let speed = car.motion.speed_mps;
        // Estimate travel time at 6 m/s² to each end of the merge.
        let travel = |d: f64| ((speed * speed + 12. * d).sqrt() - speed) / 6.;
        let entry = overlap_m.max(s);
        let entry_time = travel(entry - s);
        let join_time = travel(join - s);
        // A car that starts on the inside of a bend can reach the
        // common lane early. Allow 12 m/s² for this part of the check.
        let earliest = |d: f64| ((speed * speed + 24. * d).sqrt() - speed) / 12.;
        let (first_time, last_time) = if plan.is_some() {
            (earliest(entry - s), earliest(join - s))
        } else {
            (entry_time, join_time)
        };
        // A turn can limit the speed even with the throttle open. Use
        // the longer estimate if the test car needed more time.
        let latest = plan.map_or(join_time, |plan| {
            join_time.max(travel((plan.yield_m - s).max(0.)) + plan.duration_s)
        });
        // A faster car needs space to slow after the merge. Allow a
        // relative deceleration of 10 m/s² when it catches up.
        let braking_gap =
            |v: f64| GAP_M + plan.map_or(0., |p| (v - p.speed_mps).max(0.).powi(2) / 20.);
        let pole = self.course.pole_m + self.course.lap_m;
        for other in traffic {
            let [vx, vz] = other.velocity;
            let approach = vx.hypot(vz);
            if approach == 0. {
                continue;
            }
            // Search the approach only. Include the previous lap and
            // allow the other driver to accelerate at up to 2 m/s².
            let reach = latest * (approach + latest);
            let end = pole + join + GAP_M;
            // Search far enough for the braking check too. The speed
            // along the circuit cannot exceed the observed speed.
            let from = (entry - GAP_M).min(join - braking_gap(approach));
            let start = (pole + from - reach).max(end - self.course.lap_m);
            let position = State {
                x_m: other.center[0],
                y_m: other.center[1],
                ..State::default()
            };
            let (at, offset) = project_near(
                self.line.path(),
                position,
                (start + end) / 2.,
                (end - start) / 2.,
            );
            if offset > super::WIDTH + 1e-6 {
                continue;
            }
            let (sin, cos) = self.line.heading(at).sin_cos();
            let along = vx * cos + vz * sin;
            // At constant approach speed the minimum lead is at one
            // endpoint. At 2 m/s² the maximum lead occurs when the two
            // speeds match or at the nearest endpoint.
            let first = at - pole + first_time * along - entry;
            let last = at - pole + last_time * along - join;
            let closing = along - speed;
            let t = (closing / 4.).clamp(entry_time, join_time);
            let lead = at - pole - s + t * (closing - 2. * t);
            let catch = plan.is_some()
                && at - pole + latest * (along + latest) - join >= -braking_gap(along);
            if along > 0. && first.min(last) <= GAP_M && (lead >= -GAP_M || catch) {
                return true;
            }
        }
        false
    }

    /// Take one step at 400 Hz. Withdrawing release permission holds
    /// cars that have not moved. A failed step stops this session.
    pub fn step(&mut self, release: bool) -> Result<&[AssignedCar], String> {
        self.step_with_traffic(release, &[])
    }

    /// Supply other drivers' positions and velocities in world coordinates
    /// for this tick only. Only assigned cars enter the contact solver.
    /// An invalid observation changes nothing.
    pub fn step_with_traffic(
        &mut self,
        release: bool,
        traffic: &[Body],
    ) -> Result<&[AssignedCar], String> {
        self.check_active()?;
        crate::traffic::validate_observations(traffic)?;
        self.stopped = true;
        if self.tick() >= u64::MAX / 1000 {
            return Err("pit tick exceeds the clock limit".into());
        }
        let mut road = crate::field::RoadSamples::default();
        let mut limits = [f64::INFINITY; MAX_CARS];
        for (i, car) in self.cars.iter().enumerate() {
            road.grades[i] = car.grade;
            road.heights_m[i] = car.elevation_m;
            if let Some(exit) = &self.runs[i].exit {
                limits[i] = self.exit_limit(i, exit, traffic);
            }
        }
        if self.field.advance(release, true, &road, &limits, traffic)? != 0 {
            return Err(format!(
                "contact during the pit session at tick {}",
                self.tick()
            ));
        }
        self.next.clear();
        for (i, run) in self.runs.iter_mut().enumerate() {
            let motion = self.field.samples()[i];
            let progress = self.field.station_after(i);
            let station_m = if let Some(exit) = &run.exit {
                let s = exit.station(progress);
                let join = self
                    .course
                    .pits
                    .as_ref()
                    .map_or(f64::from(JOIN_M), |p| p.join_m);
                if s >= join {
                    // One step can cross both the handover and the timing
                    // line. Retain the previous pose only for a line ahead.
                    if join < self.course.start_m {
                        let previous = &self.cars[i].motion;
                        if self.course.road.grid_surface(previous)? == Surface::Road {
                            run.clock.observe(previous, Surface::Road)?;
                        }
                    }
                    let driver = Driver::rolling_from_grid(
                        &self.line,
                        self.course.pole_m + s,
                        &self.field.cars()[i],
                    )?;
                    *self.field.driver_mut(i) = driver;
                    run.exit = None;
                }
                s
            } else {
                let local = progress - self.course.pole_m;
                let s = local + run.shifts as f64 * self.course.lap_m;
                if local >= 2. * self.course.lap_m {
                    self.field
                        .driver_mut(i)
                        .repeat_lane(&self.line, progress - self.course.lap_m);
                    run.shifts += 1;
                }
                s
            };
            let lap = if run.exit.is_none() {
                let surface = self.course.road.grid_surface(&motion)?;
                if surface != Surface::Road {
                    return Err(format!(
                        "wheel outside the circuit in slot {} at tick {}",
                        motion.slot, motion.tick
                    ));
                }
                run.clock.observe(&motion, surface)?
            } else {
                None
            };
            let (elevation_m, grade) = match &run.exit {
                Some(exit) => exit.profile(self.course, station_m),
                None => self.course.profile_at(station_m),
            };
            self.next.push(AssignedCar {
                motion,
                velocity_mps: self.field.cars()[i].body().velocity,
                wheel_factors: self.field.cars()[i].wheel_factors(),
                rear_transfer: self.field.cars()[i].rear_transfer(),
                state: self.field.cars()[i].state(),
                controls: self.field.command(i),
                station_m,
                elevation_m,
                grade,
                crossing: run.clock.crossing(),
                lap,
                best: run.clock.best(),
                completed: run.clock.completed(),
            });
        }
        std::mem::swap(&mut self.cars, &mut self.next);
        self.stopped = false;
        Ok(&self.cars)
    }
}

struct MergeWindow {
    entry: f64,
    end: f64,
    overlap: f64,
    join: f64,
    speed: f64,
}

impl MergeWindow {
    fn conflict(&self, at: f64, v: f64, limit: impl Fn(f64) -> f64) -> bool {
        // A car can gain more than 5 m/s each second after a bend.
        // Keep the slower estimate too. Only release the exit for a
        // passing car if both estimates put it clear at entry.
        let mut passed = None;
        for accel in [3., 6.] {
            let (mut s, mut speed, mut t) = (at, v, 0.);
            for (first, until) in [(true, self.entry), (false, self.end)] {
                while t < until {
                    let dt = (until - t).min(0.2);
                    let target = limit(s + speed * dt);
                    let next = (speed + accel * dt).min(target).max(speed - 10. * dt);
                    s += (speed + next) * 0.5 * dt;
                    t += dt;
                    speed = next;
                }
                if first {
                    let ahead = s > self.overlap + 16.;
                    if passed
                        .replace(ahead)
                        .is_some_and(|previous| previous != ahead)
                    {
                        return true;
                    }
                    if ahead {
                        break;
                    }
                }
                let gap = 16. + (speed - self.speed).max(0.).powi(2) / 20.;
                if s >= self.join - gap || (first && s >= self.overlap - 16.) {
                    return true;
                }
            }
        }
        false
    }
}

#[cfg(test)]
mod merge_tests {
    use super::MergeWindow;

    #[test]
    fn check_both_approach_speeds_before_leaving_the_pits() {
        let window = MergeWindow {
            entry: 3.,
            end: 4.,
            overlap: 100.,
            join: 140.,
            speed: 30.,
        };
        // At entry, the two estimates are 73.5 m and 87 m.
        assert!(window.conflict(0., 20., |_| 60.));
        // Only the slower estimate puts the car in the merge zone.
        assert!(window.conflict(30., 20., |_| 60.));
        // Both estimates put the car ahead or safely behind.
        assert!(!window.conflict(50., 20., |_| 60.));
        assert!(!window.conflict(-60., 20., |_| 60.));
        // A slow bend stops the approaching car from closing the gap.
        assert!(!window.conflict(0., 20., |_| 20.));
    }

    #[test]
    fn yield_when_the_two_estimates_straddle_the_exit() {
        let window = MergeWindow {
            entry: 5.,
            end: 5.5,
            overlap: 100.,
            join: 140.,
            speed: 30.,
        };
        // At entry the estimates are 82.5 m and 120 m. Both are
        // outside the 16 m margin. A car between them can hit the exit.
        assert!(window.conflict(-55., 20., |_| 60.));
    }
}
