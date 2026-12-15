//! Practice and qualifying use a local row of pit boxes on the right.
//! The caller assigns the box. Only the controller changes at the join.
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
struct Exit {
    first: i32,
    distance: Vec<f64>,
}

impl Exit {
    fn build(line: &CircuitLine, course: &ClosedCourse, slot: u8) -> Result<(Self, Route), String> {
        let first = -22 - (i32::from(slot) - 1) * BOX_PITCH_M;
        let mut points: Vec<[f64; 2]> = Vec::new();
        let mut distance = Vec::new();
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
            distance.push(length);
        }
        // Keep the limiter active until the rear axle has cleared zero.
        let route = Route::new(&points, 18., distance[(LIMIT_END_M - first) as usize])?;
        Ok((Self { first, distance }, route))
    }

    fn station(&self, progress: f64) -> f64 {
        let i = self
            .distance
            .partition_point(|&d| d <= progress)
            .clamp(1, self.distance.len() - 1);
        let start = self.distance[i - 1];
        f64::from(self.first) + (i - 1) as f64 + (progress - start) / (self.distance[i] - start)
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
        if run.exit.is_some() && self.cars[index].station_m < f64::from(LIMIT_END_M) {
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
        let (exit, route) = Exit::build(&self.line, self.course, slot)?;
        let station_m = f64::from(exit.first);
        let (elevation_m, grade) = self.course.profile_at(station_m);
        let index = self.cars.len();
        self.field.append(Assignment {
            slot,
            route,
            stalled: false,
        })?;
        self.cars.push(AssignedCar {
            motion: *self.field.current(index),
            velocity_mps: self.field.cars()[index].body().velocity,
            state: self.field.cars()[index].state(),
            controls: self.field.command(index),
            station_m,
            elevation_m,
            grade,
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

    // Check for a car approaching from behind before the two paths
    // overlap. The usual following check can see the other car only
    // after it reaches the exit path. At that point it is too late.
    fn exit_limit(&self, car: &AssignedCar, traffic: &[Body]) -> f64 {
        let s = car.station_m;
        if !(0.0..74.0).contains(&s) {
            return f64::INFINITY;
        }
        if !traffic.is_empty() && self.traffic_at_exit(car, traffic) {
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

    fn traffic_at_exit(&self, car: &AssignedCar, traffic: &[Body]) -> bool {
        const GAP_M: f64 = 16.;
        let s = car.station_m;
        let speed = car.motion.speed_mps;
        // Estimate travel time at 6 m/s² to each end of the merge.
        let travel = |d: f64| ((speed * speed + 12. * d).sqrt() - speed) / 6.;
        let entry = YIELD_M.max(s);
        let join = f64::from(JOIN_M);
        let entry_time = travel(entry - s);
        let join_time = travel(join - s);
        let pole = self.course.pole_m + self.course.lap_m;
        for other in traffic {
            let [vx, vz] = other.velocity;
            let approach = vx.hypot(vz);
            if approach == 0. {
                continue;
            }
            // Search the approach only. Include the previous lap and
            // allow the other driver to accelerate at up to 2 m/s².
            let reach = join_time * (approach + join_time);
            let end = pole + join + GAP_M;
            let start = (pole + entry - GAP_M - reach).max(end - self.course.lap_m);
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
            let first = at - pole + entry_time * along - entry;
            let last = at - pole + join_time * along - join;
            let closing = along - speed;
            let t = (closing / 4.).clamp(entry_time, join_time);
            let lead = at - pole - s + t * (closing - 2. * t);
            if along > 0. && first.min(last) <= GAP_M && lead >= -GAP_M {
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
        let mut grades = [0.; MAX_CARS];
        let mut limits = [f64::INFINITY; MAX_CARS];
        for (i, car) in self.cars.iter().enumerate() {
            grades[i] = car.grade;
            if self.runs[i].exit.is_some() {
                limits[i] = self.exit_limit(car, traffic);
            }
        }
        if self
            .field
            .advance(release, true, &grades, &limits, traffic)?
            != 0
        {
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
                if s >= f64::from(JOIN_M) {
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
            let (elevation_m, grade) = self.course.profile_at(station_m);
            self.next.push(AssignedCar {
                motion,
                velocity_mps: self.field.cars()[i].body().velocity,
                state: self.field.cars()[i].state(),
                controls: self.field.command(i),
                station_m,
                elevation_m,
                grade,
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
