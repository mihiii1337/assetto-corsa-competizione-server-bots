//! Drive only the assigned slots. The caller supplies the phase at 400 Hz.
use super::{ClosedCourse, APPROACH_M};
use crate::{
    contact::Body,
    dynamics::{Controls, State},
    motion::Sample,
    road::Surface,
    rolling::{PassingField, Phase, TrafficStep},
    timing::{Crossing, Lap, LapClock},
};

/// One car at the end of the last complete step, or on the initial grid.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AssignedCar {
    pub motion: Sample,
    pub state: State,
    /// Velocity of the centre of gravity along the world X and Y axes.
    pub velocity_mps: [f64; 2],
    /// Speed of each axle relative to free rolling, front then rear.
    pub wheel_factors: [f64; 2],
    /// Scale for the rear wheel speed difference under power.
    pub rear_transfer: f64,
    /// Inputs for this step. All inputs are zero on the initial grid.
    pub controls: Controls,
    /// Distance from the full formation signal along the centre line.
    /// Includes previous laps. The short grid can start at another station.
    pub station_m: f64,
    /// Estimated height above the green signal in metres.
    pub elevation_m: f64,
    /// Rise per horizontal metre. Positive is uphill.
    pub grade: f64,
    /// A start or sector crossing only on the tick that records it.
    pub crossing: Option<Crossing>,
    /// A complete lap only on the tick that ends it.
    pub lap: Option<Lap>,
    pub best: Option<Lap>,
    pub completed: u64,
}

impl AssignedCar {
    /// Include the vertical velocity from forward motion on the road grade.
    pub fn road_speed_mps(&self) -> f64 {
        super::road_speed_mps(self.velocity_mps, self.motion.yaw_rad, self.grade)
    }
}

/// A set of drivers on a repeating circuit. Formation and racing
/// use the same vehicles and routes. Only sectors after green can count.
pub struct AssignedField<'a> {
    course: &'a ClosedCourse,
    field: PassingField<'a>,
    short_m: Option<f64>,
    front: usize,
    row_m: f64,
    clocks: Vec<LapClock>,
    cars: Vec<AssignedCar>,
    next: Vec<AssignedCar>,
    green: bool,
    formation_timing: bool,
    stopped: bool,
}

impl<'a> AssignedField<'a> {
    /// Place one car in each specified slot at rest. Supply 1 to 24 unique
    /// slots in 1..=24. Vacant rows and columns stay empty.
    pub fn new(course: &'a ClosedCourse, slots: &[u8]) -> Result<Self, String> {
        Self::new_at(course, slots, 0)
    }

    /// Place a fresh grid at this tick on the caller's 400 Hz clock.
    /// As in the lap clock, the last supported tick is u64::MAX / 1000.
    pub fn new_at(course: &'a ClosedCourse, slots: &[u8], tick: u64) -> Result<Self, String> {
        Self::place(course, slots, tick, None)
    }

    /// Place the front row this many metres before the green signal.
    /// Use the actual approach to the signal, including bends and grades.
    pub fn short_at(
        course: &'a ClosedCourse,
        slots: &[u8],
        tick: u64,
        distance_m: f64,
    ) -> Result<Self, String> {
        if !(distance_m > 0. && distance_m < course.length_m()) {
            return Err("Use a positive formationM less than one lap.".into());
        }
        Self::place(course, slots, tick, Some(distance_m))
    }

    fn place(
        course: &'a ClosedCourse,
        slots: &[u8],
        tick: u64,
        short_m: Option<f64>,
    ) -> Result<Self, String> {
        // Keep the timing lines and the repeat point fixed. For a short
        // start, use the signal on the second copy of the circuit.
        let mut field = match short_m {
            Some(m) => course.place_field(
                slots,
                &[],
                course.pole_m + course.length_m() + course.short_signal_m() - m,
                course.short_grid,
            )?,
            None => course.passing_field(slots)?,
        };
        field.set_grid_tick(tick)?;
        // Anchor the approach to one assigned row. A car on the outside
        // can be a few centimetres ahead of its partner on a bend.
        let (front, &slot) = slots
            .iter()
            .enumerate()
            .min_by_key(|(_, slot)| *slot)
            .ok_or("expected at least one slot")?;
        let mut assigned = Self {
            course,
            field,
            short_m,
            front,
            row_m: if short_m.is_some() {
                course.short_grid.offset(usize::from(slot - 1))
            } else {
                f64::from((slot - 1) / 2) * crate::formation::ROW_M
            },
            clocks: slots
                .iter()
                .map(|&slot| LapClock::new(slot, course.gates))
                .collect::<Result<_, _>>()?,
            cars: Vec::with_capacity(slots.len()),
            next: Vec::with_capacity(slots.len()),
            green: false,
            formation_timing: false,
            stopped: false,
        };
        assigned.publish(Phase::Hold)?;
        Ok(assigned)
    }

    /// Set the server car IDs in order from the first slot to the last slot.
    pub fn follow_grid_order(&mut self, order: &[Option<u16>]) {
        if self.short_m.is_some() && !self.green {
            self.field.follow_grid_order(self.front, order);
        }
    }

    /// Supply the server ID immediately before the first local slot.
    /// Only a short formation with a staggered grid uses this ID.
    pub fn follow_grid_car(&mut self, id: Option<u16>) {
        if self.short_m.is_some() && !self.green {
            self.field.follow_grid_car(self.front, id);
        }
    }

    /// Enable the server start rule on a fresh grid. Keep a start line
    /// crossing before green only if the first sector ends at or after green.
    pub fn enable_formation_timing(&mut self) -> Result<(), String> {
        if !self.green && !self.formation_timing {
            for (clock, car) in self.clocks.iter_mut().zip(&self.cars) {
                clock.observe_formation(&car.motion)?;
            }
            self.formation_timing = true;
        }
        Ok(())
    }

    /// Call before the first green step. A first sector on the last
    /// formation step counts only if the car crossed at or after green.
    pub fn take_formation_sectors(&mut self, green_ms: u64) -> Vec<Crossing> {
        if self.green || !self.formation_timing {
            return Vec::new();
        }
        self.clocks
            .iter_mut()
            .filter_map(|clock| clock.take_formation_sector(Some(green_ms)))
            .collect()
    }

    /// Supply the measured starts after the check of the last formation step.
    pub fn formation_starts(&self) -> impl Iterator<Item = (u8, u64)> + '_ {
        self.cars
            .iter()
            .zip(&self.clocks)
            .filter_map(|(car, clock)| {
                if self.green {
                    return None;
                }
                Some((car.motion.slot, clock.start_ms()?))
            })
    }

    /// Identify the other cars on a partial grid. Adjust the pace for
    /// a scheduled full formation lap only. The caller sets the phase.
    pub fn schedule_formation(&mut self, release_tick: u64, green_tick: u64) {
        let deadline = self.pace_deadline(release_tick, green_tick);
        if self.short_m.is_some() || deadline.is_some() {
            self.field
                .track_formation(self.short_m, self.course.short_signal_m(), deadline);
        } else {
            self.field.clear_formation();
        }
    }

    /// Call once on a fresh grid if the green time is unknown. Identify
    /// the other cars at release and follow the usual formation pace.
    pub fn await_green(&mut self) {
        self.field
            .track_formation(self.short_m, self.course.short_signal_m(), None);
    }

    /// Update the pace after `await_green`. Keep the other cars' original
    /// slots and speed measurements. The caller still sets the phase.
    pub fn confirm_green(&mut self, release_tick: u64, green_tick: u64) {
        // The driver did not know the green time on the previous step.
        // Keep a measured start, but do not replay a completed sector.
        if self.formation_timing && !self.green {
            for clock in &mut self.clocks {
                clock.take_formation_sector(None);
            }
        }
        self.field
            .update_green(self.pace_deadline(release_tick, green_tick));
    }

    fn pace_deadline(&self, release_tick: u64, green_tick: u64) -> Option<u64> {
        let max_distance = green_tick.saturating_sub(release_tick) as f64
            / f64::from(crate::dynamics::HZ)
            * (crate::formation::TARGET_KMH / 3.6);
        let lap = self.course.length_m();
        (self.short_m.is_none() && (lap..2. * lap).contains(&max_distance)).then_some(green_tick)
    }

    /// The initial grid or the last complete step, in the supplied order.
    pub fn cars(&self) -> &[AssignedCar] {
        &self.cars
    }

    pub fn tick(&self) -> u64 {
        self.cars[0].motion.tick
    }

    /// Retire a driver after green. Keep the original slots, wheel states
    /// and lap clocks of all other drivers. At least one car must remain.
    pub fn retire(&mut self, slot: u8) -> Result<(), String> {
        if !self.green || self.stopped || self.cars.len() <= 1 {
            return Err("Retire a car only in a running race with another car.".into());
        }
        let i = self
            .cars
            .iter()
            .position(|c| c.motion.slot == slot)
            .ok_or("Unknown race slot.")?;
        self.field.retire(i)?;
        self.clocks.remove(i);
        self.cars.remove(i);
        self.next.clear();
        // The front row reference is only used before green. The
        // field cannot return to formation after a retirement.
        Ok(())
    }

    /// Start in hold. Advance to formation, then to green. A phase can
    /// repeat. An invalid transition changes nothing. A simulation or
    /// timing error stops the field and preserves the last complete step.
    pub fn step(&mut self, phase: Phase) -> Result<&[AssignedCar], String> {
        self.step_with_traffic(phase, &[])
    }

    /// Include other drivers' positions and velocities in world coordinates
    /// for this step only. Supply no assigned cars. An invalid observation
    /// changes nothing. Only assigned cars enter the contact solver.
    pub fn step_with_traffic(
        &mut self,
        phase: Phase,
        traffic: &[Body],
    ) -> Result<&[AssignedCar], String> {
        self.advance(phase, traffic, &[], TrafficStep::Measured(&[]))
    }

    /// Supply fresh measurements and one stable race number per body.
    /// This lets a driver follow a rival across snapshots during a pass.
    /// Anonymous traffic still affects braking and lane clearance.
    pub fn step_with_numbered_traffic(
        &mut self,
        phase: Phase,
        traffic: &[Body],
        numbers: &[u16],
    ) -> Result<&[AssignedCar], String> {
        self.step_with_turn_estimates(phase, traffic, numbers, &[])
    }

    /// Supply a turn estimate in rad/s for each new measurement during
    /// formation. Use zero for an unknown rate or an empty slice for
    /// no estimates. Only the shared pace can use these estimates.
    /// The driver at risk still brakes from the measured motion.
    pub fn step_with_turn_estimates(
        &mut self,
        phase: Phase,
        traffic: &[Body],
        numbers: &[u16],
        rates: &[f64],
    ) -> Result<&[AssignedCar], String> {
        self.step_with_relay_turns(phase, traffic, numbers, rates, &[])
    }

    /// Keep the group pace estimates separate from lane entry estimates.
    /// Only the first step can use the estimate to open a rear gap.
    /// The brake check can keep the angle from measurement to arrival
    /// for the projected steps of the same report.
    /// Supply one server ID and estimate per car. Use a zero rate if
    /// there is no estimate. An empty slice selects direct measurements.
    pub fn step_with_relay_turns(
        &mut self,
        phase: Phase,
        traffic: &[Body],
        numbers: &[u16],
        rates: &[f64],
        turns: &[crate::rolling::EntryTurn],
    ) -> Result<&[AssignedCar], String> {
        if !rates.is_empty()
            && (rates.len() != traffic.len()
                || phase != Phase::Formation
                || rates.iter().any(|rate| !(-1.0..=1.0).contains(rate)))
        {
            return Err("Supply one rate from -1 to 1 rad/s per car during formation.".into());
        }
        if turns.is_empty() {
            return self.step_numbered(phase, traffic, numbers, TrafficStep::Measured(rates));
        }
        if phase != Phase::Formation
            || turns.len() != traffic.len()
            || turns
                .iter()
                .any(|t| !(-1.0..=1.0).contains(&t.rate_rps) || !(0.0..=0.1).contains(&t.age_s))
        {
            return Err("Check the number, rate and age of the formation turn estimates.".into());
        }
        self.step_numbered(phase, traffic, numbers, TrafficStep::Relay(rates, turns))
    }

    /// Supply projected poses between two numbered traffic reports.
    /// Use the original race numbers. A projection is not a new speed
    /// measurement. Supply a fresh report at least every 100 ms.
    pub fn step_with_projected_traffic(
        &mut self,
        phase: Phase,
        traffic: &[Body],
        numbers: &[u16],
    ) -> Result<&[AssignedCar], String> {
        self.step_numbered(phase, traffic, numbers, TrafficStep::Projected)
    }

    /// Step after green with a height and a source clock for each other car.
    /// Positions refer to the start of the step. Heights and ages refer to the end.
    pub fn step_with_race_reports(
        &mut self,
        traffic: &[Body],
        numbers: &[u16],
        reports: &[crate::field::RemoteReport],
    ) -> Result<&[AssignedCar], String> {
        if reports.len() != traffic.len()
            || reports.len() > crate::field::MAX_CARS
            || reports
                .iter()
                .enumerate()
                .any(|(i, r)| reports[..i].iter().any(|p| p.id == r.id))
        {
            return Err("Supply one different source ID for each observed car.".into());
        }
        self.step_numbered(Phase::Green, traffic, numbers, TrafficStep::Racing(reports))
    }

    fn step_numbered(
        &mut self,
        phase: Phase,
        traffic: &[Body],
        numbers: &[u16],
        step: TrafficStep<'_>,
    ) -> Result<&[AssignedCar], String> {
        if numbers.len() != traffic.len()
            || numbers.len() > crate::field::MAX_CARS
            || numbers
                .iter()
                .enumerate()
                .any(|(i, n)| !(1..=999).contains(n) || numbers[..i].contains(n))
        {
            return Err("Supply one unique number from 1 to 999 for each observed car.".into());
        }
        self.advance(phase, traffic, numbers, step)
    }

    fn advance(
        &mut self,
        phase: Phase,
        traffic: &[Body],
        numbers: &[u16],
        step: TrafficStep<'_>,
    ) -> Result<&[AssignedCar], String> {
        if self.stopped {
            return Err("the assigned field has stopped".into());
        }
        crate::traffic::validate_observations(traffic)?;
        // PassingField checks the transition before it moves any car.
        // It stops on a physics error and allows a retry on a phase error.
        self.field.step_numbered(phase, traffic, numbers, step)?;
        self.stopped = true;
        self.publish(phase)?;
        self.stopped = false;
        let signal_m = if self.short_m.is_some() {
            self.course.short_signal_m()
        } else {
            self.course.length_m()
        };
        if phase == Phase::Formation
            && self.cars[self.front].station_m + self.row_m >= signal_m - APPROACH_M
        {
            if self.short_m.is_some() {
                self.field
                    .approach_short_signal(signal_m - self.cars[self.front].station_m - self.row_m);
            } else {
                self.field.approach_signal();
            }
        }
        Ok(&self.cars)
    }

    fn publish(&mut self, phase: Phase) -> Result<(), String> {
        if self.field.samples()[0].tick > u64::MAX / 1000 {
            return Err("assigned tick exceeds the clock limit".into());
        }
        self.next.clear();
        let origin_m = if self.short_m.is_some() {
            self.course.pole_m + self.course.length_m()
        } else {
            self.course.pole_m
        };
        for (i, clock) in self.clocks.iter_mut().enumerate() {
            let motion = self.field.samples()[i];
            let lap = if phase == Phase::Green {
                // Preserve the four-wheel surface check during recovery.
                // A local preview needs a baseline for the first step.
                // A server grid already has the preceding sample.
                if !self.green && !self.formation_timing {
                    clock.observe(&self.cars[i].motion, Surface::Road)?;
                } else if !self.green {
                    // Discard a sector if the caller did not confirm green.
                    clock.take_formation_sector(None);
                }
                clock.observe(&motion, self.field.surface(i))?
            } else {
                if self.formation_timing {
                    clock.observe_formation(&motion)?;
                }
                None
            };
            let station_m = self.field.station(i) - origin_m;
            let (elevation_m, grade) = self.course.profile_at(station_m);
            self.next.push(AssignedCar {
                motion,
                state: self.field.state(i),
                velocity_mps: self.field.velocity_mps(i),
                wheel_factors: self.field.wheel_factors(i),
                rear_transfer: self.field.rear_transfer(i),
                controls: self.field.commands()[i],
                station_m,
                elevation_m,
                grade,
                crossing: if phase == Phase::Green {
                    clock.crossing()
                } else {
                    None
                },
                lap,
                best: clock.best(),
                completed: clock.completed(),
            });
        }
        std::mem::swap(&mut self.cars, &mut self.next);
        self.green = phase == Phase::Green;
        Ok(())
    }
}

#[cfg(test)]
mod impact;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamics::HZ;

    fn oval() -> ClosedCourse {
        ClosedCourse::new(&crate::race::outline(), [100., 600., 1100.]).unwrap()
    }

    #[test]
    fn keep_the_surviving_driver_on_the_same_clock_after_retirement() {
        let course = oval();
        let mut field = AssignedField::new(&course, &[1, 24]).unwrap();
        assert!(field.retire(1).is_err());
        field.step(Phase::Formation).unwrap();
        assert!(field.retire(1).is_err());
        field.step(Phase::Green).unwrap();
        assert!(field.retire(3).is_err());
        for _ in 0..180 * HZ {
            let car = field.step(Phase::Green).unwrap()[1];
            if car.completed == 1 && car.crossing.is_some() && car.lap.is_none() {
                field.retire(1).unwrap();
                assert_eq!(field.cars(), &[car]);
                assert!(field.retire(24).is_err());
                let best = car.best.unwrap();
                for _ in 0..90 * HZ {
                    let next = field.step(Phase::Green).unwrap()[0];
                    if let Some(lap) = next.lap {
                        assert_eq!(lap.slot, 24);
                        assert_eq!(next.completed, 2);
                        assert!(next.best.unwrap().elapsed_ms() <= best.elapsed_ms());
                        return;
                    }
                }
                panic!("The remaining car did not complete the next lap.");
            }
        }
        panic!("No crossing after the first lap.");
    }

    #[test]
    fn short_grid_moves_with_the_signal_and_preserves_the_course_origin() {
        for value in [-1., 1., f64::NAN, f64::INFINITY] {
            assert!(oval().with_short_green(value).is_err());
        }
        for fraction in [0., 0.02, 0.5, 0.98] {
            let course = oval().with_short_green(fraction).unwrap();
            let len = course.length_m();
            assert_eq!(course.finish_m(), 100.);
            let full = AssignedField::new(&course, &[1, 24]).unwrap();
            let short = AssignedField::short_at(&course, &[1, 24], 0, 150.).unwrap();
            let line = crate::driver::CircuitLine::new(course.outline()).unwrap();
            for (i, row) in [0., 99.].into_iter().enumerate() {
                assert!((full.cars()[i].station_m + row).abs() < 0.01);
                let car = short.cars()[i];
                let expected = (100. + fraction * len).rem_euclid(len) - 150. - row;
                assert!((car.station_m - expected).abs() < 0.01);
                let [x, z] = line.point(expected.rem_euclid(len));
                let [u, v] = car.motion.center;
                assert!(((x - u).hypot(z - v) - 1.75).abs() < 0.02);
            }
        }
    }

    #[test]
    fn both_columns_reach_the_short_signal_on_a_bend_below_the_cap() {
        let mut points: Vec<_> = (0..2400)
            .map(|i| {
                let angle = std::f64::consts::TAU * f64::from(i) / 2400.;
                [380. * angle.cos(), 380. * angle.sin()]
            })
            .collect();
        points.push(points[0]);
        let course = ClosedCourse::new(&points, [100., 800., 1600.])
            .unwrap()
            .with_short_green(0.25)
            .unwrap();
        let slots: Vec<_> = (1..=24).collect();
        let mut field = AssignedField::short_at(&course, &slots, 0, 150.).unwrap();
        field.schedule_formation(0, 3506);
        for _ in 0..3506 {
            let cars = field.step(Phase::Formation).unwrap();
            assert!(cars.iter().all(|c| c.motion.speed_mps * 3.6 <= 70.));
        }
        for car in field.cars() {
            assert!(car.motion.speed_mps * 3.6 >= 69.8, "{car:?}");
            let row_m = 9. * f64::from((car.motion.slot - 1) / 2);
            assert!((car.station_m + row_m - course.short_signal_m()).abs() < 2.);
        }
    }

    #[test]
    fn staggered_short_grid_keeps_vacancies_and_waits_for_the_server() {
        let course = oval()
            .with_short_green(0.)
            .unwrap()
            .with_staggered_short_grid();
        let mut group = AssignedField::short_at(&course, &[24, 1, 4, 2], 0, 300.).unwrap();
        let mut single = AssignedField::short_at(&course, &[4], 0, 300.).unwrap();
        assert_eq!(group.cars()[2], single.cars()[0]);
        group.await_green();
        single.await_green();
        for i in 0..20 * HZ {
            if i == 18 * HZ {
                group.confirm_green(0, u64::from(20 * HZ));
            }
            for car in group.step(Phase::Formation).unwrap() {
                assert_eq!((car.crossing, car.completed), (None, 0));
                assert!(car.motion.speed_mps * 3.6 <= 70.);
            }
            single.step(Phase::Formation).unwrap();
        }
        assert!(group.cars()[1].station_m > course.finish_m());
        assert!(single.cars()[0].motion.speed_mps * 3.6 > 69.);
        for car in group.step(Phase::Green).unwrap() {
            assert_eq!((car.completed, car.best), (0, None));
        }
    }

    #[test]
    fn stay_behind_the_moving_front_car_of_a_staggered_row() {
        follow_front_group(0);
    }

    #[test]
    fn follow_the_staggered_row_when_the_first_report_arrives_after_launch() {
        follow_front_group(HZ * 4 / 5);
    }

    fn follow_front_group(first_report: u32) {
        let course = oval()
            .with_short_green(0.)
            .unwrap()
            .with_staggered_short_grid();
        let mut front = AssignedField::short_at(&course, &[1, 2, 3], 0, 300.).unwrap();
        let mut local = AssignedField::short_at(&course, &[4, 5, 6], 0, 300.).unwrap();
        front.await_green();
        local.await_green();
        // The other group accelerates more slowly. Supply its position
        // and velocity at four fifths of its usual rate.
        let mut traffic = [crate::dynamics::Vehicle::default().body(); 3];
        for tick in 0..10 * HZ {
            for (other, car) in traffic.iter_mut().zip(front.cars()) {
                other.center = car.motion.center;
                other.yaw = car.motion.yaw_rad;
                other.velocity = car.velocity_mps.map(|v| v * 0.8);
                other.yaw_rate = car.state.yaw_rate_rps * 0.8;
            }
            if tick < first_report {
                local.step(Phase::Formation).unwrap();
            } else {
                local
                    .step_with_numbered_traffic(Phase::Formation, &traffic, &[1, 2, 3])
                    .unwrap();
            }
            if tick % 5 != 0 {
                front.step(Phase::Formation).unwrap();
            }
            let follower = local.cars()[0];
            let gap = front.cars()[2].station_m - follower.station_m;
            assert!(gap > 0., "Slot 4 passed slot 3 at step {tick}, gap {gap}");
            assert!(follower.motion.speed_mps * 3.6 <= 70.);
        }
        assert!(local.cars()[0].motion.speed_mps * 3.6 > 50.);
    }

    #[test]
    fn follow_a_slow_start_in_the_other_lane_of_a_staggered_row() {
        let course = oval()
            .with_short_green(0.)
            .unwrap()
            .with_staggered_short_grid();
        let row = AssignedField::short_at(&course, &[3, 4], 0, 150.).unwrap();
        let mut local = AssignedField::short_at(&course, &[4], 0, 150.).unwrap();
        local.await_green();
        let mut front = crate::dynamics::Vehicle::default().body();
        front.center = row.cars()[0].motion.center;
        front.yaw = row.cars()[0].motion.yaw_rad;
        front.velocity = [0.3, 0.];
        let start = local.cars()[0].station_m;
        for tick in 0..12 * HZ {
            let cars = local
                .step_with_numbered_traffic(Phase::Formation, &[front], &[3])
                .unwrap();
            front.center[0] += 0.3 / f64::from(HZ);
            let gap = front.center[0] - cars[0].motion.center[0];
            assert!((1.0..5.0).contains(&gap), "Step {tick}, gap {gap}");
        }
        assert!(local.cars()[0].station_m > start + 2.);
    }

    #[test]
    fn follow_the_car_before_a_second_group_on_the_short_grid() {
        use crate::test_course::{point, LAP_M};
        let recording: Vec<_> = (-100..=(LAP_M * 5.).ceil() as i32 + 100)
            .map(|n| {
                let [x, z] = point((f64::from(n) / 5.).rem_euclid(LAP_M), 1.);
                [x, 100. - 0.08 * x, z]
            })
            .collect();
        let course = ClosedCourse::from_recording(&recording, 20.)
            .unwrap()
            .with_short_green(0.05)
            .unwrap()
            .with_staggered_short_grid();
        let mut field = AssignedField::short_at(&course, &[20, 1, 19, 2, 21, 3], 0, 150.).unwrap();
        assert!(field.cars().iter().all(|car| car.grade < -0.07));
        let pole = field.cars()[1].station_m;
        // Replace the car before the second group. The temporary
        // number in the motion report differs from the server ID.
        let mut order: Vec<_> = (101..=121).map(Some).collect();
        field.follow_grid_order(&order);
        order.swap(16, 17);
        field.follow_grid_order(&order);
        field.await_green();
        let mut other = crate::dynamics::Vehicle::default().body();
        let [x, y] = field.cars()[2].motion.center;
        other.center = [x - 1., y + 9.];
        other.yaw = field.cars()[2].motion.yaw_rad;
        let report = crate::rolling::EntryTurn {
            server_id: 117,
            ..Default::default()
        };
        for tick in 0..2 * HZ {
            if tick % 12 == 0 {
                field
                    .step_with_relay_turns(Phase::Formation, &[other], &[901], &[], &[report])
                    .unwrap();
            } else {
                field
                    .step_with_projected_traffic(Phase::Formation, &[other], &[901])
                    .unwrap();
            }
            for i in [0, 2, 4] {
                assert_eq!(field.cars()[i].controls.brake, 1.);
                assert_eq!(field.cars()[i].controls.throttle, 0.);
                assert!(
                    field.cars()[i].motion.speed_mps < 0.1,
                    "tick {tick}, index {i}"
                );
            }
        }
        assert!(field.cars()[1].station_m > pole + 4.);
        field.step(Phase::Green).unwrap();
        for i in [0, 2, 4] {
            assert!(field.cars()[i].controls.throttle > 0.);
        }
    }

    #[test]
    fn use_the_server_id_when_the_adjacent_grid_box_is_behind() {
        let course = oval()
            .with_short_green(0.)
            .unwrap()
            .with_staggered_short_grid();
        let mut field = AssignedField::short_at(&course, &[4], 0, 150.).unwrap();
        field.follow_grid_car(Some(1023));
        field.await_green();
        let mut other = crate::dynamics::Vehicle::default().body();
        let [x, y] = field.cars()[0].motion.center;
        other.center = [x - 1., y + 5.];
        other.yaw = field.cars()[0].motion.yaw_rad;
        let report = crate::rolling::EntryTurn {
            server_id: 1023,
            ..Default::default()
        };
        // Change the temporary number. Drop reports for 250 ms. The
        // front car is still at rest beside the first local car.
        for tick in 0..2 * HZ {
            let number = if tick < HZ { 901 } else { 902 };
            if (HZ..HZ + HZ / 4).contains(&tick) {
                field.step(Phase::Formation).unwrap();
            } else if tick % 12 == 0 {
                field
                    .step_with_relay_turns(Phase::Formation, &[other], &[number], &[], &[report])
                    .unwrap();
            } else {
                field
                    .step_with_projected_traffic(Phase::Formation, &[other], &[number])
                    .unwrap();
            }
            assert!(field.cars()[0].motion.speed_mps < 0.1);
        }
        // The green signal releases the limit immediately.
        field.step(Phase::Green).unwrap();
        assert!(field.cars()[0].controls.throttle > 0.);
    }

    #[test]
    fn release_a_clear_lane_after_a_lost_report_or_a_stall() {
        let course = oval()
            .with_short_green(0.)
            .unwrap()
            .with_staggered_short_grid();
        for lost in [true, false] {
            let mut field = AssignedField::short_at(&course, &[4], 0, 150.).unwrap();
            field.follow_grid_car(Some(1023));
            field.await_green();
            let mut other = crate::dynamics::Vehicle::default().body();
            let [x, y] = field.cars()[0].motion.center;
            other.center = [x - 1., y + 5.];
            other.yaw = field.cars()[0].motion.yaw_rad;
            let report = crate::rolling::EntryTurn {
                server_id: 1023,
                ..Default::default()
            };
            let wait = if lost { 3 * HZ } else { 15 * HZ };
            for tick in 0..wait + HZ {
                if lost && tick > 0 {
                    field.step(Phase::Formation).unwrap();
                } else {
                    field
                        .step_with_relay_turns(Phase::Formation, &[other], &[901], &[], &[report])
                        .unwrap();
                }
                if tick + 1 < wait {
                    assert!(field.cars()[0].motion.speed_mps < 0.1);
                }
            }
            assert!(field.cars()[0].motion.speed_mps > 1.);
        }
    }

    #[test]
    fn keep_the_original_control_for_full_and_paired_starts() {
        let paired = oval().with_short_green(0.).unwrap();
        let staggered = oval()
            .with_short_green(0.)
            .unwrap()
            .with_staggered_short_grid();
        for (course, distance) in [(&paired, Some(150.)), (&staggered, None)] {
            let mut field = AssignedField::place(course, &[4], 0, distance).unwrap();
            let mut reference = AssignedField::place(course, &[4], 0, distance).unwrap();
            field.follow_grid_car(Some(1023));
            field.await_green();
            reference.await_green();
            let mut other = crate::dynamics::Vehicle::default().body();
            let [x, y] = field.cars()[0].motion.center;
            other.center = [x - 1., y + 5.];
            other.yaw = field.cars()[0].motion.yaw_rad;
            let report = crate::rolling::EntryTurn {
                server_id: 1023,
                ..Default::default()
            };
            for _ in 0..HZ {
                for f in [&mut field, &mut reference] {
                    f.step_with_relay_turns(Phase::Formation, &[other], &[901], &[], &[report])
                        .unwrap();
                }
                assert_eq!(field.cars(), reference.cars());
            }
            assert!(field.cars()[0].motion.speed_mps > 1.);
        }
    }

    #[test]
    fn follow_a_moving_grid_car_across_different_formation_lines() {
        let course = oval()
            .with_short_green(0.)
            .unwrap()
            .with_staggered_short_grid();
        let mut field = AssignedField::short_at(&course, &[4], 0, 150.).unwrap();
        field.follow_grid_car(Some(1023));
        field.await_green();
        let mut other = crate::dynamics::Vehicle::default().body();
        let [x, y] = field.cars()[0].motion.center;
        other.center = [x - 1., y + 5.];
        other.yaw = field.cars()[0].motion.yaw_rad;
        let mut report = crate::rolling::EntryTurn {
            server_id: 1023,
            ..Default::default()
        };
        for tick in 0..13 * HZ {
            other.velocity = [8., 0.];
            other.center[0] += 8. / f64::from(HZ);
            if tick == 8 * HZ {
                // A new server ID uses the same temporary number.
                report.server_id = 1022;
            }
            // Reproduce a 2.49 s interval between two reports.
            if (4 * HZ + 1..4 * HZ + 249 * HZ / 100).contains(&tick) {
                field.step(Phase::Formation).unwrap();
            } else {
                field
                    .step_with_relay_turns(Phase::Formation, &[other], &[901], &[], &[report])
                    .unwrap();
            }
            let car = field.cars()[0];
            if (3 * HZ..8 * HZ).contains(&tick) {
                assert!(other.center[0] - car.motion.center[0] > 4.);
            }
            if tick == 8 * HZ {
                assert!((7.0..9.0).contains(&car.motion.speed_mps));
            }
        }
        assert!(field.cars()[0].motion.speed_mps > 12.);
    }

    #[test]
    fn a_late_green_time_keeps_the_other_rows_in_view() {
        let course = oval();
        for short in [false, true] {
            let mut field = if short {
                AssignedField::short_at(&course, &[4], 0, 150.).unwrap()
            } else {
                AssignedField::new(&course, &[4]).unwrap()
            };
            field.await_green();
            // Identify the leader in the opposite lane on the first step.
            let start = field.cars()[0].station_m;
            let mut leader = crate::dynamics::Vehicle::default().body();
            leader.center = [start + 9., 1.75];
            field
                .step_with_numbered_traffic(Phase::Formation, &[leader], &[76])
                .unwrap();
            for _ in 0..4 * HZ {
                field.step(Phase::Formation).unwrap();
            }
            let car = field.cars()[0];
            assert!(car.station_m > start + 9.);
            assert!(car.motion.speed_mps > 19.);
            // The driver can no longer identify a new car on the grid.
            // If the original leader falls back, slot 4 must slow down.
            let green = if short { 3506 } else { 90 * u64::from(HZ) };
            field.confirm_green(0, green);
            assert_eq!(field.cars(), &[car]);
            leader.center[0] = car.station_m + 9. - 1.5;
            leader.velocity = car.velocity_mps;
            let next = field
                .step_with_numbered_traffic(Phase::Formation, &[leader], &[76])
                .unwrap();
            assert!(next[0].controls.brake > 0.);
        }
    }

    #[test]
    fn only_a_confirmed_single_lap_deadline_reduces_the_pace() {
        let course = oval();
        let mut field = AssignedField::new(&course, &[1]).unwrap();
        field.await_green();
        for _ in 0..4 * HZ {
            field.step(Phase::Formation).unwrap();
        }
        assert!(field.cars()[0].motion.speed_mps > 19.);
        for (seconds, brake) in [(150, true), (200, false), (150, true), (10, false)] {
            field.confirm_green(0, u64::from(seconds * HZ));
            let car = field.step(Phase::Formation).unwrap()[0];
            assert_eq!(car.controls.brake > 0., brake, "{seconds} s");
        }
    }

    #[test]
    fn preserve_grid_gaps_and_hold_until_the_caller_releases_the_cars() {
        let course = oval();
        for slots in [&[][..], &[0], &[25], &[7, 7], &[1; 25]] {
            assert!(AssignedField::new(&course, slots).is_err());
        }
        let mut field = AssignedField::new(&course, &[24, 3, 15]).unwrap();
        assert_eq!(field.tick(), 0);
        let grid = field.cars().to_vec();
        assert_eq!(grid.len(), 3);
        for (car, (slot, x, y)) in
            grid.iter()
                .zip([(24, -99., -1.75), (3, -9., 1.75), (15, -63., 1.75)])
        {
            assert_eq!(car.motion.slot, slot);
            assert_eq!(car.motion.center, [x, y]);
            assert_eq!(car.station_m, x);
            assert_eq!(car.motion.speed_mps, 0.);
            assert_eq!(car.motion.wheel_rad, [0.; 4]);
        }
        for tick in 1..=4 * u64::from(HZ) {
            let cars = field.step(Phase::Hold).unwrap();
            for (car, start) in cars.iter().zip(&grid) {
                assert_eq!(
                    car.motion,
                    Sample {
                        tick,
                        ..start.motion
                    }
                );
                assert_eq!(car.state, start.state);
                assert_eq!(car.controls.brake, 1.);
                assert_eq!((car.lap, car.best, car.completed), (None, None, 0));
            }
        }
    }

    #[test]
    fn phase_errors_allow_a_retry_without_moving_the_cars() {
        let course = oval();
        let slots: [u8; 24] = std::array::from_fn(|i| (24 - i) as u8);
        let mut field = AssignedField::new_at(&course, &slots, 51).unwrap();
        let mut reference = AssignedField::new_at(&course, &slots, 51).unwrap();
        for (invalid, valid) in [
            (Phase::Green, Phase::Formation),
            (Phase::Hold, Phase::Green),
            (Phase::Formation, Phase::Green),
            (Phase::Hold, Phase::Green),
        ] {
            assert!(field.step(invalid).is_err());
            assert_eq!(field.tick(), reference.tick());
            assert_eq!(field.cars(), reference.cars());
            assert_eq!(field.step(valid).unwrap(), reference.step(valid).unwrap());
        }
        assert!(field.cars().iter().all(|c| c.state.speed_mps > 0.));
    }

    #[test]
    fn a_crossing_on_the_first_green_step_starts_a_lap_on_the_callers_clock() {
        let course = oval();
        let mut field = AssignedField::new_at(&course, &[24], 913).unwrap();
        let mut before = field.cars()[0];
        assert_eq!(before.motion.tick, 913);
        while before.station_m + before.motion.speed_mps / f64::from(HZ) < 100. {
            before = field.step(Phase::Formation).unwrap()[0];
            assert!(field.tick() < course.limit_ticks());
        }
        let first = field.step(Phase::Green).unwrap()[0];
        let crossing_ms = |a: Sample, b: Sample| {
            assert!(a.center[0] < 100. && b.center[0] >= 100.);
            let fraction = (100. - a.center[0]) / (b.center[0] - a.center[0]);
            ((a.tick as f64 + fraction) * 1000. / f64::from(HZ)).round_ties_even() as u64
        };
        let start_ms = crossing_ms(before.motion, first.motion);
        assert!(first.motion.wheel_rad[0] > before.motion.wheel_rad[0]);
        before = first;
        loop {
            let car = field.step(Phase::Green).unwrap()[0];
            assert!(field.tick() < course.limit_ticks());
            if let Some(lap) = car.lap {
                assert_eq!(lap.slot, 24);
                assert_eq!(lap.start_ms, start_ms);
                assert_eq!(lap.finish_ms, crossing_ms(before.motion, car.motion));
                assert_eq!(lap.sectors_ms.iter().sum::<u64>(), lap.elapsed_ms());
                assert_eq!((car.best, car.completed), (Some(lap), 1));
                let next = field.step(Phase::Green).unwrap()[0];
                assert_eq!((next.lap, next.best, next.completed), (None, Some(lap), 1));
                break;
            }
            assert_eq!((car.best, car.completed), (None, 0));
            before = car;
        }
    }

    #[test]
    fn server_timing_drops_complete_formation_sectors_and_keeps_the_final_start() {
        let course = oval();
        let mut field = AssignedField::new(&course, &[24, 3]).unwrap();
        field.enable_formation_timing().unwrap();
        let lap = course.length_m();
        while field.cars()[1].station_m < lap + 120. {
            let cars = field.step(Phase::Formation).unwrap();
            for car in cars {
                assert!(car.lap.is_none() && car.crossing.is_none() && car.best.is_none());
                assert_eq!(car.completed, 0);
            }
            if (700.0..lap).contains(&cars[1].station_m) {
                assert!(field.formation_starts().next().is_none());
            }
            assert!(field.tick() < course.limit_ticks());
        }
        let starts: Vec<_> = field.formation_starts().collect();
        assert_eq!(starts.len(), 1);
        assert_eq!(starts[0].0, 3);
        let green = crate::race::time_ms(field.tick());
        let mut done = [false; 2];
        while done.contains(&false) {
            for (i, car) in field.step(Phase::Green).unwrap().iter().enumerate() {
                if let Some(lap) = car.lap {
                    if i == 0 {
                        assert!(lap.start_ms > green);
                    } else {
                        assert_eq!(lap.start_ms, starts[0].1);
                        assert!(lap.start_ms < green);
                    }
                    done[i] = true;
                }
            }
            assert!(field.tick() < course.limit_ticks());
        }
    }

    #[test]
    fn formation_never_starts_a_lap_even_after_the_leader_passes_the_signal() {
        // A slight bend tests the speed control on approach to the signal.
        // The leading car occupies the second position in the input array.
        let mut points = crate::race::outline();
        for p in points.iter_mut().rev().take_while(|p| p[0] > -120.) {
            p[1] += (std::f64::consts::PI * p[0] / 120.).sin().powi(2);
        }
        let course = ClosedCourse::new(&points, [100., 600., 1100.]).unwrap();
        let mut field = AssignedField::new(&course, &[24, 3]).unwrap();
        let lap_m = course.length_m();
        // Delay green until slot 3 has already passed the timing line twice.
        while field.cars()[1].station_m < lap_m + 120. {
            let cars = field.step(Phase::Formation).unwrap();
            let approach = (lap_m - 100.0..=lap_m).contains(&cars[1].station_m);
            for car in cars {
                let kmh = car.motion.speed_mps * 3.6;
                assert!(kmh <= 70.);
                assert!(!approach || kmh >= 69.8);
                assert_eq!((car.lap, car.best, car.completed), (None, None, 0));
            }
            assert!(field.tick() < course.limit_ticks());
        }
        let release = crate::race::time_ms(field.tick());
        assert!(field.cars()[0].station_m < lap_m + 100.);
        // Slot 24 can start its lap almost a circuit before slot 3.
        while field.cars()[1].completed == 0 {
            for car in field.step(Phase::Green).unwrap() {
                if let Some(lap) = car.lap {
                    assert!(lap.start_ms > release);
                    let first_finish = if car.motion.slot == 24 { 2. } else { 3. };
                    let distance = (first_finish + (car.completed - 1) as f64) * lap_m + 100.;
                    assert!((car.station_m - distance).abs() < 0.3);
                }
            }
            assert!(field.tick() < course.limit_ticks());
        }
        assert!(field.cars()[0].completed > 0);
    }

    #[test]
    fn stop_at_the_clock_limit_and_keep_the_last_complete_sample() {
        let course = oval();
        let last = u64::MAX / 1000;
        assert!(AssignedField::new_at(&course, &[3], last + 1).is_err());
        let mut field = AssignedField::new_at(&course, &[3], last - 1).unwrap();
        let car = field.step(Phase::Formation).unwrap()[0];
        assert_eq!(car.motion.tick, last);
        for _ in 0..2 {
            assert!(field.step(Phase::Green).is_err());
            assert_eq!(field.tick(), last);
            assert_eq!(field.cars(), &[car]);
        }
    }

    #[test]
    fn a_single_rear_slot_can_complete_twelve_laps() {
        let course = oval();
        let mut field = AssignedField::new(&course, &[24]).unwrap();
        field.step(Phase::Formation).unwrap();
        for count in 1..=12 {
            loop {
                let car = field.step(Phase::Green).unwrap()[0];
                assert!(car.motion.tick < 5 * course.limit_ticks());
                if let Some(lap) = car.lap {
                    assert_eq!(car.completed, count);
                    assert!(lap.invalid.is_none());
                    assert!(
                        (car.station_m - (count as f64 * course.length_m() + 100.)).abs() < 0.3
                    );
                    break;
                }
            }
        }
    }

    #[test]
    fn use_the_grade_at_each_row_for_both_motion_and_height() {
        use crate::test_course::{point, LAP_M};
        let launch = |slope| {
            let recording: Vec<_> = (-100..=(LAP_M * 5.).ceil() as i32 + 100)
                .map(|n| {
                    let [x, z] = point((f64::from(n) / 5.).rem_euclid(LAP_M), 1.);
                    [x, 100. + slope * x, z]
                })
                .collect();
            let course = ClosedCourse::from_recording(&recording, 20.).unwrap();
            let mut field = AssignedField::new(&course, &[24, 3]).unwrap();
            let held = field.step(Phase::Hold).unwrap();
            for car in held {
                assert_eq!(car.motion.speed_mps, 0.);
                assert!((car.grade.abs() - f64::abs(slope)).abs() < 1e-5);
                assert!((car.elevation_m - car.grade * car.station_m).abs() < 0.01);
            }
            for _ in 0..HZ {
                field.step(Phase::Formation).unwrap();
            }
            field.cars()[0]
        };
        let a = launch(0.04);
        let b = launch(-0.04);
        assert!((a.grade + b.grade).abs() < 1e-5);
        let (up, down) = if a.grade > 0. { (a, b) } else { (b, a) };
        assert!(up.motion.speed_mps + 0.4 < down.motion.speed_mps);
    }
}
