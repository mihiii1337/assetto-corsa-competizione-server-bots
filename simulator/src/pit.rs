//! Ordered offline departures from a shared pit lane. A slot identifies
//! its current occupant. Only a session can change the active cars.

use crate::contact::Body;
use crate::driver::{BoxClearance, Driver, Route};
use crate::dynamics::{Controls, Vehicle};
use crate::field::{Field, MAX_CARS};
use crate::motion::{MotionSink, Sample};

/// Supply slots in the range 1 to 24. Lower numbers have priority. A route
/// starts at the assigned box and must cover the entire simulated drive.
pub struct Assignment {
    pub slot: u8,
    pub route: Route,
    pub stalled: bool,
}

struct Entry {
    slot: u8,
    driver: Driver,
    clear_m: f64,
    first_motion: Option<u64>,
}

/// The field, commands and motion samples always use the caller's order.
/// Only the permission to start follows the sorted slot numbers.
pub struct PitField {
    field: Field,
    entries: Vec<Entry>,
    commands: Vec<Controls>,
    order: Vec<usize>,
    reserved: Option<u8>,
    last_departure: Option<u64>,
    spacing: u64,
    tick: u64,
    motion: MotionSink,
    stopped: bool,
}

impl PitField {
    /// Set the minimum separation between departures in 400 Hz ticks.
    /// The previous car must also clear the merge by at least 3 m.
    pub fn new(
        assignments: Vec<Assignment>,
        walls: Vec<Body>,
        spacing_ticks: u32,
    ) -> Result<Self, String> {
        let count = assignments.len();
        if !(1..=MAX_CARS).contains(&count) {
            return Err("expected 1 to 24 pit assignments".into());
        }
        let mut field = Self::empty(walls, spacing_ticks)?;
        for assignment in assignments {
            field.append(assignment)?;
        }
        Ok(field)
    }

    pub(crate) fn empty(walls: Vec<Body>, spacing_ticks: u32) -> Result<Self, String> {
        Ok(Self {
            field: Field::empty(walls)?,
            entries: Vec::new(),
            commands: Vec::new(),
            order: Vec::new(),
            reserved: None,
            last_departure: None,
            spacing: u64::from(spacing_ticks),
            tick: 0,
            motion: MotionSink::empty(),
            stopped: false,
        })
    }

    pub(crate) fn append(&mut self, assignment: Assignment) -> Result<(), String> {
        self.append_with_gearing(assignment, None)
    }

    pub(crate) fn append_with_gearing(
        &mut self,
        assignment: Assignment,
        gearing: Option<crate::gearing::Calibration>,
    ) -> Result<(), String> {
        let Assignment {
            slot,
            route,
            stalled,
        } = assignment;
        let clear_m = route.merge_m() + 3.;
        if route.length_m() <= clear_m {
            return Err("route must extend beyond the merge clearance".into());
        }
        let mut car = route.vehicle();
        if let Some(calibration) = gearing {
            car.set_gearing(calibration);
        }
        if stalled {
            car.stall();
        }
        self.field
            .check_box(&car)
            .map_err(|e| format!("slot {slot}: {e}"))?;
        for (entry, active) in self.entries.iter().zip(self.field.cars()) {
            if entry.first_motion.is_some() && !entry.driver.clear_of_box(active, car.body()) {
                return Err(format!(
                    "box for slot {slot} is in the path of slot {}",
                    entry.slot
                ));
            }
        }
        self.motion.append(slot, &car)?;
        self.field.append_checked(car);
        self.commands.push(Controls::default());
        self.order.push(self.entries.len());
        self.entries.push(Entry {
            slot,
            driver: Driver::new(route),
            clear_m,
            first_motion: None,
        });
        self.sort_order();
        Ok(())
    }

    pub(crate) fn remove(&mut self, index: usize) {
        self.field.remove(index);
        self.motion.remove(index);
        self.commands.remove(index);
        let leaving = self.entries.remove(index);
        if self.reserved == Some(leaving.slot) {
            self.reserved = None;
        }
        // Keep the departure time even if the last car leaves.
        self.order.clear();
        self.order.extend(0..self.entries.len());
        self.sort_order();
    }

    fn sort_order(&mut self) {
        self.order.sort_unstable_by_key(|&i| {
            let slot = self.entries[i].slot;
            (self.reserved != Some(slot), slot)
        });
    }

    pub(crate) fn index(&self, slot: u8) -> Option<usize> {
        self.entries.iter().position(|e| e.slot == slot)
    }

    pub(crate) fn current(&self, index: usize) -> &Sample {
        &self.motion.current()[index]
    }

    pub(crate) fn driver(&self, index: usize) -> &Driver {
        &self.entries[index].driver
    }

    pub(crate) fn driver_mut(&mut self, index: usize) -> &mut Driver {
        &mut self.entries[index].driver
    }

    pub(crate) fn station_after(&self, index: usize) -> f64 {
        self.entries[index]
            .driver
            .station_after(&self.field.cars()[index])
    }

    pub(crate) fn command(&self, index: usize) -> Controls {
        self.commands[index]
    }

    pub(crate) fn set_initial_tick(&mut self, tick: u64) -> Result<(), String> {
        self.motion.set_grid_tick(tick)?;
        self.tick = tick;
        Ok(())
    }

    pub fn tick(&self) -> u64 {
        self.tick
    }
    pub fn cars(&self) -> &[Vehicle] {
        self.field.cars()
    }
    pub fn slot(&self, index: usize) -> Option<u8> {
        self.entries.get(index).map(|e| e.slot)
    }
    pub fn first_motion(&self, index: usize) -> Option<u64> {
        self.entries.get(index)?.first_motion
    }
    pub fn restart_count(&self, index: usize) -> Option<u64> {
        self.field.restart_count(index)
    }
    pub fn samples(&self) -> &[Sample] {
        self.motion.latest()
    }

    fn can_release(&self, tick: u64) -> bool {
        self.last_departure.is_none_or(|t| tick - t >= self.spacing)
            && self
                .entries
                .iter()
                .all(|e| e.first_motion.is_none() || e.driver.progress_m() >= e.clear_m)
    }

    /// Check a trial field before accepting a set of box positions.
    /// Removing a parked car can only remove constraints on other cars.
    /// Return true if every car can leave first. Return false if a
    /// sequence works but at least one car must wait for another car.
    pub(crate) fn check_release_order(mut self) -> Result<bool, String> {
        let mut independent = true;
        while !self.order.is_empty() {
            // The driver also checks the merge reservation. Two clear
            // departure paths can still cross each other's merge area.
            let mut next = None;
            for &i in &self.order {
                if self.queue_clearance(i, &[]) == BoxClearance::Clear
                    && self.entries[i]
                        .driver
                        .controls(self.field.cars(), i, true)?
                        .throttle
                        > 0.
                {
                    next.get_or_insert(i);
                } else {
                    independent = false;
                }
                if !independent && next.is_some() {
                    break;
                }
            }
            // All cars passed with all other cars still in place.
            if independent {
                return Ok(true);
            }
            let Some(index) = next else {
                return Err(format!(
                    "no clear departure path for the remaining pit boxes, including slot {}",
                    self.entries[self.order[0]].slot
                ));
            };
            self.remove(index);
        }
        Ok(false)
    }

    fn queue_clearance(&self, index: usize, traffic: &[Body]) -> BoxClearance {
        let cars = self.field.cars();
        let entry = &self.entries[index];
        let car = &cars[index];
        // Observed traffic has no known route. Keep the full clearance.
        if traffic
            .iter()
            .any(|&body| !entry.driver.clear_of_box(car, body))
        {
            return BoxClearance::Blocked;
        }
        let mut leaders = [false; MAX_CARS];
        for (j, other) in cars.iter().enumerate() {
            if j == index {
                continue;
            }
            match entry
                .driver
                .box_clearance(car, entry.clear_m, &self.entries[j].driver, other)
            {
                BoxClearance::Blocked => return BoxClearance::Blocked,
                BoxClearance::WaitForLeader => leaders[j] = true,
                BoxClearance::Clear => (),
            }
        }
        if !leaders.contains(&true) {
            return BoxClearance::Clear;
        }
        // Ignore only the leaders that we must wait for. A separate
        // conflict at the merge must not reserve this box.
        let others = cars
            .iter()
            .enumerate()
            .filter(|(j, _)| *j != index && !leaders[*j])
            .map(|(_, other)| other.body())
            .chain(traffic.iter().copied());
        if entry.driver.merge_clear(car, others) {
            BoxClearance::WaitForLeader
        } else {
            BoxClearance::Blocked
        }
    }

    /// Advance one tick and return the number of contacts. If permission
    /// is withdrawn, cars that already moved continue along their routes.
    /// A contact or error ends the test. Do not retry a partial step.
    pub fn step(&mut self, allow_release: bool) -> Result<usize, String> {
        self.advance(
            allow_release,
            false,
            &crate::field::RoadSamples::default(),
            &[f64::INFINITY; MAX_CARS],
            &[],
        )
    }

    /// The fixed-field test requires strict slot order. A session can
    /// receive a lower slot behind a car that is still in its box.
    pub(crate) fn step_session(&mut self, allow_release: bool) -> Result<usize, String> {
        self.advance(
            allow_release,
            true,
            &crate::field::RoadSamples::default(),
            &[f64::INFINITY; MAX_CARS],
            &[],
        )
    }

    pub(crate) fn advance(
        &mut self,
        allow_release: bool,
        skip_blocked: bool,
        road: &crate::field::RoadSamples,
        limits: &[f64; MAX_CARS],
        traffic: &[Body],
    ) -> Result<usize, String> {
        if self.stopped {
            return Err("the pit test has stopped".into());
        }
        self.stopped = true;
        let tick = self.tick.checked_add(1).ok_or("tick overflow")?;
        let ready = allow_release && self.can_release(tick);
        let mut wait = false;
        let mut grant = None;
        for &i in &self.order {
            let mut offer =
                ready && !wait && grant.is_none() && self.entries[i].first_motion.is_none();
            if offer && skip_blocked {
                let clearance = self.queue_clearance(i, traffic);
                // Keep priority only while the leader moves clear.
                // A blocked car must let the next free box start.
                wait = clearance == BoxClearance::WaitForLeader;
                offer = clearance == BoxClearance::Clear;
            }
            let entry = &mut self.entries[i];
            self.commands[i] = entry
                .driver
                .controls_with_traffic(self.field.cars(), i, offer, limits[i], traffic)
                .map_err(|e| format!("slot {} at tick {tick}: {e}", entry.slot))?;
            // A blocked box must not hold a car that can clear its exit.
            // Reserve the first clear box while its engine starts.
            if offer && (!skip_blocked || self.commands[i].throttle > 0.) {
                grant = Some(i);
            }
        }
        let contacts = self.field.step_on_road(&self.commands, road)?.len();
        self.motion.record(tick, self.field.cars())?;
        self.tick = tick;
        if contacts == 0 {
            // Withdrawing permission pauses the queue. When permission
            // is active, a blocked car must give up its reservation.
            let mut reserved = if ready { None } else { self.reserved };
            if let Some(i) = grant {
                if self.field.cars()[i].state().speed_mps > 0. {
                    self.entries[i].first_motion = Some(tick);
                    self.last_departure = Some(tick);
                    reserved = None;
                } else {
                    reserved = Some(self.entries[i].slot);
                }
            }
            if reserved != self.reserved {
                self.reserved = reserved;
                self.sort_order();
            }
            self.stopped = false;
        }
        Ok(contacts)
    }
}
