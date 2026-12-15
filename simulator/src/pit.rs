//! Ordered offline departures from a shared pit lane. Each slot identifies
//! one car for the duration of the run. No session or network protocol.

use crate::contact::{resolve, Body};
use crate::driver::{Driver, Route};
use crate::dynamics::{Controls, Vehicle};
use crate::field::{Field, MAX_CARS};
use crate::motion::{MotionSink, Sample};

/// Supply slots in the range 1 to 24. Lower numbers leave first. A route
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
    next: usize,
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
        let mut entries = Vec::with_capacity(count);
        let mut cars: Vec<Vehicle> = Vec::with_capacity(count);
        for Assignment {
            slot,
            route,
            stalled,
        } in assignments
        {
            let clear_m = route.merge_m() + 3.;
            if route.length_m() <= clear_m {
                return Err("route must extend beyond the merge clearance".into());
            }
            let mut car = route.vehicle();
            if stalled {
                car.stall();
            }
            // Check copies. An invalid assignment cannot move an existing car.
            for mut other in cars.iter().map(Vehicle::body).chain(walls.iter().copied()) {
                if resolve(&mut car.body(), &mut other)?.is_some() {
                    return Err(format!("slot {slot} overlaps a vehicle or wall"));
                }
            }
            cars.push(car);
            entries.push(Entry {
                slot,
                driver: Driver::new(route),
                clear_m,
                first_motion: None,
            });
        }
        let slots: Vec<u8> = entries.iter().map(|e| e.slot).collect();
        let motion = MotionSink::new(&slots, &cars)?;
        let mut order: Vec<_> = (0..count).collect();
        order.sort_unstable_by_key(|&i| slots[i]);
        Ok(Self {
            field: Field::new(cars, walls)?,
            entries,
            commands: vec![Controls::default(); count],
            order,
            next: 0,
            spacing: u64::from(spacing_ticks),
            tick: 0,
            motion,
            stopped: false,
        })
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

    fn candidate(&self, tick: u64) -> Option<usize> {
        let &index = self.order.get(self.next)?;
        if self.next > 0 {
            let prior = &self.entries[self.order[self.next - 1]];
            if tick - prior.first_motion? < self.spacing
                || prior.driver.progress_m() < prior.clear_m
            {
                return None;
            }
        }
        Some(index)
    }

    /// Advance one tick and return the number of contacts. If permission
    /// is withdrawn, cars that already moved continue along their routes.
    /// A contact or error ends the test. Do not retry a partial step.
    pub fn step(&mut self, allow_release: bool) -> Result<usize, String> {
        if self.stopped {
            return Err("the pit test has stopped".into());
        }
        self.stopped = true;
        let tick = self.tick.checked_add(1).ok_or("tick overflow")?;
        let grant = if allow_release {
            self.candidate(tick)
        } else {
            None
        };
        for (i, entry) in self.entries.iter_mut().enumerate() {
            self.commands[i] = entry
                .driver
                .controls(self.field.cars(), i, grant == Some(i))
                .map_err(|e| format!("slot {} at tick {tick}: {e}", entry.slot))?;
        }
        let contacts = self.field.step(&self.commands)?.len();
        self.motion.record(tick, self.field.cars())?;
        self.tick = tick;
        if contacts == 0 {
            if let Some(i) = grant {
                if self.field.cars()[i].state().speed_mps > 0. {
                    self.entries[i].first_motion = Some(tick);
                    self.next += 1;
                }
            }
            self.stopped = false;
        }
        Ok(contacts)
    }
}
