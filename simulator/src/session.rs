//! An offline session with a changeable list of cars. The public key is
//! the slot number. Indices are private and can change between ticks.

use crate::contact::Body;
use crate::motion::Sample;
use crate::pit::{Assignment, PitField};
use crate::road::Road;
use crate::timing::{FieldTiming, Gate, LapClock, TimedSample};

pub struct Session<'a> {
    pit: PitField,
    timing: FieldTiming<'a>,
    road: &'a Road,
    stopped: bool,
}

impl<'a> Session<'a> {
    /// Start with zero to 24 assignments. All cars enter through the
    /// pit lane. The session clock runs even when the field is empty.
    pub fn new(
        assignments: Vec<Assignment>,
        walls: Vec<Body>,
        spacing_ticks: u32,
        road: &'a Road,
        gates: [Gate; 3],
    ) -> Result<Self, String> {
        let mut session = Self {
            pit: PitField::empty(walls, spacing_ticks)?,
            timing: FieldTiming::empty(road, gates)?,
            road,
            stopped: false,
        };
        for assignment in assignments {
            session.join(assignment)?;
        }
        Ok(session)
    }

    fn check_active(&self) -> Result<(), String> {
        if self.stopped {
            return Err("the session stopped after a failed step".into());
        }
        Ok(())
    }

    /// Add a fresh car at rest between steps. The new driver gets no lap
    /// history from a previous occupant of this slot. A rejected join
    /// leaves the old field, release order and clocks unchanged.
    pub fn join(&mut self, assignment: Assignment) -> Result<(), String> {
        self.check_active()?;
        let slot = assignment.slot;
        let pose = Sample::new(slot, self.tick(), &assignment.route.vehicle())?;
        if !self.road.pit_box(&pose) {
            return Err(format!(
                "slot {slot} must start with all four wheels in the pit lane"
            ));
        }
        self.timing.append(slot)?;
        if let Err(error) = self.pit.append(assignment) {
            // Only timing has appended the new occupant. It is at the
            // index immediately after the last existing car.
            self.timing.remove(self.len());
            return Err(error);
        }
        Ok(())
    }

    /// Read any results that you need before you remove the car.
    /// A removed car has no motion samples or clock from this point.
    pub fn remove(&mut self, slot: u8) -> Result<(), String> {
        self.check_active()?;
        let index = self
            .pit
            .index(slot)
            .ok_or_else(|| format!("no car in slot {slot}"))?;
        self.timing.remove(index);
        self.pit.remove(index);
        Ok(())
    }

    /// Produce one complete tick in the order in which cars joined.
    /// Existing drivers continue when permission to leave the pits is
    /// withdrawn. Contact or an error stops the run. Discard a failed run.
    pub fn step(&mut self, allow_release: bool) -> Result<&[TimedSample], String> {
        self.check_active()?;
        self.stopped = true;
        if self.pit.step_session(allow_release)? != 0 {
            return Err(format!("contact at tick {}", self.tick()));
        }
        let reports = self.timing.observe(self.pit.samples())?;
        self.stopped = false;
        Ok(reports)
    }

    pub fn len(&self) -> usize {
        self.pit.cars().len()
    }
    pub fn is_empty(&self) -> bool {
        self.pit.cars().is_empty()
    }
    pub fn tick(&self) -> u64 {
        self.pit.tick()
    }
    /// At entry this is the initial pose at the current session tick.
    pub fn sample(&self, slot: u8) -> Option<&Sample> {
        Some(self.pit.current(self.pit.index(slot)?))
    }
    /// Inputs for the last step of the current occupant. At entry all inputs are zero.
    pub fn controls(&self, slot: u8) -> Option<crate::dynamics::Controls> {
        Some(self.pit.command(self.pit.index(slot)?))
    }
    pub fn clock(&self, slot: u8) -> Option<&LapClock> {
        self.timing.clock(slot)
    }
    pub fn first_motion(&self, slot: u8) -> Option<u64> {
        self.pit.first_motion(self.pit.index(slot)?)
    }
    pub fn restart_count(&self, slot: u8) -> Option<u64> {
        self.pit.restart_count(self.pit.index(slot)?)
    }
}
