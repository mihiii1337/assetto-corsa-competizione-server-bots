//! Drive the independent vehicle model from an assigned grid and a session
//! clock. All cars share one physics field. This module opens no sockets.

use crate::schedule::Schedule;
use serde::Serialize;
use server_bots_sim::{
    dynamics::HZ,
    race::{AssignedCar, AssignedField, ClosedCourse},
    rolling::Phase,
    timing::Lap,
};
use std::io;

#[cfg(test)]
mod checks;
mod stream;

pub use stream::run;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Entry {
    pub number: u16,
    pub slot: u8,
}

#[derive(Clone, Copy, Debug, Serialize, PartialEq, Eq)]
#[serde(rename_all = "camelCase")]
pub struct Finish {
    pub number: u16,
    pub slot: u8,
    /// Milliseconds from the start of this grid, including the hold.
    pub finish_ms: u64,
    pub elapsed_ms: u64,
    pub sectors_ms: [u64; 3],
    pub valid: bool,
}

impl Finish {
    fn new(number: u16, lap: Lap) -> Self {
        Self {
            number,
            slot: lap.slot,
            finish_ms: lap.finish_ms,
            elapsed_ms: lap.elapsed_ms(),
            sectors_ms: lap.sectors_ms,
            valid: lap.invalid.is_none(),
        }
    }
}

fn field<'a>(
    course: &'a ClosedCourse,
    entries: &[Entry],
    tick: u64,
) -> Result<AssignedField<'a>, String> {
    if !(1..=24).contains(&entries.len()) {
        return Err("Supply 1 to 24 cars.".into());
    }
    let mut slots = [0; 24];
    for (i, entry) in entries.iter().enumerate() {
        if !(1..=999).contains(&entry.number)
            || entries[..i]
                .iter()
                .any(|other| other.number == entry.number)
        {
            return Err("Use a different number from 1 to 999 for each car.".into());
        }
        slots[i] = entry.slot;
    }
    AssignedField::new_at(course, &slots[..entries.len()], tick)
}

/// The driver consumes assignments in caller order. Grid slots can be
/// sparse. The caller supplies the session number and clock at grid entry.
pub struct Worker<'a> {
    course: &'a ClosedCourse,
    field: AssignedField<'a>,
    entries: Vec<Entry>,
    schedule: Schedule,
    start_ms: u32,
    epoch: u64,
    phase: Phase,
    finishes: Vec<Finish>,
    pending: Vec<Finish>,
    failed: bool,
}

impl<'a> Worker<'a> {
    /// Release and green are offsets from start_ms. Use the same wrapping
    /// millisecond clock and phase calculation as the live schedule.
    pub fn new(
        course: &'a ClosedCourse,
        entries: Vec<Entry>,
        epoch: u64,
        start_ms: u32,
        release_ms: u32,
        green_ms: u32,
    ) -> Result<Self, String> {
        if epoch == 0 || green_ms > 3_600_000 || green_ms.saturating_sub(release_ms) < 1000 {
            return Err("Use a positive epoch and allow at least one second of formation. Give green within one hour.".into());
        }
        let start = f64::from(start_ms);
        let release = f64::from(start_ms.wrapping_add(release_ms));
        let green = f64::from(start_ms.wrapping_add(green_ms));
        // A race schedule with a single release and no separate closing
        // time. The first absent boundary keeps the race at phase 4.
        let schedule = Schedule {
            bounds: [start, release, release, green, 0., 0., 0.],
            present: 0b1111,
            index: 0,
            kind: 10,
        };
        Ok(Self {
            course,
            field: field(course, &entries, 0)?,
            entries,
            schedule,
            start_ms,
            epoch,
            phase: Phase::Hold,
            finishes: Vec::with_capacity(24),
            pending: Vec::with_capacity(24),
            failed: false,
        })
    }

    pub fn epoch(&self) -> u64 {
        self.epoch
    }

    pub fn tick(&self) -> u64 {
        self.field.tick()
    }

    pub fn stamp_ms(&self) -> f64 {
        (f64::from(self.start_ms) + self.tick() as f64 * (1000. / f64::from(HZ)))
            .rem_euclid(4294967296.)
    }

    /// The phase applied to the last completed physics step.
    pub fn phase(&self) -> Phase {
        self.phase
    }

    fn next_phase(&self) -> Result<Phase, String> {
        // Green is the last scheduled signal. A signed clock difference
        // can only order times within half the 32-bit range. Do not
        // compare the start times again after the cars have gone green.
        if self.phase == Phase::Green {
            return Ok(Phase::Green);
        }
        match self.schedule.phase(self.stamp_ms()) {
            0 | 1 => Ok(Phase::Hold),
            2 | 3 => Ok(Phase::Formation),
            4 => Ok(Phase::Green),
            _ => Err("No active race phase.".into()),
        }
    }

    pub fn cars(&self) -> impl ExactSizeIterator<Item = (u16, &AssignedCar)> {
        self.entries
            .iter()
            .zip(self.field.cars())
            .map(|(e, car)| (e.number, car))
    }

    /// All lap events in the last successful batch, including laps that
    /// finished before the last tick of the batch.
    pub fn finishes(&self) -> &[Finish] {
        &self.finishes
    }

    fn check(&self, epoch: u64) -> Result<(), String> {
        if epoch != self.epoch {
            Err("The command does not match the active grid.".into())
        } else if self.failed {
            Err("The field stopped. Start a new grid.".into())
        } else {
            Ok(())
        }
    }

    /// Replace the full grid before release. Never reset the session clock.
    pub fn assign(&mut self, epoch: u64, entries: Vec<Entry>) -> Result<(), String> {
        self.check(epoch)?;
        if self.next_phase()? != Phase::Hold {
            return Err("The grid has already been released.".into());
        }
        let next = field(self.course, &entries, self.tick())?;
        self.field = next;
        self.entries = entries;
        self.finishes.clear();
        Ok(())
    }

    /// Process up to one second in order. A physics error stops this grid.
    /// Rejected commands do not change the field or clock.
    pub fn advance(&mut self, epoch: u64, ticks: u32) -> Result<(), String> {
        self.check(epoch)?;
        if !(1..=HZ).contains(&ticks) {
            return Err(format!("Request 1 to {HZ} ticks."));
        }
        self.pending.clear();
        for _ in 0..ticks {
            let phase = self.next_phase()?;
            let cars = self.field.step(phase).inspect_err(|_| self.failed = true)?;
            for (entry, car) in self.entries.iter().zip(cars) {
                if let Some(lap) = car.lap {
                    self.pending.push(Finish::new(entry.number, lap));
                }
            }
            self.phase = phase;
        }
        std::mem::swap(&mut self.finishes, &mut self.pending);
        Ok(())
    }
}

/// Exercise an assigned slot without pole or any game components.
pub fn self_test() -> io::Result<()> {
    let course = ClosedCourse::mixed().map_err(io::Error::other)?;
    let mut field = Worker::new(
        &course,
        vec![Entry {
            number: 720,
            slot: 24,
        }],
        1,
        u32::MAX - 500,
        1000,
        15000,
    )
    .map_err(io::Error::other)?;
    for second in 1..=16 {
        field.advance(1, HZ).map_err(io::Error::other)?;
        let (number, car) = field
            .cars()
            .next()
            .ok_or_else(|| io::Error::other("Missing car."))?;
        if number != 720
            || car.motion.slot != 24
            || car.motion.tick != u64::from(second * HZ)
            || (second == 1 && car.motion.speed_mps != 0.)
            || (second == 15 && !(69.8..=70.).contains(&(car.motion.speed_mps * 3.6)))
            || (second == 16 && field.phase() != Phase::Green)
        {
            return Err(io::Error::other("Field self-test failed."));
        }
    }
    Ok(())
}
