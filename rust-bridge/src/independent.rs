//! Drive the independent vehicle model from assigned slots and a session
//! clock. All cars share one physics field. This module opens no sockets.

use crate::schedule::Schedule;
use serde::Serialize;
use server_bots_sim::{
    contact::Body,
    dynamics::HZ,
    formation::TARGET_KMH,
    race::{AssignedCar, AssignedField, ClosedCourse, PracticeField},
    rolling::Phase,
    timing::{Crossing, Invalidation, Lap},
};
use std::io;

mod assignment;
#[cfg(test)]
mod checks;
mod closing;
mod lines;
mod motion;
mod order;
mod server;
mod stream;
mod timing;
mod traffic;

pub use crate::submission::Times as TimingStats;
pub use assignment::{Assignment, StartPlan};
pub use motion::{MotionCar, MotionFrame};
pub use order::{assigned_entries, LocalCar};
pub use stream::{
    check_pit_walls, circuit_files, compile_layout, import_height, import_measurements,
    import_practice, layout_course, layout_outline, measure_pit_walls, read_sectors, run,
    start_plan, validate_layout, PrivateSession, RosterChange, SessionRecord,
};
#[cfg(windows)]
pub use stream::{record_height, record_layout, record_missing, record_sectors};
pub use timing::{TimingCollector, TimingFrame};
pub use traffic::{Observation, Traffic};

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
    /// Milliseconds from the start of this session, including the hold.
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

/// One line crossing on the session clock. Sector 0 starts the first lap.
/// Sector 3 finishes a lap and starts the next one at the same instant.
#[derive(Clone, Copy, Debug, Serialize, PartialEq, Eq)]
#[serde(rename_all = "camelCase")]
pub struct LineReport {
    pub number: u16,
    pub slot: u8,
    pub sector: u8,
    pub start_ms: u64,
    pub time_ms: u64,
    /// The caller's wrapping clock. Use time_ms to compare reports.
    pub stamp_ms: u32,
    pub splits_ms: [u64; 3],
    pub valid: bool,
    #[serde(serialize_with = "lines::write_reason")]
    pub invalid: Option<Invalidation>,
}

impl LineReport {
    fn new(number: u16, origin: u32, c: Crossing) -> Self {
        Self {
            number,
            slot: c.slot,
            sector: c.sector,
            start_ms: c.start_ms,
            time_ms: c.time_ms,
            stamp_ms: origin.wrapping_add(c.time_ms as u32),
            splits_ms: c.splits_ms,
            valid: c.invalid.is_none(),
            invalid: c.invalid,
        }
    }
}

fn check_entry(entries: &[Entry], entry: Entry) -> Result<(), String> {
    if !(1..=999).contains(&entry.number) || entries.iter().any(|e| e.number == entry.number) {
        return Err("Use a different number from 1 to 999 for each car.".into());
    }
    if !(1..=24).contains(&entry.slot) || entries.iter().any(|e| e.slot == entry.slot) {
        return Err("Use a different slot from 1 to 24 for each car.".into());
    }
    Ok(())
}

fn slots(entries: &[Entry]) -> Result<Vec<u8>, String> {
    if !(1..=24).contains(&entries.len()) {
        return Err("Supply 1 to 24 cars.".into());
    }
    let mut slots = Vec::with_capacity(entries.len());
    for (i, &entry) in entries.iter().enumerate() {
        check_entry(&entries[..i], entry)?;
        slots.push(entry.slot);
    }
    Ok(slots)
}

fn stamp_ms(start: u32, tick: u64) -> f64 {
    // A full 2^32 seconds spans an integer number of clock wraps.
    // Reduce the tick before conversion to keep the half millisecond.
    let ticks = tick % (u64::from(HZ) << 32);
    (f64::from(start) + ticks as f64 * (1000. / f64::from(HZ))).rem_euclid(4294967296.)
}

/// Keep the last complete batch available if a later step fails.
struct Session {
    entries: Vec<Entry>,
    start_ms: u32,
    epoch: u64,
    finishes: Vec<Finish>,
    pending: Vec<Finish>,
    crossings: Vec<LineReport>,
    pending_crossings: Vec<LineReport>,
    failed: bool,
    expect_traffic: bool,
    closing: Option<closing::Closing>,
    sampler: Option<motion::Sampler>,
    timing: Option<TimingCollector>,
}

impl Session {
    fn new(entries: Vec<Entry>, epoch: u64, start_ms: u32) -> Self {
        Self {
            entries,
            start_ms,
            epoch,
            finishes: Vec::with_capacity(24),
            pending: Vec::with_capacity(24),
            crossings: Vec::new(),
            pending_crossings: Vec::new(),
            failed: false,
            expect_traffic: false,
            closing: None,
            sampler: None,
            timing: None,
        }
    }

    fn stamp_ms(&self, tick: u64) -> f64 {
        stamp_ms(self.start_ms, tick)
    }

    fn check(&self, epoch: u64) -> Result<(), String> {
        if epoch != self.epoch {
            Err("The command does not match the active session.".into())
        } else if self.failed {
            Err("The field stopped. Start a new session.".into())
        } else {
            Ok(())
        }
    }

    fn begin(
        &mut self,
        epoch: u64,
        tick: u64,
        ticks: u32,
        snapshot: Option<&Traffic>,
    ) -> Result<(u32, Vec<Body>), String> {
        self.check(epoch)?;
        if !(1..=HZ).contains(&ticks) {
            return Err(format!("Request 1 to {HZ} ticks."));
        }
        // An ended session needs a new epoch even if the previous
        // command supplied traffic. Check the full request for traffic
        // limits before applying a shorter final batch.
        let steps = match &self.closing {
            Some(limit) => limit.batch(tick, ticks)?,
            None => ticks,
        };
        let bodies = match snapshot {
            Some(snapshot) => snapshot.prepare(tick, ticks, &self.entries)?,
            None if self.expect_traffic => {
                return Err("Refresh traffic or send an empty list to clear it.".into())
            }
            None => Vec::new(),
        };
        self.expect_traffic = !bodies.is_empty();
        self.pending.clear();
        self.pending_crossings.clear();
        Ok((steps, bodies))
    }

    fn record(&mut self, tick: u64, step: Result<&[AssignedCar], String>) -> Result<(), String> {
        let cars = step.inspect_err(|_| self.failed = true)?;
        if let Some(sampler) = &mut self.sampler {
            sampler.record(self.epoch, tick, self.start_ms, &self.entries, cars);
        }
        let first = self.pending.len();
        for (entry, car) in self.entries.iter().zip(cars) {
            if let Some(crossing) = car.crossing {
                if self.closing.as_ref().is_some_and(|c| !c.accepts(crossing)) {
                    continue;
                }
                self.pending_crossings
                    .push(LineReport::new(entry.number, self.start_ms, crossing));
            }
            if let Some(lap) = car.lap {
                self.pending.push(Finish::new(entry.number, lap));
            }
        }
        if self.pending.len() > first {
            if let Some(closing) = &mut self.closing {
                closing.record(&self.pending[first..]);
            }
        }
        Ok(())
    }

    fn publish(&mut self) {
        if let Some(sampler) = &mut self.sampler {
            sampler.publish();
        }
        std::mem::swap(&mut self.finishes, &mut self.pending);
        std::mem::swap(&mut self.crossings, &mut self.pending_crossings);
        if let Some(timing) = &mut self.timing {
            timing.publish(&self.crossings);
        }
    }

    fn clear_reports(&mut self) {
        if let Some(timing) = &mut self.timing {
            timing.assign(&self.entries);
        }
        if let Some(sampler) = &mut self.sampler {
            sampler.clear();
        }
        self.finishes.clear();
        self.crossings.clear();
    }
}

/// The driver consumes assignments in caller order. Grid slots can be
/// sparse. The caller supplies the session number and clock at grid entry.
pub struct Worker<'a> {
    course: &'a ClosedCourse,
    field: AssignedField<'a>,
    session: Session,
    schedule: Schedule,
    server: Option<server::ServerRace>,
    formation_m: Option<f64>,
    phase: Phase,
    turns: traffic::FormationTurns,
    entry_history: traffic::EntryHistory,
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
        Self::with_formation(course, entries, epoch, start_ms, release_ms, green_ms, None)
    }

    /// Set a short formation distance, or omit it to start at the signal.
    /// The clock still gives green if traffic delays the approach.
    pub fn with_formation(
        course: &'a ClosedCourse,
        entries: Vec<Entry>,
        epoch: u64,
        start_ms: u32,
        release_ms: u32,
        green_ms: u32,
        formation_m: Option<f64>,
    ) -> Result<Self, String> {
        if epoch == 0 || green_ms > 3_600_000 || green_ms.saturating_sub(release_ms) < 1000 {
            return Err("Use a positive epoch and allow at least one second of formation. Give green within one hour.".into());
        }
        if formation_m.is_some_and(|m| m > f64::from(green_ms - release_ms) * TARGET_KMH / 3600.) {
            return Err("Allow more time to cover formationM at the formation speed limit.".into());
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
        Self::build(course, entries, epoch, start_ms, schedule, formation_m)
    }

    fn build(
        course: &'a ClosedCourse,
        entries: Vec<Entry>,
        epoch: u64,
        start_ms: u32,
        schedule: Schedule,
        formation_m: Option<f64>,
    ) -> Result<Self, String> {
        let mut field = place_grid(course, &entries, 0, formation_m)?;
        set_formation(&mut field, start_ms, &schedule);
        Ok(Self {
            course,
            field,
            session: Session::new(entries, epoch, start_ms),
            schedule,
            server: None,
            formation_m,
            phase: Phase::Hold,
            turns: traffic::FormationTurns::default(),
            entry_history: traffic::EntryHistory::default(),
        })
    }

    pub fn epoch(&self) -> u64 {
        self.session.epoch
    }

    pub fn tick(&self) -> u64 {
        self.field.tick()
    }

    pub fn stamp_ms(&self) -> f64 {
        self.session.stamp_ms(self.tick())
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

    /// Read the simulated state. A car can continue to drive after its
    /// finish. Use `finishes()` after each advance to count scored laps.
    pub fn cars(&self) -> impl ExactSizeIterator<Item = (u16, &AssignedCar)> {
        self.session
            .entries
            .iter()
            .zip(self.field.cars())
            .map(|(e, car)| (e.number, car))
    }

    /// All lap events in the last successful batch, including laps that
    /// finished before the last tick of the batch.
    pub fn finishes(&self) -> &[Finish] {
        &self.session.finishes
    }

    /// All start and sector reports from the last successful batch.
    pub fn crossings(&self) -> &[LineReport] {
        &self.session.crossings
    }

    /// Replace the full grid before release. Never reset the session clock.
    pub fn assign(&mut self, epoch: u64, entries: Vec<Entry>) -> Result<(), String> {
        if self.server.is_some() {
            return Err("Supply a server grid with regrid.".into());
        }
        self.replace_grid(epoch, entries)
    }

    fn replace_grid(&mut self, epoch: u64, entries: Vec<Entry>) -> Result<(), String> {
        self.session.check(epoch)?;
        if self.next_phase()? != Phase::Hold {
            return Err("The grid has already been released.".into());
        }
        self.field = place_grid(self.course, &entries, self.tick(), self.formation_m)?;
        if self.server.is_some() {
            self.field.enable_formation_timing()?;
        }
        set_formation(&mut self.field, self.session.start_ms, &self.schedule);
        self.entry_history = traffic::EntryHistory::default();
        self.session.entries = entries;
        self.session.clear_reports();
        Ok(())
    }

    /// Process up to one second in order. A physics error stops this grid.
    /// Rejected commands do not change the field or clock.
    pub fn advance(&mut self, epoch: u64, ticks: u32) -> Result<(), String> {
        self.advance_with_traffic(epoch, ticks, None)
    }

    /// Supply all observed vehicles at the start of this batch. After
    /// the first observation, send a new sample or an explicit empty list.
    pub fn advance_with_traffic(
        &mut self,
        epoch: u64,
        ticks: u32,
        snapshot: Option<&Traffic>,
    ) -> Result<(), String> {
        self.advance_reports(epoch, ticks, snapshot, &[])
    }

    fn advance_reports(
        &mut self,
        epoch: u64,
        ticks: u32,
        snapshot: Option<&Traffic>,
        samples: &[traffic::RelaySample],
    ) -> Result<(), String> {
        if !samples.is_empty()
            && snapshot.is_none_or(|t| {
                t.cars.len() != samples.len()
                    || t.cars
                        .iter()
                        .zip(samples)
                        .any(|(car, sample)| car.number != sample.pose.number)
            })
        {
            return Err("Match each source report to its observed car.".into());
        }
        let (ticks, mut observed) = self.session.begin(epoch, self.tick(), ticks, snapshot)?;
        let entry = if self.phase == Phase::Green {
            None
        } else {
            Some(self.entry_history.update(samples))
        };
        // Projection keeps the order of the current batch. The next
        // snapshot can list the same drivers in a different order.
        let mut numbers = [0; traffic::MAX_OBSERVED];
        let mut reports = [server_bots_sim::field::RemoteReport::default(); traffic::MAX_OBSERVED];
        if let Some(snapshot) = snapshot {
            for (number, car) in numbers.iter_mut().zip(&snapshot.cars) {
                *number = car.number;
            }
        }
        for age in 0..ticks {
            let phase = self.next_phase()?;
            if self.server.is_some() && self.phase == Phase::Formation && phase == Phase::Green {
                let origin = self.session.start_ms;
                let green = crate::schedule::relative(self.schedule.bounds[3], f64::from(origin));
                for c in self.field.take_formation_sectors(green.ceil() as u64) {
                    if self
                        .session
                        .closing
                        .as_ref()
                        .is_some_and(|end| !end.accepts(c))
                    {
                        continue;
                    }
                    if let Some(entry) = self.session.entries.iter().find(|e| e.slot == c.slot) {
                        self.session.pending_crossings.push(LineReport::new(
                            entry.number,
                            origin,
                            c,
                        ));
                    }
                }
                if let Some(timing) = &mut self.session.timing {
                    timing.formation_starts(self.field.formation_starts());
                }
            }
            if age > 0 && phase == Phase::Green && self.phase == Phase::Formation {
                // A batch can include the green signal. End each inferred
                // turn before the first racing step.
                self.turns.end(&mut observed, age);
            }
            let estimates;
            let rates = if ticks == 1 && phase == Phase::Formation {
                estimates = self.turns.estimates(snapshot, self.field.cars());
                &estimates[..observed.len()]
            } else {
                &[]
            };
            let ids = &numbers[..observed.len()];
            let tick = self.field.tick() + 1;
            let state = if phase == Phase::Green && !samples.is_empty() {
                for (report, source) in reports.iter_mut().zip(samples) {
                    let age_s = source.age_s + f64::from(age + 1) / f64::from(HZ);
                    *report = server_bots_sim::field::RemoteReport {
                        id: source.id,
                        stamp_ms: source.stamp_ms,
                        age_s,
                        height_m: source.y_m - self.course.green_y_m() + source.vy_mps * age_s,
                    };
                }
                self.field
                    .step_with_race_reports(&observed, ids, &reports[..samples.len()])
            } else if age == 0 {
                let turns = match &entry {
                    Some(estimates) if phase == Phase::Formation => &estimates[..samples.len()],
                    _ => &[],
                };
                self.field
                    .step_with_relay_turns(phase, &observed, ids, rates, turns)
            } else {
                self.field
                    .step_with_projected_traffic(phase, &observed, ids)
            };
            self.session.record(tick, state)?;
            self.phase = phase;
            if age == 0 && ticks > 1 && phase == Phase::Formation {
                // The first step must use the measurements unchanged.
                self.turns
                    .update(&mut observed, snapshot, self.field.cars());
            }
            traffic::project(&mut observed);
        }
        self.session.publish();
        Ok(())
    }
}

fn place_grid<'a>(
    course: &'a ClosedCourse,
    entries: &[Entry],
    tick: u64,
    formation_m: Option<f64>,
) -> Result<AssignedField<'a>, String> {
    let slots = slots(entries)?;
    match formation_m {
        Some(m) => AssignedField::short_at(course, &slots, tick, m),
        None => AssignedField::new_at(course, &slots, tick),
    }
}

fn boundary_tick(start: u32, reading: f64) -> u64 {
    let ms = crate::schedule::relative(reading, f64::from(start));
    (ms * f64::from(HZ) / 1000.).ceil() as u64
}

fn set_formation(field: &mut AssignedField<'_>, start: u32, schedule: &Schedule) {
    if schedule.present & 8 == 0 {
        field.await_green();
    } else {
        field.schedule_formation(
            boundary_tick(start, schedule.bounds[1]),
            boundary_tick(start, schedule.bounds[3]),
        );
    }
}

/// Practice and qualifying use the same pit release and lap timing.
struct Pits<'a> {
    course: &'a ClosedCourse,
    field: PracticeField<'a>,
    session: Session,
    release_tick: u64,
}

impl<'a> Pits<'a> {
    fn new(
        course: &'a ClosedCourse,
        entries: Vec<Entry>,
        epoch: u64,
        start_ms: u32,
        release_ms: u32,
    ) -> Result<Self, String> {
        if epoch == 0 || release_ms > 3_600_000 {
            return Err("Use a positive epoch and release the cars within one hour.".into());
        }
        Ok(Self {
            course,
            field: PracticeField::new_at(course, &slots(&entries)?, 0)?,
            session: Session::new(entries, epoch, start_ms),
            release_tick: (u64::from(release_ms) * u64::from(HZ)).div_ceil(1000),
        })
    }

    // Sample release before each step. At the boundary the last step
    // was still on hold, but the next step already has permission.
    fn phase(&self) -> &'static str {
        if self.field.tick() > self.release_tick {
            "open"
        } else {
            "hold"
        }
    }

    fn assign(&mut self, epoch: u64, entries: Vec<Entry>) -> Result<(), String> {
        self.session.check(epoch)?;
        let tick = self.field.tick();
        if tick >= self.release_tick {
            return Err("The pit lane is already open.".into());
        }
        self.field = PracticeField::new_at(self.course, &slots(&entries)?, tick)?;
        self.session.entries = entries;
        self.session.clear_reports();
        Ok(())
    }

    fn join(&mut self, epoch: u64, entry: Entry) -> Result<(), String> {
        self.session.check(epoch)?;
        if let Some(limit) = &self.session.closing {
            limit.check_roster(self.field.tick())?;
        }
        check_entry(&self.session.entries, entry)?;
        self.field.join(entry.slot)?;
        self.session.entries.push(entry);
        self.session.clear_reports();
        Ok(())
    }

    fn leave(&mut self, epoch: u64, number: u16) -> Result<(), String> {
        self.session.check(epoch)?;
        if let Some(limit) = &self.session.closing {
            limit.check_roster(self.field.tick())?;
        }
        let entries = &mut self.session.entries;
        let i = entries
            .iter()
            .position(|e| e.number == number)
            .ok_or("Unknown car number.")?;
        self.field.remove(entries[i].slot)?;
        if let Some(limit) = &mut self.session.closing {
            limit.remove(entries[i].slot);
        }
        entries.remove(i);
        self.session.clear_reports();
        Ok(())
    }

    fn advance_with_traffic(
        &mut self,
        epoch: u64,
        ticks: u32,
        snapshot: Option<&Traffic>,
    ) -> Result<(), String> {
        let (ticks, mut observed) =
            self.session
                .begin(epoch, self.field.tick(), ticks, snapshot)?;
        for _ in 0..ticks {
            let release = self.field.tick() >= self.release_tick;
            let tick = self.field.tick() + 1;
            self.session
                .record(tick, self.field.step_with_traffic(release, &observed))?;
            traffic::project(&mut observed);
        }
        self.session.publish();
        Ok(())
    }
}

/// Exercise an assigned slot without pole or any game components.
pub fn self_test() -> io::Result<()> {
    let course = ClosedCourse::mixed()
        .and_then(|c| c.with_timing([300., 800., 1415.]))
        .map_err(io::Error::other)?;
    let origin = u32::MAX - 45_000;
    let mut field = Worker::new(
        &course,
        vec![Entry {
            number: 720,
            slot: 24,
        }],
        1,
        origin,
        1000,
        15000,
    )
    .map_err(io::Error::other)?;
    field
        .collect_timing(150_000, 160_000)
        .map_err(io::Error::other)?;
    let mut reports = Vec::new();
    let mut frames = Vec::new();
    for second in 1..=150 {
        field.advance(1, HZ).map_err(io::Error::other)?;
        reports.extend_from_slice(field.crossings());
        let timing = field
            .timing()
            .ok_or_else(|| io::Error::other("Missing timing collector."))?;
        frames.extend_from_slice(timing.frames());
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
        if let [lap] = field.finishes() {
            return lines::check_lap(&frames, &reports, lap);
        }
    }
    Err(io::Error::other("No timed lap in the field self-test."))
}
