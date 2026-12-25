//! Apply a server-assigned race slot to an existing physical participant.
use super::*;
use crate::schedule::{relative, Schedule};
use crate::{race_reference::Grid, vehicle::bridge_vehicle_start_command, world::WorldBuilder};
use serde_json::Value;

pub(super) struct RaceMode {
    driving: i32,
    session: i32,
    formation: u8,
    steering: u8,
}
impl RaceMode {
    fn read(g: &Guest, engine: u64) -> Result<Self> {
        Ok(Self {
            driving: g.read(engine + 0x21c)?,
            session: g.read(engine + 0x220)?,
            formation: g.read(engine + 0x308)?,
            steering: g.read(engine + 0xa8)?,
        })
    }
}

// A schedule correction can return the field to formation after green.
// Only the first transition in this race can enable the start section.
fn first_green(seen: &mut bool, phase: u32, previous_mode: u8) -> bool {
    if *seen || phase < 4 {
        return false;
    }
    *seen = true;
    phase == 4 && matches!(previous_mode, 5 | 6)
}

#[test]
fn enable_the_start_section_only_once_per_grid() {
    for mode in [5, 6] {
        let mut seen = false;
        assert!(!first_green(&mut seen, 3, mode));
        assert!(first_green(&mut seen, 4, mode));
        assert!(!first_green(&mut seen, 4, 1));
        assert!(!first_green(&mut seen, 3, 1));
        assert!(!first_green(&mut seen, 4, mode));
    }
    for (phase, previous) in [(4, 0), (4, 1), (4, 2), (5, 6)] {
        let mut seen = false;
        assert!(!first_green(&mut seen, phase, previous));
        assert!(!first_green(&mut seen, 4, 6));
    }
}

fn first_local_slot(slots: &std::collections::BTreeMap<i32, usize>) -> Option<(i32, usize)> {
    slots
        .iter()
        .min_by_key(|(_, slot)| **slot)
        .map(|(&id, &slot)| (id, slot))
}

#[test]
fn follow_the_front_local_slot_after_grid_changes() {
    let mut slots = std::collections::BTreeMap::new();
    assert_eq!(first_local_slot(&slots), None);
    slots.extend([(1, 18), (8, 4), (5, 7)]);
    assert_eq!(first_local_slot(&slots), Some((8, 4)));
    slots.insert(5, 1);
    assert_eq!(first_local_slot(&slots), Some((5, 1)));
    slots.remove(&5);
    slots.remove(&8);
    assert_eq!(first_local_slot(&slots), Some((1, 18)));
}

// A remote leader can trigger green before the first local car reaches
// the recorded close point. Use only the final second of a known schedule.
fn close_on_signal(schedule: &Schedule, now: f64, slot: usize, progress: f64) -> bool {
    slot > 1
        && (0.0..=1.0).contains(&progress)
        && schedule.present & 8 != 0
        && schedule.phase(now) == 3
        && relative(schedule.bounds[3], now) <= 1000.
}

#[test]
fn use_the_last_second_only_when_green_is_known_and_pole_is_remote() {
    let mut schedule = Schedule {
        kind: 10,
        present: 7,
        bounds: [0., 2000., 3000., 12000., 0., 0., 0.],
        ..Default::default()
    };
    assert!(!close_on_signal(&schedule, 11000., 4, 0.1));
    schedule.present = 15;
    assert!(!close_on_signal(&schedule, 10999., 4, 0.1));
    assert!(!close_on_signal(&schedule, 11000., 1, 0.1));
    assert!(!close_on_signal(&schedule, 11000., 4, f64::NAN));
    assert!(close_on_signal(&schedule, 11000., 4, 0.1));
    assert!(!close_on_signal(&schedule, 12000., 4, 0.1));
    schedule.bounds[..4].copy_from_slice(&[-6000., -4000., -2000., 500.]);
    assert!(close_on_signal(&schedule, 4_294_966_796., 4, 0.1));
    schedule.kind = 4;
    assert!(!close_on_signal(&schedule, 499., 4, 0.1));
}

impl Simulator {
    pub(super) fn scheduled_phase(&mut self, schedule: &Schedule, now: f64) -> Result<f64> {
        let (id, slot) = first_local_slot(&self.grid_slots).ok_or(INVALID)?;
        let car = self.drivers.get(&id).ok_or(INVALID)?.0;
        let position = self.g.read::<f32>(car + 0x5ff8)?;
        let progress = self
            .race_grid
            .as_ref()
            .ok_or(INVALID)?
            .formation_progress(slot, position.into())?;
        let close = close_on_signal(schedule, now, slot, progress);
        self.apply_phase(schedule.phase(now), now, progress, close)?;
        Ok(progress)
    }

    pub(in crate::installation) fn end_grid(&mut self) -> Result<()> {
        if let Some(mode) = self.pre_race.as_ref() {
            self.g.write(self.engine + 0x21c, mode.driving)?;
            self.g.write(self.engine + 0x220, mode.session)?;
            self.g.write(self.engine + 0x308, mode.formation)?;
            self.g.write(self.engine + 0xa8, mode.steering)?;
        }
        if let Some(adapter) = &self.adapters {
            for &id in self.grid_slots.keys() {
                adapter.grid_hold(&self.g, id, false)?;
            }
            adapter.spacing_phase(&self.g, false, [0; 25])?;
        }
        self.pre_race = None;
        self.green_seen = false;
        self.grid_slots.clear();
        self.formation = None;
        Ok(())
    }
    pub(in crate::installation) fn open_grid(&mut self, dir: &Path) -> Result<()> {
        let cache = self.scene_path.as_ref().ok_or(INVALID)?;
        let grid = Grid::open(dir, cache, self.circuit)?;
        self.end_grid()?;
        self.race_grid = Some(grid);
        Ok(())
    }
    pub(in crate::installation) fn place_on_grid(&mut self, id: i32, slot: usize) -> Result<()> {
        // The guest clock can stop while all cars are inactive.
        // Use the same clock as the next physics step.
        let grid_ms = self.epoch.ok_or(INVALID)? + self.tick as f64 * 2.5;
        if self
            .grid_slots
            .iter()
            .any(|(&other, &used)| other != id && used == slot)
        {
            return Err(INVALID);
        }
        let &(car, driver) = self.drivers.get(&id).ok_or(INVALID)?;
        if self.g.read::<u64>(car + 0xf48)? != self.engine
            || self.g.read::<u64>(car + 0x6230)? != driver
        {
            return Err(INVALID);
        }
        let model = self.models.get(&id).ok_or(INVALID)?;
        let integer = |v: &Value| usize::try_from(v.as_u64().ok_or(INVALID)?).map_err(|_| INVALID);
        let identity = [integer(&model["raceNumber"])?, integer(&model["carModel"])?];
        let grid = self.race_grid.as_ref().ok_or(INVALID)?;
        let mut header = grid.header()?;
        let start = grid.starting_car(identity, slot)?;
        let grid_position = start.progress;
        let steering = &start.sample["steeringReference"];
        let session = i32::try_from(integer(&steering["session"])?).map_err(|_| INVALID)?;
        let enabled =
            u8::try_from(integer(&steering["isSteeringEnabled"])?).map_err(|_| INVALID)?;
        let roster = self.g.read::<[u64; 3]>(self.engine + 8)?;
        if self.pre_race.is_none() {
            self.pre_race = Some(RaceMode::read(&self.g, self.engine)?);
        }
        let mut builder = WorldBuilder::new(self.g.vm, GAME, self.heap)?;
        checkpoint::CarRestore {
            builder: &mut builder,
            engine: self.engine,
            track: self.track,
            scratch: &mut self.restore_scratch,
        }
        .apply(
            (car, driver),
            &start.saved,
            &mut header,
            start.sample,
            grid_position,
            self.align_grid_control_time.then_some(grid_ms),
        )?;
        check(bridge_vehicle_start_command(self.g.vm, GAME, car, 0))?;
        self.g.write(self.engine + 0x220, session)?;
        self.g.write(self.engine + 0xa8, enabled)?;
        self.g.write(self.engine + 0x308, 0u8)?;
        self.g.write(car + 0x1182, 0u8)?;
        self.g
            .write(car + 0x61d8, u16::try_from(slot).map_err(|_| INVALID)?)?;
        self.g.write(car + 0x61dc, start.side)?;
        if self.g.read::<[u64; 3]>(self.engine + 8)? != roster
            || self.g.read::<u8>(car + 0x63c0)? != 0
        {
            return Err(INVALID);
        }
        if self.timing.is_some() {
            check(timing::bridge_simulator_timing_reset(self, id))?;
            self.timing
                .as_mut()
                .ok_or(INVALID)?
                .set_grid(id, grid_position)?;
        }
        if let Some(adapter) = &self.adapters {
            adapter.pit_launch(&self.g, id, None)?;
            // A late grid assignment can arrive without a change of phase.
            // Command 0 identifies the wait. Mode 1 also applies after green.
            let hold = self.formation.is_none_or(|f| f.command == 0);
            adapter.grid_hold(&self.g, id, hold)?;
            self.pit_exits.remove(&id);
        }
        self.parked.remove(&id);
        if let Some(f) = &self.formation {
            if matches!(f.command, 2 | 3) {
                check(bridge_vehicle_start_command(
                    self.g.vm, GAME, car, f.command,
                ))?;
            }
        }
        self.grid_slots.insert(id, slot);
        Ok(())
    }
    pub(in crate::installation) fn start_phase(
        &mut self,
        phase: u32,
        clock: f64,
        pole: f64,
    ) -> Result<()> {
        self.apply_phase(phase, clock, pole, false)
    }

    fn apply_phase(
        &mut self,
        phase: u32,
        clock: f64,
        pole: f64,
        close_on_signal: bool,
    ) -> Result<()> {
        let (delay, close) = self
            .race_grid
            .as_ref()
            .ok_or(INVALID)?
            .release_parameters()?;
        let previous = self.formation.unwrap_or_default();
        let mut next = previous
            .next(phase, clock, delay, close, pole)
            .ok_or(INVALID)?;
        if close_on_signal && (next.mode, next.command) == (5, 2) {
            next.mode = 6;
        }
        if self.pre_race.is_none() {
            self.pre_race = Some(RaceMode::read(&self.g, self.engine)?);
        }
        if self.formation.is_none() || next.mode != previous.mode {
            self.g.write(self.engine + 0x21c, i32::from(next.mode))?;
        }
        if self.formation.is_none() || next.command != previous.command {
            for id in self.grid_slots.keys() {
                if let Some(adapter) = &self.adapters {
                    adapter.grid_hold(&self.g, *id, next.command == 0)?;
                }
                let car = self.drivers.get(id).ok_or(INVALID)?.0;
                check(bridge_vehicle_start_command(
                    self.g.vm,
                    GAME,
                    car,
                    next.command,
                ))?;
            }
        }
        let start = first_green(&mut self.green_seen, phase, previous.mode);
        // Mode 1 also applies on the stationary grid. Require the start command.
        if self.formation.is_none()
            || (previous.mode, previous.command) != (next.mode, next.command)
        {
            if let Some(adapter) = &self.adapters {
                let green = (next.mode, next.command) == (1, 2);
                let mut starters = [0u8; 25];
                if start
                    && self
                        .spacing
                        .as_ref()
                        .is_some_and(|(_, table)| table[0][2] == crate::spacing::START)
                {
                    for &id in self.grid_slots.keys() {
                        if (1..=24).contains(&id)
                            && self.members.as_ref().is_some_and(|m| m.active(id))
                        {
                            starters[id as usize] = 1;
                        }
                    }
                }
                adapter.spacing_phase(&self.g, green, starters)?;
            }
        }
        self.formation = Some(next);
        Ok(())
    }
}
/// # Safety
/// Supply a local race reference directory as a readable UTF-16 slice.
#[no_mangle]
pub unsafe extern "C" fn bridge_simulator_grid_open(
    s: &mut Simulator,
    path: *const u16,
    n: usize,
) -> i32 {
    if path.is_null() || !(1..=32767).contains(&n) {
        return INVALID;
    }
    let dir = PathBuf::from(OsString::from_wide(slice::from_raw_parts(path, n)));
    status(s.open_grid(&dir))
}
#[no_mangle]
pub extern "C" fn bridge_simulator_grid_place(s: &mut Simulator, id: i32, slot: usize) -> i32 {
    status(s.place_on_grid(id, slot))
}
#[no_mangle]
pub extern "C" fn bridge_simulator_grid_end(s: &mut Simulator) -> i32 {
    status(s.end_grid())
}
#[no_mangle]
pub extern "C" fn bridge_simulator_race_phase(
    s: &mut Simulator,
    phase: u32,
    client_ms: f64,
    pole_position: f64,
) -> i32 {
    status(s.start_phase(phase, client_ms, pole_position))
}
