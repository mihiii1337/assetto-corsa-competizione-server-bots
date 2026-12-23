//! Apply a server-assigned race slot to an existing physical participant.
use super::*;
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

impl Simulator {
    pub(super) fn formation_progress(&self) -> Result<f64> {
        let (id, slot) = first_local_slot(&self.grid_slots).ok_or(INVALID)?;
        let car = self.drivers.get(&id).ok_or(INVALID)?.0;
        let position = self.g.read::<f32>(car + 0x5ff8)?;
        self.race_grid
            .as_ref()
            .ok_or(INVALID)?
            .formation_progress(slot, position.into())
    }

    pub(in crate::installation) fn end_grid(&mut self) -> Result<()> {
        if let Some(mode) = self.pre_race.as_ref() {
            self.g.write(self.engine + 0x21c, mode.driving)?;
            self.g.write(self.engine + 0x220, mode.session)?;
            self.g.write(self.engine + 0x308, mode.formation)?;
            self.g.write(self.engine + 0xa8, mode.steering)?;
        }
        self.pre_race = None;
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
        if self.epoch.is_none()
            || self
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
            start.progress,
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
        }
        if let Some(adapter) = &self.adapters {
            adapter.pit_launch(&self.g, id, None)?;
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
        let (delay, close) = self
            .race_grid
            .as_ref()
            .ok_or(INVALID)?
            .release_parameters()?;
        let previous = self.formation.unwrap_or_default();
        let next = previous
            .next(phase, clock, delay, close, pole)
            .ok_or(INVALID)?;
        if self.pre_race.is_none() {
            self.pre_race = Some(RaceMode::read(&self.g, self.engine)?);
        }
        if self.formation.is_none() || next.mode != previous.mode {
            self.g.write(self.engine + 0x21c, i32::from(next.mode))?;
        }
        if self.formation.is_none() || next.command != previous.command {
            for id in self.grid_slots.keys() {
                let car = self.drivers.get(id).ok_or(INVALID)?.0;
                check(bridge_vehicle_start_command(
                    self.g.vm,
                    GAME,
                    car,
                    next.command,
                ))?;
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
