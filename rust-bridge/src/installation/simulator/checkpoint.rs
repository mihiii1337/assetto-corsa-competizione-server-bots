//! Restore the cars and their driver inputs from the same validated session.
use super::*;
use crate::{
    checkpoint_json::game_json,
    reference_files::read,
    vehicle::*,
    world::{WorldBuilder, WorldEntry},
};
use serde_json::Value as Json;
pub(super) fn qualifying_circuit(header: &Json) -> Result<Circuit> {
    if header["sessionType"] != "Qualifying" {
        return Err(INVALID);
    }
    Circuit::from_id(header["trackName"].as_str().ok_or(INVALID)?).ok_or(INVALID)
}

fn f(v: &Json) -> Result<f64> {
    v.as_f64().filter(|n| n.is_finite()).ok_or(INVALID)
}
fn integer(v: &Json) -> Result<i32> {
    i32::try_from(v.as_i64().ok_or(INVALID)?).map_err(|_| INVALID)
}
fn flag(v: &Json) -> Result<u8> {
    match v {
        Json::Bool(b) => Ok((*b).into()),
        _ => u8::try_from(integer(v)?).map_err(|_| INVALID),
    }
}
fn numbers<const N: usize>(j: &Json, keys: [&str; N]) -> Result<[f64; N]> {
    let mut values = [0.; N];
    for (dst, key) in values.iter_mut().zip(keys) {
        *dst = f(&j[key])?;
    }
    Ok(values)
}
mod pits;
#[cfg(test)]
mod profile_tests;
pub(super) struct Saved {
    circuit: Circuit,
    pits: Option<Box<pits::Starts>>,
    entries: BTreeMap<(i32, i32), i32>,
    states: BTreeMap<i32, usize>,
    physics: Json,
    race: Json,
    drivers: Json,
}
impl Saved {
    fn body(&self, id: i32) -> Result<&Json> {
        self.physics["cars"]
            .get(usize::try_from(id).map_err(|_| INVALID)?)
            .ok_or(INVALID)
    }
    fn state(&self, id: i32) -> Result<&Json> {
        self.race["carStates"]
            .get(*self.states.get(&id).ok_or(INVALID)?)
            .ok_or(INVALID)
    }
    fn progress(&self, id: i32) -> Result<f64> {
        f(&self.state(id)?["carCache"]["lerpSplinePosition"])
    }
    fn stationary(&self, id: i32) -> Result<()> {
        let [x, y, z] = numbers(&self.body(id)?["body"]["velocity"], ["x", "y", "z"])?;
        if x.hypot(y).hypot(z) > 0.03 {
            return Err(INVALID);
        }
        Ok(())
    }
    fn waiting(&self, id: i32) -> Result<()> {
        self.stationary(id)?;
        let saved = self.body(id)?;
        if integer(&saved["ai"]["currentSpline"])? != 1
            || flag(&saved["isEngineIgnitionOn"])? != 0
            || integer(&self.state(id)?["aiCommand"])? != 4
        {
            return Err(INVALID);
        }
        Ok(())
    }
    // Driver inputs belong to the baseline identity. The pose and its header
    // come from one stationary observation. Timing belongs to the assigned box.
    fn car(&self, record: &Json, pit: Option<usize>) -> Result<(Json, &Json, f64, &Self)> {
        let key = (
            integer(&record["raceNumber"])?,
            integer(&record["carModel"])?,
        );
        let id = *self.entries.get(&key).ok_or(INVALID)?;
        let sample = &self.drivers["cars"][id.to_string()];
        if record["raceNumber"] != sample["raceNumber"]
            || record["carModel"] != sample["carModel"]
            || integer(&sample["carId"])? != id
        {
            return Err(INVALID);
        }
        let Some(slot) = pit else {
            return Ok((self.body(id)?.clone(), sample, self.progress(id)?, self));
        };
        let index = slot.checked_sub(1).ok_or(INVALID)?;
        let (source, owner, dest, progress) = if let Some(plan) = &self.pits {
            let (source, owner) = plan.driver(self, id)?;
            let (dest, progress) = plan.slot(index)?;
            (source, owner, dest, progress)
        } else {
            let target = i32::try_from(index).map_err(|_| INVALID)?;
            (
                self,
                id,
                crate::garage::position(&self.body(target)?["body"]).ok_or(INVALID)?,
                self.progress(target)?,
            )
        };
        source.waiting(owner)?;
        let mut saved = source.body(owner)?.clone();
        crate::garage::place(&mut saved, dest).ok_or(INVALID)?;
        Ok((saved, sample, progress, source))
    }
    fn header(&self) -> Result<serde_json::Map<String, Json>> {
        Ok(self
            .physics
            .as_object()
            .ok_or(INVALID)?
            .iter()
            .filter(|(k, _)| *k != "cars")
            .map(|(k, v)| (k.clone(), v.clone()))
            .collect())
    }
    fn load(path: &Path, circuit: Circuit) -> Result<Self> {
        let parent = path.parent().ok_or(INVALID)?;
        let root = parent.parent().ok_or(INVALID)?;
        let file = path.file_name().and_then(|n| n.to_str()).ok_or(INVALID)?;
        let number = file
            .strip_suffix("P.json")
            .filter(|s| !s.is_empty() && s.as_bytes().iter().all(u8::is_ascii_digit))
            .ok_or(INVALID)?;
        let race = format!("{number}R.json");
        let header = game_json(&read(parent.join(format!("{number}H.json"))).map_err(|_| INVALID)?)
            .map_err(|_| INVALID)?;
        if qualifying_circuit(&header)? != circuit {
            return Err(INVALID);
        }
        let manifest: BTreeMap<String, String> = serde_json::from_slice(
            &read(root.join("driver-checkpoint-hashes.private.json")).map_err(|_| INVALID)?,
        )
        .map_err(|_| INVALID)?;
        let bound = |p: &Path, key: &str| -> Result<Json> {
            let bytes = read(p).map_err(|_| INVALID)?;
            if manifest.get(key) != Some(&format!("{:x}", Sha256::digest(&bytes))) {
                return Err(INVALID);
            }
            game_json(&bytes).map_err(|_| INVALID)
        };
        let drivers = bound(&root.join("drivers.private.json"), "drivers.private.json")?;
        if drivers["checkpoint"] != race
            || drivers["track"] != circuit.name()
            || drivers["session"] != "Qualifying"
        {
            return Err(INVALID);
        }
        let race = bound(&parent.join(&race), &race)?;
        Self::from_parts(circuit, bound(path, file)?, race, drivers)
    }
    fn from_parts(circuit: Circuit, physics: Json, race: Json, drivers: Json) -> Result<Self> {
        let mut entries = BTreeMap::new();
        for e in race["officialTiming"]["entryList"]
            .as_array()
            .ok_or(INVALID)?
        {
            let key = (integer(&e["raceNumber"])?, integer(&e["carModel"])?);
            if entries.insert(key, integer(&e["carId"])?).is_some() {
                return Err(INVALID);
            }
        }
        let mut states = BTreeMap::new();
        for (i, row) in race["carStates"]
            .as_array()
            .ok_or(INVALID)?
            .iter()
            .enumerate()
        {
            if states.insert(integer(&row["carId"])?, i).is_some() {
                return Err(INVALID);
            }
        }
        Ok(Self {
            circuit,
            entries,
            states,
            physics,
            pits: None,
            race,
            drivers,
        })
    }
}
// The race reference and the running session can have different clocks.
// A control time in the future can limit steering through the formation.
// Only move a recorded past event that would be in the future on this grid.
fn control_time(steering: &Json, grid_ms: Option<f64>) -> Result<f64> {
    let event = f(&steering["controls"]["0x6078"])?;
    let Some(now) = grid_ms else {
        return Ok(event);
    };
    if !now.is_finite() || now < 0. {
        return Err(INVALID);
    }
    if event <= now {
        return Ok(event);
    }
    let recorded = f(&steering["simulationTime"])?;
    if event > recorded {
        return Ok(event);
    }
    Ok((now - (recorded - event)).max(0.))
}

#[test]
fn keep_the_age_of_a_grid_control_from_a_later_clock() {
    let sample = serde_json::json!({"simulationTime": 12000., "controls": {"0x6078": 11500.}});
    assert_eq!(control_time(&sample, Some(9000.)), Ok(8500.));
    assert_eq!(control_time(&sample, Some(250.)), Ok(0.));
    assert_eq!(control_time(&sample, Some(11500.)), Ok(11500.));
    assert_eq!(control_time(&sample, Some(13000.)), Ok(11500.));
    assert_eq!(control_time(&sample, None), Ok(11500.));
    assert!(control_time(&sample, Some(f64::NAN)).is_err());
    assert!(control_time(&sample, Some(-1.)).is_err());
}

#[test]
fn do_not_infer_an_event_from_an_unknown_time() {
    let mut sample = serde_json::json!({"simulationTime": 1000., "controls": {"0x6078": 0.}});
    assert_eq!(control_time(&sample, Some(500.)), Ok(0.));
    sample["controls"]["0x6078"] = Json::from(1000.);
    assert_eq!(control_time(&sample, Some(500.)), Ok(500.));
    sample["controls"]["0x6078"] = Json::from(1500.);
    assert_eq!(control_time(&sample, Some(500.)), Ok(1500.));
    sample["simulationTime"] = Json::Null;
    assert!(control_time(&sample, Some(500.)).is_err());
    assert_eq!(control_time(&sample, None), Ok(1500.));
}

pub(super) struct CarRestore<'a> {
    pub(super) builder: &'a mut WorldBuilder,
    pub(super) engine: u64,
    pub(super) track: u64,
    pub(super) scratch: &'a mut Option<Buffers>,
}
impl CarRestore<'_> {
    pub(super) fn apply(
        &mut self,
        (car, driver): (u64, u64),
        saved: &Json,
        header: &mut serde_json::Map<String, Json>,
        sample: &Json,
        progress: f64,
        grid_ms: Option<f64>,
    ) -> Result<()> {
        let steering = &sample["steeringReference"];
        let control_ms = control_time(steering, grid_ms)?;
        let g = Guest::new(self.builder.g.vm, GAME)?;
        let ignition = &saved["drivetrain"];
        let values = numbers(
            ignition,
            [
                "engineVel",
                "driveVel",
                "outShaftLVel",
                "outShaftRVel",
                "rootVel",
                "engineLifeLeft",
            ],
        )?;
        check(bridge_vehicle_ignition(
            g.vm,
            GAME,
            car,
            integer(&ignition["currentGearIndex"])?,
            flag(&saved["isEngineIgnitionOn"])?,
            &values,
        ))?;
        header.insert("cars".into(), Json::Array(vec![saved.clone()]));
        let blob = serde_json::to_vec(header).map_err(|_| INVALID)?;
        if self
            .scratch
            .as_ref()
            .is_none_or(|b| b.capacity <= blob.len() as u64)
        {
            let cap = (blob.len() + 1)
                .checked_next_power_of_two()
                .ok_or(INVALID)?;
            *self.scratch = Some(Buffers {
                content: self.builder.allocate(cap)?,
                capacity: cap as u64,
                string: self.builder.allocate(32)?,
                view: self.builder.allocate(48)?,
                cars: self.builder.allocate(16)?,
            });
        }
        let buffers = self.scratch.as_ref().ok_or(INVALID)?;
        let mut result = Verified::default();
        unsafe {
            check(bridge_vehicle_restore(
                g.vm,
                GAME,
                self.engine,
                car,
                buffers,
                blob.as_ptr(),
                blob.len(),
                &mut result,
            ))?;
        }
        let reference = &steering["driver"];
        let op = &sample["driverFields"];
        let [vx, vy, vz] = numbers(&saved["body"]["velocity"], ["x", "y", "z"])?;
        let switches = [
            flag(&reference["0x1e1"])?,
            flag(&reference["0x198"])?,
            flag(&reference["0x428"])?,
        ];
        let state = DriverSetup {
            track_position: progress as f32,
            speed: vx.hypot(vy).hypot(vz) as f32,
            steering: numbers(
                reference,
                ["0x2a8", "0x2ac", "0x2b0", "0x2b4", "0x204", "0x84", "0x18"],
            )?
            .map(|v| v as f32),
            mode: integer(&reference["0x214"])?,
            switches,
            operating: numbers(op, ["0x1c", "0x418", "0x90", "0xe4", "0xe8"])?.map(|v| v as f32),
            pressure: f(&op["0x3c8"])?,
        };
        check(bridge_driver_setup(
            g.vm, GAME, car, driver, self.track, &state,
        ))?;
        g.write(car + 0x68, f(&steering["controls"]["0x68"])? as f32)?;
        g.write(car + 0x6078, control_ms)?;
        Ok(())
    }
}
impl Simulator {
    pub(in crate::installation) fn restore_field(&mut self, file: &Path) -> Result<()> {
        self.restore_session(file, None)
    }
    pub(in crate::installation) fn restore_session(
        &mut self,
        file: &Path,
        pits: Option<&BTreeMap<i32, usize>>,
    ) -> Result<()> {
        if self.epoch.is_some() || self.drivers.is_empty() {
            return Err(INVALID);
        }
        if pits.is_some() && self.circuit != Circuit::Misano {
            // The original C call supplies one stationary checkpoint only.
            return Err(INVALID);
        }
        let s = Saved::load(file, self.circuit)?;
        let cars = s.physics["cars"].as_array().ok_or(INVALID)?;
        if let Some(pits) = pits {
            let occupied: std::collections::BTreeSet<_> = pits.values().collect();
            if !pits.keys().eq(self.drivers.keys())
                || occupied.len() != pits.len()
                || pits.values().any(|slot| !(1..=cars.len()).contains(slot))
            {
                return Err(INVALID);
            }
        }
        let mut header = s.header()?;
        let mut b = WorldBuilder::new(self.g.vm, GAME, self.heap)?;
        let mut field = Vec::with_capacity(self.drivers.len());
        let mut epoch = None;
        for (&id, &(car, driver)) in &self.drivers {
            let record = self.models.get(&id).ok_or(INVALID)?;
            let (saved, sample, progress, _) = s.car(record, pits.map(|slots| slots[&id]))?;
            CarRestore {
                builder: &mut b,
                engine: self.engine,
                track: self.track,
                scratch: &mut self.restore_scratch,
            }
            .apply((car, driver), &saved, &mut header, sample, progress, None)?;
            let steering = &sample["steeringReference"];
            if pits.is_some() {
                self.g.write(car + 0x1182, 0u8)?;
                self.g.call(0x347f320, &[car, 4], &[], &[])?;
                self.parked.insert(id);
            }
            let time = f(&steering["simulationTime"])?;
            if epoch.is_none() {
                epoch = Some(time);
                self.g.write(self.engine + 0x38, time)?;
                // Validate the sampled paused qualifying state before applying
                // the original runtime's resume transition below.
                flag(&steering["isSteeringEnabled"])?;
                integer(&steering["session"])?;
            }
            let wrapper = self.g.read::<u64>(car + 0xf10)?;
            field.push(WorldEntry {
                car,
                driver,
                chassis: self.g.read::<u64>(wrapper + 8)?,
            });
        }
        b.register(self.engine, &field)?;
        self.members = Some(super::membership::Members::new(self, &field)?);
        self.g.call(0x38d20b0, &[1], &[], &[])?;
        if self.g.reg_bits(35)? != 1 {
            return Err(INVALID);
        }
        self.g.write(self.engine + 0xa8, 1u8)?;
        self.g.write(self.engine + 0x220, 2i32)?;
        self.g.call(0x774280, &[], &[], &[])?;
        let scale = f64::from(self.g.read::<f32>(GAME + 0x51fddec)?);
        let expected = 127. / 301f64.log10();
        if !scale.is_finite() || (scale - expected).abs() > 1e-6 * expected {
            return Err(INVALID);
        }
        self.motion_buffers = Some((b.allocate(64)?, b.allocate(256)?));
        self.epoch = epoch;
        if pits.is_some() {
            self.pit_reference = Some(s);
        }
        Ok(())
    }
    pub(in crate::installation) fn garage_reference(&mut self, file: &Path) -> Result<()> {
        self.profile_garages(file, file)
    }
    pub(in crate::installation) fn profile_garages(
        &mut self,
        file: &Path,
        early: &Path,
    ) -> Result<()> {
        let mut saved = Saved::load(file, self.circuit)?;
        match self.circuit {
            Circuit::Misano if early != file => return Err(INVALID),
            Circuit::Misano => (),
            _ => saved.pits = Some(Box::new(pits::Starts::load(&saved, file, early)?)),
        }
        for id in self.drivers.keys() {
            saved.car(self.models.get(id).ok_or(INVALID)?, Some(1))?;
        }
        self.pit_reference = Some(saved);
        Ok(())
    }
    pub(in crate::installation) fn park(&mut self, id: i32, slot: usize) -> Result<()> {
        if self.epoch.is_none() {
            return Err(INVALID);
        }
        let (car, driver) = *self.drivers.get(&id).ok_or(INVALID)?;
        let source = self.pit_reference.as_ref().ok_or(INVALID)?;
        let (saved, sample, progress, physical) =
            source.car(self.models.get(&id).ok_or(INVALID)?, Some(slot))?;
        let roster = self.g.read::<[u64; 3]>(self.engine + 8)?;
        let time = self.g.read::<u64>(self.engine + 0x38)?;
        let mut b = WorldBuilder::new(self.g.vm, GAME, self.heap)?;
        CarRestore {
            builder: &mut b,
            engine: self.engine,
            track: self.track,
            scratch: &mut self.restore_scratch,
        }
        .apply(
            (car, driver),
            &saved,
            &mut physical.header()?,
            sample,
            progress,
            None,
        )?;
        self.g.write(car + 0x1182, 0u8)?;
        self.g.call(0x347f320, &[car, 4], &[], &[])?;
        if self.g.read::<u64>(self.engine + 0x38)? != time
            || self.g.read::<[u64; 3]>(self.engine + 8)? != roster
            || self.g.read::<u8>(car + 0x63c0)? != 4
        {
            return Err(INVALID);
        }
        self.parked.insert(id);
        if let Some(adapter) = &self.adapters {
            adapter.pit_launch(&self.g, id, None)?;
            self.pit_exits.remove(&id);
        }
        self.grid_slots.remove(&id);
        if self.timing.is_some() {
            check(super::timing::bridge_simulator_timing_reset(self, id))?;
        }
        Ok(())
    }
    pub(in crate::installation) fn depart(&mut self, id: i32) -> Result<()> {
        if self.epoch.is_none()
            || !self.parked.contains(&id)
            || !self.members.as_ref().is_some_and(|m| m.active(id))
        {
            return Err(INVALID);
        }
        let &(car, driver) = self.drivers.get(&id).ok_or(INVALID)?;
        check(bridge_vehicle_depart(self.g.vm, GAME, car, driver))?;
        if let Some(adapter) = &self.adapters {
            adapter.pit_launch(&self.g, id, Some(self.position(id)?))?;
            if self.circuit == Circuit::Cota && self.timing.is_some() {
                adapter.pit_lane(&self.g, id, true)?;
                self.pit_exits.insert(id, Default::default());
            }
        }
        self.parked.remove(&id);
        Ok(())
    }
    pub(in crate::installation) fn step(&mut self) -> Result<()> {
        let tick = self.tick.checked_add(1).ok_or(INVALID)?;
        let epoch = self.epoch.ok_or(INVALID)?;
        if self.members.as_ref().ok_or(INVALID)?.moving_field() {
            check(crate::bridge_step(
                self.g.vm,
                GAME,
                self.engine,
                tick,
                epoch,
            ))?;
        }
        self.tick = tick;
        let scheduled = tick % 12 == 6;
        self.events.step(scheduled, |state, limit| {
            check(crate::events::bridge_events_clear(
                self.g.vm, GAME, state, limit,
            ))
        })?;
        if scheduled {
            if let Some(backend) = &self.adapters {
                backend.verify(&self.g)?;
            }
        }
        Ok(())
    }
    pub(in crate::installation) fn position(&self, id: i32) -> Result<[f64; 3]> {
        let car = self.drivers.get(&id).ok_or(INVALID)?.0;
        Self::body_position(&self.g, car)
    }
    pub(super) fn body_position(g: &Guest, car: u64) -> Result<[f64; 3]> {
        let wrapper = g.read::<u64>(car + 0xf10)?;
        let body = g.read::<u64>(wrapper + 8)?;
        g.read(body + 0x138)
    }
    pub(in crate::installation) fn motion(
        &self,
        id: i32,
        connection: u16,
        slot: u16,
        sequence: u8,
        stamp: u32,
    ) -> Result<[u8; 68]> {
        let &(car, _) = self.drivers.get(&id).ok_or(INVALID)?;
        let (buffer, payload) = self.motion_buffers.ok_or(INVALID)?;
        let args = crate::Writer {
            buffer,
            payload,
            car,
            connection: connection.into(),
            slot: slot.into(),
            sequence: sequence.into(),
            stamp,
            ping: 0,
        };
        let mut bytes = [0; 68];
        unsafe {
            check(crate::bridge_motion(self.g.vm, GAME, &args, &mut bytes))?;
        }
        if bytes[0] != 0x1e
            || bytes[1..3] != connection.to_le_bytes()
            || bytes[3..5] != slot.to_le_bytes()
            || bytes[5] != sequence
            || bytes[6..10] != stamp.to_le_bytes()
        {
            return Err(INVALID);
        }
        Ok(bytes)
    }
}
/// # Safety
/// Supply the supported local checkpoint path as UTF-16 after creating the
/// intended drivers. Discard a world whose restoration fails.
#[no_mangle]
pub unsafe extern "C" fn bridge_simulator_restore(
    world: &mut Simulator,
    path: *const u16,
    n: usize,
) -> i32 {
    if path.is_null() || !(1..=32767).contains(&n) {
        return INVALID;
    }
    status(
        world.restore_field(&PathBuf::from(OsString::from_wide(slice::from_raw_parts(
            path, n,
        )))),
    )
}
#[no_mangle]
pub extern "C" fn bridge_simulator_step(world: &mut Simulator) -> i32 {
    status(world.step())
}
/// # Safety
/// Pass one server-assigned pit slot per constructed car and a readable path to
/// the local stationary qualifying save. Discard the world if restoration fails.
#[no_mangle]
pub unsafe extern "C" fn bridge_simulator_garages(
    world: &mut Simulator,
    path: *const u16,
    n: usize,
    slots: *const [i32; 2],
    count: usize,
) -> i32 {
    status((|| {
        if path.is_null()
            || !(1..=32767).contains(&n)
            || slots.is_null()
            || !(1..=24).contains(&count)
        {
            return Err(INVALID);
        }
        let file = PathBuf::from(OsString::from_wide(slice::from_raw_parts(path, n)));
        let mut assignment = BTreeMap::new();
        for &[id, slot] in slice::from_raw_parts(slots, count) {
            if assignment
                .insert(id, usize::try_from(slot).map_err(|_| INVALID)?)
                .is_some()
            {
                return Err(INVALID);
            }
        }
        world.restore_session(&file, Some(&assignment))
    })())
}
#[no_mangle]
pub extern "C" fn bridge_simulator_depart(world: &mut Simulator, id: i32) -> i32 {
    status(world.depart(id))
}
#[no_mangle]
pub extern "C" fn bridge_simulator_position(world: &Simulator, id: i32, out: &mut [f64; 3]) -> i32 {
    status(world.position(id).map(|p| *out = p))
}
#[no_mangle]
pub extern "C" fn bridge_simulator_motion(
    world: &mut Simulator,
    id: i32,
    connection: u16,
    slot: u16,
    sequence: u8,
    stamp: u32,
    out: &mut [u8; 68],
) -> i32 {
    status(
        world
            .motion(id, connection, slot, sequence, stamp)
            .map(|bytes| *out = bytes),
    )
}
/// # Safety
/// Supply a local stationary qualifying checkpoint as a readable UTF-16 slice.
#[no_mangle]
pub unsafe extern "C" fn bridge_simulator_garage_reference(
    world: &mut Simulator,
    path: *const u16,
    n: usize,
) -> i32 {
    if path.is_null() || !(1..=32767).contains(&n) {
        return INVALID;
    }
    status(
        world.garage_reference(&PathBuf::from(OsString::from_wide(slice::from_raw_parts(
            path, n,
        )))),
    )
}
#[no_mangle]
pub extern "C" fn bridge_simulator_park(world: &mut Simulator, id: i32, slot: usize) -> i32 {
    status(world.park(id, slot))
}

#[cfg(test)]
mod pit_checks {
    use super::*;

    /// Repeat the reported Misano pit exit in isolation. This is a diagnostic
    /// comparison, so record distance and position, not a fabricated lap result.
    #[test]
    #[ignore = "Requires installed simulator, Misano saves and scene cache"]
    fn compare_isolated_box_departures() {
        let _world = super::super::OFFLINE_WORLD
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        let file = |k: &str| PathBuf::from(std::env::var_os(k).unwrap());
        let mut w = Simulator::open(&file("ACC_BOT_TEST_GAME")).unwrap();
        w.scene(&file("ACC_BOT_TEST_SCENE")).unwrap();
        let mut trials = Vec::new();
        for number in [113u16, 28] {
            let id = *w
                .models
                .iter()
                .find(|(_, m)| m["raceNumber"] == number)
                .unwrap()
                .0;
            w.construct_driver(id).unwrap();
            trials.push((number, id));
        }
        w.restore_field(&file("ACC_BOT_TEST_CHECKPOINT")).unwrap();
        w.garage_reference(&file("ACC_BOT_TEST_GARAGE")).unwrap();
        w.accelerate().unwrap();
        w.prepare_governor().unwrap();
        for _ in 0..960 {
            w.step().unwrap();
        }
        for &(_, id) in &trials {
            w.set_member(id, false).unwrap();
        }
        for (number, id) in trials {
            for slot in [23, 1] {
                w.park(id, slot).unwrap();
                w.set_member(id, true).unwrap();
                for _ in 0..140 {
                    w.step().unwrap();
                }
                let origin = w.position(id).unwrap();
                w.depart(id).unwrap();
                let mut past = origin;
                for tick in 1..=12000 {
                    w.step().unwrap();
                    if tick == 10000 {
                        past = w.position(id).unwrap();
                    }
                }
                let end = w.position(id).unwrap();
                let dist =
                    |p: [f64; 3]| (0..3).map(|i| (p[i] - end[i]).powi(2)).sum::<f64>().sqrt();
                assert!(end.iter().all(|n| n.is_finite()));
                println!("isolated #{number} slot {slot} at 30 s: displacement {:.2} m, in last 5 s {:.2} m, xyz {end:?}",dist(origin),dist(past));
                w.set_member(id, false).unwrap();
            }
        }
    }
}
