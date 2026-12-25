//! Bind the project's freestanding Rust math, field and formation adapters
//! into the private simulator before attaching the Windows physics processor.
use super::*;
use crate::physics_cpu::*;
use std::collections::BTreeSet;

struct Module(BTreeMap<String, u64>);
impl Module {
    fn map(p: &mut WorldPages, data: &[u8], base: u64, exports: &str) -> Result<Self> {
        let pe = PE::parse(data).map_err(|_| INVALID)?;
        if pe.image_base != base || !pe.imports.is_empty() {
            return Err(INVALID);
        }
        let symbols: BTreeMap<_, _> = pe
            .exports
            .iter()
            .map(|e| {
                if e.reexport.is_some() {
                    return Err(INVALID);
                }
                Ok((e.name.ok_or(INVALID)?.to_owned(), base + e.rva as u64))
            })
            .collect::<Result<_>>()?;
        if exports.split_whitespace().collect::<BTreeSet<_>>()
            != symbols.keys().map(String::as_str).collect()
        {
            return Err(INVALID);
        }
        image(p, &pe, data, base)?;
        Ok(Self(symbols))
    }
    fn at(&self, s: &str) -> Result<u64> {
        self.0.get(s).copied().ok_or(INVALID)
    }
}
pub(super) struct Adapters {
    field: Module,
    race: Module,
    graph: u64,
    spacing: Option<f64>,
    // The network provider owns these objects. Retain just the car and body
    // handles so a local join can rebuild both lists before the next step.
    remote: Option<RemoteView>,
    pub(super) contact_epoch: u64,
}
struct RemoteView {
    storage: u64,
    cars: Vec<(u64, u64)>,
}
impl Adapters {
    pub(super) fn install(s: &mut Simulator) -> Result<Self> {
        let p = unsafe { s.pages.as_mut() }.ok_or(INVALID)?;
        let field = Module::map(
            p,
            include_bytes!(concat!(env!("OUT_DIR"), "/field.dll")),
            0x26a000000,
            include_str!("../../../../rust-guest/field.exports"),
        )?;
        let race = Module::map(
            p,
            include_bytes!(concat!(env!("OUT_DIR"), "/race.dll")),
            0x26c000000,
            include_str!("../../../../rust-guest/race.exports"),
        )?;
        let slot = |name: &str| -> Result<u64> {
            p.game_imports
                .iter()
                .find(|i| i.name == name)
                .map(|i| i.slot)
                .ok_or(INVALID)
        };
        let g = &s.g;
        let power = slot("powf")?;
        g.write(field.at("field_guest_pow")?, s.crt_pow)?;
        g.write(field.at("field_host_pow")?, g.read::<u64>(power)?)?;
        let tls = slot("TlsGetValue")?;
        let platform = unsafe { s.platform.as_ref() }.ok_or(INVALID)?;
        let [key, val] = platform.physics_tls()?;
        g.write(
            field.at("field_tls_id")?,
            u32::try_from(key).map_err(|_| INVALID)?,
        )?;
        g.write(field.at("field_tls_value")?, val)?;
        g.write(field.at("field_previous_tls")?, g.read::<u64>(tls)?)?;
        let counter = slot("QueryPerformanceCounter")?;
        g.write(field.at("field_original_counter")?, g.read::<u64>(counter)?)?;
        let graph = field.at("field_contact_graph")?;
        g.write(
            graph,
            [GAME + 0x345802f, GAME + 0x34c7dd2, GAME + 0x47946e0],
        )?;
        let heap = g.read::<u64>(GAME + 0x122e5b6 + 0x3e19ea2)?;
        let vtable = g.read::<u64>(heap)?;
        for (off, previous, current) in [
            (0x10, "field_previous_alloc", "field_allocate"),
            (0x30, "field_previous_free", "field_deallocate"),
        ] {
            g.write(field.at(previous)?, g.read::<u64>(vtable + off)?)?;
            g.write(vtable + off, field.at(current)?)?;
        }
        for (addr, target) in [
            (tls, "field_get_tls"),
            (slot("GetAsyncKeyState")?, "field_key_state"),
            (power, "field_pow"),
            (counter, "field_query_counter"),
        ] {
            g.write(addr, field.at(target)?)?;
        }
        let cpp = unsafe { s.cpp.as_ref() }.ok_or(INVALID)?;
        g.write(race.at("race_random_state")?, cpp.random_state())?;
        g.write(slot("rand")?, race.at("race_random")?)?;
        g.write(race.at("race_original_controls")?, GAME + 0x3485020)?;
        g.write(race.at("race_group_rule")?, GAME + 0x3472990)?;
        for (&id, reference) in &s.approaches {
            if !(1..=24).contains(&id) {
                return Err(INVALID);
            }
            let stride = std::mem::size_of::<crate::approach::Zones>() as u64;
            g.write(race.at("approach_curves")? + stride * id as u64, *reference)?;
        }
        if let Some((_, windows)) = s.spacing {
            g.write(race.at("spacing_windows")?, windows)?;
        }
        let mut adapter = Self {
            spacing: s.spacing.map(|(length, _)| length),
            field,
            race,
            graph,
            remote: None,
            contact_epoch: 0,
        };
        adapter.sync_roster(g, s.engine)?;
        Ok(adapter)
    }
    pub(super) fn sync_roster(&mut self, g: &Guest, engine: u64) -> Result<()> {
        let owned @ [begin, end, cap] = g.read::<[u64; 3]>(engine + 8)?;
        let size = end.checked_sub(begin).ok_or(INVALID)?;
        let cars = size / 8;
        let remote = self.remote.as_ref().map_or(0, |v| v.cars.len());
        if end > cap || size > 25 * 8 || size % 8 != 0 || cars as usize + remote > 64 {
            return Err(INVALID);
        }
        g.write(self.graph + 24, [cars as u32, remote as u32])?;
        let mut active = [[0u64; 2]; 25];
        for i in 0..cars {
            let car = g.read::<u64>(begin + 8 * i)?;
            let shape = g.read::<u64>(car + 0xf10)?;
            let body = g.read::<u64>(shape + 8)?;
            g.write(self.graph + 32 + 8 * i, body)?;
            active[i as usize] = [car, body];
        }
        if self.spacing.is_some() {
            // Publish only the active simulation cars. The game driver handles network cars.
            g.write(self.race.at("spacing_field")?, active)?;
            self.reset_spacing(g)?;
        }
        if let Some(view) = &self.remote {
            self.write_view(g, engine, owned, view)?;
            self.contact_epoch = self.contact_epoch.wrapping_add(1);
        }
        Ok(())
    }
    #[cfg(test)]
    pub(super) fn start_flags(&self, g: &Guest) -> Result<[u8; 25]> {
        g.read(self.race.at("spacing_start")?)
    }
    #[cfg(test)]
    pub(super) fn spacing_data(&self) -> Result<(u64, u64)> {
        Ok((
            self.race.at("spacing_length")?,
            self.race.at("spacing_lift")?,
        ))
    }
    #[cfg(test)]
    pub(super) fn follow_address(&self) -> Result<u64> {
        self.race.at("spacing_follow")
    }
    #[cfg(test)]
    pub(super) fn grid_brakes(&self, g: &Guest) -> Result<[u8; 25]> {
        g.read(self.race.at("grid_hold")?)
    }
    pub(super) fn grid_hold(&self, g: &Guest, id: i32, hold: bool) -> Result<()> {
        if !(1..=24).contains(&id) {
            return Err(INVALID);
        }
        g.write(self.race.at("grid_hold")? + id as u64, u8::from(hold))
    }
    pub(super) fn cancel_start(&self, g: &Guest, id: i32) -> Result<()> {
        if !(1..=24).contains(&id) {
            return Ok(());
        }
        self.grid_hold(g, id, false)?;
        if self.spacing.is_some() {
            g.write(self.race.at("spacing_start")? + id as u64, 0u8)?;
        }
        Ok(())
    }
    fn reset_spacing(&self, g: &Guest) -> Result<()> {
        g.write(self.race.at("spacing_lift")?, [0f32; 25])?;
        g.write(
            self.race.at("spacing_follow")?,
            [0u8; std::mem::size_of::<[crate::spacing::Follow; 25]>()],
        )
    }
    pub(super) fn spacing_phase(&self, g: &Guest, green: bool, starters: [u8; 25]) -> Result<()> {
        if let Some(length) = self.spacing {
            g.write(self.race.at("spacing_start")?, starters)?;
            self.reset_spacing(g)?;
            g.write(
                self.race.at("spacing_length")?,
                if green { length } else { 0. },
            )?;
        }
        Ok(())
    }
    pub(super) fn limit(&self, g: &Guest, kmh: f64) -> Result<()> {
        g.write(self.race.at("race_limit_kmh")?, kmh)
    }
    pub(super) fn formation_gap(&self, g: &Guest, demand: [f32; 25]) -> Result<()> {
        g.write(self.race.at("formation_gap")?, demand)
    }
    pub(super) fn approach(&self, g: &Guest, id: i32, active: bool) -> Result<()> {
        if !(1..=24).contains(&id) {
            return Err(INVALID);
        }
        g.write(
            self.race.at("approach_enabled")? + id as u64,
            u8::from(active),
        )
    }
    pub(super) fn pit_lane(&self, g: &Guest, id: i32, active: bool) -> Result<()> {
        if !(1..=24).contains(&id) {
            return Err(INVALID);
        }
        g.write(
            self.race.at("pit_lane_limited")? + id as u64,
            u8::from(active),
        )
    }
    #[cfg(test)]
    pub(super) fn pit_lane_flag(&self, g: &Guest, id: i32) -> Result<u8> {
        if !(1..=24).contains(&id) {
            return Err(INVALID);
        }
        g.read(self.race.at("pit_lane_limited")? + id as u64)
    }
    pub(super) fn pit_launch(&self, g: &Guest, id: i32, origin: Option<[f64; 3]>) -> Result<()> {
        if !(1..=24).contains(&id) {
            return Err(INVALID);
        }
        self.cancel_start(g, id)?;
        if origin.is_none() {
            self.pit_lane(g, id, false)?;
        }
        let value = match origin {
            Some([x, y, z]) if x.is_finite() && y.is_finite() && z.is_finite() => [21., x, y, z],
            Some(_) => return Err(INVALID),
            None => [0.; 4],
        };
        g.write(self.race.at("pit_launch_limits")? + 32 * id as u64, value)
    }
    pub(super) fn close_data(&self) -> Result<u64> {
        self.race.at("race_close_speeds")
    }
    fn race_handler(&self) -> Result<u64> {
        self.race.at("race_limited_controls")
    }
    pub(super) fn set_remote(
        &mut self,
        g: &Guest,
        engine: u64,
        storage: u64,
        cars: Vec<(u64, u64)>,
    ) -> Result<()> {
        // Keep an empty view after the last opponent leaves. Drivers that
        // later become active must also return to the normal control handler.
        self.remote = Some(RemoteView { storage, cars });
        self.sync_roster(g, engine)
    }
    fn write_view(&self, g: &Guest, engine: u64, owned: [u64; 3], view: &RemoteView) -> Result<()> {
        let n = (owned[1] - owned[0]) / 8;
        let storage = view.storage;
        let others = &view.cars;
        for i in 0..n {
            g.write(storage + i * 8, g.read::<u64>(owned[0] + i * 8)?)?;
        }
        for (i, &(car, body)) in others.iter().enumerate() {
            g.write(storage + 8 * (n + i as u64), car)?;
            g.write(self.graph + 32 + 64 * 8 + 8 * i as u64, body)?;
        }
        g.write(self.contact_base(), 0u64)?;
        g.write(self.contact_base() + 20, [0u32; 4096])?;
        g.write(
            self.field.at("field_original_controls")?,
            self.race.at("race_field_controls")?,
        )?;
        g.write(self.field.at("field_engine_cars")?, engine + 8)?;
        g.write(self.field.at("field_owned")?, owned)?;
        g.write(
            self.field.at("field_perceived")?,
            [
                storage,
                storage + 8 * (n + others.len() as u64),
                storage + 512,
            ],
        )?;
        for i in 0..n {
            let car = g.read::<u64>(owned[0] + i * 8)?;
            let driver = g.read::<u64>(car + 0x6230)?;
            let table = g.read::<u64>(driver)?;
            let limited = self.race_handler()?;
            let perceive = self.field.at("field_acquire_controls")?;
            let current = g.read::<u64>(table + 8)?;
            if current != limited && current != perceive {
                return Err(INVALID);
            }
            g.write(
                table + 8,
                if others.is_empty() { limited } else { perceive },
            )?;
        }
        Ok(())
    }
    pub(super) fn contact_base(&self) -> u64 {
        self.graph + 32 + 2 * 64 * 8
    }
    pub(super) fn view_count(&self, g: &Guest) -> Result<u64> {
        g.read(self.field.at("field_perceptions")?)
    }
    #[cfg(test)]
    pub(super) fn contact_graph(&self) -> u64 {
        self.graph
    }
    #[cfg(test)]
    pub(super) fn roster_counts(&self, g: &Guest) -> Result<[u32; 2]> {
        g.read(self.graph + 24)
    }
    pub(super) fn verify(&self, g: &Guest) -> Result<()> {
        let cache = g.read::<u32>(self.field.at("field_cache_error")?)?;
        let perception = g.read::<u32>(self.field.at("field_perception_error")?)?;
        let contacts = g.read::<u32>(self.contact_base() + 16)?;
        let limit = g.read::<f64>(self.race.at("race_limit_kmh")?)?;
        if cache != 0 || perception != 0 || contacts != 0 || !limit.is_finite() {
            eprintln!("Physics guard triggered: cache={cache}, perception={perception}, contacts={contacts}, limit={limit}");
            return Err(INVALID);
        }
        Ok(())
    }
}
impl Simulator {
    // Allocate once, before driving. A zero limit leaves the stock inputs unchanged.
    pub(super) fn prepare_governor(&mut self) -> Result<()> {
        let adapter = self.adapters.as_ref().ok_or(INVALID)?;
        let handler = adapter.race_handler()?;
        let mut copied = BTreeMap::new();
        let mut builder = crate::world::WorldBuilder::new(self.g.vm, GAME, self.heap)?;
        for &(_, driver) in self.drivers.values() {
            let table = self.g.read::<u64>(driver)?;
            if table < 8 || self.g.read::<u64>(table + 8)? != GAME + 0x3485020 {
                return Err(INVALID);
            }
            let saved = match copied.get(&table) {
                Some(&v) => v,
                None => {
                    let p = builder.allocate(0x108)? + 8;
                    self.g
                        .write(p - 8, self.g.read::<[u8; 0x108]>(table - 8)?)?;
                    self.g.write(p + 8, handler)?;
                    copied.insert(table, p);
                    p
                }
            };
            self.g.write(driver, saved)?;
        }
        Ok(())
    }
    pub(in crate::installation) fn accelerate(&mut self) -> Result<()> {
        if self.epoch.is_none() || self.tick != 0 || !self.cpu.is_null() || self.adapters.is_some()
        {
            return Err(INVALID);
        }
        self.adapters = Some(Adapters::install(self)?);
        let pages = unsafe { self.pages.as_ref() }.ok_or(INVALID)?;
        let platform = unsafe { self.platform.as_ref() }.ok_or(INVALID)?;
        let [key, value] = platform.physics_tls()?;
        unsafe {
            check(open_physics_cpu(&mut self.cpu, self.g.vm))?;
            let cpu = self.cpu.as_mut().ok_or(INVALID)?;
            check(bridge_pages_attach(pages, cpu))?;
            set_physics_services(cpu, key, value, 0, self.crt_pow);
            bridge_cpu_set_native_heap(cpu, self.heap);
            check(bind_physics_cpu(self.cpu))?;
        }
        Ok(())
    }
}
