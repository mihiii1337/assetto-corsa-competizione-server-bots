//! Own a fresh offline simulator. All resources have one owner, including when
//! the installed files cannot be loaded or a factory fails partway through.
use super::cpp::services::{bridge_cpp_close, bridge_cpp_open, CppRuntime};
use super::*;
use crate::track::Circuit;
use crate::{heap::*, pages::*, platform::*};
use std::{ffi::c_void, ptr};
mod adapters;
mod checkpoint;
mod grid;
mod membership;
mod preflight;
mod timing;
mod traffic;
pub(super) mod worker;

#[cfg(test)]
// The accelerated runtime binds one CPU per process. Do not race two worlds
// when running these tests with the test harness's default thread count.
static OFFLINE_WORLD: std::sync::Mutex<()> = std::sync::Mutex::new(());

#[link(name = "unicorn", kind = "raw-dylib")]
extern "C" {
    fn uc_open(arch: i32, mode: i32, vm: *mut *mut c_void) -> i32;
    fn uc_close(vm: *mut c_void) -> i32;
}
pub struct Simulator {
    pub(super) g: Guest,
    pages: *mut WorldPages,
    heap: *mut Heap,
    platform: *mut Services,
    cpp: *mut CppRuntime,
    engine: u64,
    track: u64,
    circuit: Circuit,
    game: PathBuf,
    #[cfg(test)]
    services: Vec<String>,
    models: BTreeMap<i32, serde_json::Value>,
    loaded: bool,
    scene_path: Option<PathBuf>,
    race_grid: Option<crate::race_reference::Grid>,
    align_grid_control_time: bool,
    grid_slots: BTreeMap<i32, usize>,
    formation: Option<crate::schedule::Formation>,
    green_seen: bool,
    pre_race: Option<grid::RaceMode>,
    parameters: BTreeMap<i32, u64>,
    drivers: BTreeMap<i32, (u64, u64)>,
    epoch: Option<f64>,
    tick: u64,
    cpu: *mut crate::physics_cpu::PhysicsCpu,
    adapters: Option<adapters::Adapters>,
    crt_pow: u64,
    events: crate::events::EventPump,
    motion_buffers: Option<(u64, u64)>,
    restore_scratch: Option<crate::vehicle::Buffers>,
    parked: std::collections::BTreeSet<i32>,
    pit_reference: Option<checkpoint::Saved>,
    members: Option<membership::Members>,
    // A clock reset or a new set of timing lines must not discard a pit departure.
    pit_exits: BTreeMap<i32, timing::pit_exit::Exit>,
    timing: Option<timing::Timing>,
    measured_lines: Option<[f64; 3]>,
    marker_supplement: Option<crate::track::crossings::Supplement>,
    approaches: BTreeMap<i32, crate::approach::Zones>,
    spacing: Option<(f64, crate::spacing::Windows)>,
}
impl Simulator {
    pub(super) fn open(path: &Path) -> Result<Box<Self>> {
        // The original C entry point has no circuit argument.
        Self::for_circuit(path, Circuit::Misano)
    }
    fn for_circuit(path: &Path, circuit: Circuit) -> Result<Box<Self>> {
        let mut vm = ptr::null_mut();
        unsafe {
            check(uc_open(4, 8, &mut vm))?;
        }
        let mut s = Box::new(Self {
            g: Guest::new(vm, GAME)?,
            pages: bridge_pages_new(vm),
            heap: bridge_heap_create(0x26000000, 0x2000000, 0x90000000, 0x8000000),
            platform: bridge_platform_open(vm),
            cpp: ptr::null_mut(),
            engine: 0,
            track: 0,
            circuit,
            game: path.to_owned(),
            #[cfg(test)]
            services: Vec::new(),
            models: BTreeMap::new(),
            loaded: false,
            scene_path: None,
            race_grid: None,
            align_grid_control_time: false,
            grid_slots: BTreeMap::new(),
            formation: None,
            pre_race: None,
            green_seen: false,
            parameters: BTreeMap::new(),
            drivers: BTreeMap::new(),
            epoch: None,
            tick: 0,
            cpu: ptr::null_mut(),
            adapters: None,
            crt_pow: 0,
            events: Default::default(),
            motion_buffers: None,
            restore_scratch: None,
            parked: Default::default(),
            pit_reference: None,
            members: None,
            pit_exits: BTreeMap::new(),
            timing: None,
            measured_lines: None,
            marker_supplement: None,
            approaches: BTreeMap::new(),
            spacing: None,
        });
        let pages = unsafe { s.pages.as_mut() }.ok_or(INVALID)?;
        let platform = unsafe { s.platform.as_mut() }.ok_or(INVALID)?;
        if s.heap.is_null() {
            return Err(INVALID);
        }
        let layout = load(pages, path)?;
        s.crt_pow = layout.powf;
        let power_slot = pages
            .game_imports
            .iter()
            .find(|i| i.name == "powf" && i.dll.contains("crt-math"))
            .ok_or(INVALID)?
            .slot;
        // The isolated CRT's powf needs its Windows runtime. Use the same
        // scalar provider as the normal worker, with no guest pointers crossing.
        let power = 0x590b0050;
        unsafe {
            pages.allocate(power & !4095, 4096, 7)?;
        }
        s.g.write(power, 0xc3u8)?;
        s.g.write(power_slot, power)?;
        check(bridge_platform_install(platform, power, 3))?;
        s.g.write(GAME + 0x5260758, 0xabcu64)?;
        for (i, name) in layout.services.iter().enumerate() {
            let pc = BASE_SERVICE + i as u64 * 16;
            match name.as_str() {
                "QueryPerformanceCounter" => check(bridge_platform_install(platform, pc, 1))?,
                "TlsGetValue" | "FlsGetValue" => check(bridge_platform_install(platform, pc, 2))?,
                _ => {
                    let rc = unsafe {
                        bridge_platform_startup(platform, s.heap, pc, name.as_ptr(), name.len())
                    };
                    if rc < 0 {
                        return Err(rc);
                    }
                }
            }
        }
        #[cfg(test)]
        {
            s.services = layout.services;
        }
        check(bridge_platform_listen(platform, None))?;
        crate::world::init_ode(&s.g)?;
        // The headless engine provides a private diagnostic sink to the stock
        // factories. The C++ adapter installs the category and failure methods.
        let sink = MEM + 0x18000;
        let vt = MEM + 0x18100;
        let method = MEM + 0x18300;
        s.g.write(method, 0xc3u8)?;
        s.g.write(sink, vt)?;
        s.g.write(vt, [method, method, method, method, method])?;
        s.g.write(GAME + 0x34cb867 + 0x1ab38a1, sink)?;
        unsafe {
            check(bridge_cpp_open(pages, s.heap, &mut s.cpp))?;
        }
        let mut builder = crate::world::WorldBuilder::new(vm, GAME, s.heap)?;
        s.engine = builder.allocate(0x310)?;
        builder.engine(s.engine)?;
        check(crate::events::bridge_events_init(
            vm,
            GAME,
            s.engine,
            &mut s.events.state,
        ))?;
        s.track = builder.allocate(0x160)?;
        builder.track(s.track, s.engine, s.circuit.name())?;
        Ok(s)
    }
    #[cfg(test)]
    pub(super) fn stopped_at(&self) -> String {
        let pc = self.g.reg_bits(crate::RIP).unwrap_or_default();
        let service = pc
            .checked_sub(BASE_SERVICE)
            .and_then(|offset| usize::try_from(offset / 16).ok())
            .and_then(|slot| self.services.get(slot));
        let stack = self
            .g
            .reg_bits(crate::RSP)
            .and_then(|sp| self.g.read::<[u64; 10]>(sp))
            .unwrap_or_default();
        format!("{pc:x} ({service:?}), stack {stack:x?}")
    }
    pub(super) fn scene(&mut self, cache: &Path) -> Result<()> {
        self.scene_for_profile(cache, None, || false, |_| true)
            .map(|_| ())
    }
    fn scene_for_profile(
        &mut self,
        cache: &Path,
        expected: Option<&[String; 4]>,
        stop: fn() -> bool,
        progress: impl FnMut(crate::track::scene::SurfaceProgress) -> bool,
    ) -> Result<bool> {
        if self.loaded {
            return Err(INVALID);
        }
        // Construction changes the world in place. A failed scene is discarded
        // by the caller; retrying the same world could duplicate colliders.
        self.loaded = true;
        let mut b = crate::world::WorldBuilder::new(self.g.vm, GAME, self.heap)?;
        let mut scene = crate::track::scene::read(cache, self.circuit, expected)?;
        self.align_grid_control_time = scene.align_grid_control_time;
        let approaches = std::mem::take(&mut scene.approaches);
        self.spacing = scene
            .traffic_spacing
            .take()
            .map(|plan| plan.validate())
            .transpose()?;
        (self.measured_lines, self.marker_supplement) = scene.take_timing()?;
        let Some(models) = crate::track::scene::restore(
            &mut b,
            &self.game,
            scene,
            self.engine,
            self.track,
            stop,
            progress,
        )?
        else {
            return Ok(false);
        };
        self.models = models;
        if !approaches.is_empty() {
            for (&id, record) in &self.models {
                let model = u8::try_from(record["carModel"].as_u64().ok_or(INVALID)?)
                    .map_err(|_| INVALID)?;
                if let Some(curve) = approaches.get(&model) {
                    self.approaches.insert(id, curve.zones());
                }
            }
        }
        self.scene_path = Some(cache.to_owned());
        Ok(true)
    }
    pub(super) fn construct_driver(&mut self, id: i32) -> Result<()> {
        self.build_driver(id, None)
    }
    fn build_driver(
        &mut self,
        id: i32,
        preflight: Option<&mut preflight::Preflight>,
    ) -> Result<()> {
        if self.drivers.contains_key(&id) {
            return Err(INVALID);
        }
        let record = self.models.get(&id).ok_or(INVALID)?;
        let number = record["raceNumber"]
            .as_u64()
            .and_then(|v| u32::try_from(v).ok())
            .ok_or(INVALID)?;
        let mut b = crate::world::WorldBuilder::new(self.g.vm, GAME, self.heap)?;
        let params = b.allocate(0xe88)?;
        self.g
            .call_limited(GAME + 0xe6f0a0, &[params], &[], &[], 10_000_000)?;
        if self.g.reg_bits(35)? != params {
            return Err(INVALID);
        }
        crate::model::apply_record(
            self.g.vm,
            unsafe { self.heap.as_mut() }.ok_or(INVALID)?,
            params,
            record,
        )?;
        let car = b.car(self.engine, params, Some(number), self.circuit.name())?;
        self.g.write(car + 0x5cd0, id)?;
        b.fit_body(car, 0, record["geometry"].clone())?;
        let operating = crate::model::operating_state(record)?;
        b.fit_body(car, 1, operating["bodyMassTensors"].clone())?;
        let model = record["carModel"]
            .as_i64()
            .and_then(|v| i32::try_from(v).ok())
            .ok_or(INVALID)?;
        b.fit_compounds(car, id, model, &record["compounds"])?;
        let b4 = serde_json::from_value(record["tyreB4"].clone()).map_err(|_| INVALID)?;
        b.fitted(car, &record["compoundAero"], b4, &operating)?;
        b.active_aero(car, &operating)?;
        b.mechanics(car, &operating)?;
        let driver = b.allocate(0x2000)?;
        b.driver(car, driver)?;
        if let Some(field) = preflight {
            // Construct both drivers before the car starts to use either one.
            let fresh = b.allocate(0x2000)?;
            b.driver(car, fresh)?;
            field.reserve(id, car, fresh)?;
        }
        self.g.write(car + 0x6230, driver)?;
        self.parameters.insert(id, params);
        self.drivers.insert(id, (car, driver));
        Ok(())
    }
}
impl Drop for Simulator {
    fn drop(&mut self) {
        unsafe {
            crate::physics_cpu::close_physics_cpu(self.cpu);
            if !self.cpp.is_null() {
                bridge_cpp_close(self.cpp);
            }
            if !self.platform.is_null() {
                let mut err = 0;
                bridge_platform_close(self.platform, &mut err);
            }
            if !self.heap.is_null() {
                bridge_heap_free(self.heap);
            }
            if !self.pages.is_null() {
                bridge_pages_close(self.pages);
            }
            uc_close(self.g.vm);
        }
    }
}
/// # Safety
/// Supply a readable UTF-16 path to the supported local game. On success the
/// caller owns one world and must close it on the same simulation thread.
#[no_mangle]
pub unsafe extern "C" fn bridge_simulator_open(
    path: *const u16,
    len: usize,
    out: &mut *mut Simulator,
) -> i32 {
    *out = ptr::null_mut();
    status((|| {
        if path.is_null() || !(1..=32767).contains(&len) {
            return Err(INVALID);
        }
        let file = PathBuf::from(OsString::from_wide(slice::from_raw_parts(path, len)));
        *out = Box::into_raw(Simulator::open(&file)?);
        Ok(())
    })())
}
/// # Safety
/// Consume a live world created by `bridge_simulator_open` exactly once.
#[no_mangle]
pub unsafe extern "C" fn bridge_simulator_close(world: *mut Simulator) {
    if !world.is_null() {
        drop(Box::from_raw(world));
    }
}

/// # Safety
/// Load one verified local scene into a fresh world. Discard the world on error.
#[no_mangle]
pub unsafe extern "C" fn bridge_simulator_scene(
    world: &mut Simulator,
    cache: *const u16,
    len: usize,
) -> i32 {
    if cache.is_null() || !(1..=32767).contains(&len) {
        return INVALID;
    }
    let path = PathBuf::from(OsString::from_wide(slice::from_raw_parts(cache, len)));
    status(world.scene(&path))
}
#[no_mangle]
pub extern "C" fn bridge_simulator_driver(world: &mut Simulator, id: i32) -> i32 {
    status(world.construct_driver(id))
}
#[no_mangle]
pub extern "C" fn bridge_simulator_accelerate(world: &mut Simulator) -> i32 {
    status(world.accelerate())
}
