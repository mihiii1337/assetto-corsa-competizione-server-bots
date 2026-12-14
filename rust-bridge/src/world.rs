//! Construction and membership of an offline simulation world. Each guest
//! allocation follows the same ordering as the verified Windows world.
use crate::{
    check,
    heap::{bridge_heap_alloc, Heap},
    status, uc_mem_write, Guest, Result, INVALID,
};
use std::{collections::BTreeSet, ffi::c_void, slice};
mod body;
mod driver;
pub(crate) mod operating;
pub(crate) mod starter;
mod tyres;

pub(super) struct WorldBuilder {
    pub(super) g: Guest,
    heap: std::ptr::NonNull<Heap>,
}
pub(super) fn init_ode(g: &Guest) -> Result<()> {
    g.call_limited(g.base + 0x38d20e0, &[0], &[], &[], 10_000_000)?;
    if g.reg_bits(35)? == 0 {
        return Err(INVALID);
    }
    Ok(())
}
/// Initialize the original dynamics library after its private heap and TLS exist.
#[no_mangle]
pub extern "C" fn bridge_world_init_ode(vm: *mut c_void) -> i32 {
    status(Guest::new(vm, crate::installation::GAME).and_then(|g| init_ode(&g)))
}
impl WorldBuilder {
    pub(super) fn new(vm: *mut c_void, base: u64, heap: *mut Heap) -> Result<Self> {
        Ok(Self {
            g: Guest::new(vm, base)?,
            heap: std::ptr::NonNull::new(heap).ok_or(INVALID)?,
        })
    }
    // The game may invoke the allocator from its constructors. Borrow the heap
    // only for this host allocation, never across a guest call.
    pub(super) fn allocate(&mut self, n: usize) -> Result<u64> {
        let p = unsafe { bridge_heap_alloc(self.heap.as_mut(), self.g.vm, n as u64, 32, 1) };
        if p == 0 {
            Err(INVALID)
        } else {
            Ok(p)
        }
    }
    fn checked_ctor(&self, method: u64, args: &[u64], extra: &[u64]) -> Result<()> {
        self.g
            .call_limited(self.g.base + method, args, &[], extra, 10_000_000)?;
        if self.g.reg_bits(35)? != args[0] {
            return Err(INVALID);
        }
        Ok(())
    }
    fn source(&mut self, s: &str) -> Result<(u64, usize)> {
        let data: Vec<u16> = s.encode_utf16().chain([0]).collect();
        let bytes = data.len() * 2;
        let p = self.allocate(bytes)?;
        unsafe {
            check(uc_mem_write(self.g.vm, p, data.as_ptr().cast(), bytes))?;
        }
        Ok((p, data.len() - 1))
    }
    fn empty_string(&mut self) -> Result<u64> {
        let p = self.allocate(32)?;
        self.g.write(p + 24, 7u64)?;
        Ok(p)
    }
    fn car_string(&mut self, s: &str) -> Result<u64> {
        let (src, n) = self.source(s)?;
        let obj = self.empty_string()?;
        self.g.call(0xdb3800, &[obj, src, n as u64], &[], &[])?;
        Ok(obj)
    }
    pub(crate) fn car(
        &mut self,
        engine: u64,
        params: u64,
        number: Option<u32>,
        track: &str,
    ) -> Result<u64> {
        if engine == 0 || params == 0 {
            return Err(INVALID);
        }
        let car = self.allocate(0x6480)?;
        let (model, track_name) = if let Some(number) = number {
            (
                self.car_string(&format!("#{number}"))?,
                self.car_string(track)?,
            )
        } else {
            (self.empty_string()?, self.empty_string()?)
        };
        self.checked_ctor(0x3478c80, &[car, engine, model, track_name], &[params, 0])?;
        Ok(car)
    }
    pub(super) fn track(&mut self, track: u64, engine: u64, name: &str) -> Result<()> {
        if engine == 0 || track == 0 {
            return Err(INVALID);
        }
        let obj = self.empty_string()?;
        let (src, n) = self.source(name)?;
        self.g.call(0xdb3800, &[obj, src, n as u64], &[], &[])?;
        let variant = self.empty_string()?;
        let grip = self.allocate(28)?;
        self.g.write(grip, [1f32, 0.5, 0., 0., 0., 0., 0.])?;
        self.checked_ctor(0x3475160, &[track, engine, obj, variant], &[grip, 0, 0])?;
        if self.g.read::<u64>(engine + 0x230)? != track || self.g.read::<u64>(track + 0x80)? != 0 {
            return Err(INVALID);
        }
        Ok(())
    }
    pub(super) fn engine(&self, engine: u64) -> Result<()> {
        if engine == 0 {
            return Err(INVALID);
        }
        self.checked_ctor(0x3470300, &[engine, 0, 0, 0], &[])?;
        let [core, track] = self.g.read::<[u64; 2]>(engine + 0x228)?;
        if core == 0 || track != 0 || self.g.read::<[u64; 4]>(core)?.contains(&0) {
            return Err(INVALID);
        }
        Ok(())
    }
    pub(crate) fn register(&mut self, engine: u64, entries: &[WorldEntry]) -> Result<()> {
        let mut cars = BTreeSet::new();
        let mut drivers = BTreeSet::new();
        let mut chassis = BTreeSet::new();
        let mut ids = BTreeSet::new();
        let mut positions = Vec::<[f64; 3]>::with_capacity(entries.len());
        for e in entries {
            if [e.car, e.driver, e.chassis].contains(&0)
                || !cars.insert(e.car)
                || !drivers.insert(e.driver)
                || !chassis.insert(e.chassis)
                || !ids.insert(self.g.read::<i32>(e.car + 0x5cd0)?)
                || self.g.read::<u64>(e.car + 0xf48)? != engine
            {
                return Err(INVALID);
            }
            let p = self.g.read::<[f64; 3]>(e.chassis + 0x138)?;
            if !p.iter().all(|v| v.is_finite())
                || positions
                    .iter()
                    .any(|q| (p[0] - q[0]).hypot(p[1] - q[1]).hypot(p[2] - q[2]) < 1.5)
            {
                return Err(INVALID);
            }
            positions.push(p);
        }
        let start = self.allocate(8 * entries.len())?;
        for (i, e) in entries.iter().enumerate() {
            self.g.write(start + 8 * i as u64, e.car)?;
        }
        let end = start + 8 * entries.len() as u64;
        self.g.write(engine + 8, [start, end, end])
    }
}

#[repr(C)]
pub struct WorldEntry {
    pub(crate) car: u64,
    pub(crate) driver: u64,
    pub(crate) chassis: u64,
}

/// # Safety
/// All supplied guest addresses and the allocator belong to the same active
/// offline simulator. The optional name is the measured circuit's identifier.
#[no_mangle]
pub unsafe extern "C" fn bridge_world_construct(
    vm: *mut c_void,
    base: u64,
    h: *mut Heap,
    engine: u64,
    param: u64,
    number: i32,
    name: *const u8,
    len: usize,
    kind: u32,
    out: &mut u64,
) -> i32 {
    status((|| {
        let mut w = WorldBuilder::new(vm, base, h)?;
        let track = if len == 0 {
            ""
        } else {
            if len > 100 || name.is_null() {
                return Err(INVALID);
            }
            let data = slice::from_raw_parts(name, len);
            if !data.iter().all(|v| v.is_ascii_alphanumeric() || *v == b'_') {
                return Err(INVALID);
            }
            std::str::from_utf8(data).map_err(|_| INVALID)?
        };
        *out = match kind {
            0 => {
                w.engine(engine)?;
                engine
            }
            1 if !track.is_empty() => {
                w.track(param, engine, track)?;
                param
            }
            2 if number == -1 => w.car(engine, param, None, track)?,
            2 if number >= 0 && !track.is_empty() => {
                w.car(engine, param, Some(number as u32), track)?
            }
            _ => return Err(INVALID),
        };
        Ok(())
    })())
}
/// # Safety
/// Entries refer to vehicles in a shared offline world; registrations are committed
/// only after checking every participant and its spawn location.
#[no_mangle]
pub unsafe extern "C" fn bridge_world_register(
    vm: *mut c_void,
    base: u64,
    h: *mut Heap,
    engine: u64,
    entries: *const WorldEntry,
    n: usize,
) -> i32 {
    status((|| {
        if engine == 0 || entries.is_null() || !(1..=25).contains(&n) {
            return Err(INVALID);
        }
        WorldBuilder::new(vm, base, h)?.register(engine, slice::from_raw_parts(entries, n))
    })())
}
