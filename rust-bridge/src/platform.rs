//! Clock, private single-thread TLS and the tyre power function for the offline
//! numerical guest. The only callable services are chosen by the host.
use crate::{
    check,
    physics_cpu::{uc_emu_stop, uc_hook_add, uc_hook_del},
    Guest, Result, INVALID, XMM0,
};
use std::{collections::BTreeMap, ffi::c_void, ptr};
use windows_sys::Win32::System::Performance::{QueryPerformanceCounter, QueryPerformanceFrequency};
mod number;
mod startup;
mod streams;
use startup::{Op, Startup};

pub struct Services {
    vm: *mut c_void,
    frequency: u64,
    tls: BTreeMap<u64, u64>,
    hooks: Vec<usize>,
    error: i32,
    startup: Startup,
    clock_tls: BTreeMap<u64, Service>,
    fallback: Option<extern "C" fn(u64) -> i32>,
    listening: bool,
}
#[derive(Copy, Clone)]
enum Service {
    Clock,
    Tls,
    Power,
}
impl Services {
    pub(crate) fn physics_tls(&self) -> Result<[u64; 2]> {
        let mut live = self.tls.iter().filter(|(_, v)| **v != 0);
        let (&key, &value) = live.next().ok_or(INVALID)?;
        if live.next().is_some() {
            return Err(INVALID);
        }
        Ok([key, value])
    }
    fn run(&self, which: Service) -> Result<()> {
        let g = Guest::new(self.vm, 0x140000000)?;
        match which {
            Service::Clock => {
                let mut ticks = 0i64;
                if unsafe { QueryPerformanceCounter(&mut ticks) } == 0 || ticks < 0 {
                    return Err(INVALID);
                }
                let ticks = ticks as u64;
                let ns = (ticks / self.frequency)
                    .checked_mul(1_000_000_000)
                    .and_then(|v| {
                        v.checked_add((ticks % self.frequency) * 1_000_000_000 / self.frequency)
                    })
                    .ok_or(INVALID)?;
                g.write(g.reg_bits(38)?, ns)?;
                g.reg(35, &1u64)
            }
            Service::Tls => g.reg(35, self.tls.get(&g.reg_bits(38)?).unwrap_or(&0)),
            Service::Power => {
                let x = f32::from_bits(g.reg_bits(XMM0)? as u32);
                let y = f32::from_bits(g.reg_bits(XMM0 + 1)? as u32);
                g.reg(XMM0, &[x.powf(y).to_bits(), 0, 0, 0])
            }
        }
    }
    fn call(&mut self, which: Service) {
        if let Err(e) = self.run(which) {
            self.error = e;
            unsafe {
                uc_emu_stop(self.vm);
            }
        }
    }
    fn remove(&mut self) -> Result<()> {
        while let Some(&h) = self.hooks.last() {
            unsafe {
                check(uc_hook_del(self.vm, h))?;
            }
            self.hooks.pop();
        }
        Ok(())
    }
}
type Callback = unsafe extern "C" fn(*mut c_void, u64, u32, *mut Services);
unsafe extern "C" fn power(_: *mut c_void, _: u64, _: u32, s: *mut Services) {
    (*s).call(Service::Power)
}
unsafe extern "C" fn startup_service(vm: *mut c_void, pc: u64, _: u32, s: *mut Services) {
    let s = &mut *s;
    if let Some(&which) = s.clock_tls.get(&pc) {
        s.call(which);
        return;
    }
    if !s.startup.slots.contains_key(&pc) {
        let rc = s.fallback.map_or(INVALID, |call| call(pc));
        if rc != 0 {
            s.error = rc;
            uc_emu_stop(vm);
        }
        return;
    }
    let result = (|| {
        let (op, n) = s.startup.slots.get_mut(&pc).ok_or(INVALID)?;
        *n = n.saturating_add(1);
        let op = *op;
        s.startup
            .call(&Guest::new(vm, 0x140000000)?, op, &mut s.tls)
    })();
    if let Err(e) = result {
        s.error = e;
        uc_emu_stop(vm);
    }
}
/// # Safety
/// The simulator heap must outlive this service object. Returns one for a
/// registered service, zero for an import that another component must handle.
#[no_mangle]
pub unsafe extern "C" fn bridge_platform_startup(
    s: &mut Services,
    h: *mut crate::heap::Heap,
    pc: u64,
    name: *const u8,
    len: usize,
) -> i32 {
    if name.is_null()
        || h.is_null()
        || len > 512
        || !(0x21000000..0x2100ff00).contains(&pc)
        || !pc.is_multiple_of(16)
    {
        return INVALID;
    }
    let Ok(name) = std::str::from_utf8(std::slice::from_raw_parts(name, len)) else {
        return INVALID;
    };
    let Some(op) = Op::named(name) else { return 0 };
    if !s.startup.heap.is_null() && s.startup.heap != h {
        return INVALID;
    }
    s.startup.heap = h;
    s.startup.slots.insert(pc, (op, 0));
    1
}
/// # Safety
/// The output must hold capacity pairs. A null pointer queries the required length.
#[no_mangle]
pub unsafe extern "C" fn bridge_platform_get_tls(
    s: &Services,
    out: *mut [u64; 2],
    capacity: usize,
) -> usize {
    if !out.is_null() && capacity >= s.tls.len() {
        for (i, (&k, &v)) in s.tls.iter().enumerate() {
            out.add(i).write([k, v]);
        }
    }
    s.tls.len()
}
/// # Safety
/// The output must hold capacity pairs. The sizing query performs no writes.
#[no_mangle]
pub unsafe extern "C" fn bridge_platform_counts(
    s: &Services,
    out: *mut [u64; 2],
    capacity: usize,
) -> usize {
    if !out.is_null() && capacity >= s.startup.slots.len() {
        for (i, (&pc, &(_, n))) in s.startup.slots.iter().enumerate() {
            out.add(i).write([pc, n]);
        }
    }
    s.startup.slots.len()
}
#[no_mangle]
pub extern "C" fn bridge_platform_open(vm: *mut c_void) -> *mut Services {
    let mut freq = 0;
    if vm.is_null()
        || unsafe { QueryPerformanceFrequency(&mut freq) } == 0
        || !(1..=1_000_000_000).contains(&freq)
    {
        return ptr::null_mut();
    }
    Box::into_raw(Box::new(Services {
        vm,
        frequency: freq as u64,
        tls: BTreeMap::new(),
        hooks: Vec::new(),
        error: 0,
        startup: Startup::default(),
        clock_tls: BTreeMap::new(),
        fallback: None,
        listening: false,
    }))
}
#[no_mangle]
pub extern "C" fn bridge_platform_install(s: &mut Services, pc: u64, kind: u32) -> i32 {
    let routine: Callback = match kind {
        1 | 2 if (0x21000000..0x2100ff00).contains(&pc) && pc.is_multiple_of(16) => {
            s.clock_tls.insert(
                pc,
                if kind == 1 {
                    Service::Clock
                } else {
                    Service::Tls
                },
            );
            return 0;
        }
        3 if pc == 0x590b0050 => power,
        _ => return INVALID,
    };
    let mut h = 0;
    let rc = unsafe {
        uc_hook_add(
            s.vm,
            &mut h,
            4,
            routine as *const c_void,
            ptr::from_mut(s).cast(),
            pc,
            pc,
        )
    };
    if rc == 0 {
        s.hooks.push(h);
    }
    rc
}
/// Install one range for the entire fixed offline service table. Separate
/// per-import hooks make the emulator rebuild large tables for every code block.
#[no_mangle]
pub extern "C" fn bridge_platform_listen(
    s: &mut Services,
    fallback: Option<extern "C" fn(u64) -> i32>,
) -> i32 {
    if s.listening {
        return INVALID;
    }
    let mut h = 0;
    let rc = unsafe {
        uc_hook_add(
            s.vm,
            &mut h,
            4,
            startup_service as *const c_void,
            ptr::from_mut(s).cast(),
            0x21000000,
            0x2100ffff,
        )
    };
    if rc == 0 {
        s.hooks.push(h);
        s.fallback = fallback;
        s.listening = true;
    }
    rc
}
#[no_mangle]
pub extern "C" fn bridge_platform_tls(s: &mut Services, key: u64, value: u64) {
    if value == 0 {
        s.tls.remove(&key);
    } else {
        s.tls.insert(key, value);
    }
}
/// # Safety
/// The offline VM must remain alive until its services have been detached.
/// A failed detach keeps the object and its remaining hooks alive for retry.
#[no_mangle]
pub unsafe extern "C" fn bridge_platform_close(
    handle: *mut Services,
    service_error: &mut i32,
) -> i32 {
    let Some(s) = handle.as_mut() else { return 0 };
    if let Err(e) = s.remove() {
        return e;
    }
    *service_error = s.error;
    drop(Box::from_raw(handle));
    0
}
