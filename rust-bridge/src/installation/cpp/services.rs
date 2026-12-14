//! Windows support used while constructing and driving the original vehicles.
//! The offline world has one simulation thread and no OS devices or filesystem.
use super::*;
use crate::{
    heap::{bridge_heap_alloc, Heap},
    physics_cpu::{uc_emu_stop, uc_hook_add, uc_hook_del},
};
use std::{collections::BTreeMap, ffi::c_void, ptr};
#[link(name = "ucrtbase", kind = "raw-dylib")]
extern "C" {
    fn __pctype_func() -> *const u16;
}

#[derive(Default, Serialize)]
pub struct Diagnostics {
    calls: BTreeMap<String, u64>,
    blocked: Vec<String>,
    fatal: Vec<String>,
    warnings: u64,
}
pub struct CppRuntime {
    g: Guest,
    heap: *mut Heap,
    layout: CppLayout,
    log: Diagnostics,
    locale: u64,
    null_names: u64,
    devices: u64,
    table: u64,
    rng: u32,
    hook: usize,
}
impl CppRuntime {
    pub(in crate::installation) fn random_state(&self) -> u32 {
        self.rng
    }
    fn alloc(&mut self, n: u64, align: u64) -> Result<u64> {
        // Never borrow the heap across a guest call.
        let p = unsafe {
            bridge_heap_alloc(self.heap.as_mut().ok_or(INVALID)?, self.g.vm, n, align, 1)
        };
        if p == 0 {
            Err(INVALID)
        } else {
            Ok(p)
        }
    }
    fn binding(&mut self, name: &str) -> Result<u64> {
        if let Some(&p) = self.layout.condition_imports.get(name) {
            return Ok(p);
        }
        let p = SERVICES + 16 * self.layout.services.len() as u64;
        if p >= ONCE {
            return Err(INVALID);
        }
        self.g.write(p, 0xc3u8)?;
        self.layout.services.push(name.into());
        Ok(p)
    }
    fn bytes<const N: usize>(&self, p: u64) -> Result<[u8; N]> {
        self.g.read::<[u8; N]>(p)
    }
    fn wide<const N: usize>(&self, p: u64) -> Result<String> {
        let words = self.g.read::<[u16; N]>(p)?;
        Ok(String::from_utf16_lossy(
            &words[..words.iter().position(|c| *c == 0).unwrap_or(N)],
        ))
    }
    fn write_wide(&self, p: u64, text: &str) -> Result<()> {
        let words: Vec<_> = text.encode_utf16().chain([0]).collect();
        unsafe {
            check(uc_mem_write(
                self.g.vm,
                p,
                words.as_ptr().cast(),
                words.len() * 2,
            ))
        }
    }
    fn start(pages: &mut WorldPages, heap: *mut Heap) -> Result<Box<Self>> {
        let g = Guest::new(pages.vm, GAME)?;
        if heap.is_null() {
            return Err(INVALID);
        }
        let mut s = Box::new(Self {
            layout: install(pages)?,
            g,
            heap,
            log: Default::default(),
            locale: 0,
            null_names: 0,
            devices: 0,
            table: 0,
            rng: 1,
            hook: 0,
        });
        s.locale = s.alloc(4, 32)?;
        s.g.write(s.locale, [67u16, 0])?;
        s.null_names = s.alloc(48, 32)?;
        s.devices = s.alloc(8, 32)?;
        let methods = s.alloc(128, 32)?;
        s.table = s.alloc(514, 32)?;
        let locale_ptr = unsafe { __pctype_func() };
        if locale_ptr.is_null() {
            return Err(INVALID);
        }
        unsafe {
            check(uc_mem_write(s.g.vm, s.table, locale_ptr.sub(1).cast(), 514))?;
        }
        let sink = s.g.read::<u64>(GAME + 0x34cb8a4 + 0x1ab3864)?;
        let vtable = s.g.read::<u64>(sink)?;
        let category = s.binding("observe_debug_category")?;
        let failure = s.binding("observe_physics_failure")?;
        let devices = s.binding("enumerate_empty_headless_device_list")?;
        s.g.write(vtable + 8, category)?;
        s.g.write(vtable + 0x20, failure)?;
        s.g.write(s.devices, methods)?;
        s.g.write(methods + 0x20, devices)?;
        let ctx = ptr::from_mut(s.as_mut()).cast();
        unsafe {
            check(uc_hook_add(
                s.g.vm,
                &mut s.hook,
                4,
                dispatch as *const c_void,
                ctx,
                SERVICES,
                ONCE - 1,
            ))?;
        }
        Ok(s)
    }
    fn run(&mut self, pc: u64) -> Result<()> {
        let i = pc
            .checked_sub(SERVICES)
            .filter(|n| n % 16 == 0)
            .ok_or(INVALID)?
            / 16;
        let name = self.layout.services.get(i as usize).ok_or(INVALID)?;
        *self.log.calls.entry(name.clone()).or_default() += 1;
        let a = self.g.reg_bits(38)?;
        let b = self.g.reg_bits(40)?;
        let n = match name.as_str() {
            "GetSystemInfo" => {
                self.g.write(a, [9u16, 0])?;
                self.g.write(a + 4, 4096u32)?;
                self.g.write(a + 8, [0x10000u64, 0x7ffffffeffff, 1])?;
                return self.g.write(a + 32, 1u32);
            }
            "GetForegroundWindow"
            | "GetActiveWindow"
            | "GetConsoleWindow"
            | "LoadLibraryW"
            | "LoadLibraryExW"
            | "CreateMutexW"
            | "ReleaseMutex"
            | "CreateEventW"
            | "enumerate_empty_headless_device_list"
            | "___lc_codepage_func"
            | "___lc_collate_cp_func"
            | "_initialize_onexit_table"
            | "_register_onexit_function" => 0,
            "InitializeCriticalSectionAndSpinCount" => 1,
            "RegOpenKeyExW" => 2,
            "GetFileAttributesW" | "WaitForSingleObject" => u32::MAX as u64,
            "_wsetlocale" | "setlocale" => {
                if b != 0 {
                    let c = if name == "_wsetlocale" {
                        self.g.read::<u16>(b)?
                    } else {
                        self.g.read::<u8>(b)? as u16
                    };
                    if c != 0 && c != 67 {
                        return Err(INVALID);
                    }
                }
                self.locale
            }
            "GetModuleHandleW" if a == 0 => GAME,
            "GetModuleHandleW" => match self.wide::<45>(a)?.to_ascii_lowercase().as_str() {
                "kernel32.dll" | "api-ms-win-core-synch-l1-2-0.dll" => 0x75000000,
                _ => 0,
            },
            "GetProcAddress" if a == 0x75000000 && b > 0xffff => {
                let buf = self.bytes::<64>(b)?;
                let s = &buf[..buf.iter().position(|x| *x == 0).unwrap_or(buf.len())];
                if matches!(
                    s,
                    b"InitializeConditionVariable"
                        | b"SleepConditionVariableCS"
                        | b"WakeAllConditionVariable"
                ) {
                    self.binding(std::str::from_utf8(s).map_err(|_| INVALID)?)?
                } else {
                    0
                }
            }
            "GetProcAddress" => 0,
            "GetModuleFileNameW" => {
                let path = r"C:\ACC\AC2-Win64-Shipping.exe";
                let cap = self.g.reg_bits(106)?;
                let n = path.len().min(cap.saturating_sub(1) as usize);
                if cap > 0 {
                    self.write_wide(b, &path[..n])?;
                }
                n as u64
            }
            "GetCurrentDirectoryW" => {
                let path = r"C:\ACC";
                if a > path.len() as u64 {
                    self.write_wide(b, path)?;
                    path.len() as u64
                } else {
                    path.len() as u64 + 1
                }
            }
            "_wfsopen" => {
                let path = self.wide::<128>(a)?;
                *self
                    .log
                    .calls
                    .entry(format!("file requested: {path}"))
                    .or_default() += 1;
                0
            }
            "__pctype_func" => self.table + 2,
            "___lc_locale_name_func" => self.null_names,
            "GetLocalTime" | "GetSystemTime" => {
                return self.g.write(a, [2026u16, 12, 2, 8, 18, 0, 0, 0])
            }
            "rand" => {
                self.rng = self.rng.wrapping_mul(214013).wrapping_add(2531011);
                u64::from((self.rng >> 16) & 32767)
            }
            "DirectInput8Create" => {
                self.g.write(self.g.reg_bits(107)?, self.devices)?;
                0
            }
            "EncodePointer" | "DecodePointer" => a,
            "_aligned_malloc" => self.alloc(a, b)?,
            "_aligned_free"
            | "_lock_locales"
            | "_unlock_locales"
            | "AcquireSRWLockExclusive"
            | "ReleaseSRWLockExclusive"
            | "EnterCriticalSection"
            | "LeaveCriticalSection"
            | "InitializeConditionVariable"
            | "WakeAllConditionVariable"
            | "observe_debug_category" => return Ok(()),
            "observe_physics_failure" => {
                let msg = self.wide::<80>(b)?;
                if msg == "Possible debug for non orderer packets" {
                    self.log.warnings += 1;
                    return Ok(());
                }
                self.log.fatal.push(msg);
                return Err(INVALID);
            }
            _ => {
                self.log.blocked.push(name.clone());
                return Err(INVALID);
            }
        };
        self.g.reg(35, &n)
    }
}
unsafe extern "C" fn dispatch(vm: *mut c_void, pc: u64, _: u32, s: *mut CppRuntime) {
    if (*s).run(pc).is_err() {
        uc_emu_stop(vm);
    }
}
/// # Safety
/// The heap and simulator must remain valid until this object closes.
#[no_mangle]
pub unsafe extern "C" fn bridge_cpp_open(
    pages: &mut WorldPages,
    heap: *mut Heap,
    out: &mut *mut CppRuntime,
) -> i32 {
    status(CppRuntime::start(pages, heap).map(|s| *out = Box::into_raw(s)))
}
/// # Safety
/// Supply this object's live handle and a writable buffer of the declared size.
#[no_mangle]
pub unsafe extern "C" fn bridge_cpp_report(
    s: &CppRuntime,
    layout: u8,
    out: *mut u8,
    len: usize,
    n: &mut usize,
) -> i32 {
    status((|| {
        let data = match layout {
            0 => serde_json::to_vec(&s.log),
            1 => serde_json::to_vec(&s.layout),
            _ => return Err(INVALID),
        }
        .map_err(|_| INVALID)?;
        *n = data.len();
        if out.is_null() {
            return Ok(());
        }
        if len < data.len() {
            return Err(INVALID);
        }
        ptr::copy_nonoverlapping(data.as_ptr(), out, data.len());
        Ok(())
    })())
}
#[no_mangle]
pub extern "C" fn bridge_cpp_warnings(s: &CppRuntime) -> u64 {
    s.log.warnings
}
/// # Safety
/// Consume one successful open after all physics calls have completed.
#[no_mangle]
pub unsafe extern "C" fn bridge_cpp_close(s: *mut CppRuntime) -> i32 {
    let Some(ctx) = s.as_mut() else {
        return INVALID;
    };
    let code = uc_hook_del(ctx.g.vm, ctx.hook);
    if code == 0 {
        drop(Box::from_raw(s));
    }
    code
}
