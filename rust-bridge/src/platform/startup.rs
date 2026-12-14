//! C memory and thread services needed when constructing an original offline world.
use super::*;
use crate::{
    heap::{bridge_heap_alloc, bridge_heap_release, bridge_heap_size, Heap},
    uc_mem_read, uc_mem_write,
};
use std::collections::BTreeSet;

#[derive(Clone, Copy)]
pub(super) enum Op {
    Alloc,
    Free,
    ZeroAlloc,
    Realloc,
    GameAlloc,
    GameFree,
    Copy,
    Fill,
    TlsAlloc,
    TlsSet,
    TlsFree,
    Process,
    Thread,
    ThreadId,
    Duplicate,
    Close,
    Frequency,
    Errno,
    IsDigit,
    IsHex,
    IsSpace,
    Integer(bool),
    Decimal,
    KeyState,
    Stream,
    Print,
    Flush,
    Divide,
    EnterStatic,
    LeaveStatic,
    SetStaticEvent,
    ResetStaticEvent,
}
impl Op {
    pub(super) fn named(name: &str) -> Option<Self> {
        Some(match name {
            "malloc" => Self::Alloc,
            "EnterCriticalSection" => Self::EnterStatic,
            "LeaveCriticalSection" => Self::LeaveStatic,
            "SetEvent" => Self::SetStaticEvent,
            "ResetEvent" => Self::ResetStaticEvent,
            "free" => Self::Free,
            "calloc" => Self::ZeroAlloc,
            "realloc" => Self::Realloc,
            "ue_malloc" => Self::GameAlloc,
            "ue_free" => Self::GameFree,
            "memcpy" | "memmove" => Self::Copy,
            "memset" => Self::Fill,
            "TlsAlloc" | "FlsAlloc" => Self::TlsAlloc,
            "TlsSetValue" | "FlsSetValue" => Self::TlsSet,
            "TlsFree" | "FlsFree" => Self::TlsFree,
            "GetCurrentProcess" => Self::Process,
            "GetCurrentThread" => Self::Thread,
            "GetCurrentThreadId" => Self::ThreadId,
            "DuplicateHandle" => Self::Duplicate,
            "CloseHandle" => Self::Close,
            "QueryPerformanceFrequency" => Self::Frequency,
            "_errno" => Self::Errno,
            "isdigit" => Self::IsDigit,
            "isxdigit" => Self::IsHex,
            "isspace" => Self::IsSpace,
            "div" | "ldiv" => Self::Divide,
            "strtol" => Self::Integer(true),
            "strtoul" => Self::Integer(false),
            "strtod" => Self::Decimal,
            "GetAsyncKeyState" => Self::KeyState,
            "__acrt_iob_func" => Self::Stream,
            "__stdio_common_vfprintf" => Self::Print,
            "fflush" => Self::Flush,
            _ => return None,
        })
    }
}
pub(super) struct Startup {
    streams: super::streams::Streams,
    pub heap: *mut Heap,
    pub slots: BTreeMap<u64, (Op, u64)>,
    handles: BTreeSet<u64>,
    static_depth: u32,
    signalled: bool,
    next_tls: u64,
    next_handle: u64,
}
impl Default for Startup {
    fn default() -> Self {
        Self {
            streams: Default::default(),
            heap: ptr::null_mut(),
            slots: BTreeMap::new(),
            handles: BTreeSet::new(),
            static_depth: 0,
            signalled: false,
            next_tls: 1,
            next_handle: 0x70000000,
        }
    }
}
fn size(n: u64) -> Result<usize> {
    usize::try_from(n)
        .ok()
        .filter(|n| *n <= 128 * 1024 * 1024)
        .ok_or(INVALID)
}
fn copy(g: &Guest, dest: u64, src: u64, n: u64) -> Result<()> {
    let n = size(n)?;
    if n == 0 || dest == src {
        return Ok(());
    }
    let mut bytes = vec![0u8; n];
    unsafe {
        check(uc_mem_read(g.vm, src, bytes.as_mut_ptr().cast(), n))?;
        check(uc_mem_write(g.vm, dest, bytes.as_ptr().cast(), n))
    }
}
impl Startup {
    fn alloc(&mut self, g: &Guest, n: u64, align: u64, clear: bool) -> Result<u64> {
        let heap = unsafe { self.heap.as_mut() }.ok_or(INVALID)?;
        let addr = unsafe { bridge_heap_alloc(heap, g.vm, n, align, clear.into()) };
        if addr == 0 {
            Err(INVALID)
        } else {
            Ok(addr)
        }
    }
    fn free(&mut self, p: u64) -> Result<()> {
        check(bridge_heap_release(
            unsafe { self.heap.as_mut() }.ok_or(INVALID)?,
            p,
        ))
    }
    pub(super) fn call(&mut self, g: &Guest, op: Op, tls: &mut BTreeMap<u64, u64>) -> Result<()> {
        let a = g.reg_bits(38)?;
        let b = g.reg_bits(40)?;
        let c = g.reg_bits(106)?;
        let result = match op {
            Op::Integer(signed) => return super::number::convert(g, a, b, c as u32, Some(signed)),
            Op::Decimal => return super::number::convert(g, a, b, 10, None),
            Op::KeyState => 0,
            Op::Stream => super::streams::stream(u64::from(a as u32))?,
            Op::Print => {
                if g.reg_bits(107)? != 0 {
                    return Err(INVALID);
                }
                self.streams
                    .print(g, b, c, g.read(g.reg_bits(crate::RSP)? + 0x28)?)?
            }
            Op::Flush => {
                self.streams.flush(a)?;
                0
            }
            Op::EnterStatic | Op::LeaveStatic => {
                if a != g.base + 0x5260728 {
                    return Err(INVALID);
                }
                self.static_depth = if matches!(op, Op::EnterStatic) {
                    self.static_depth.checked_add(1)
                } else {
                    self.static_depth.checked_sub(1)
                }
                .ok_or(INVALID)?;
                return Ok(());
            }
            Op::SetStaticEvent | Op::ResetStaticEvent => {
                if a != 0xabc {
                    return Err(INVALID);
                }
                self.signalled = matches!(op, Op::SetStaticEvent);
                1
            }
            Op::Alloc => self.alloc(g, a, 32, false)?,
            Op::ZeroAlloc => self.alloc(g, a.checked_mul(b).ok_or(INVALID)?, 32, true)?,
            Op::GameAlloc => self.alloc(g, b, c, false)?,
            Op::Free | Op::GameFree => {
                self.free(if matches!(op, Op::GameFree) { b } else { a })?;
                0
            }
            Op::Realloc => {
                let p = self.alloc(g, b, 32, true)?;
                if a != 0 {
                    let old = bridge_heap_size(unsafe { self.heap.as_ref() }.ok_or(INVALID)?, a);
                    if old == 0 {
                        return Err(INVALID);
                    }
                    copy(g, p, a, b.min(old))?;
                    self.free(a)?;
                }
                p
            }
            Op::Copy => {
                copy(g, a, b, c)?;
                a
            }
            Op::Fill => {
                let n = size(c)?;
                let buf = [b as u8; 4096];
                for offset in (0..n).step_by(buf.len()) {
                    unsafe {
                        check(uc_mem_write(
                            g.vm,
                            a.checked_add(offset as u64).ok_or(INVALID)?,
                            buf.as_ptr().cast(),
                            (n - offset).min(buf.len()),
                        ))?;
                    }
                }
                a
            }
            Op::TlsAlloc => {
                let key = self.next_tls;
                self.next_tls = self.next_tls.checked_add(1).ok_or(INVALID)?;
                tls.insert(key, 0);
                key
            }
            Op::TlsSet => {
                tls.insert(a, b);
                1
            }
            Op::TlsFree => {
                tls.remove(&a);
                1
            }
            Op::Process => u64::MAX,
            Op::Thread => u64::MAX - 1,
            Op::ThreadId => 1,
            Op::Duplicate => {
                if (a, b, c) != (u64::MAX, u64::MAX - 1, u64::MAX) {
                    return Err(INVALID);
                }
                let handle = self.next_handle;
                self.next_handle = self.next_handle.checked_add(1).ok_or(INVALID)?;
                g.write(g.reg_bits(107)?, handle)?;
                self.handles.insert(handle);
                1
            }
            Op::Close => {
                if !self.handles.remove(&a) {
                    return Err(INVALID);
                }
                1
            }
            Op::Frequency => {
                g.write(a, 1_000_000_000u64)?;
                1
            }
            Op::Errno => 0x22001fe0,
            Op::IsDigit | Op::IsHex | Op::IsSpace => {
                u64::from(u8::try_from(a as u32).is_ok_and(|v| match op {
                    Op::IsDigit => v.is_ascii_digit(),
                    Op::IsHex => v.is_ascii_hexdigit(),
                    _ => matches!(v, 9..=13 | 32),
                }))
            }
            Op::Divide => {
                let (n, d) = (a as i32 as i64, b as i32 as i64);
                if d == 0 {
                    return Err(INVALID);
                }
                u64::from((n / d) as u32) | (u64::from((n % d) as u32) << 32)
            }
        };
        g.reg(35, &result)
    }
}
