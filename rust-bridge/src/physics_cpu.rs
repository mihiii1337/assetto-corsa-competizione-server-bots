//! Windows Hypervisor Platform adapter for the eight fixed simulation entry points.
//! Guest pages belong to the offline world and are never executable in this host process.
use crate::{
    heap::{bridge_heap_alloc, bridge_heap_release, Heap},
    uc_reg_write, Guest,
};
use std::{ffi::c_void, mem, ptr};
use windows_sys::Win32::System::{Hypervisor::*, Memory::*, Performance::*};

const BASE: u64 = 0x140000000;
const TABLE: u64 = 0xd0000000;
const GUARD: u64 = 0x24100000;
const ENTRIES: [u64; 8] = [
    0x3480bd0, 0x38d1220, 0x38e58d0, 0x3485023, 0x34a4fe0, 0x347eed0, 0x38d5360, 0x3471b30,
];
const UC_REGS: [i32; 34] = [
    35, 38, 40, 37, 44, 36, 43, 39, 106, 107, 108, 109, 110, 111, 112, 113, 41, 25, 122, 123, 124,
    125, 126, 127, 128, 129, 130, 131, 132, 133, 134, 135, 136, 137,
];
const FAILURE: i32 = 0x80004005u32 as i32;
const UNEXPECTED: i32 = 0x8000ffffu32 as i32;
const BAD_ARG: i32 = 0x80070057u32 as i32;
const NO_MEMORY: i32 = 0x8007000eu32 as i32;
type Result<T> = std::result::Result<T, i32>;
type HeapCall = unsafe extern "C" fn(u32, u64, u64) -> u64;
#[link(name = "unicorn", kind = "raw-dylib")]
extern "C" {
    pub(super) fn uc_hook_add(
        vm: *mut c_void,
        handle: *mut usize,
        kind: i32,
        callback: *const c_void,
        data: *mut c_void,
        begin: u64,
        end: u64,
        ...
    ) -> i32;
    pub(super) fn uc_hook_del(vm: *mut c_void, handle: usize) -> i32;
    pub(super) fn uc_emu_stop(vm: *mut c_void) -> i32;
    fn uc_reg_read_batch(
        vm: *mut c_void,
        ids: *const i32,
        values: *const *mut c_void,
        n: i32,
    ) -> i32;
    fn uc_reg_write_batch(
        vm: *mut c_void,
        ids: *const i32,
        values: *const *mut c_void,
        n: i32,
    ) -> i32;
}
fn whp(rc: i32) -> Result<()> {
    if rc < 0 {
        Err(rc)
    } else {
        Ok(())
    }
}
fn uc(rc: i32) -> Result<()> {
    if rc != 0 {
        Err(FAILURE)
    } else {
        Ok(())
    }
}

#[repr(align(16))]
struct Registers<const N: usize>([WHV_REGISTER_VALUE; N]);
impl<const N: usize> Registers<N> {
    fn zero() -> Self {
        unsafe { mem::zeroed() }
    }
    fn pointers(&mut self) -> [*mut c_void; N] {
        self.0.each_mut().map(|v| ptr::from_mut(v).cast())
    }
    fn word(&self, i: usize) -> u64 {
        unsafe { self.0[i].Reg64 }
    }
}
pub struct PhysicsCpu {
    sim: *mut c_void,
    partition: WHV_PARTITION_HANDLE,
    processor: bool,
    tables: *mut c_void,
    hooks: [usize; 8],
    regs: [WHV_REGISTER_NAME; 34],
    phases: [[u64; 3]; 8],
    services: [u64; 8],
    fallback: [u64; 48],
    counts: [u64; 48],
    diagnostic: [u64; 12],
    last: [u64; 3],
    tls: [u64; 2],
    power: [u64; 2],
    heap: Option<HeapCall>,
    native_heap: *mut Heap,
    enabled: bool,
    error: i32,
}
impl PhysicsCpu {
    fn new(vm: *mut c_void) -> Self {
        Self {
            sim: vm,
            partition: 0,
            processor: false,
            tables: ptr::null_mut(),
            hooks: [0; 8],
            regs: std::array::from_fn(|i| {
                if i < 18 {
                    i as i32
                } else {
                    WHvX64RegisterXmm0 + (i - 18) as i32
                }
            }),
            phases: [[0; 3]; 8],
            services: [0; 8],
            fallback: [0; 48],
            counts: [0; 48],
            diagnostic: [0; 12],
            last: [0; 3],
            tls: [0; 2],
            power: [0; 2],
            heap: None,
            native_heap: ptr::null_mut(),
            enabled: true,
            error: 0,
        }
    }
    fn set<const N: usize>(
        &self,
        names: &[WHV_REGISTER_NAME; N],
        values: &Registers<N>,
    ) -> Result<()> {
        unsafe {
            whp(WHvSetVirtualProcessorRegisters(
                self.partition,
                0,
                names.as_ptr(),
                N as u32,
                values.0.as_ptr(),
            ))
        }
    }
    fn get<const N: usize>(
        &self,
        names: &[WHV_REGISTER_NAME; N],
        values: &mut Registers<N>,
    ) -> Result<()> {
        unsafe {
            whp(WHvGetVirtualProcessorRegisters(
                self.partition,
                0,
                names.as_ptr(),
                N as u32,
                values.0.as_mut_ptr(),
            ))
        }
    }
    unsafe fn open(&mut self) -> Result<()> {
        whp(WHvCreatePartition(&mut self.partition))?;
        let cores = 1u32;
        whp(WHvSetPartitionProperty(
            self.partition,
            WHvPartitionPropertyCodeProcessorCount,
            ptr::from_ref(&cores).cast(),
            4,
        ))?;
        whp(WHvSetupPartition(self.partition))?;
        whp(WHvCreateVirtualProcessor(self.partition, 0, 0))?;
        self.processor = true;
        const SIZE: usize = 34 * 4096;
        self.tables = VirtualAlloc(ptr::null(), SIZE, MEM_RESERVE | MEM_COMMIT, PAGE_READWRITE);
        if self.tables.is_null() {
            return Err(NO_MEMORY);
        }
        let pages = std::slice::from_raw_parts_mut(self.tables.cast::<u64>(), SIZE / 8);
        pages[0] = (TABLE + 4096) | 3;
        for i in 0..32 {
            pages[512 + i] = (TABLE + (i as u64 + 2) * 4096) | 3;
            for j in 0..512 {
                pages[(2 + i) * 512 + j] = (((i * 512 + j) as u64) << 21) | 0x83;
            }
        }
        whp(WHvMapGpaRange(
            self.partition,
            self.tables,
            TABLE,
            SIZE as u64,
            WHvMapGpaRangeFlagRead | WHvMapGpaRangeFlagWrite,
        ))?;
        let names = [
            WHvX64RegisterCr0,
            WHvX64RegisterCr3,
            WHvX64RegisterCr4,
            WHvX64RegisterEfer,
            WHvX64RegisterCs,
            WHvX64RegisterSs,
            WHvX64RegisterDs,
            WHvX64RegisterEs,
            WHvX64RegisterFs,
            WHvX64RegisterGs,
            WHvX64RegisterXmmControlStatus,
            WHvX64RegisterFpControlStatus,
        ];
        let mut values = Registers::zero();
        for (v, x) in values.0.iter_mut().zip([0x80010033, TABLE, 0x620, 0x500]) {
            v.Reg64 = x;
        }
        for i in 4..10 {
            values.0[i].Segment.Limit = u32::MAX;
            values.0[i].Segment.Selector = if i == 4 { 8 } else { 16 };
            values.0[i].Segment.Anonymous.Attributes = if i == 4 { 0xa09b } else { 0xc093 };
        }
        let g = Guest::new(self.sim, BASE)?;
        values.0[9].Segment.Base = g.reg_bits(251)?;
        values.0[10].XmmControlStatus.Anonymous.XmmStatusControl = g.reg_bits(249)? as u32 | 0x1f80;
        values.0[10].XmmControlStatus.Anonymous.XmmStatusControlMask = 0xffff;
        values.0[11].FpControlStatus.Anonymous.FpControl = 0x37f;
        self.set(&names, &values)
    }
    fn stack(address: u64) -> Result<()> {
        if (0x23000000..=0x231ffff8).contains(&address) {
            Ok(())
        } else {
            Err(UNEXPECTED)
        }
    }
    unsafe fn service(&mut self, g: &Guest, target: u64) -> Result<bool> {
        let heap_op = match target {
            0x21003dd0 => 1,
            0x21003de0 => 2,
            0x21003c40 => 3,
            _ => 0,
        };
        let group = match target {
            0x21003dd0 | 0x21003de0 | 0x21003c40
                if !self.native_heap.is_null() || self.heap.is_some() =>
            {
                0
            }
            0x21001ad0 => 1,
            0x21001ab0 => 2,
            0x590b0050 => 3,
            0x590b0040 => 4,
            0x590b0020 | 0x590b0030 => 5,
            0x590b0000 | 0x590b0010 => 6,
            _ => return Ok(false),
        };
        let names = [
            WHvX64RegisterRsp,
            WHvX64RegisterRip,
            WHvX64RegisterRcx,
            WHvX64RegisterXmm0,
            WHvX64RegisterXmm1,
            WHvX64RegisterRax,
            WHvX64RegisterRdx,
            WHvX64RegisterR8,
        ];
        let mut v = Registers::zero();
        self.get(&names, &mut v)?;
        let arg = v.word(2);
        if (group == 6 && arg != BASE + 0x5260728)
            || (group == 5 && arg != 0xabc)
            || (group == 1 && arg != self.tls[0])
        {
            return Ok(false);
        }
        let sp = v.word(0);
        Self::stack(sp)?;
        v.0[1].Reg64 = g.read::<u64>(sp)?;
        v.0[0].Reg64 = sp + 8;
        self.services[group] += 1;
        match group {
            0 => {
                let size = if heap_op == 3 { arg } else { v.word(6) };
                let alignment = if heap_op == 1 { v.word(7) } else { 32 };
                let result = if let Some(heap) = self.native_heap.as_mut() {
                    if heap_op == 2 {
                        if bridge_heap_release(heap, size) != 0 {
                            return Err(UNEXPECTED);
                        }
                        0
                    } else {
                        if size > 0x8000000 || alignment > 65536 {
                            return Err(NO_MEMORY);
                        }
                        let p = bridge_heap_alloc(heap, self.sim, size, alignment, 0);
                        if p == 0 {
                            return Err(NO_MEMORY);
                        }
                        p
                    }
                } else {
                    self.heap.ok_or(UNEXPECTED)?(heap_op, size, alignment)
                };
                if result == u64::MAX {
                    return Err(NO_MEMORY);
                }
                v.0[5].Reg64 = result;
            }
            1 => v.0[5].Reg64 = self.tls[1],
            2 => {
                let (mut now, mut freq) = (0, 0);
                if QueryPerformanceCounter(&mut now) == 0
                    || QueryPerformanceFrequency(&mut freq) == 0
                    || freq <= 0
                {
                    return Err(FAILURE);
                }
                let ns = (i128::from(now) * 1_000_000_000 / i128::from(freq)) as u64;
                g.write(arg, ns)?;
                v.0[5].Reg64 = 1;
            }
            3 => {
                let x = f32::from_bits(v.word(3) as u32);
                let y = f32::from_bits(v.word(4) as u32);
                v.0[3] = mem::zeroed();
                v.0[3].Reg32 = x.powf(y).to_bits();
            }
            4 => v.0[5].Reg64 = 0,
            5 => v.0[5].Reg64 = 1,
            _ => (),
        }
        self.set(&names, &v)?;
        Ok(true)
    }
    unsafe fn step(&mut self, index: usize) -> Result<()> {
        self.phases[index][0] += 1;
        let g = Guest::new(self.sim, BASE)?;
        let mut state = Registers::<34>::zero();
        uc(uc_reg_read_batch(
            self.sim,
            UC_REGS.as_ptr(),
            state.pointers().as_ptr(),
            34,
        ))?;
        self.set(&self.regs, &state)?;
        let sp = state.word(4);
        Self::stack(sp)?;
        let ret = g.read::<u64>(sp)?;
        g.write(sp, GUARD)?;
        self.diagnostic[..3].copy_from_slice(&[sp, ret, state.word(1)]);
        let pow = self.power;
        let mut saved_pow = None;
        let mut out: WHV_RUN_VP_EXIT_CONTEXT = mem::zeroed();
        let run = (|| {
            if pow[0] != 0 {
                saved_pow = Some(g.read::<u64>(pow[0])?);
                g.write(pow[0], pow[1])?;
            }
            for _ in 0..=6000 {
                whp(WHvRunVirtualProcessor(
                    self.partition,
                    0,
                    ptr::from_mut(&mut out).cast(),
                    mem::size_of_val(&out) as u32,
                ))?;
                if out.ExitReason != WHvRunVpExitReasonMemoryAccess
                    || out.Anonymous.MemoryAccess.AccessInfo.AsUINT32 & 3
                        != WHvMemoryAccessExecute as u32
                    || !self.service(&g, out.VpContext.Rip)?
                {
                    return Ok(());
                }
            }
            Err(UNEXPECTED)
        })();
        let restored = g.write(sp, ret);
        if let Some(value) = saved_pow {
            g.write(pow[0], value)?;
        }
        restored?;
        run?;
        self.get(&self.regs, &mut state)?;
        let pc = state.word(16);
        self.last = [pc, out.Anonymous.MemoryAccess.Gpa, out.ExitReason as u64];
        self.diagnostic[3..7].copy_from_slice(&[
            state.word(4),
            state.word(1),
            state.word(7),
            state.word(3),
        ]);
        if out.ExitReason != WHvRunVpExitReasonMemoryAccess {
            return Err(UNEXPECTED);
        }
        if pc == GUARD {
            self.phases[index][1] += 1;
            state.0[16].Reg64 = ret;
        } else if out.Anonymous.MemoryAccess.AccessInfo.AsUINT32 & 3
            == WHvMemoryAccessExecute as u32
        {
            self.phases[index][2] += 1;
            if let Some(i) = self.fallback.iter().position(|&p| p == 0 || p == pc) {
                self.fallback[i] = pc;
                self.counts[i] += 1
            }
        } else {
            return Err(UNEXPECTED);
        }
        uc(uc_reg_write_batch(
            self.sim,
            UC_REGS.as_ptr(),
            state.pointers().as_ptr(),
            34,
        ))?;
        uc(uc_reg_write(
            self.sim,
            41,
            ptr::from_ref(&state.0[16]).cast(),
        ))
    }
}
impl Drop for PhysicsCpu {
    fn drop(&mut self) {
        unsafe {
            for h in self.hooks.iter().copied().filter(|h| *h != 0) {
                uc_hook_del(self.sim, h);
            }
            if self.processor {
                WHvDeleteVirtualProcessor(self.partition, 0);
            }
            if self.partition != 0 {
                WHvDeletePartition(self.partition);
            }
            if !self.tables.is_null() {
                VirtualFree(self.tables, 0, MEM_RELEASE);
            }
        }
    }
}
unsafe extern "C" fn physics_entry(
    vm: *mut c_void,
    pc: u64,
    _length: u32,
    instance: *mut PhysicsCpu,
) {
    let p = &mut *instance;
    let Some(i) = ENTRIES.iter().position(|rva| BASE + rva == pc) else {
        return;
    };
    if p.error != 0 || (i == 7 && !p.enabled) {
        return;
    }
    if let Err(error) = p.step(i) {
        p.error = error;
        uc_emu_stop(vm);
    }
}

/// # Safety
/// The caller owns a live offline simulation on this thread until close.
#[no_mangle]
pub unsafe extern "C" fn open_physics_cpu(out: &mut *mut PhysicsCpu, vm: *mut c_void) -> i32 {
    *out = ptr::null_mut();
    if vm.is_null() {
        return BAD_ARG;
    }
    let mut p = Box::new(PhysicsCpu::new(vm));
    if let Err(rc) = p.open() {
        return rc;
    }
    *out = Box::into_raw(p);
    0
}
/// # Safety
/// The mapping must refer to a page-aligned allocation owned by this simulation
/// until its partition is closed. Only verified numeric image sections are executable.
#[no_mangle]
pub unsafe extern "C" fn attach_physics_pages(
    p: &PhysicsCpu,
    backing: *const c_void,
    address: u64,
    bytes: u64,
    exec: i32,
) -> i32 {
    if backing.is_null()
        || bytes == 0
        || !address.is_multiple_of(4096)
        || !bytes.is_multiple_of(4096)
        || address
            .checked_add(bytes)
            .is_none_or(|end| end > 32 * 1024 * 1024 * 1024)
    {
        return BAD_ARG;
    }
    WHvMapGpaRange(
        p.partition,
        backing,
        address,
        bytes,
        WHvMapGpaRangeFlagRead
            | if exec == 0 {
                WHvMapGpaRangeFlagWrite
            } else {
                WHvMapGpaRangeFlagExecute
            },
    )
}
/// # Safety
/// The returned CPU handle must remain stable until the hooks have been removed.
#[no_mangle]
pub unsafe extern "C" fn bind_physics_cpu(p: *mut PhysicsCpu) -> i32 {
    let sim = (*p).sim;
    for (i, rva) in ENTRIES.iter().enumerate() {
        let addr = BASE + rva;
        if (*p).hooks[i] != 0 {
            return BAD_ARG;
        }
        let rc = uc_hook_add(
            sim,
            &mut (*p).hooks[i],
            4,
            physics_entry as *const c_void,
            p.cast(),
            addr,
            addr,
        );
        if rc != 0 {
            return rc;
        }
    }
    0
}
#[no_mangle]
pub extern "C" fn set_physics_services(
    p: &mut PhysicsCpu,
    key: u64,
    value: u64,
    slot: u64,
    pow: u64,
) {
    p.tls = [key, value];
    p.power = [slot, pow];
}
#[no_mangle]
pub extern "C" fn bridge_cpu_set_native_heap(p: &mut PhysicsCpu, heap: *mut Heap) {
    p.native_heap = heap;
}
#[no_mangle]
pub extern "C" fn set_physics_heap(p: &mut PhysicsCpu, heap: Option<HeapCall>) {
    p.heap = heap;
}
#[no_mangle]
pub extern "C" fn set_field_step_enabled(p: &mut PhysicsCpu, enabled: i32) {
    p.enabled = enabled != 0;
}
#[no_mangle]
pub extern "C" fn field_service_counts(p: &PhysicsCpu, out: &mut [u64; 8]) {
    *out = p.services;
}
#[no_mangle]
pub extern "C" fn physics_phase_counts(p: &PhysicsCpu, out: &mut [[u64; 3]; 8]) {
    *out = p.phases;
}
#[no_mangle]
pub extern "C" fn physics_cpu_report(p: &PhysicsCpu, out: &mut [u64; 121]) {
    for phase in 0..3 {
        for i in 0..3 {
            out[phase * 3 + i] = p.phases[i][phase];
        }
    }
    out[9..12].copy_from_slice(&p.last);
    out[12] = p.error as u32 as u64;
    out[13..61].copy_from_slice(&p.fallback);
    out[61..109].copy_from_slice(&p.counts);
    out[109..].copy_from_slice(&p.diagnostic);
}
/// # Safety
/// Return a successful open handle exactly once, on its owning thread.
#[no_mangle]
pub unsafe extern "C" fn close_physics_cpu(p: *mut PhysicsCpu) {
    if !p.is_null() {
        drop(Box::from_raw(p));
    }
}
