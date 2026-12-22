// In-process bridge for the Windows x64 ACC 1.10.4 physics world.
// All addresses except the borrowed Unicorn instance and output buffers are guest addresses.
#[path = "../../checkpoint_json.rs"]
mod checkpoint_json;
mod course;
mod events;
mod fleet;
mod garage;
mod heap;
mod installation;
pub use installation::drive;
mod model;
mod pacer;
mod pages;
mod physics_cpu;
mod platform;
mod publish;
mod race_reference;
mod sockets;
mod track;
mod vehicle;
mod world;
use std::{ffi::c_void, mem::size_of, ptr};

#[link(name = "unicorn", kind = "raw-dylib")]
extern "C" {
    fn uc_mem_read(vm: *mut c_void, address: u64, dst: *mut c_void, size: usize) -> i32;
    fn uc_mem_write(vm: *mut c_void, address: u64, src: *const c_void, size: usize) -> i32;
    fn uc_reg_read(vm: *mut c_void, id: i32, dst: *mut c_void) -> i32;
    fn uc_reg_write(vm: *mut c_void, id: i32, src: *const c_void) -> i32;
    fn uc_emu_start(vm: *mut c_void, begin: u64, end: u64, timeout: u64, count: usize) -> i32;
}

const STACK: u64 = 0x231ff008;
const RETURN: u64 = 0x24000000;
const RIP: i32 = 41;
const RSP: i32 = 44;
const INTEGER_REGS: [i32; 4] = [38, 40, 106, 107];
const XMM0: i32 = 122;
const INCOMPLETE: i32 = -2;
const STREAM_ERROR: i32 = -3;

type Result<T> = std::result::Result<T, i32>;
fn check(code: i32) -> Result<()> {
    if code == 0 {
        Ok(())
    } else {
        Err(code)
    }
}
fn status(result: Result<()>) -> i32 {
    result.err().unwrap_or(0)
}

// Only integer and IEEE float scalars and their fixed arrays cross guest memory.
trait Value: Copy {}
impl Value for u8 {}
impl Value for u16 {}
impl Value for u32 {}
impl Value for i32 {}
impl Value for u64 {}
impl Value for f32 {}
impl Value for f64 {}
impl<T: Value, const N: usize> Value for [T; N] {}

struct Guest {
    vm: *mut c_void,
    base: u64,
}
impl Guest {
    fn new(vm: *mut c_void, base: u64) -> Result<Self> {
        if vm.is_null() || base == 0 {
            Err(INVALID)
        } else {
            Ok(Self { vm, base })
        }
    }
    fn read<T: Value>(&self, address: u64) -> Result<T> {
        let mut value = std::mem::MaybeUninit::<T>::uninit();
        unsafe {
            check(uc_mem_read(
                self.vm,
                address,
                value.as_mut_ptr().cast(),
                size_of::<T>(),
            ))?;
            Ok(value.assume_init())
        }
    }
    fn write<T: Value>(&self, address: u64, value: T) -> Result<()> {
        unsafe {
            check(uc_mem_write(
                self.vm,
                address,
                ptr::from_ref(&value).cast(),
                size_of::<T>(),
            ))
        }
    }
    fn reg<T: Value>(&self, id: i32, value: &T) -> Result<()> {
        unsafe { check(uc_reg_write(self.vm, id, ptr::from_ref(value).cast())) }
    }
    fn reg_bits(&self, id: i32) -> Result<u64> {
        let mut words = [0u64; 2]; // XMM registers require a full 128-bit destination.
        unsafe { check(uc_reg_read(self.vm, id, words.as_mut_ptr().cast()))? }
        Ok(words[0])
    }
    fn call(&self, rva: u64, ints: &[u64], fp: &[f64], extra: &[u64]) -> Result<()> {
        self.call_at(self.base.checked_add(rva).ok_or(INVALID)?, ints, fp, extra)
    }
    fn call_at(&self, target: u64, ints: &[u64], fp: &[f64], extra: &[u64]) -> Result<()> {
        self.call_limited(target, ints, fp, extra, 0)
    }
    fn call_limited(
        &self,
        target: u64,
        ints: &[u64],
        fp: &[f64],
        extra: &[u64],
        budget: usize,
    ) -> Result<()> {
        self.prepare_call(ints, fp, extra)?;
        unsafe {
            check(uc_emu_start(self.vm, target, RETURN, 0, budget))?;
        }
        if self.reg_bits(RIP)? != RETURN {
            return Err(INCOMPLETE);
        }
        Ok(())
    }
    fn prepare_call(&self, ints: &[u64], fp: &[f64], extra: &[u64]) -> Result<()> {
        self.write(STACK, RETURN)?;
        for (i, arg) in extra.iter().enumerate() {
            self.write(STACK + 0x28 + 8 * i as u64, *arg)?;
        }
        for (id, arg) in INTEGER_REGS.iter().zip(ints) {
            self.reg(*id, arg)?;
        }
        for (i, arg) in fp.iter().enumerate() {
            self.reg(XMM0 + i as i32 + 1, &[arg.to_bits(), 0])?;
        }
        self.reg(RSP, &STACK)
    }
}

#[no_mangle]
pub extern "C" fn bridge_version() -> u32 {
    1
}

#[no_mangle]
pub extern "C" fn bridge_step(
    vm: *mut c_void,
    base: u64,
    engine: u64,
    tick: u64,
    epoch: f64,
) -> i32 {
    status((|| {
        let g = Guest::new(vm, base)?;
        if tick == 0 || !epoch.is_finite() {
            return Err(INVALID);
        }
        g.write(engine + 0x218, u8::from((tick - 1).is_multiple_of(3)))?;
        g.call(
            0x3471b30,
            &[engine],
            &[0.0025, epoch + tick as f64 * 2.5],
            &[],
        )
    })())
}

#[repr(C)]
pub struct Writer {
    buffer: u64,
    payload: u64,
    car: u64,
    connection: u32,
    slot: u32,
    sequence: u32,
    stamp: u32,
    ping: u32,
}

/// Both pointers must remain valid for the call. Output holds one 68-byte motion record.
#[no_mangle]
/// # Safety
/// Supply the current thread's live guest, one readable writer and an exclusive 68-byte output.
pub unsafe extern "C" fn bridge_motion(
    vm: *mut c_void,
    base: u64,
    args: *const Writer,
    output: *mut [u8; 68],
) -> i32 {
    status((|| {
        let g = Guest::new(vm, base)?;
        let w = args.as_ref().ok_or(INVALID)?;
        if output.is_null() {
            return Err(INVALID);
        }
        g.write(w.payload, 0x1eu8)?;
        g.write(w.buffer + 0x10, [w.payload, w.payload + 1, w.payload + 256])?;
        g.call(
            0x352f920,
            &[
                w.buffer,
                w.slot.into(),
                w.connection.into(),
                (w.sequence & 255).into(),
            ],
            &[],
            &[w.stamp.into(), w.ping.into(), w.car],
        )?;
        let [begin, end, cap] = g.read::<[u64; 3]>(w.buffer + 0x10)?;
        if begin != w.payload || end != begin + 68 || cap < end || cap > begin + 256 {
            return Err(STREAM_ERROR);
        }
        output.write(g.read(begin)?);
        Ok(())
    })())
}

#[repr(C)]
pub struct Opponent {
    car: u64,
    wrapper: u64,
    body: u64,
    spline: u64,
    near: u64,
    xyz: u64,
    profile: u64,
    matrix: u64,
    position_method: u64,
    last: [f64; 3],
    has_last: u32,
}

#[no_mangle]
/// # Safety
/// The guest and the exclusive opponent state must belong to the same active simulation.
pub unsafe extern "C" fn bridge_refresh(
    vm: *mut c_void,
    base: u64,
    opponent: *mut Opponent,
) -> i32 {
    status((|| {
        let g = Guest::new(vm, base)?;
        let v = opponent.as_mut().ok_or(INVALID)?;
        g.call(v.position_method, &[v.wrapper, v.xyz], &[], &[])?;
        let point = g.read::<[f64; 3]>(v.xyz)?;
        let distance_sq: f64 = point
            .iter()
            .zip(v.last)
            .map(|(a, b)| (a - b) * (a - b))
            .sum();
        if v.has_last != 0 && distance_sq > 10000.0 {
            g.write(v.near, -1i32)?;
        }
        v.last = point;
        v.has_last = 1;
        g.call(0x34b4700, &[v.spline, v.xyz, v.near], &[], &[])?;
        let u = f32::from_bits(g.reg_bits(XMM0)? as u32);
        g.call(0x3453760, &[v.spline + 0x50, v.xyz], &[0., u.into()], &[])?;
        g.write(v.car + 0x5ff8, u)?;
        g.write(v.car + 0x6000, (-f64::from_bits(g.reg_bits(XMM0)?)) as f32)?;
        let [x, y, z] = g.read::<[f64; 3]>(v.body + 0x1d8)?;
        g.write(v.car + 0x634c, (x * x + y * y + z * z).sqrt() as f32)?;
        g.call(0x346ebf0, &[v.spline, v.profile], &[0., u.into()], &[])?;
        g.write(v.car + 0x6010, g.read::<[f32; 2]>(v.profile + 8)?)?;
        g.write(v.car + 0x602c, g.read::<u32>(v.profile + 0x60)?)?;
        g.call(0x34c8ed0, &[v.wrapper, v.matrix], &[], &[])?;
        let axis = g.read::<[f64; 3]>(v.matrix + 0x40)?;
        let forward = g.read::<[f32; 3]>(v.profile + 0x2c)?;
        let dot: f64 = axis
            .iter()
            .zip(forward)
            .map(|(a, b)| a * f64::from(b))
            .sum();
        g.write(v.car + 0x6030, (3. - 2. * dot.abs()) as f32)
    })())
}

#[no_mangle]
/// # Safety
/// The guest must be live on this thread and the record readable for all 63 bytes.
pub unsafe extern "C" fn bridge_receive(
    vm: *mut c_void,
    base: u64,
    engine: u64,
    scratch: u64,
    net_context: u64,
    slot: u16,
    now: f64,
    record: *const [u8; 63],
) -> i32 {
    status((|| {
        let g = Guest::new(vm, base)?;
        let raw = record.as_ref().ok_or(INVALID)?;
        if u16::from_le_bytes([raw[0], raw[1]]) != slot || !now.is_finite() {
            return Err(INVALID);
        }
        let stream = scratch + 0x100;
        let payload = scratch + 0x200;
        let slot_out = scratch + 0x320;
        g.write(engine + 0x38, now)?;
        g.write(payload, *raw)?;
        g.write(stream + 0x10, [payload, payload + 63])?;
        g.write(stream + 0x28, 0u32)?;
        g.call(0x352ba30, &[scratch, stream, slot_out], &[0., 0., now], &[])?;
        if g.read::<u16>(slot_out)? != slot || g.read::<u32>(stream + 0x28)? != 63 {
            return Err(STREAM_ERROR);
        }
        g.call(0x352f1d0, &[net_context, scratch, slot.into()], &[], &[])
    })())
}
