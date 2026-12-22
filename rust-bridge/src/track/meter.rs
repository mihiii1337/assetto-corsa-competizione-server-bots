//! Bound the work of a large, static circuit surface during scene creation.
//! This meter belongs to one synchronous call on the simulation thread.
use crate::{
    check,
    physics_cpu::{uc_emu_stop, uc_hook_add, uc_hook_del},
    uc_emu_start, Guest, Result, INCOMPLETE, INVALID, RETURN, RIP,
};
use std::{cell::Cell, ffi::c_void, ptr};

const BLOCK: i32 = 1 << 3;
// UC_CTL_WRITE(UC_CTL_TB_FLUSH, 0) in Unicorn 2.1.4.
const FLUSH: i32 = (1 << 30) | 10;
const POLL_BYTES: usize = 4 * 1024 * 1024;
// A second bound if the emulator does not reach the next block.
const TIMEOUT_US: u64 = 30_000_000;

#[link(name = "unicorn", kind = "raw-dylib")]
extern "C" {
    fn uc_ctl(vm: *mut c_void, operation: i32, ...) -> i32;
}

struct Meter {
    remaining: Cell<usize>,
    until_poll: Cell<usize>,
    result: Cell<Option<Result<bool>>>,
    stop: fn() -> bool,
}

impl Meter {
    fn new(budget: usize, stop: fn() -> bool) -> Self {
        Self {
            remaining: Cell::new(budget),
            until_poll: Cell::new(POLL_BYTES),
            result: Cell::new(None),
            stop,
        }
    }

    // Charge the full byte count before the block runs. An x86 instruction
    // occupies at least one byte. A partial block still costs the full amount.
    fn charge(&self, bytes: usize) -> bool {
        if self.result.get().is_some() {
            return false;
        }
        let left = self.remaining.get();
        if bytes == 0 || bytes > left {
            self.result.set(Some(Err(INCOMPLETE)));
            return false;
        }
        self.remaining.set(left - bytes);
        let next = self.until_poll.get();
        if bytes >= next {
            self.until_poll.set(POLL_BYTES);
            if (self.stop)() {
                self.result.set(Some(Ok(false)));
                return false;
            }
        } else {
            self.until_poll.set(next - bytes);
        }
        true
    }
}

unsafe extern "C" fn on_block(vm: *mut c_void, _: u64, size: u32, arg: *mut c_void) {
    let meter = &*arg.cast::<Meter>();
    if !meter.charge(size as usize) && uc_emu_stop(vm) != 0 {
        meter.result.set(Some(Err(INCOMPLETE)));
    }
}

/// Return false only for an operator request to discard this scene.
pub(super) fn run(g: &Guest, target: u64, budget: usize, stop: fn() -> bool) -> Result<bool> {
    execute(g, target, budget, stop, TIMEOUT_US)
}

fn execute(
    g: &Guest,
    target: u64,
    budget: usize,
    stop: fn() -> bool,
    timeout: u64,
) -> Result<bool> {
    if budget == 0 || timeout == 0 || target == RETURN {
        return Err(INVALID);
    }
    let meter = Box::new(Meter::new(budget, stop));
    let mut handle = 0;
    // The VM belongs to this thread. A cached translation can precede the
    // hook or refer to it after removal. Discard both sets of translations.
    unsafe {
        check(uc_ctl(g.vm, FLUSH))?;
        check(uc_hook_add(
            g.vm,
            &mut handle,
            BLOCK,
            on_block as *const c_void,
            ptr::from_ref(&*meter).cast_mut().cast(),
            1,
            0,
        ))?;
        let rc = uc_emu_start(g.vm, target, RETURN, timeout, 0);
        let detached = uc_hook_del(g.vm, handle);
        let flushed = uc_ctl(g.vm, FLUSH);
        if detached != 0 || flushed != 0 {
            // The scene must be discarded. A residual callback must not
            // use freed memory. The meter contains no borrowed references.
            meter.result.set(Some(Err(INVALID)));
            Box::leak(meter);
            return Err(INVALID);
        }
        check(rc)?;
    }
    if let Some(result) = meter.result.get() {
        return result;
    }
    if meter.remaining.get() == budget || g.reg_bits(RIP)? != RETURN {
        return Err(INCOMPLETE);
    }
    Ok(true)
}

#[cfg(test)]
mod tests;
