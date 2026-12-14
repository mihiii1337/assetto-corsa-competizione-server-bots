//! Consume disposable collision notifications between steps on the owning simulation thread.
use super::{status, Guest, Result, INVALID};
use std::ffi::c_void;

const ENGINE_VTABLE: u64 = 0x45c4ff0;
const QUEUE_VTABLE: u64 = 0x45c4fb8;
const QUEUE_OFFSET: u64 = 0x48;
const POP_IMPORT: u64 = 0x3a07118;
const RAX: i32 = 35;

#[repr(C)]
#[derive(Default)]
pub struct PhysicsEvents {
    queue: u64,
    pop: u64,
    removed: u64,
}

#[no_mangle]
pub extern "C" fn bridge_events_init(
    vm: *mut c_void,
    base: u64,
    engine: u64,
    out: &mut PhysicsEvents,
) -> i32 {
    status((|| {
        let g = Guest::new(vm, base)?;
        let queue = engine.checked_add(QUEUE_OFFSET).ok_or(INVALID)?;
        if g.read::<u64>(engine)?.checked_sub(base) != Some(ENGINE_VTABLE)
            || g.read::<u64>(queue)?.checked_sub(base) != Some(QUEUE_VTABLE)
        {
            return Err(INVALID);
        }
        let pop = g.read::<u64>(base.checked_add(POP_IMPORT).ok_or(INVALID)?)?;
        if pop == 0 {
            return Err(INVALID);
        }
        *out = PhysicsEvents {
            queue,
            pop,
            removed: 0,
        };
        Ok(())
    })())
}

fn drain(limit: u32, removed: &mut u64, mut pop: impl FnMut() -> Result<bool>) -> Result<()> {
    for _ in 0..limit.min(64) {
        if !pop()? {
            break;
        }
        *removed += 1;
    }
    Ok(())
}

#[no_mangle]
pub extern "C" fn bridge_events_clear(
    vm: *mut c_void,
    base: u64,
    state: &mut PhysicsEvents,
    limit: u32,
) -> i32 {
    status((|| {
        let g = Guest::new(vm, base)?;
        if state.queue == 0 || state.pop == 0 {
            return Err(INVALID);
        }
        drain(limit, &mut state.removed, || {
            g.call_at(state.pop, &[state.queue, 0], &[], &[])?;
            Ok(g.reg_bits(RAX)? as u8 != 0)
        })
    })())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn bounded_drain_preserves_remaining_contacts_and_partial_error_count() {
        let mut pending = 67u32;
        let mut removed = 0;
        let mut pop = || {
            Ok(if pending == 0 {
                false
            } else {
                pending -= 1;
                true
            })
        };
        drain(100, &mut removed, &mut pop).unwrap();
        assert_eq!(removed, 64);
        drain(64, &mut removed, pop).unwrap();
        assert_eq!((removed, pending), (67, 0));
        let mut calls = 0;
        assert_eq!(
            drain(64, &mut removed, || {
                calls += 1;
                if calls == 2 {
                    Err(INVALID)
                } else {
                    Ok(true)
                }
            }),
            Err(INVALID)
        );
        assert_eq!(removed, 68);
    }
}
