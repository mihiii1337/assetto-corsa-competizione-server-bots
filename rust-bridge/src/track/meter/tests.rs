use super::*;
use crate::{uc_mem_write, INVALID};

#[link(name = "unicorn", kind = "raw-dylib")]
extern "C" {
    fn uc_open(arch: i32, mode: i32, vm: *mut *mut c_void) -> i32;
    fn uc_close(vm: *mut c_void) -> i32;
    fn uc_mem_map(vm: *mut c_void, address: u64, size: usize, perms: u32) -> i32;
}

struct Machine(Guest);
impl Machine {
    fn new() -> Self {
        let mut vm = ptr::null_mut();
        unsafe {
            check(uc_open(4, 8, &mut vm)).unwrap();
            let m = Self(Guest::new(vm, 1).unwrap());
            check(uc_mem_map(vm, RETURN - 4096, 8192, 7)).unwrap();
            m
        }
    }

    fn program(&self, count: u32) -> u64 {
        // Sum the integers from count down to one. End at the return address.
        let mut code = vec![0x31, 0xc0, 0xb9]; // xor eax, eax; mov ecx, count
        code.extend(count.to_le_bytes());
        code.extend([0x01, 0xc8, 0xff, 0xc9, 0x75, 0xfa]); // add; dec; jnz
        let start = RETURN - code.len() as u64;
        unsafe {
            check(uc_mem_write(
                self.0.vm,
                start,
                code.as_ptr().cast(),
                code.len(),
            ))
            .unwrap();
        }
        start
    }
}
impl Drop for Machine {
    fn drop(&mut self) {
        unsafe {
            uc_close(self.0.vm);
        }
    }
}

#[test]
fn reject_unknown_sizes_and_stop_permanently_on_exhaustion() {
    let m = Meter::new(12, || false);
    assert!(m.charge(8));
    assert!(!m.charge(5));
    assert!(!m.charge(1));
    assert_eq!(m.result.get(), Some(Err(INCOMPLETE)));
    assert!(!Meter::new(1, || false).charge(0));
}

#[test]
fn exact_limit_and_cleanup_after_a_short_budget() {
    let m = Machine::new();
    let start = m.program(100);
    for _ in 0..2 {
        assert_eq!(run(&m.0, start, 0, || false), Err(INVALID));
        assert_eq!(run(&m.0, start, 606, || false), Err(INCOMPLETE));
        assert_ne!(m.0.reg_bits(RIP).unwrap(), RETURN);
        assert_eq!(run(&m.0, start, 607, || false), Ok(true));
        assert_eq!(m.0.reg_bits(35).unwrap(), 5050);
        unsafe {
            check(uc_emu_start(m.0.vm, start, RETURN, 0, 3)).unwrap();
        }
        assert_ne!(m.0.reg_bits(RIP).unwrap(), RETURN);
    }
}

#[test]
fn distinguish_operator_stop_and_timeout_from_normal_completion() {
    let m = Machine::new();
    let start = m.program(100_000_000);
    assert_eq!(run(&m.0, start, usize::MAX, || true), Ok(false));
    assert_ne!(m.0.reg_bits(RIP).unwrap(), RETURN);
    assert_eq!(
        execute(&m.0, start, usize::MAX, || false, 1_000),
        Err(INCOMPLETE)
    );
    assert_ne!(m.0.reg_bits(RIP).unwrap(), RETURN);
    // The original register values and the previous hooks must not affect a new call.
    assert_eq!(run(&m.0, m.program(10), 67, || false), Ok(true));
    assert_eq!(m.0.reg_bits(35).unwrap(), 55);
}
#[test]
fn detach_the_meter_after_an_emulator_error() {
    let m = Machine::new();
    // This address is outside the test program. No instructions can run.
    assert!(run(&m.0, RETURN - 8192, 100, || false).is_err());
    assert_eq!(run(&m.0, m.program(2), 19, || false), Ok(true));
    assert_eq!(m.0.reg_bits(35).unwrap(), 3);
}
