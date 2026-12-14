//! Construct a driver using the installed game's factory in the offline world.
use super::*;
use crate::physics_cpu::{uc_emu_stop, uc_hook_add, uc_hook_del};
use crate::{uc_mem_read, RSP};

const FORMATS: [&[u8]; 2] = [b"STRAIGHT FACTOR: %f\n", b"Car half width: %f\n"];

struct DriverOutput {
    base: u64,
    binding: u64,
    stream: u64,
    lines: Vec<String>,
    error: i32,
}

impl DriverOutput {
    fn visit(&mut self, g: &Guest, address: u64) -> Result<()> {
        if address == self.binding && g.reg_bits(38)? == 1 {
            return g.reg(35, &self.stream);
        }
        if address != self.binding + 16 || g.reg_bits(40)? != self.stream || self.lines.len() >= 16
        {
            return Err(INVALID);
        }
        let mut bytes = [0u8; 32];
        unsafe {
            check(uc_mem_read(
                g.vm,
                g.reg_bits(106)?,
                bytes.as_mut_ptr().cast(),
                bytes.len(),
            ))?;
        }
        let end = bytes.iter().position(|b| *b == 0).ok_or(INVALID)?;
        let format = FORMATS
            .iter()
            .position(|f| *f == &bytes[..end])
            .ok_or(INVALID)?;
        let args = g.read::<u64>(g.reg_bits(RSP)? + 0x28)?;
        let number = g.read::<f64>(args)?;
        if !number.is_finite() {
            return Err(INVALID);
        }
        let line = match format {
            0 => format!("STRAIGHT FACTOR: {number:.6}"),
            _ => format!("Car half width: {number:.6}"),
        };
        g.reg(35, &(line.len() as u64 + 1))?;
        self.lines.push(line);
        Ok(())
    }
}

unsafe extern "C" fn output(vm: *mut c_void, address: u64, _: u32, context: *mut DriverOutput) {
    let context = &mut *context;
    if let Err(e) = Guest::new(vm, context.base).and_then(|g| context.visit(&g, address)) {
        context.error = e;
        uc_emu_stop(vm);
    }
}

impl WorldBuilder {
    pub(crate) fn driver(&mut self, car: u64, driver: u64) -> Result<Vec<String>> {
        if car == 0 || driver == 0 {
            return Err(INVALID);
        }
        let stream = self.allocate(16)?;
        let binding = self.allocate(32)?;
        let mut code = [0x90u8; 17];
        code[0] = 0xc3;
        code[16] = 0xc3;
        self.g.write(binding, code)?;
        let stdout = self.g.base + 0xfb7cce + 0x2a512ca;
        let print = self.g.base + 0xfb7ced + 0x2a511e3;
        let previous_stream = self.g.read::<u64>(stdout)?;
        let previous_print = self.g.read::<u64>(print)?;
        let mut state = Box::new(DriverOutput {
            base: self.g.base,
            binding,
            stream,
            lines: vec![],
            error: 0,
        });
        let mut handle = 0;
        unsafe {
            check(uc_hook_add(
                self.g.vm,
                &mut handle,
                4,
                output as *const c_void,
                std::ptr::from_mut(state.as_mut()).cast(),
                binding,
                binding + 16,
            ))?;
        }
        let result = (|| {
            self.g.write(stdout, binding)?;
            self.g.write(print, binding + 16)?;
            self.checked_ctor(0x3483a50, &[driver, car], &[])?;
            let vtable = self.g.read::<u64>(driver)?;
            if self.g.read::<u64>(vtable + 8)? != self.g.base + 0x3485020 {
                return Err(INVALID);
            }
            Ok(())
        })();
        let restore_stream = self.g.write(stdout, previous_stream);
        let restore_print = self.g.write(print, previous_print);
        let detach = unsafe { uc_hook_del(self.g.vm, handle) };
        if detach != 0 {
            // The caller must discard this VM. Its callback still owns the data.
            Box::leak(state);
            return Err(detach);
        }
        restore_stream?;
        restore_print?;
        check(state.error)?;
        result?;
        Ok(state.lines)
    }
}

/// # Safety
/// The allocator and both objects belong to the same isolated offline world.
/// Supply enough space for the constructor messages, as a UTF-8 JSON array.
#[no_mangle]
pub unsafe extern "C" fn bridge_world_driver(
    vm: *mut c_void,
    base: u64,
    heap: *mut Heap,
    car: u64,
    driver: u64,
    out: *mut u8,
    capacity: usize,
    n: &mut usize,
) -> i32 {
    status((|| {
        if out.is_null() || capacity < 2048 {
            return Err(INVALID);
        }
        let lines = WorldBuilder::new(vm, base, heap)?.driver(car, driver)?;
        let bytes = serde_json::to_vec(&lines).map_err(|_| INVALID)?;
        if bytes.len() > capacity {
            return Err(INVALID);
        }
        std::ptr::copy_nonoverlapping(bytes.as_ptr(), out, bytes.len());
        *n = bytes.len();
        Ok(())
    })())
}
