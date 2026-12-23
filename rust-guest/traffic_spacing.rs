//! The host replaces this table between steps when the roster changes.
use crate::spacing::{self, Car, Lift};

#[no_mangle]
pub static mut spacing_windows: spacing::Windows = [[0.; 3]; spacing::COUNT];
#[no_mangle]
pub static mut spacing_length: f64 = 0.;
#[no_mangle]
pub static mut spacing_field: [[u64; 2]; 25] = [[0; 2]; 25];
#[no_mangle]
pub static mut spacing_lift: [Lift; 25] = [Lift::NEW; 25];

pub(super) unsafe fn enabled() -> bool {
    spacing_length > 0.
}

// Use the same body velocity as the speed limit. Read only the active
// pairs that the host put in the contact graph for this step.
unsafe fn sample(car: *mut u8, body: *mut u8) -> Car {
    use core::arch::x86_64::{_mm_cvtsd_f64, _mm_set_sd, _mm_sqrt_sd};
    let velocity = body.add(0x1d8).cast::<f64>();
    let v2 = (0..3)
        .map(|axis| velocity.add(axis).read_unaligned())
        .map(|v| v * v)
        .sum::<f64>();
    let x = _mm_set_sd(v2);
    Car {
        speed: _mm_cvtsd_f64(_mm_sqrt_sd(x, x)),
        offset: car.add(0x6000).cast::<f32>().read_unaligned(),
        position: car.add(0x5ff8).cast::<f32>().read_unaligned(),
    }
}

// The control callback checks the simulation ID before it calls this function.
pub(super) unsafe fn update(id: usize, car: *mut u8, inputs: *mut u8, active: bool) {
    let lift = &mut spacing_lift[id];
    if !active {
        lift.reset();
        return;
    }
    let windows = &*core::ptr::addr_of!(spacing_windows);
    let u = car.add(0x5ff8).cast::<f32>().read_unaligned();
    let Some(zone) = spacing::select(windows, u) else {
        lift.reset();
        return;
    };
    let field = &*core::ptr::addr_of!(spacing_field);
    let Some(&[_, body]) = field.iter().find(|&&[c, b]| c == car as u64 && b != 0) else {
        lift.reset();
        return;
    };
    let others = field
        .iter()
        .filter(|&&[c, b]| c != 0 && c != car as u64 && b != 0)
        .map(|&[c, b]| sample(c as *mut u8, b as *mut u8));
    let throttle = inputs.add(0x14).cast::<f32>();
    let input = throttle.read_unaligned();
    let limit = lift.limit(
        Some(zone),
        spacing_length,
        sample(car, body as *mut u8),
        others,
        input,
    );
    if limit < input {
        throttle.write_unaligned(limit);
    }
}
