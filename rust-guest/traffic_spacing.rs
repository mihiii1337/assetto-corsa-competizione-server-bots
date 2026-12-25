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
#[no_mangle]
pub static mut spacing_start: [u8; 25] = [0; 25];
#[no_mangle]
pub static mut spacing_follow: [spacing::Follow; 25] = [spacing::Follow::NEW; 25];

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
    let start = &mut spacing_start[id];
    let follow = &mut spacing_follow[id];
    if !active {
        *start = 0;
        *follow = spacing::Follow::NEW;
        lift.reset();
        return;
    }
    let windows = &*core::ptr::addr_of!(spacing_windows);
    let u = car.add(0x5ff8).cast::<f32>().read_unaligned();
    let zone = spacing::select_after_green(windows, u, start);
    if !zone.is_some_and(|w| w.mode == spacing::Mode::Follow) {
        *follow = spacing::Follow::NEW;
    }
    if zone.is_none() && !lift.reducing() {
        return;
    }
    if !(0.0..=1.0).contains(&u) {
        *follow = spacing::Follow::NEW;
        lift.reset();
        return;
    }
    let field = &*core::ptr::addr_of!(spacing_field);
    let Some(&[_, body]) = field.iter().find(|&&[c, b]| c == car as u64 && b != 0) else {
        *start = 0;
        *follow = spacing::Follow::NEW;
        lift.reset();
        return;
    };
    let others = field
        .iter()
        .filter(|&&[c, b]| c != 0 && c != car as u64 && b != 0)
        .map(|&[c, b]| (c, sample(c as *mut u8, b as *mut u8)));
    let throttle = inputs.add(0x14).cast::<f32>();
    let input = throttle.read_unaligned();
    let limit = match zone {
        Some(mut section) if section.mode == spacing::Mode::Follow => {
            let own = sample(car, body as *mut u8);
            if !(0.0..=1.0).contains(&input) {
                *follow = spacing::Follow::NEW;
                lift.reset();
                return;
            }
            if let Some(lead) = follow.observe(section, spacing_length, own, others) {
                section.mode = spacing::Mode::SlowCorner;
                lift.limit(
                    Some(section),
                    spacing_length,
                    own,
                    core::iter::once(lead),
                    input,
                )
            } else {
                lift.release(input)
            }
        }
        Some(section) => lift.limit(
            Some(section),
            spacing_length,
            sample(car, body as *mut u8),
            others.map(|(_, car)| car),
            input,
        ),
        None => lift.release(input),
    };
    if limit < input {
        throttle.write_unaligned(limit);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // This is the only test that installs a roster in the callback module.
    // These arrays stand in for two owned cars. No game files are necessary.
    #[test]
    fn apply_and_release_the_limit_on_the_active_driver() {
        let mut cars = [[0u8; 0x6010]; 2];
        let mut bodies = [[0u8; 0x200]; 2];
        let mut inputs = [0u8; 0x40];
        let a = cars[0].as_mut_ptr();
        let b = cars[1].as_mut_ptr();
        let mut apply = |step: i32, request: f32, active: bool| {
            // Speed 60 m/s. Each step is 0.15 m. The other car is 5 m ahead.
            let u = 0.5 + step as f32 * 0.15 / 5000.;
            inputs[0x14..0x18].copy_from_slice(&request.to_ne_bytes());
            unsafe {
                a.add(0x5ff8).cast::<f32>().write_unaligned(u);
                b.add(0x5ff8).cast::<f32>().write_unaligned(u + 0.001);
                update(1, a, inputs.as_mut_ptr(), active);
            }
            f32::from_ne_bytes(inputs[0x14..0x18].try_into().unwrap())
        };
        for body in &mut bodies {
            body[0x1d8..0x1e0].copy_from_slice(&60f64.to_ne_bytes());
        }
        unsafe {
            spacing_length = 5000.;
            spacing_windows[0] = [0.45, 0.50, 1.];
            spacing_field[0] = [a as u64, bodies[0].as_ptr() as u64];
            spacing_field[1] = [b as u64, bodies[1].as_ptr() as u64];
            assert!(enabled());
        }
        let mut previous = 1.;
        for step in -400..=200 {
            let output = apply(step, 1., true);
            assert!((output - previous).abs() <= 0.005001);
            if step == -100 {
                assert!(output < 0.001);
            }
            if step == 0 {
                assert!((output - 0.50).abs() < 0.006);
            }
            previous = output;
        }
        assert_eq!(previous, 1.);
        // A fresh request after coasting must not inherit the previous limit.
        for step in -300..-250 {
            assert!(apply(step, 1., true) < 1.);
        }
        assert_eq!(apply(0, 0., true), 0.);
        assert_eq!(apply(1, 1., true), 1.);
        // More than one step of reduction must remain if a reset fails.
        for step in -300..-295 {
            assert!(apply(step, 1., true) < 1.);
        }
        assert_eq!(apply(0, 1., false), 1.);
        assert_eq!(apply(1, 1., true), 1.);
        assert!(apply(-300, 1., true) < 1.);
        assert!(apply(-299, 1., true) < 1.);
        unsafe {
            spacing_field[0] = [0; 2];
        }
        assert_eq!(apply(0, 1., true), 1.);
        unsafe {
            spacing_field[0] = [a as u64, bodies[0].as_ptr() as u64];
        }
        assert_eq!(apply(1, 1., true), 1.);
        unsafe {
            spacing_windows[0] = [0.94, 0.055, spacing::START];
            spacing_start[1] = 1;
        }
        // The test car is at 0.98, then 0.02, then outside the section.
        assert!(apply(16000, 1., true) < 1.);
        assert!(apply(-16000, 1., true) < 1.);
        assert_eq!(apply(0, 0., true), 0.);
        assert_eq!(apply(16000, 1., true), 1.);
        unsafe {
            spacing_start[1] = 1;
        }
        assert!(apply(16000, 1., true) < 1.);
        assert_eq!(apply(16000, 1., false), 1.);
        assert_eq!(apply(16000, 1., true), 1.);
        // The third driver follows the first driver for 199 steps.
        // Its exit must not interrupt the count for the first driver.
        let mut third = [0u8; 0x6010];
        third[0x5ff8..0x5ffc].copy_from_slice(&0.49f32.to_ne_bytes());
        let third_car = third.as_mut_ptr();
        let mut body = bodies[0];
        let mut other_inputs = [0u8; 0x40];
        unsafe {
            spacing_windows[0] = [0.45, 0.50, spacing::FOLLOW];
            spacing_field[2] = [third_car as u64, body.as_mut_ptr() as u64];
        }
        let mut other = |active| {
            other_inputs[0x14..0x18].copy_from_slice(&1f32.to_ne_bytes());
            unsafe {
                update(3, third_car, other_inputs.as_mut_ptr(), active);
            }
            f32::from_ne_bytes(other_inputs[0x14..0x18].try_into().unwrap())
        };
        for _ in 0..199 {
            assert_eq!(apply(-300, 1., true), 1.);
            assert_eq!(other(true), 1.);
        }
        assert_eq!(other(false), 1.);
        assert_eq!(apply(-300, 1., true), 0.995);
        assert_eq!(other(true), 1.);
        assert_eq!(other(false), 1.);
        assert_eq!(apply(-300, 1., false), 1.);
        for _ in 0..199 {
            assert_eq!(apply(-300, 1., true), 1.);
        }
        assert_eq!(apply(1, 1., true), 1.);
        assert_eq!(apply(-300, 1., true), 1.);
        assert_eq!(apply(-300, 1., false), 1.);
        unsafe {
            spacing_field = [[0; 2]; 25];
            spacing_windows = [[0.; 3]; spacing::COUNT];
            spacing_length = 0.;
        }
    }
}
