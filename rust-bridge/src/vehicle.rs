//! Restore the original car and verify all six dynamic bodies before publishing its pose.
use super::{check, status, uc_mem_write, Guest, Result, INVALID};
use serde::Deserialize;
use std::{ffi::c_void, slice};

const RAX: i32 = 35;
const MISMATCH: i32 = -4;

#[repr(C)]
pub struct DriverSetup {
    pub(crate) track_position: f32,
    pub(crate) speed: f32,
    pub(crate) steering: [f32; 7],
    pub(crate) mode: i32,
    pub(crate) switches: [u8; 3],
    pub(crate) operating: [f32; 5],
    pub(crate) pressure: f64,
}

#[no_mangle]
pub extern "C" fn bridge_driver_setup(
    vm: *mut c_void,
    base: u64,
    car: u64,
    driver: u64,
    track: u64,
    s: &DriverSetup,
) -> i32 {
    status((|| {
        let g = Guest::new(vm, base)?;
        if car == 0
            || driver == 0
            || track == 0
            || g.read::<u64>(car + 0x6230)? != driver
            || !s.pressure.is_finite()
            || ![s.track_position, s.speed]
                .iter()
                .chain(&s.steering)
                .chain(&s.operating)
                .all(|v| v.is_finite())
        {
            return Err(INVALID);
        }
        let course = g.read::<u64>(track + 0x80)?;
        if course == 0 {
            return Err(INVALID);
        }
        g.write(car + 0x5ff8, s.track_position)?;
        g.write(car + 0x6008, g.read::<f64>(course + 0xf8 + 0x70)?)?;
        g.write(car + 0x634c, s.speed)?;
        for (off, &v) in [0x2a8, 0x2ac, 0x2b0, 0x2b4, 0x204, 0x84, 0x18]
            .into_iter()
            .zip(&s.steering)
        {
            g.write(driver + off, v)?;
        }
        g.write(driver + 0x214, s.mode)?;
        for (off, &v) in [0x1e1, 0x198, 0x428].into_iter().zip(&s.switches) {
            g.write(driver + off, v)?;
        }
        for (off, &v) in [0x1c, 0x418, 0x90, 0xe4, 0xe8]
            .into_iter()
            .zip(&s.operating)
        {
            g.write(driver + off, v)?;
        }
        g.write(driver + 0x3c8, s.pressure)
    })())
}

#[derive(Deserialize)]
struct Vector {
    x: f64,
    y: f64,
    z: f64,
}
impl Vector {
    fn error(&self, actual: [f64; 3]) -> Result<f64> {
        let [x, y, z] = actual;
        let deviation = (x - self.x).hypot(y - self.y).hypot(z - self.z);
        if deviation <= 0.001 {
            Ok(deviation)
        } else {
            Err(MISMATCH)
        }
    }
}
#[derive(Deserialize)]
struct Matrix {
    position: Vector,
}
#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Body {
    matrix: Matrix,
    velocity: Vector,
    angular_velocity: Vector,
}
#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Sample {
    body: Body,
    fuel_tank_body: Body,
    susp_bodies: [Body; 4],
}
#[derive(Deserialize)]
struct Save {
    cars: [Sample; 1],
}

#[repr(C)]
pub struct Buffers {
    pub(crate) content: u64,
    pub(crate) capacity: u64,
    pub(crate) string: u64,
    pub(crate) view: u64,
    pub(crate) cars: u64,
}
#[repr(C)]
#[derive(Default)]
pub struct Verified {
    position: [f64; 3],
    velocity: [f64; 3],
    errors: [[f64; 3]; 6],
}

fn chassis(g: &Guest, wrapper_field: u64) -> Result<u64> {
    let wrapper = g.read::<u64>(wrapper_field)?;
    if wrapper == 0 {
        return Err(INVALID);
    }
    let body = g.read::<u64>(wrapper.checked_add(8).ok_or(INVALID)?)?;
    if body == 0 {
        return Err(INVALID);
    }
    Ok(body)
}

/// # Safety
/// The caller owns the live VM and all scratch buffers on this thread for this call.
/// `payload` contains `len` readable UTF-8 bytes, `out` is exclusive.
#[no_mangle]
pub unsafe extern "C" fn bridge_vehicle_restore(
    vm: *mut c_void,
    base: u64,
    engine: u64,
    car: u64,
    b: &Buffers,
    payload: *const u8,
    len: usize,
    out: &mut Verified,
) -> i32 {
    status((|| {
        if payload.is_null()
            || len == 0
            || len as u64 >= b.capacity
            || car == 0
            || engine == 0
            || [b.content, b.string, b.view, b.cars].contains(&0)
        {
            return Err(INVALID);
        }
        let g = Guest::new(vm, base)?;
        let blob = slice::from_raw_parts(payload, len);
        let [saved] = serde_json::from_slice::<Save>(blob)
            .map_err(|_| INVALID)?
            .cars;
        check(uc_mem_write(vm, b.content, blob.as_ptr().cast(), len))?;
        g.write(b.content.checked_add(len as u64).ok_or(INVALID)?, 0u8)?;
        g.write(b.string, [b.content, 0, len as u64, len as u64])?;
        g.write(b.cars, car)?;
        g.write(b.view + 8, [b.cars, b.cars + 8, b.cars + 8])?;
        g.call(0x34aff40, &[engine, b.string, b.view], &[], &[])?;
        if g.reg_bits(RAX)? as u8 == 0 {
            return Err(MISMATCH);
        }

        let body = chassis(&g, car + 0xf10)?;
        let mut result = Verified {
            position: g.read(body + 0x138)?,
            ..Default::default()
        };
        g.call(0x38cfdd0, &[body], &[], &[])?;
        result.velocity = g.read(g.reg_bits(RAX)?)?;
        saved.body.velocity.error(result.velocity)?;
        let wheels = g.read::<u64>(car + 0x5640)?;
        if wheels == 0 {
            return Err(INVALID);
        }
        let mut bodies = [body, chassis(&g, car + 0xf20)?, 0, 0, 0, 0];
        for (dst, wheel) in bodies[2..].iter_mut().zip(g.read::<[u64; 4]>(wheels)?) {
            if wheel == 0 {
                return Err(INVALID);
            }
            *dst = chassis(&g, wheel + 0x198)?;
        }
        let parts = [&saved.body, &saved.fuel_tank_body]
            .into_iter()
            .chain(&saved.susp_bodies);
        for ((errors, body), values) in result.errors.iter_mut().zip(bodies).zip(parts) {
            *errors = [
                values.matrix.position.error(g.read(body + 0x138)?)?,
                values.velocity.error(g.read(body + 0x1d8)?)?,
                values.angular_velocity.error(g.read(body + 0x1f8)?)?,
            ];
        }
        *out = result;
        Ok(())
    })())
}

#[no_mangle]
pub extern "C" fn bridge_vehicle_ignition(
    vm: *mut c_void,
    base: u64,
    car: u64,
    gear: i32,
    on: u8,
    drivetrain: &[f64; 6],
) -> i32 {
    status((|| {
        let g = Guest::new(vm, base)?;
        if car == 0 || on > 1 || !drivetrain.iter().all(|v| v.is_finite()) {
            return Err(INVALID);
        }
        g.call(0x34a8440, &[car + 0x1060, gear as u64, 1], &[], &[])?;
        for (offset, &v) in [0x1068, 0x1080, 0x1098, 0x10b0, 0x1110, 0x1188]
            .into_iter()
            .zip(drivetrain)
        {
            g.write(car + offset, v)?;
        }
        g.write(car + 0x1244, on)
    })())
}

#[no_mangle]
pub extern "C" fn bridge_vehicle_depart(vm: *mut c_void, base: u64, car: u64, driver: u64) -> i32 {
    status((|| {
        let g = Guest::new(vm, base)?;
        if car == 0 || driver == 0 || g.read::<u64>(car + 0x6230)? != driver {
            return Err(INVALID);
        }
        g.call(0x347d580, &[car, 0], &[], &[])?;
        g.write(car + 0x1244, 1u8)?;
        g.write(car + 0x1182, 1u8)?;
        g.call(0x347f320, &[car, 2], &[], &[])?;
        if g.read::<u8>(car + 0x63c0)? != 2 {
            return Err(MISMATCH);
        }
        Ok(())
    })())
}

#[no_mangle]
pub extern "C" fn bridge_vehicle_start_command(
    vm: *mut c_void,
    base: u64,
    car: u64,
    command: u8,
) -> i32 {
    status((|| {
        let g = Guest::new(vm, base)?;
        if car == 0 || !matches!(command, 0 | 2 | 3) || g.read::<u64>(car + 0x6230)? == 0 {
            return Err(INVALID);
        }
        if command == 3 {
            g.write(car + 0x1244, 1u8)?;
            g.write(car + 0x1182, 1u8)?;
        }
        g.call(0x347f320, &[car, command.into()], &[], &[])
    })())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn restore_checks_one_millimetre_and_rejects_nonfinite_positions() {
        let v = Vector {
            x: 1.,
            y: 2.,
            z: -3.,
        };
        assert!(v.error([1., 2.0009, -3.]).is_ok());
        assert_eq!(v.error([1.0008, 2.0008, -3.]), Err(MISMATCH));
        assert_eq!(v.error([f64::NAN, 2., -3.]), Err(MISMATCH));
    }
}
