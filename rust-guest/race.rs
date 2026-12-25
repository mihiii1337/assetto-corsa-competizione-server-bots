//! Freestanding Windows x64 formation adapter for the private single-threaded physics guest.
#![no_std]
mod approach;
mod spacing;
mod traffic_spacing;
use core::{mem::MaybeUninit, ptr};

type Controls = unsafe extern "C" fn(*mut u8, *mut u8, f64, *mut u8);
type Rules = unsafe extern "C" fn(*mut u8);
#[no_mangle]
pub static _fltused: i32 = 0;
#[no_mangle]
pub static mut race_random_state: u32 = 1;
#[no_mangle]
pub static mut race_random_calls: u64 = 0;
#[no_mangle]
pub static mut race_external_rule_calls: u64 = 0;
#[no_mangle]
pub static mut race_original_controls: Option<Controls> = None;
#[no_mangle]
pub static mut race_group_rule: Option<Rules> = None;
#[no_mangle]
pub static mut race_limit_kmh: f64 = 0.;
// Only the cars on the stationary grid get a brake command.
#[no_mangle]
pub static mut grid_hold: [u8; 25] = [0; 25];
// The host sets one demand per simulation ID. Zero keeps the usual controls.
#[no_mangle]
pub static mut formation_gap: [f32; 25] = [0.; 25];
#[no_mangle]
pub static mut approach_curves: [approach::Zones; 25] = [approach::EMPTY; 25];
#[no_mangle]
pub static mut approach_enabled: [u8; 25] = [0; 25];
static mut APPROACH_CONTROLS: [approach::Control; 25] = [approach::Control::NEW; 25];
#[no_mangle]
// Per owned simulation id: temporary pedal limit and the actual departure
// point. Server pit numbers and grid ranks are independent of these ids.
pub static mut pit_launch_limits: [[f64; 4]; 25] = [[0.; 4]; 25];
#[no_mangle]
pub static mut pit_lane_limited: [u8; 25] = [0; 25];
#[repr(C)]
#[derive(Clone, Copy)]
pub struct FormationSpeed {
    ticks: u64,
    last: f64,
    peak: f64,
}
#[no_mangle]
pub static mut race_close_speeds: [FormationSpeed; 25] = [FormationSpeed {
    ticks: 0,
    last: 0.,
    peak: 0.,
}; 25];

/// Apply a club rolling-start limit through the pedals of the original car.
/// The underlying driver retains steering, braking for traffic and gear selection.
/// # Safety
/// Called only with an owned AI driver's stock control block in the private guest.
#[no_mangle]
pub unsafe extern "C" fn race_limited_controls(
    driver: *mut u8,
    inputs: *mut u8,
    dt: f64,
    request: *mut u8,
) {
    race_original_controls.unwrap_unchecked()(driver, inputs, dt, request);
    let car = driver.add(0x218).cast::<*mut u8>().read_unaligned();
    let id = car.add(0x5cd0).cast::<i32>().read_unaligned();
    let mut launch = if (1..=24).contains(&id) {
        pit_launch_limits[id as usize][0]
    } else {
        0.
    };
    let owned = (1..=24).contains(&id);
    let in_lane = owned && pit_lane_limited[id as usize] == 1;
    if owned && !in_lane && grid_hold[id as usize] == 1 {
        inputs.add(0x14).cast::<f32>().write_unaligned(0.);
        inputs.add(0x18).cast::<f32>().write_unaligned(1.);
        return;
    }
    let approach = owned && !in_lane && approach_enabled[id as usize] == 1 && launch <= 0.;
    if owned && !approach {
        APPROACH_CONTROLS[id as usize] = approach::Control::NEW;
    }
    if !in_lane && !approach && race_limit_kmh <= 0. && launch <= 0. {
        return;
    }
    let engine = car.add(0xf48).cast::<*mut u8>().read_unaligned();
    let phase = engine.add(0x21c).cast::<i32>().read_unaligned();
    // A late arrival can leave a box while other cars form the grid.
    let formation = !in_lane && race_limit_kmh > 0. && matches!(phase, 5 | 6);
    if owned && traffic_spacing::enabled() {
        traffic_spacing::update(
            id as usize,
            car,
            inputs,
            !in_lane && !formation && launch <= 0. && race_limit_kmh > 0.,
        );
    }
    if !in_lane && !approach && !formation && launch <= 0. {
        return;
    }
    let chassis = car.add(0xf10).cast::<*mut u8>().read_unaligned();
    let body = chassis.add(8).cast::<*mut u8>().read_unaligned();
    if !formation && (1..=24).contains(&id) && launch > 0. {
        let position = body.add(0x138).cast::<f64>();
        let start = &mut pit_launch_limits[id as usize];
        let distance2 = (0..3)
            .map(|axis| {
                let delta = position.add(axis).read_unaligned() - start[axis + 1];
                delta * delta
            })
            .sum::<f64>();
        // End the box turn once. Keep the lane limit on the same step.
        if distance2 >= 18. * 18. {
            start[0] = 0.;
            if !in_lane {
                return;
            }
            launch = 0.;
        }
    }
    let velocity = body.add(0x1d8).cast::<f64>();
    let v2 = (0..3)
        .map(|axis| velocity.add(axis).read_unaligned())
        .map(|v| v * v)
        .sum::<f64>();
    use core::arch::x86_64::{_mm_cvtsd_f64, _mm_set_sd, _mm_sqrt_sd};
    let squared = _mm_set_sd(v2);
    let kmh = 3.6 * _mm_cvtsd_f64(_mm_sqrt_sd(squared, squared));
    if approach && !formation && (1..=24).contains(&id) {
        let throttle = inputs.add(0x14).cast::<f32>();
        let brake = inputs.add(0x18).cast::<f32>();
        let u = car.add(0x5ff8).cast::<f32>().read_unaligned();
        let (t, b) = APPROACH_CONTROLS[id as usize].inputs(
            &approach_curves[id as usize],
            u as f64,
            kmh,
            throttle.read_unaligned(),
            brake.read_unaligned(),
        );
        throttle.write_unaligned(t);
        brake.write_unaligned(b);
        return;
    }
    let slot = car.add(0x61d8).cast::<u16>().read_unaligned();
    if formation && phase == 6 && (1..=25).contains(&slot) {
        let entry = &mut race_close_speeds[slot as usize - 1];
        entry.ticks += 1;
        entry.last = kmh;
        entry.peak = entry.peak.max(kmh);
    }
    // A common early pace prevents a wave of catch-up braking at the back
    // when the front rows are still on the original 50 km/h approach.
    let target = if in_lane && launch <= 0. {
        50.
    } else if !formation {
        launch
    } else if phase == 5 {
        race_limit_kmh.min(50.)
    } else {
        race_limit_kmh
    };
    let headroom = (target - kmh) as f32;
    let throttle = inputs.add(0x14).cast::<f32>();
    let brake = inputs.add(0x18).cast::<f32>();
    let mut max_throttle = ((headroom - 0.6) / 1.8).clamp(0., 1.);
    let mut min_brake = ((0.7 - headroom) * 0.5).clamp(0., 1.);
    if formation && owned {
        // Close the throttle before we add brake pressure. Keep a stronger
        // brake command from the driver or the speed limit.
        let demand = formation_gap[id as usize];
        max_throttle = max_throttle.min((1. - demand * 5.).max(0.));
        min_brake = min_brake.max((demand - 0.2).max(0.) * 0.18);
    }
    throttle.write_unaligned(throttle.read_unaligned().min(max_throttle));
    brake.write_unaligned(brake.read_unaligned().max(min_brake));
}

#[repr(C)]
#[derive(Clone, Copy)]
struct Cars {
    begin: *mut *mut u8,
    end: *mut *mut u8,
    capacity: *mut *mut u8,
}
static mut LAST_ENGINE: *mut u8 = ptr::null_mut();
static mut LAST_TIME: f64 = 0.;
static mut COMPLETE_FLAG: u8 = 0;

/// # Safety
/// Only the owning guest vCPU may access the CRT stream.
#[no_mangle]
pub unsafe extern "C" fn race_random() -> i32 {
    race_random_state = race_random_state.wrapping_mul(214013).wrapping_add(2531011);
    race_random_calls = race_random_calls.wrapping_add(1);
    ((race_random_state >> 16) & 32767) as i32
}

/// # Safety
/// The VM loader binds both callbacks and supplies valid original driver, engine and roster objects.
/// An external car may participate in perception without owning a starting-grid position.
#[no_mangle]
pub unsafe extern "C" fn race_field_controls(
    driver: *mut u8,
    inputs: *mut u8,
    dt: f64,
    request: *mut u8,
) {
    let car = driver.add(0x218).cast::<*mut u8>().read_unaligned();
    let engine = car.add(0xf48).cast::<*mut u8>().read_unaligned();
    let phase = engine.add(0x21c).cast::<i32>().read_unaligned();
    let now = engine.add(0x38).cast::<f64>().read_unaligned();
    if !matches!(phase, 5 | 6) {
        LAST_ENGINE = ptr::null_mut();
        COMPLETE_FLAG = 0;
    } else if engine != LAST_ENGINE || now != LAST_TIME {
        let roster = engine.add(8).cast::<Cars>();
        let previous = roster.read_unaligned();
        let bytes = (previous.end as usize).checked_sub(previous.begin as usize);
        if let Some(bytes) = bytes.filter(|n| *n <= 64 * 8 && n.is_multiple_of(8)) {
            let mut storage = MaybeUninit::<[*mut u8; 64]>::uninit();
            let grid = storage.as_mut_ptr().cast::<*mut u8>();
            let mut count = 0;
            for i in 0..bytes / 8 {
                let entrant = previous.begin.add(i).read();
                let rank = entrant.add(0x61d8).cast::<u16>().read_unaligned();
                if (1..=64).contains(&rank) {
                    grid.add(count).write(entrant);
                    count += 1;
                }
            }
            if count > 0 {
                roster.write_unaligned(Cars {
                    begin: grid,
                    end: grid.add(count),
                    capacity: grid.add(count),
                });
                *engine.add(0x308) = if engine == LAST_ENGINE {
                    COMPLETE_FLAG
                } else {
                    0
                };
                race_group_rule.unwrap_unchecked()(engine);
                COMPLETE_FLAG = *engine.add(0x308);
                roster.write_unaligned(previous);
                race_external_rule_calls = race_external_rule_calls.wrapping_add(1);
            }
        }
        LAST_ENGINE = engine;
        LAST_TIME = now;
    }
    race_limited_controls(driver, inputs, dt, request);
}
