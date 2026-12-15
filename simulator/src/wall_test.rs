//! End the first offline session with the car in slot 1 against a wall.
//! Start the next session with a fresh field, fresh samples and reversed slots.

use server_bots_sim::{
    contact::Body,
    dynamics::{Controls, Vehicle, HZ, WHEEL_RADIUS},
    field::{Field, Target},
    motion::MotionSink,
};
use std::time::{Duration, Instant};

const CARS: usize = 24;
const TICKS: u32 = 60 * HZ;

fn session(slots: [u8; CARS], after_restart: bool) -> Result<(), String> {
    let start = Instant::now();
    let wall_car = slots
        .iter()
        .position(|&slot| slot == 1)
        .ok_or("missing slot 1")?;
    let body = Vehicle::default().body();
    let wall = Body {
        center: [body.half_length + 0.25, 0.0],
        half_length: 0.25,
        half_width: 6.0,
        inv_mass: 0.0,
        inv_inertia: 0.0,
        ..body
    };
    // Run an independent reference vehicle for each clear lane.
    let mut reference = Vec::with_capacity(CARS);
    for slot in slots {
        let mut car = Vehicle::default();
        if slot != 1 {
            car = Vehicle::rolling(15.0, 1)?;
            car.place(0.0, 12.0 * f64::from(slot - 1), 0.0);
        }
        reference.push(car);
    }
    let mut field = Field::new(reference.clone(), vec![wall])?;
    let mut motion = MotionSink::new(&slots, field.cars())?;
    let setup = start.elapsed();
    if !motion.latest().is_empty() || motion.current().len() != CARS {
        return Err("incorrect initial motion samples".into());
    }
    for (i, sample) in motion.current().iter().enumerate() {
        if sample.tick != 0
            || sample.slot != slots[i]
            || sample.wheel_rad != [0.0; 4]
            || sample.center != reference[i].body().center
            || sample.yaw_rad != 0.0
            || sample.speed_mps != reference[i].state().speed_mps
            || field.restart_count(i) != Some(0)
        {
            return Err(format!("incorrect initial state in slot {}", slots[i]));
        }
    }

    let mut commands = [Controls {
        throttle: 0.4,
        ..Controls::default()
    }; CARS];
    let mut times = Vec::with_capacity(TICKS as usize);
    let mut storage = None;
    // Only the second session has a clear tick before and after the load.
    let padding = u32::from(after_restart);
    let mut first_step = Duration::ZERO;
    for tick in 1..=TICKS + 2 * padding {
        let pressure = tick > padding && tick <= TICKS + padding;
        commands[wall_car].throttle = if pressure { 1.0 } else { 0.0 };
        let now = Instant::now();
        let hits = field.step(&commands)?;
        let count = hits.len();
        let address = hits.as_ptr();
        let first = hits.first().copied();
        let samples = motion.record(u64::from(tick), field.cars())?;
        let elapsed = now.elapsed();

        if tick == 1 {
            first_step = elapsed;
        }
        if pressure {
            times.push(elapsed);
            let hit = first.ok_or_else(|| format!("no contact at tick {tick}"))?;
            if *storage.get_or_insert(address) != address {
                return Err(format!("contact buffer moved at tick {tick}"));
            }
            let c = hit.contact;
            if count != 1
                || hit.car != wall_car
                || hit.other != Target::Wall(0)
                || !c.impulse.is_finite()
                || c.impulse <= 0.0
                || !c.penetration.is_finite()
                || c.penetration <= 0.0
                || !c.point.into_iter().chain(c.normal).all(f64::is_finite)
                || (c.normal[0] - 1.0).hypot(c.normal[1]) > 1e-9
                || (c.point[0] - body.half_length).abs() > c.penetration
                || c.point[1].abs() > body.half_width
            {
                return Err(format!("incorrect wall contact at tick {tick}"));
            }
        } else if count != 0 {
            return Err(format!("unexpected contact at tick {tick}"));
        }

        if samples.len() != CARS {
            return Err(format!("incomplete field at tick {tick}"));
        }
        for (i, sample) in samples.iter().enumerate() {
            let slot = slots[i];
            let state = field.cars()[i].state();
            if i == wall_car {
                if state.speed_mps > 1e-9
                    || state.x_m.abs() > 1e-9
                    || state.y_m.abs() > 1e-9
                    || state.yaw_rad.abs() > 1e-9
                    || state.yaw_rate_rps.abs() > 1e-9
                {
                    return Err(format!("slot 1 moved at tick {tick}"));
                }
            } else {
                reference[i].step(commands[i]);
                if state != reference[i].state() || state.speed_mps <= 0.0 {
                    return Err(format!("unexpected motion in slot {slot} at tick {tick}"));
                }
            }
            if sample.slot != slot
                || sample.tick != u64::from(tick)
                || sample.center != [state.x_m, state.y_m]
                || sample.yaw_rad != state.yaw_rad
                || sample.speed_mps != state.speed_mps
                || !sample
                    .wheel_rad
                    .iter()
                    .all(|angle| (angle * WHEEL_RADIUS - state.x_m).abs() <= 1e-7)
            {
                return Err(format!("incorrect sample in slot {slot} at tick {tick}"));
            }
        }
    }

    let number = 1 + padding;
    println!(
        "Session {number} | {TICKS} wall contacts, 1 per tick under pressure | setup {:.3} ms, first step {:.3} ms",
        setup.as_secs_f64() * 1000.0, first_step.as_secs_f64() * 1000.0
    );
    crate::step_times::report("Field and motion under load", &mut times);
    Ok(())
}

pub fn run() -> Result<(), String> {
    let mut slots = std::array::from_fn(|i| (i + 1) as u8);
    session(slots, false).map_err(|e| format!("session 1 failed, {e}"))?;
    slots.reverse();
    session(slots, true).map_err(|e| format!("session 2 failed, {e}"))?;
    println!("Synthetic wall test | {CARS} cars, 2 sessions at {HZ} Hz, 1 restart");
    println!("0 contacts on the first tick after restart and on release");
    Ok(())
}
