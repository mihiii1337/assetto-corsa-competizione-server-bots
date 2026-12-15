//! Run with `cargo run --release --locked --offline -- pit-test`.
//! All routes and pit boxes use synthetic geometry in one coordinate system.

use server_bots_sim::{
    driver::Route,
    dynamics::{Vehicle, HZ},
    pit::{Assignment, PitField},
};
use std::time::{Duration, Instant};

const CARS: usize = 24;
const SECONDS: u32 = 130;
const TICKS: u32 = SECONDS * HZ;
const HOLD_TICKS: u32 = HZ;
const SPACING_TICKS: u32 = HZ * 14 / 10;
const EXIT_X: f64 = 120.0;
const MERGE_M: f64 = 18.0;

fn assigned_slot(index: usize) -> u8 {
    (1 + index * 7 % CARS) as u8
}

fn route(slot: u8) -> Result<Route, String> {
    let x0 = -12.5 * f64::from(slot - 1);
    let mut points: Vec<_> = (0..=30)
        .map(|i| {
            let x = f64::from(i) * 0.5;
            let t = x / 15.0;
            [x0 + x, -6.0 * (1.0 - t * t * (3.0 - 2.0 * t))]
        })
        .collect();
    // Measure the turn along the path. All cars must use the same exit line.
    let turn_m: f64 = points
        .windows(2)
        .map(|p| (p[1][0] - p[0][0]).hypot(p[1][1] - p[0][1]))
        .sum();
    let pit_end_m = turn_m + EXIT_X - (x0 + 15.0);
    points.push([8500.0, 0.0]);
    Route::new(&points, MERGE_M, pit_end_m)
}

pub fn run() -> Result<(), String> {
    let mut assignments = Vec::with_capacity(CARS);
    for slot in (0..CARS).map(assigned_slot) {
        assignments.push(Assignment {
            slot,
            route: route(slot)?,
            stalled: matches!(slot, 3 | 10),
        });
    }
    let mut field = PitField::new(assignments, vec![], SPACING_TICKS)?;
    let initial: Vec<_> = field.cars().iter().map(Vehicle::state).collect();
    let mut starts = [None; CARS];
    let mut exits = [None; CARS];
    let mut peak_kmh = 0.0_f64;
    let mut contacts = 0;
    let mut times = Vec::with_capacity(TICKS as usize);

    for tick in 1..=u64::from(TICKS) {
        let release = tick > u64::from(HOLD_TICKS);
        let now = Instant::now();
        contacts += field.step(release)?;
        times.push(now.elapsed());

        // Check the samples outside the timed step. Cars stay in input order.
        if contacts != 0 {
            return Err(format!("contact at tick {tick}"));
        }
        if field.tick() != tick || field.samples().len() != CARS {
            return Err(format!("incomplete field at tick {tick}"));
        }
        for (i, sample) in field.samples().iter().enumerate() {
            let slot = assigned_slot(i);
            let rank = usize::from(slot - 1);
            let state = field.cars()[i].state();
            if sample.slot != slot
                || sample.tick != tick
                || sample.center != [state.x_m, state.y_m]
                || sample.yaw_rad != state.yaw_rad
                || sample.speed_mps != state.speed_mps
                || !sample.wheel_rad.into_iter().all(f64::is_finite)
            {
                return Err(format!(
                    "invalid motion sample for slot {slot} at tick {tick}"
                ));
            }
            if !release
                && (state != initial[i]
                    || field.restart_count(i) != Some(0)
                    || sample.wheel_rad != [0.; 4])
            {
                return Err(format!("slot {slot} changed before release"));
            }
            if state.speed_mps > 0.0 {
                starts[rank].get_or_insert(tick);
            }
            if field.first_motion(i) != starts[rank] {
                return Err(format!("wrong departure tick for slot {slot}"));
            }
            if exits[rank].is_none() {
                let kmh = state.speed_mps * 3.6;
                if kmh > 60. {
                    return Err(format!("slot {slot} at {kmh} km/h on tick {tick}"));
                }
                peak_kmh = peak_kmh.max(kmh);
                if state.x_m >= EXIT_X {
                    if sample.wheel_rad.iter().any(|&v| v <= 0.) {
                        return Err(format!("no forward wheel motion for slot {slot}"));
                    }
                    exits[rank] = Some(tick);
                }
            }
        }
    }

    let mut last_exit = 0;
    let mut last_start = 0;
    for (rank, (start, exit)) in starts.into_iter().zip(exits).enumerate() {
        let slot = rank + 1;
        let start = start.ok_or_else(|| format!("slot {slot} did not move"))?;
        let exit = exit.ok_or_else(|| format!("slot {slot} did not leave the pit lane"))?;
        if (rank > 0 && start < last_start + u64::from(SPACING_TICKS)) || exit <= last_exit {
            return Err(format!("incorrect release or exit order at slot {slot}"));
        }
        last_start = start;
        last_exit = exit;
    }
    let mut restarts = 0;
    for (i, car) in field.cars().iter().enumerate() {
        let slot = assigned_slot(i);
        let count = field.restart_count(i).ok_or("missing starter count")?;
        if field.slot(i) != Some(slot)
            || count != u64::from(matches!(slot, 3 | 10))
            || !car.engine_running()
        {
            return Err(format!("wrong slot or engine state for slot {slot}"));
        }
        restarts += count;
    }

    let budget = Duration::from_secs_f64(1.0 / f64::from(HZ));
    let misses = times.iter().filter(|&&d| d > budget).count();
    let elapsed: Duration = times.iter().sum();
    times.sort_unstable();
    let p99 = times[(times.len() * 99).div_ceil(100) - 1];
    let worst = times.last().unwrap();
    println!("Synthetic pit lane | {CARS} cars, {SECONDS} s at {HZ} Hz");
    println!(
        "{} exits in slot order, last at {:.3} s | {restarts} restarts, {contacts} contacts",
        CARS,
        last_exit as f64 / f64::from(HZ)
    );
    println!(
        "Peak pit speed {peak_kmh:.3} km/h | {} samples",
        TICKS as usize * CARS
    );
    println!(
        "Field steps {:.4} s, p99 {:.3} ms, worst {:.3} ms, {misses}/{TICKS} over {:.3} ms",
        elapsed.as_secs_f64(),
        p99.as_secs_f64() * 1000.0,
        worst.as_secs_f64() * 1000.0,
        budget.as_secs_f64() * 1000.0
    );
    Ok(())
}
