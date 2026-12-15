//! Run with `cargo run --release --offline --example field_test`.
//! These are ideal straight-line and wall tests, with no track or game.

use server_bots_sim::{
    contact::Body,
    dynamics::{Controls, Vehicle, HZ},
    field::{Field, Target},
    formation::{Formation, Start, TARGET_KMH},
};
use std::time::{Duration, Instant};

const CARS: usize = 24;
const TICKS: u32 = HZ * 60;
const HOLD_TICKS: u32 = HZ * 3;
const ROLLING: [usize; CARS] = [
    1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24,
];
const SHUFFLED: [usize; CARS] = [
    17, 9, 4, 3, 14, 1, 7, 5, 21, 13, 15, 19, 16, 22, 11, 6, 18, 2, 23, 20, 24, 10, 8, 12,
];

fn wall_field() -> Result<Field, String> {
    let mut cars = Vec::new();
    let mut walls = Vec::new();
    for i in 0..CARS {
        let mut car = Vehicle::default();
        let y = i as f64 * 4.0;
        car.place(0.0, y, 0.0);
        let body = car.body();
        walls.push(Body {
            center: [body.half_length + 0.25, y],
            half_length: 0.25,
            half_width: 1.45,
            inv_mass: 0.0,
            inv_inertia: 0.0,
            ..body
        });
        cars.push(car);
    }
    Field::new(cars, walls)
}

fn run(label: &str, mut grid: Option<Formation>, hold: u32) -> Result<(), String> {
    let start = if hold == 0 {
        Start::Rolling
    } else {
        Start::Standing
    };
    let mut field = match &grid {
        Some(f) => Field::new(f.cars(start)?, vec![])?,
        None => wall_field()?,
    };
    let initial: Vec<_> = field.cars().iter().map(Vehicle::state).collect();
    let gas = [Controls {
        throttle: 1.0,
        ..Controls::default()
    }; CARS];
    let budget = Duration::from_secs_f64(1.0 / f64::from(HZ));
    let mut misses = 0;
    let mut worst = Duration::ZERO;
    let mut timed = Duration::ZERO;
    let (mut total, mut peak) = (0, 0);
    let (mut min, mut max) = (f64::INFINITY, 0.0_f64);
    let mut first_at_speed = None;
    for tick in 0..TICKS {
        let released = tick >= hold;
        let now = Instant::now();
        let commands = match &mut grid {
            Some(f) => f.controls(field.cars(), released)?,
            None => &gas,
        };
        let events = field.step(commands)?;
        let elapsed = now.elapsed();
        timed += elapsed;
        worst = worst.max(elapsed);
        misses += u32::from(elapsed > budget);
        total += events.len();
        peak = peak.max(events.len());

        // Acceptance checks are outside the timed controls + physics step.
        if grid.is_none() {
            if events.len() != CARS
                || events.iter().any(|hit| {
                    hit.other != Target::Wall(hit.car)
                        || !hit.contact.impulse.is_finite()
                        || hit.contact.impulse <= 0.0
                })
            {
                return Err(format!("{label}: unexpected wall contact at tick {tick}"));
            }
        } else if !events.is_empty() {
            return Err(format!("{label}: unexpected contact at tick {tick}"));
        }
        let displacement = field.cars()[0].state().x_m - initial[0].x_m;
        let mut slowest = f64::INFINITY;
        for (i, car) in field.cars().iter().enumerate() {
            let state = car.state();
            let speed = state.speed_mps * 3.6;
            if !(0.0..=TARGET_KMH).contains(&speed) {
                return Err(format!("{label}: car {i} at {speed} km/h on tick {tick}"));
            }
            min = min.min(speed);
            max = max.max(speed);
            slowest = slowest.min(speed);
            if let Some(f) = &grid {
                let slot = f.slots()[i] - 1;
                let x = displacement - (slot / 2) as f64 * 9.0;
                let y = 1.75 - (slot % 2) as f64 * 3.5;
                if (!released && state != initial[i])
                    || (x - state.x_m).abs() > 1e-7
                    || state.y_m != y
                {
                    return Err(format!(
                        "{label}: car {i} moved outside its slot at tick {tick}"
                    ));
                }
            } else if speed > 1e-8 || state.x_m.abs() > 1e-8 {
                return Err(format!("{label}: car {i} drifted at tick {tick}"));
            }
        }
        if grid.is_some() && released {
            if slowest >= 69.8 {
                first_at_speed.get_or_insert(tick + 1 - hold);
            } else if hold == 0 || tick >= hold + 5 * HZ {
                return Err(format!("{label}: below 69.8 km/h at tick {tick}"));
            }
        }
    }

    println!("{label} | {total} contacts, peak {peak}/tick | post-step {min:.4}–{max:.4} km/h");
    println!(
        "  Controls + physics {:.4} s, worst tick {:.3} ms, {misses}/{TICKS} over {:.3} ms",
        timed.as_secs_f64(),
        worst.as_secs_f64() * 1000.0,
        budget.as_secs_f64() * 1000.0
    );
    if let Some(ticks) = first_at_speed.filter(|_| hold > 0) {
        println!(
            "  All cars at 69.8–70 km/h after {:.4} s of driving",
            f64::from(ticks) / f64::from(HZ)
        );
    }
    Ok(())
}

fn main() -> Result<(), String> {
    println!("Synthetic field | {CARS} cars, 60 s per case at {HZ} Hz | no track, game or network");
    run("Rolling in two columns", Some(Formation::new(&ROLLING)?), 0)?;
    run("Sustained wall pressure", None, 0)?;
    run(
        "Shuffled slots, 3 s hold",
        Some(Formation::new(&SHUFFLED)?),
        HOLD_TICKS,
    )
}
