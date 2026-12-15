//! Run with `cargo run --release --locked --offline -- lap-test`.
//! One car drives three consecutive laps on a synthetic stadium.

use server_bots_sim::{
    driver::{Driver, Route},
    dynamics::HZ,
    motion::MotionSink,
    road::{Road, Surface},
    timing::{Gate, Invalidation, Lap, LapClock},
};
use std::f64::consts::{FRAC_PI_2, PI};

const SLOT: u8 = 7;
pub(crate) const HALF_WIDTH_M: f64 = 5.0;
const RADIUS_M: f64 = 60.0;

pub(crate) fn stadium(turn_x: f64) -> Vec<[f64; 2]> {
    let mut points = vec![[0.0, 0.0]];
    let turn = |i| {
        let (s, c) = (PI * f64::from(i) / 128.0).sin_cos();
        (RADIUS_M * s, RADIUS_M * c)
    };
    for i in 0..=128 {
        let (dx, dy) = turn(i);
        points.push([turn_x + dx, RADIUS_M - dy]);
    }
    for i in 0..128 {
        let (dx, dy) = turn(i);
        points.push([-dx, RADIUS_M + dy]);
    }
    points.push(points[0]);
    points
}

pub(crate) fn gates() -> Result<[Gate; 3], String> {
    Ok([
        Gate::new([250.0, 0.0], 0.0, HALF_WIDTH_M)?,
        Gate::new([350.0, 2.0 * RADIUS_M], PI, HALF_WIDTH_M)?,
        Gate::new([-RADIUS_M, RADIUS_M], -FRAC_PI_2, HALF_WIDTH_M)?,
    ])
}

pub fn run() -> Result<(), String> {
    let circuit = stadium(500.0);
    let road = Road::new(&circuit, HALF_WIDTH_M)?;
    let mut clock = LapClock::new(SLOT, gates()?)?;

    // Turn 120 m early on lap 3. The car crosses the infield and returns
    // to the far straight before the first sector gate. Keep the road fixed.
    let mut path = circuit.repeat(2);
    path.extend(stadium(380.0));
    path.push([500.0, 0.0]); // Continue past the finish.
    let route = Route::new(&path, 18.0, 60.0)?;
    let mut cars = [route.vehicle()];
    let mut driver = Driver::new(route);
    let mut motion = MotionSink::new(&[SLOT], &cars)?;
    let mut laps = Vec::<Lap>::with_capacity(3);
    let mut cut_ticks = 0;

    for tick in 1..=u64::from(180 * HZ) {
        let mut controls = driver.controls(&cars, 0, true)?;
        if laps.len() == 1 {
            controls.throttle = controls.throttle.min(0.5);
        }
        cars[0].step(controls);
        let sample = &motion.record(tick, &cars)?[0];
        let surface = road.surface(sample)?;
        if surface == Surface::Cut {
            if laps.len() != 2 {
                return Err(format!("unexpected cut at tick {tick}"));
            }
            cut_ticks += 1;
        }
        let Some(lap) = clock.observe(sample, surface)? else {
            continue;
        };
        if lap.slot != SLOT
            || lap.finish_ms <= lap.start_ms
            || lap.sectors_ms.contains(&0)
            || lap.sectors_ms.iter().sum::<u64>() != lap.elapsed_ms()
            || laps
                .last()
                .is_some_and(|prev| prev.finish_ms != lap.start_ms)
        {
            return Err(format!("incorrect lap or sector times at tick {tick}"));
        }
        laps.push(lap);
        if clock.completed() != laps.len() as u64
            || clock.start_ms() != Some(lap.finish_ms)
            || clock.last() != Some(lap)
            || clock.best() != laps.first().copied()
        {
            return Err(format!("incorrect lap clock state at tick {tick}"));
        }
        if laps.len() == 3 {
            break;
        }
    }

    let [first, slow, cut] = laps.as_slice() else {
        return Err(format!("only {} laps in 180 s", laps.len()));
    };
    if first.invalid.is_some() || slow.invalid.is_some() || slow.elapsed_ms() <= first.elapsed_ms()
    {
        return Err("expected two valid laps with a slower second lap".into());
    }
    if cut_ticks == 0
        || cut.invalid != Some(Invalidation::Cut)
        || cut.sectors_ms[0] >= first.sectors_ms[0]
        || cut.elapsed_ms() >= first.elapsed_ms()
    {
        return Err("expected a faster first sector and a faster invalid lap after the cut".into());
    }

    println!("Synthetic stadium | 3 laps at {HZ} Hz, 2 valid, 1 cut ({cut_ticks} ticks off road)");
    for (i, lap) in laps.iter().enumerate() {
        let [a, b, c] = lap.sectors_ms;
        let status = if lap.invalid.is_some() {
            "invalid"
        } else {
            "valid"
        };
        println!(
            "Lap {} | {status}, {} ms | sectors {a}, {b}, {c} ms",
            i + 1,
            lap.elapsed_ms()
        );
    }
    println!("Best valid lap 1 | {} ms", first.elapsed_ms());
    Ok(())
}
