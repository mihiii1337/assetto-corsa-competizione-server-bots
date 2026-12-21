//! Remove a car on its second lap. Give the same slot to a new car in the pit lane.

use crate::lap_test::{gates, stadium, HALF_WIDTH_M};
use server_bots_sim::{
    driver::Route,
    dynamics::HZ,
    motion::Sample,
    pit::Assignment,
    road::{Road, Surface},
    session::Session,
    timing::{LapClock, TimedSample},
};

const MIDDLE: u8 = 10;
const SLOTS: [u8; 3] = [3, MIDDLE, 24];
const ABSENCE: u64 = HZ as u64;

fn box_x(slot: u8) -> f64 {
    -100.0 - 2.0 * f64::from(slot)
}

fn assignment(slot: u8, circuit: &[[f64; 2]]) -> Result<Assignment, String> {
    let x = box_x(slot);
    let mut path = vec![[x, 0.0]];
    // The leader can start a fourth lap before the new car finishes its first.
    for _ in 0..5 {
        path.extend_from_slice(circuit);
    }
    Ok(Assignment {
        slot,
        route: Route::new(&path, 18.0, -16.0 - x)?,
        stalled: slot != 3,
    })
}

// Keep a separate clock and the last pose for each uninterrupted drive.
struct Drive {
    previous: Sample,
    clock: LapClock,
    first_motion: Option<u64>,
}

impl Drive {
    fn new(slot: u8, tick: u64) -> Result<Self, String> {
        Ok(Self {
            previous: Sample {
                slot,
                tick,
                center: [box_x(slot), 0.0],
                yaw_rad: 0.0,
                speed_mps: 0.0,
                wheel_rad: [0.0; 4],
            },
            clock: LapClock::new(slot, gates()?)?,
            first_motion: None,
        })
    }

    fn observe(&mut self, sample: &TimedSample, steer: f64) -> Result<(), String> {
        let car = sample.motion;
        let slot = car.slot;
        let tick = car.tick;
        if car.speed_mps > 0.0 {
            self.first_motion.get_or_insert(tick);
        }
        if tick != self.previous.tick + 1
            || (self.first_motion.is_some() && car.speed_mps == 0.0)
            || !crate::wheel_check::forward(
                &self.previous,
                &car,
                steer,
                self.first_motion.is_some(),
            )
        {
            return Err(format!("interrupted motion in slot {slot} at tick {tick}"));
        }
        let start = self.clock.start_ms();
        if sample.surface == Surface::Cut
            || (start.is_some() && sample.surface != Surface::Road)
            || self.clock.observe(&car, sample.surface)? != sample.lap
            || sample.lap.is_some_and(|lap| {
                lap.invalid.is_some()
                    || Some(lap.start_ms) != start
                    || lap.sectors_ms.contains(&0)
                    || lap.sectors_ms.iter().sum::<u64>() != lap.elapsed_ms()
            })
        {
            return Err(format!("incorrect timing in slot {slot} at tick {tick}"));
        }
        self.previous = car;
        Ok(())
    }

    fn check(&self, run: &Session<'_>) -> Result<(), String> {
        let slot = self.previous.slot;
        let tick = self.previous.tick;
        let clock = run.clock(slot).ok_or("missing lap clock")?;
        let restarts = run.restart_count(slot).ok_or("missing starter count")?;
        if run.tick() != tick
            || run.sample(slot) != Some(&self.previous)
            || run.first_motion(slot) != self.first_motion
            || (self.first_motion.is_some() && restarts != u64::from(slot != 3))
            || clock.completed() != self.clock.completed()
            || clock.start_ms() != self.clock.start_ms()
            || clock.last() != self.clock.last()
            || clock.best() != self.clock.best()
        {
            return Err(format!("incorrect state in slot {slot} at tick {tick}"));
        }
        Ok(())
    }
}

fn step(runs: &mut [Session<'_>; 2], drives: &mut [Drive]) -> Result<(), String> {
    let [ordered, shuffled] = runs;
    let tick = ordered.tick() + 1;
    if tick > u64::from(180 * HZ) {
        return Err("roster test did not finish within 180 s".into());
    }
    let a = ordered.step(true)?;
    let b = shuffled.step(true)?;
    let ordered_slots = drives.iter().map(|d| d.previous.slot);
    let shuffled_slots = [24, 3, MIDDLE].into_iter().take(drives.len());
    if !a.iter().map(|r| r.motion.slot).eq(ordered_slots)
        || !b.iter().map(|r| r.motion.slot).eq(shuffled_slots)
    {
        return Err(format!("incorrect slot order at tick {tick}"));
    }
    for sample in a {
        let slot = sample.motion.slot;
        if b.iter().find(|s| s.motion.slot == slot) != Some(sample) {
            return Err(format!("different results in slot {slot} at tick {tick}"));
        }
    }
    // Both orders gave the same poses. Use the second set to keep
    // the first session available for the input check.
    for drive in &mut *drives {
        let slot = drive.previous.slot;
        let sample = b
            .iter()
            .find(|s| s.motion.slot == slot)
            .ok_or("missing car")?;
        drive.observe(
            sample,
            ordered.controls(slot).ok_or("missing controls")?.steer,
        )?;
    }
    for run in runs {
        for drive in &*drives {
            drive.check(run)?;
        }
    }
    Ok(())
}

pub fn run() -> Result<(), String> {
    let circuit = stadium(500.0);
    let road = Road::new(&circuit, HALF_WIDTH_M)?.with_pit(&[[-160.0, 0.0], [-21.0, 0.0]], 2.0)?;
    let session = |slots: [u8; 3]| {
        let cars = slots
            .into_iter()
            .map(|s| assignment(s, &circuit))
            .collect::<Result<_, _>>()?;
        Session::new(cars, vec![], 2 * HZ, &road, gates()?)
    };
    let mut runs = [session(SLOTS)?, session([24, 3, MIDDLE])?];
    let mut drives = SLOTS
        .into_iter()
        .map(|s| Drive::new(s, 0))
        .collect::<Result<Vec<_>, _>>()?;
    loop {
        step(&mut runs, &mut drives)?;
        let [x, y] = drives[1].previous.center;
        // Halfway along the far straight, after the first sector of lap two.
        if drives[1].clock.completed() == 1 && y > 100.0 && x <= 250.0 {
            break;
        }
    }
    if drives
        .iter()
        .any(|d| d.clock.completed() != 1 || d.clock.start_ms().is_none())
    {
        return Err("expected all three cars on lap two".into());
    }

    drives.remove(1);
    for run in &mut runs {
        run.remove(MIDDLE)?;
        if run.len() != 2
            || run.sample(MIDDLE).is_some()
            || run.clock(MIDDLE).is_some()
            || run.first_motion(MIDDLE).is_some()
            || run.restart_count(MIDDLE).is_some()
        {
            return Err("slot 10 still has state after removal".into());
        }
        for drive in &drives {
            drive.check(run)?;
        }
    }
    for _ in 0..ABSENCE {
        step(&mut runs, &mut drives)?;
    }
    let join = runs[0].tick();
    drives.push(Drive::new(MIDDLE, join)?);
    for run in &mut runs {
        run.join(assignment(MIDDLE, &circuit)?)?;
        if run.len() != 3 || run.restart_count(MIDDLE) != Some(0) {
            return Err("incorrect roster or starter count at rejoin".into());
        }
        for drive in &drives {
            drive.check(run)?;
        }
    }
    while drives[2].clock.completed() == 0 {
        step(&mut runs, &mut drives)?;
    }
    if drives[0].clock.completed() < 2
        || drives[1].clock.completed() < 2
        || drives[2].first_motion.is_none_or(|tick| tick <= join)
    {
        return Err("missing continuous laps or new departure".into());
    }
    println!("Synthetic roster | 3 cars, 2 slot orders, 0 contacts per run");
    println!("Slot {MIDDLE} | 1 valid lap before removal, {ABSENCE} ticks absent, 1 valid lap after rejoining");
    println!("Slots 3 and 24 | continuous motion and valid lap times");
    Ok(())
}
