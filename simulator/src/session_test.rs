//! Three cars leave the pit lane and complete two timed laps on one road.

use crate::lap_test::{gates, stadium, HALF_WIDTH_M};
use server_bots_sim::{
    driver::Route,
    dynamics::HZ,
    pit::{Assignment, PitField},
    road::{Road, Surface},
    timing::{FieldTiming, Invalidation, Lap},
};

const SLOTS: [u8; 3] = [3, 10, 24];
const SHUFFLED: [u8; 3] = [24, 3, 10];
const CUT: u8 = 3;
const STALLED: u8 = 10;
const HOLD: u64 = HZ as u64;
const SPACING: u32 = 2 * HZ;

fn field(slots: [u8; 3], circuit: &[[f64; 2]]) -> Result<PitField, String> {
    let mut assignments = Vec::new();
    for slot in slots {
        // The boxes are in line on the approach to the first straight.
        let start_x = -100.0 - 2.0 * f64::from(slot);
        let mut path = vec![[start_x, 0.0]];
        path.extend_from_slice(circuit);
        if slot == CUT {
            path.extend(stadium(380.0)); // Turn 120 m early on lap 2.
        } else {
            path.extend_from_slice(circuit);
        }
        // Keep the leaders on the circuit until the last car finishes.
        path.extend_from_slice(circuit);
        assignments.push(Assignment {
            slot,
            route: Route::new(&path, 18.0, -16.0 - start_x)?,
            stalled: slot == STALLED,
        });
    }
    PitField::new(assignments, vec![], SPACING)
}

pub fn run() -> Result<(), String> {
    let circuit = stadium(500.0);
    let road = Road::new(&circuit, HALF_WIDTH_M)?.with_pit(&[[-160.0, 0.0], [-21.0, 0.0]], 2.0)?;
    let lines = gates()?;
    let mut ordered = field(SLOTS, &circuit)?;
    let mut shuffled = field(SHUFFLED, &circuit)?;
    let mut timing = FieldTiming::new(&SLOTS, &road, lines)?;
    let mut other_timing = FieldTiming::new(&SHUFFLED, &road, lines)?;
    let mut exits = [None; 3];
    let mut laps = SLOTS.map(|_| Vec::<Lap>::with_capacity(2));
    let mut indices = [0; 3];
    for (i, slot) in SLOTS.iter().enumerate() {
        indices[i] = SHUFFLED
            .iter()
            .position(|s| s == slot)
            .ok_or("missing slot")?;
    }

    for tick in 1..=u64::from(120 * HZ) {
        if ordered.step(tick > HOLD)? != 0 || shuffled.step(tick > HOLD)? != 0 {
            return Err(format!("contact at tick {tick}"));
        }
        let a = timing.observe(ordered.samples())?;
        let b = other_timing.observe(shuffled.samples())?;
        if a.len() != SLOTS.len() || b.len() != SHUFFLED.len() {
            return Err(format!("incomplete field at tick {tick}"));
        }
        for (i, &slot) in SLOTS.iter().enumerate() {
            let j = indices[i];
            let sample = &a[i];
            if sample.motion.tick != tick
                || sample.motion.slot != slot
                || sample.motion != ordered.samples()[i]
                || b[j].motion != shuffled.samples()[j]
                || sample != &b[j]
            {
                return Err(format!(
                    "different motion or timing in slot {slot} at tick {tick}"
                ));
            }
            if sample.surface == Surface::Pit {
                if exits[i].is_some() || sample.motion.speed_mps * 3.6 > 60.0 {
                    return Err(format!("pit violation in slot {slot} at tick {tick}"));
                }
            } else {
                exits[i].get_or_insert(tick);
            }
            if sample.surface == Surface::Cut && (slot != CUT || laps[i].len() != 1) {
                return Err(format!("unexpected cut in slot {slot} at tick {tick}"));
            }
            if let Some(lap) = sample.lap {
                let shortcut = slot == CUT && laps[i].len() == 1;
                if laps[i].len() >= 2
                    || lap.slot != slot
                    || lap.finish_ms <= lap.start_ms
                    || lap.invalid != shortcut.then_some(Invalidation::Cut)
                    || lap.sectors_ms.contains(&0)
                    || lap.sectors_ms.iter().sum::<u64>() != lap.elapsed_ms()
                {
                    return Err(format!("incorrect lap in slot {slot} at tick {tick}"));
                }
                laps[i].push(lap);
            }
        }
        if laps.iter().all(|v| v.len() == 2) {
            break;
        }
    }

    let mut last_start = 0;
    let mut last_exit = 0;
    for (i, &slot) in SLOTS.iter().enumerate() {
        let j = indices[i];
        let start = ordered.first_motion(i).ok_or("missing departure")?;
        let exit = exits[i].ok_or("missing exit")?;
        let restarts = Some(u64::from(slot == STALLED));
        if start <= HOLD
            || (i > 0 && start < last_start + u64::from(SPACING))
            || shuffled.first_motion(j) != Some(start)
            || exit <= start
            || exit <= last_exit
            || ordered.restart_count(i) != restarts
            || shuffled.restart_count(j) != restarts
        {
            return Err(format!(
                "incorrect departure, exit or restart in slot {slot}"
            ));
        }
        last_start = start;
        last_exit = exit;

        let &[first, last] = laps[i].as_slice() else {
            return Err(format!("slot {slot} did not complete two laps in 120 s"));
        };
        if first.finish_ms != last.start_ms
            || (slot == CUT && last.elapsed_ms() >= first.elapsed_ms())
        {
            return Err(format!("incorrect lap times in slot {slot}"));
        }
        let best = if last.invalid.is_none() && last.elapsed_ms() < first.elapsed_ms() {
            last
        } else {
            first
        };
        for run in [&timing, &other_timing] {
            let clock = run.clock(slot).ok_or("missing clock")?;
            if clock.completed() != 2 || clock.last() != Some(last) || clock.best() != Some(best) {
                return Err(format!("incorrect clock in slot {slot}"));
            }
        }
        let status = if last.invalid.is_some() {
            "invalid"
        } else {
            "valid"
        };
        println!(
            "Slot {slot} | last {} ms ({status}), best {} ms",
            last.elapsed_ms(),
            best.elapsed_ms()
        );
    }
    println!("Synthetic session | 3 cars, 2 slot orders, 1 restart, 0 contacts per run");
    println!("6 laps per run | 5 valid, 1 faster invalid lap in slot {CUT}");
    Ok(())
}
