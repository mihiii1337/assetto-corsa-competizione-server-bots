//! Check the 400 Hz clock on a synthetic course. The default test uses
//! a fixed sequence of late calls. Only the optional run sleeps.
mod exercise;

use crate::{step_times, test_course::course};
use exercise::{Exercise, END};
use server_bots_sim::{
    pacer::{Pacer, MAX_BATCH},
    road::Road,
};
use std::{
    thread,
    time::{Duration, Instant},
};

pub fn run(realtime: bool) -> Result<(), String> {
    let centre = course(1.);
    let road = Road::new(&centre, 5.)?;
    let mut exercise = Exercise::new(&road, &centre)?;
    if realtime {
        measure(&mut exercise)?;
    } else {
        let mut reference = Exercise::new(&road, &centre)?;
        compare(&mut exercise, &mut reference)?;
        reference.finish()?;
    }
    exercise.finish()?;
    println!("Synthetic worker | 24 cars, {END} ticks, 576000 samples, 24 valid laps, 0 contacts");
    Ok(())
}

fn compare(field: &mut Exercise<'_>, reference: &mut Exercise<'_>) -> Result<(), String> {
    let mut pacer = Pacer::new(END);
    let mut checked = 0;
    let mut peak = 0;
    let mut delayed_laps = 0;
    // The first two pauses include the start of formation and green.
    // The last pause includes all finish line crossings for lap one.
    let pauses = [(1_199, 97), (3_599, 200), (7_200, 800), (12_000, 12_000)];
    while pacer.completed() < END {
        let start = pacer.completed();
        let count = pauses
            .iter()
            .find(|&&(at, _)| at == start)
            .map_or(1, |&(_, count)| count);
        let target = start + count;
        let elapsed = Duration::from_micros(target * 2_500);
        loop {
            let before = checked;
            let batch = pacer.advance_to(elapsed, |tick, planned| {
                if tick != checked + 1 || planned != Duration::from_micros(tick * 2_500) {
                    return Err(format!("incorrect clock at tick {tick}"));
                }
                let expected = reference.step(tick)?;
                if count == 12_000 {
                    delayed_laps += expected.iter().filter(|s| s.lap.is_some()).count();
                }
                if field.step(tick)? != expected {
                    return Err(format!("motion or timing changed at tick {tick}"));
                }
                checked += 1;
                Ok(())
            })?;
            let due = target - before;
            if batch.steps != due.min(MAX_BATCH)
                || batch.steps != checked - before
                || checked != pacer.completed()
                || batch.pending != target - checked
                || batch.oldest_delay != Duration::from_micros((due - 1) * 2_500)
            {
                return Err(format!("incorrect batch after tick {before}"));
            }
            peak = peak.max(due);
            if batch.pending == 0 {
                break;
            }
        }
    }
    if checked != END || peak != 12_000 || delayed_laps != 24 {
        return Err(format!(
            "incomplete delay test, {delayed_laps} laps during the last delay"
        ));
    }
    println!("Pacing | pauses between calls of 242.5 ms, 500 ms, 2 s and 30 s | up to {peak} ticks due, limit {MAX_BATCH} per call");
    println!("Worker samples match the reference at every tick");
    Ok(())
}

fn measure(field: &mut Exercise<'_>) -> Result<(), String> {
    let mut pacer = Pacer::new(END);
    let mut work = Vec::with_capacity(END as usize);
    let mut delays = Vec::with_capacity(END as usize);
    let mut peak_due = 0;
    let start = Instant::now();
    while let Some(deadline) = pacer.next_deadline() {
        let wait = deadline.saturating_sub(start.elapsed());
        if !wait.is_zero() {
            thread::sleep(wait);
        }
        let batch = pacer.advance_to(start.elapsed(), |tick, planned| {
            let begin = Instant::now();
            delays.push(begin.duration_since(start).saturating_sub(planned));
            field.step(tick)?;
            work.push(begin.elapsed());
            Ok(())
        })?;
        peak_due = peak_due.max(batch.steps + batch.pending);
    }
    let duration = start.elapsed();
    let (p99, worst, late, worst_response, over) = delays_and_finishes(&mut delays, &work);
    println!(
        "Worker time {:.4} s | peak {peak_due} ticks due",
        duration.as_secs_f64()
    );
    println!(
        "Worker start delay | p99 {:.3} ms, worst {:.3} ms, {late}/{END} over 2.500 ms",
        p99.as_secs_f64() * 1000.,
        worst.as_secs_f64() * 1000.
    );
    step_times::report("Worker steps", &mut work);
    println!(
        "Worker finish delay | worst {:.3} ms, {over}/{END} over 2.500 ms",
        worst_response.as_secs_f64() * 1000.
    );
    Ok(())
}

// Calculate finish times before sorting. Each delay must stay with
// the cost of the same step.
fn delays_and_finishes(
    delays: &mut [Duration],
    work: &[Duration],
) -> (Duration, Duration, usize, Duration, usize) {
    assert_eq!(delays.len(), work.len());
    let budget = Duration::from_micros(2500);
    let response = delays.iter().zip(work).map(|(delay, cost)| *delay + *cost);
    let worst_response = response.clone().max().unwrap();
    let over = response.filter(|&time| time > budget).count();
    delays.sort_unstable();
    let p99 = delays[(delays.len() * 99).div_ceil(100) - 1];
    let worst = *delays.last().unwrap();
    let late = delays.iter().filter(|&&d| d > budget).count();
    (p99, worst, late, worst_response, over)
}

#[test]
fn finish_delay_uses_the_work_of_the_same_step() {
    let us = Duration::from_micros;
    let mut starts = [us(100); 100];
    let mut work = [us(200); 100];
    starts[0] = us(2600);
    work[0] = us(400);
    starts[1] = us(2300); // Exactly on the next deadline.
    work[2] = us(2500);
    assert_eq!(
        delays_and_finishes(&mut starts, &work),
        (us(2300), us(2600), 1, us(3000), 2)
    );
}
