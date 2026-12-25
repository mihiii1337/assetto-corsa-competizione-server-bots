//! The circuit fraction can stay constant while a car moves backwards.
//! Only the simulator can supply an independent body position for each sample.
use super::{Clock, Sample};

const MAX_HOLD: u8 = 50;
const MAX_REVERSE_M: f64 = 3.1;

pub(super) struct Motion {
    start: [f64; 3],
    last: [f64; 3],
    held: u8,
    travel_m: f64,
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

/// Check a delayed change in the circuit fraction. Never credit forward
/// progress. The clock still checks each gate and keeps the lap verdict.
pub(super) fn check(
    motion: &mut Option<Motion>,
    clock: &Clock,
    s: Sample,
    on_road: bool,
    body: impl FnOnce() -> Option<[f64; 3]>,
) -> bool {
    let prior = motion.take();
    let p = clock.previous;
    if !on_road
        || clock.count == 0
        || clock.has_previous == 0
        || s.serial.checked_sub(p.serial) != Some(4)
        || (s.time - p.time - 10.).abs() >= 0.001
        || !(0.0..=p.position).contains(&s.position)
        || clock
            .gates
            .iter()
            .any(|&gate| s.position <= gate && gate <= p.position)
    {
        return false;
    }
    let back = (p.position - s.position) * clock.length;
    // Start only with a small reverse step. A stationary car cannot start
    // the check. Do not read the body on each normal forward step.
    let seed = back > 0. && back <= 0.3;
    if !seed && prior.is_none() {
        return false;
    }
    let Some(now) = body().filter(|v| v.iter().all(|x| x.is_finite())) else {
        return false;
    };
    if seed {
        *motion = Some(Motion {
            start: now,
            last: now,
            held: 0,
            travel_m: 0.,
        });
        return false;
    }
    let Some(mut m) = prior else { return false };
    // Each observation covers 10 ms. For a hold longer than 300 ms,
    // also limit the total distance that the body can travel.
    let step = distance(m.last, now);
    if !(0.01..=0.25).contains(&step) {
        return false;
    }
    m.travel_m += step;
    if s.position == p.position && m.held < MAX_HOLD {
        m.held += 1;
        m.last = now;
        *motion = Some(m);
        return false;
    }
    // Only the horizontal displacement can explain the reverse change.
    (10..=MAX_HOLD).contains(&m.held)
        && (m.held <= 30 || m.travel_m <= MAX_REVERSE_M)
        && back > 0.
        && back <= MAX_REVERSE_M
        && (now[0] - m.start[0]).hypot(now[2] - m.start[2]) >= back
}
