//! The circuit fraction can stay constant while a car moves backwards.
//! Only the simulator can supply an independent body position for each sample.
use super::{Clock, Sample};

pub(super) struct Motion {
    start: [f64; 3],
    last: [f64; 3],
    held: u8,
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
        });
        return false;
    }
    let Some(mut m) = prior else { return false };
    // Require continuous slow motion for 100 to 300 ms. Use displacement,
    // not the sum of the steps, to exclude oscillation at the same point.
    if !(0.01..=0.25).contains(&distance(m.last, now)) {
        return false;
    }
    if s.position == p.position && m.held < 30 {
        m.held += 1;
        m.last = now;
        *motion = Some(m);
        return false;
    }
    (10..=30).contains(&m.held)
        && back > 0.
        && back <= 3.1
        && (now[0] - m.start[0]).hypot(now[2] - m.start[2]) >= back
}
