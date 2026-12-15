//! Three-sector timing from the car centre and a local road assessment.
//! No game clock, normalized distance, or recorded lap times are required.

use crate::driver::Route;
use crate::dynamics::HZ;
use crate::field::MAX_CARS;
use crate::motion::Sample;
use crate::road::{Road, Surface};

// Include the rounding margin used to accept a recorded route near 120 m/s.
const MAX_STEP: f64 = 120.0 / HZ as f64 + 1e-8;
const LIMIT: f64 = 10_000_000.0;

/// A finite timing line. The heading points in the direction of travel.
#[derive(Clone, Copy, Debug)]
pub struct Gate {
    center: [f64; 2],
    normal: [f64; 2],
    half_width: f64,
}

impl Gate {
    pub fn new(center: [f64; 2], heading_rad: f64, half_width_m: f64) -> Result<Self, String> {
        if !center.into_iter().all(|n| n.abs() <= LIMIT)
            || !heading_rad.is_finite()
            || !(half_width_m > 0.0 && half_width_m <= LIMIT)
        {
            return Err("invalid timing gate".into());
        }
        let (s, c) = heading_rad.sin_cos();
        // Use exact axes for quarter turns. Even sin(PI) can shift a
        // crossing off a half-millisecond tie away from the centre.
        let normal = if heading_rad.abs() <= std::f64::consts::TAU
            && heading_rad % std::f64::consts::FRAC_PI_2 == 0.
        {
            [c.round(), s.round()]
        } else {
            [c, s]
        };
        Ok(Self {
            center,
            normal,
            half_width: half_width_m,
        })
    }

    pub fn on_route(route: &Route, distance_m: f64, half_width_m: f64) -> Result<Self, String> {
        if !(0.0..=route.length_m()).contains(&distance_m) {
            return Err("gate is outside the route".into());
        }
        Self::new(
            route.point(distance_m),
            route.heading(distance_m),
            half_width_m,
        )
    }

    fn local(self, p: [f64; 2]) -> [f64; 2] {
        let [c, s] = self.normal;
        let dx = p[0] - self.center[0];
        let dy = p[1] - self.center[1];
        // A point on an oblique line can project a few ulps to either
        // side of zero. Travel along the line must not start a lap.
        let along = dx * c + dy * s;
        let scale = self.center[0].abs() + self.center[1].abs() + dx.abs() + dy.abs() + 1.;
        let along = if along.abs() <= 4. * f64::EPSILON * scale {
            0.
        } else {
            along
        };
        [along, dy * c - dx * s]
    }

    // Require a separating axis with more than one tick of clearance.
    // A single valid movement can then cross at most one line.
    fn separated(self, other: Self) -> bool {
        let [a, b] = self.local(other.center);
        let [c, s] = self.normal;
        let [u, v] = other.normal;
        a.abs() > MAX_STEP + (c * v - s * u).abs() * other.half_width
            || b.abs() > MAX_STEP + self.half_width + (c * u + s * v).abs() * other.half_width
    }

    fn crossing(self, from: [f64; 2], to: [f64; 2]) -> Option<(bool, f64)> {
        let [a, left] = self.local(from);
        let [b, right] = self.local(to);
        // Assign a point exactly on the line to the forward side. A car
        // that stops on the line cannot generate repeated events.
        if (a < 0.) == (b < 0.) {
            return None;
        }
        let fraction = -a / (b - a);
        ((left + (right - left) * fraction).abs() <= self.half_width).then_some((a < 0., fraction))
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Invalidation {
    Cut,
    Pit,
}

impl Invalidation {
    fn at(surface: Surface) -> Option<Self> {
        match surface {
            Surface::Road => None,
            Surface::Cut => Some(Self::Cut),
            Surface::Pit => Some(Self::Pit),
        }
    }
}

/// All times are milliseconds on the simulation clock. The first invalid
/// sample determines the reason. Completed invalid laps keep their splits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lap {
    pub slot: u8,
    pub start_ms: u64,
    pub finish_ms: u64,
    pub sectors_ms: [u64; 3],
    pub invalid: Option<Invalidation>,
}

impl Lap {
    pub fn elapsed_ms(&self) -> u64 {
        self.finish_ms - self.start_ms
    }
}

#[derive(Clone)]
struct Running {
    stamps: [u64; 3],
    last_gate: usize,
    reversed: bool,
    invalid: Option<Invalidation>,
}

/// One clock per slot. A new clock starts with no lap in progress.
#[derive(Clone)]
pub struct LapClock {
    slot: u8,
    gates: [Gate; 3],
    previous: Option<(Sample, Surface)>,
    running: Option<Running>,
    completed: u64,
    last: Option<Lap>,
    best: Option<Lap>,
}

// Keep the largest even whole-millisecond base in integer arithmetic.
// Scale the fractional tick separately to preserve half-millisecond ties.
fn stamp(previous: u64, fraction: f64) -> u64 {
    let hz = u64::from(HZ);
    let scaled = previous * 1000;
    let even_ms = scaled / (2 * hz) * 2;
    let remainder = (scaled - even_ms * hz) as f64 / f64::from(HZ);
    let partial_ms = fraction * (1000. / f64::from(HZ));
    // Projection onto an oblique line can move a mathematical tie to
    // either side. Use a fixed one-picosecond tolerance, independent of
    // the length of the session. Keep the integer base out of this step.
    let ms = remainder + partial_ms;
    let half = ms.floor() + 0.5;
    let rounded = if (ms - half).abs() <= 1e-9 { half } else { ms };
    even_ms + rounded.round_ties_even() as u64
}

impl LapClock {
    /// Supply the finish line, then the ends of sectors one and two.
    pub fn new(slot: u8, gates: [Gate; 3]) -> Result<Self, String> {
        if !(1..=MAX_CARS).contains(&usize::from(slot)) {
            return Err("invalid timing slot".into());
        }
        for (i, gate) in gates.iter().enumerate() {
            for &other in &gates[..i] {
                if !gate.separated(other) && !other.separated(*gate) {
                    return Err("timing gates overlap or are too close".into());
                }
            }
        }
        Ok(Self {
            slot,
            gates,
            previous: None,
            running: None,
            completed: 0,
            last: None,
            best: None,
        })
    }

    pub fn best(&self) -> Option<Lap> {
        self.best
    }
    pub fn last(&self) -> Option<Lap> {
        self.last
    }
    pub fn completed(&self) -> u64 {
        self.completed
    }

    /// Return the time of the first forward crossing for the current lap.
    pub fn start_ms(&self) -> Option<u64> {
        self.running.as_ref().map(|r| r.stamps[0])
    }

    /// Accept consecutive post-step samples for this slot. The first
    /// sample sets a baseline. A rejected sample leaves the clock unchanged.
    pub fn observe(&mut self, sample: &Sample, surface: Surface) -> Result<Option<Lap>, String> {
        if sample.slot != self.slot
            || sample.tick > u64::MAX / 1000
            || !sample.center.iter().all(|v| v.abs() <= LIMIT)
            || !sample.yaw_rad.is_finite()
            || !(0.0..=120.).contains(&sample.speed_mps)
            || !sample.wheel_rad.iter().all(|v| v.is_finite())
        {
            return Err("invalid timing sample or slot".into());
        }
        let Some((prev, prior_surface)) = self.previous else {
            self.previous = Some((*sample, surface));
            return Ok(None);
        };
        if sample.tick != prev.tick + 1 {
            return Err("expected the next 400 Hz sample for this slot".into());
        }
        if (sample.center[0] - prev.center[0]).hypot(sample.center[1] - prev.center[1]) > MAX_STEP {
            return Err("timing sample exceeds 120 m/s".into());
        }
        self.previous = Some((*sample, surface));
        if let Some(lap) = self.running.as_mut() {
            lap.invalid = lap.invalid.or(Invalidation::at(surface));
        }
        let Some((index, (forward, fraction))) = self
            .gates
            .iter()
            .enumerate()
            .find_map(|(i, g)| g.crossing(prev.center, sample.center).map(|hit| (i, hit)))
        else {
            return Ok(None);
        };
        if let Some(lap) = self.running.as_mut() {
            if index == lap.last_gate && (!forward || lap.reversed) {
                // A brief reversal over the last line and the return over
                // that line preserve all timestamps and any earlier cut.
                lap.reversed = !forward;
                return Ok(None);
            }
            if !forward || lap.reversed {
                self.running = None;
            }
        }
        if !forward {
            return Ok(None);
        }
        let time = stamp(prev.tick, fraction);
        if index != 0 {
            if let Some(lap) = self.running.as_mut() {
                if index == lap.last_gate + 1 {
                    lap.stamps[index] = time;
                    lap.last_gate = index;
                } else {
                    self.running = None;
                }
            }
            return Ok(None);
        }
        // Both sides of a finish share the two bracketing surface samples.
        let next = Running {
            stamps: [time, 0, 0],
            last_gate: 0,
            reversed: false,
            invalid: Invalidation::at(prior_surface).or(Invalidation::at(surface)),
        };
        let Some(run) = self.running.replace(next).filter(|r| r.last_gate == 2) else {
            return Ok(None);
        };
        let [a, b, c] = run.stamps;
        let lap = Lap {
            slot: self.slot,
            start_ms: a,
            finish_ms: time,
            sectors_ms: [b - a, c - b, time - c],
            invalid: run.invalid,
        };
        self.completed += 1;
        self.last = Some(lap);
        if lap.invalid.is_none() && self.best.is_none_or(|b| lap.elapsed_ms() < b.elapsed_ms()) {
            self.best = Some(lap);
        }
        Ok(Some(lap))
    }
}

/// A step for one slot. The lap is present only on the finish tick.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TimedSample {
    pub motion: Sample,
    pub surface: Surface,
    pub lap: Option<Lap>,
}

/// Time all cars on one road with one set of lines. Each car keeps
/// its own running clock, previous sample, last lap and best lap.
pub struct FieldTiming<'a> {
    road: &'a Road,
    clocks: Vec<LapClock>,
    next: Vec<LapClock>,
    results: Vec<TimedSample>,
    tick: u64,
}

impl<'a> FieldTiming<'a> {
    /// Pass the slots in the order used by the motion recorder.
    pub fn new(slots: &[u8], road: &'a Road, gates: [Gate; 3]) -> Result<Self, String> {
        if !(1..=MAX_CARS).contains(&slots.len()) {
            return Err(format!("expected 1 to {MAX_CARS} timing slots"));
        }
        let mut clocks = Vec::with_capacity(slots.len());
        for (i, &slot) in slots.iter().enumerate() {
            if slots[..i].contains(&slot) {
                return Err(format!("duplicate timing slot {slot}"));
            }
            clocks.push(LapClock::new(slot, gates)?);
        }
        Ok(Self {
            road,
            next: clocks.clone(),
            clocks,
            results: Vec::with_capacity(slots.len()),
            tick: 0,
        })
    }

    /// Look up a clock by assigned slot, independent of the input order.
    pub fn clock(&self, slot: u8) -> Option<&LapClock> {
        self.clocks.iter().find(|c| c.slot == slot)
    }

    /// Submit one complete field per tick, starting at tick 1.
    /// A rejected field leaves all clocks unchanged. Correct the samples
    /// and submit the full field again for the same tick.
    pub fn observe(&mut self, samples: &[Sample]) -> Result<&[TimedSample], String> {
        if samples.len() != self.clocks.len() {
            return Err("expected one sample per timing slot".into());
        }
        let tick = self.tick + 1; // LapClock rejects ticks above u64::MAX / 1000.
        self.results.clear();
        self.next.clone_from_slice(&self.clocks);
        for (clock, &motion) in self.next.iter_mut().zip(samples) {
            if motion.tick != tick || motion.slot != clock.slot {
                return Err(format!("expected slot {} at tick {tick}", clock.slot));
            }
            let surface = self.road.surface(&motion)?;
            let lap = clock.observe(&motion, surface)?;
            self.results.push(TimedSample {
                motion,
                surface,
                lap,
            });
        }
        std::mem::swap(&mut self.clocks, &mut self.next);
        self.tick = tick;
        Ok(&self.results)
    }
}
