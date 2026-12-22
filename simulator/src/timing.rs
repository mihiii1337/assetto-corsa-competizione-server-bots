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

    fn validate_set(gates: &[Self; 3]) -> Result<(), String> {
        for (i, gate) in gates.iter().enumerate() {
            for &other in &gates[..i] {
                if !gate.separated(other) && !other.separated(*gate) {
                    return Err("timing gates overlap or are too close".into());
                }
            }
        }
        Ok(())
    }

    pub(crate) fn crossing(self, from: [f64; 2], to: [f64; 2]) -> Option<(bool, f64)> {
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

/// One forward crossing on the simulation clock. Sector 0 starts a lap.
/// Each crossing includes all completed sector times and the first
/// invalidation up to this point. The remaining sector times are zero.
/// A finish reports sector 3 of the completed lap only.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Crossing {
    pub slot: u8,
    pub time_ms: u64,
    pub start_ms: u64,
    pub sector: u8,
    pub splits_ms: [u64; 3],
    pub invalid: Option<Invalidation>,
}

#[derive(Clone)]
struct Running {
    stamps: [u64; 3],
    last_gate: usize,
    reversed: bool,
    invalid: Option<Invalidation>,
}

impl Running {
    fn finish_sector(&self, slot: u8, time_ms: u64) -> Crossing {
        let [a, b, c] = self.stamps;
        Crossing {
            slot,
            time_ms,
            start_ms: a,
            sector: (self.last_gate + 1) as u8,
            splits_ms: match self.last_gate {
                0 => [time_ms - a, 0, 0],
                1 => [b - a, time_ms - b, 0],
                _ => [b - a, c - b, time_ms - c],
            },
            invalid: self.invalid,
        }
    }
}

/// One clock per slot. A new clock starts with no lap in progress.
#[derive(Clone)]
pub struct LapClock {
    slot: u8,
    gates: [Gate; 3],
    previous: Option<(Sample, Surface)>,
    running: Option<Running>,
    crossing: Option<Crossing>,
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
        Gate::validate_set(&gates)?;
        Self::with_validated_gates(slot, gates)
    }

    fn with_validated_gates(slot: u8, gates: [Gate; 3]) -> Result<Self, String> {
        if !(1..=MAX_CARS).contains(&usize::from(slot)) {
            return Err("invalid timing slot".into());
        }
        Ok(Self {
            slot,
            gates,
            previous: None,
            running: None,
            crossing: None,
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

    /// Return the crossing for the last accepted sample, if any.
    pub fn crossing(&self) -> Option<Crossing> {
        self.crossing
    }

    /// Return the time of the first forward crossing for the current lap.
    pub fn start_ms(&self) -> Option<u64> {
        self.running.as_ref().map(|r| r.stamps[0])
    }

    // Keep a first sector for one step. The green signal can fall
    // between the start of the step and the measured sector crossing.
    pub(crate) fn observe_formation(&mut self, sample: &Sample) -> Result<(), String> {
        self.take_formation_sector(None);
        self.observe(sample, Surface::Road)?;
        if self.running.as_ref().is_some_and(|r| r.reversed) {
            self.running = None;
        }
        Ok(())
    }

    pub(crate) fn take_formation_sector(&mut self, green_ms: Option<u64>) -> Option<Crossing> {
        let first = self.crossing.take().filter(|c| c.sector == 1)?;
        if green_ms.is_some_and(|green| first.time_ms >= green) {
            return Some(first);
        }
        self.running = None;
        None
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
        self.crossing = None;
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
                    self.crossing = Some(lap.finish_sector(self.slot, time));
                    lap.stamps[index] = time;
                    lap.last_gate = index;
                } else {
                    self.running = None;
                }
            }
            return Ok(None);
        }
        // Both sides of a finish share the two bracketing surface samples.
        let invalid = Invalidation::at(prior_surface).or(Invalidation::at(surface));
        let next = Running {
            stamps: [time, 0, 0],
            last_gate: 0,
            reversed: false,
            invalid,
        };
        let Some(run) = self.running.replace(next).filter(|r| r.last_gate == 2) else {
            self.crossing = Some(Crossing {
                slot: self.slot,
                time_ms: time,
                start_ms: time,
                sector: 0,
                splits_ms: [0; 3],
                invalid,
            });
            return Ok(None);
        };
        let crossing = run.finish_sector(self.slot, time);
        self.crossing = Some(crossing);
        let lap = Lap {
            slot: self.slot,
            start_ms: crossing.start_ms,
            finish_ms: time,
            sectors_ms: crossing.splits_ms,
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
    gates: [Gate; 3],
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
        let mut field = Self::empty(road, gates)?;
        for &slot in slots {
            field.append(slot)?;
        }
        Ok(field)
    }

    pub(crate) fn empty(road: &'a Road, gates: [Gate; 3]) -> Result<Self, String> {
        Gate::validate_set(&gates)?;
        Ok(Self {
            road,
            gates,
            clocks: Vec::with_capacity(MAX_CARS),
            next: Vec::with_capacity(MAX_CARS),
            results: Vec::with_capacity(MAX_CARS),
            tick: 0,
        })
    }

    /// The first sample after entry sets the baseline for this car.
    pub(crate) fn append(&mut self, slot: u8) -> Result<(), String> {
        if self.clock(slot).is_some() {
            return Err(format!("duplicate timing slot {slot}"));
        }
        let clock = LapClock::with_validated_gates(slot, self.gates)?;
        self.clocks.push(clock);
        self.next.clear();
        self.results.clear();
        Ok(())
    }

    pub(crate) fn remove(&mut self, index: usize) {
        self.clocks.remove(index);
        self.next.clear();
        self.results.clear();
    }

    /// Look up a clock by assigned slot, independent of the input order.
    pub fn clock(&self, slot: u8) -> Option<&LapClock> {
        self.clocks.iter().find(|c| c.slot == slot)
    }

    /// Return the crossing for this slot in the last accepted field.
    pub fn crossing(&self, slot: u8) -> Option<Crossing> {
        self.clock(slot)?.crossing()
    }

    /// Submit one complete field per tick, starting at tick 1.
    /// A rejected field leaves all clocks unchanged. Correct the samples
    /// and submit the full field again for the same tick.
    pub fn observe(&mut self, samples: &[Sample]) -> Result<&[TimedSample], String> {
        if samples.len() != self.clocks.len() {
            return Err("expected one sample per timing slot".into());
        }
        // Apply the same tick limit even when there are no clocks.
        if self.tick >= u64::MAX / 1000 {
            return Err("timing tick exceeds the clock limit".into());
        }
        let tick = self.tick + 1;
        self.results.clear();
        self.next.clone_from(&self.clocks);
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

#[cfg(test)]
mod tests {
    use super::*;

    fn gates() -> [Gate; 3] {
        [0., 0.5, 1.].map(|x| Gate::new([x, 0.], 0., 0.125).unwrap())
    }

    fn sample(slot: u8, tick: u64, x: f64, y: f64) -> Sample {
        Sample {
            slot,
            tick,
            center: [x, y],
            yaw_rad: 0.,
            speed_mps: 100.,
            wheel_rad: [0.; 4],
        }
    }

    #[test]
    fn empty_fields_validate_gates_and_keep_the_session_tick() {
        let road = Road::new(&[[-4., 0.], [4., 0.]], 2.).unwrap();
        assert!(FieldTiming::new(&[], &road, gates()).is_err());
        assert!(FieldTiming::empty(&road, [gates()[0]; 3]).is_err());
        let mut field = FieldTiming::empty(&road, gates()).unwrap();
        assert!(field.observe(&[]).unwrap().is_empty());
        field.append(24).unwrap();
        field.observe(&[sample(24, 2, -0.25, 0.)]).unwrap();
        field.remove(0);
        assert!(field.clock(24).is_none());
        assert!(field.observe(&[]).unwrap().is_empty());
        field.append(24).unwrap();
        assert!(field.observe(&[sample(24, 3, -0.25, 0.)]).is_err());
        field.observe(&[sample(24, 4, -0.25, 0.)]).unwrap();
        field.observe(&[sample(24, 5, 0., 0.)]).unwrap();
        assert_eq!(field.clock(24).unwrap().start_ms(), Some(12));
    }

    #[test]
    fn slot_reuse_preserves_the_other_cars_invalid_lap() {
        let road = Road::new(&[[-4., -0.8], [4., -0.8]], 0.1).unwrap();
        let mut field = FieldTiming::new(&[7, 3], &road, gates()).unwrap();
        // Cross all three lines on the road. Cut outside the gates on return.
        for tick in 1..=15 {
            let d = tick as f64 * 0.25;
            let (x, y) = match tick {
                1..=7 => (d - 0.5, 0.),
                8..=14 => (3.25 - d, 0.25),
                _ => (-0.25, 0.),
            };
            field
                .observe(&[7, 3].map(|s| sample(s, tick, x, y)))
                .unwrap();
        }
        for slot in [0, 25, 3] {
            assert!(field.append(slot).is_err());
        }
        for slot in [7, 3] {
            assert_eq!(field.clock(slot).unwrap().start_ms(), Some(5));
        }

        // A rejected finish can leave a lap in the scratch buffer.
        let finish = |slot| sample(slot, 16, 0., 0.);
        assert!(field.observe(&[finish(7), finish(7)]).is_err());
        field.remove(0);
        field.append(7).unwrap();
        let reports = field.observe(&[finish(3), finish(7)]).unwrap();
        assert_eq!(reports.len(), 2);
        assert_eq!(reports[0].surface, Surface::Road);
        let lap = reports[0].lap.unwrap();
        assert_eq!((lap.slot, lap.start_ms, lap.finish_ms), (3, 5, 40));
        assert_eq!(lap.sectors_ms, [5, 5, 25]);
        assert_eq!(lap.invalid, Some(Invalidation::Cut));
        assert_eq!(reports[1].lap, None);
        let fresh = field.clock(7).unwrap();
        assert_eq!(fresh.start_ms(), None);
        assert_eq!(fresh.completed(), 0);
        assert_eq!(fresh.last(), None);
        assert_eq!(fresh.best(), None);
    }
}
