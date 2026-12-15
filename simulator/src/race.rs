//! Full offline race with a common green signal. Keep the same cars
//! through the formation lap, two timed laps and the last finish.
mod classification;
mod frame;

pub use classification::Row;
pub use frame::{Car, Frame};

use crate::{
    dynamics::HZ,
    motion::Sample,
    pacer::Pacer,
    road::{Road, Surface},
    rolling::{PassingField, Phase},
    test_course::{course_with_laps, point, station, LAP_M},
    timing::{FieldTiming, Gate},
};
use classification::Classification;
use std::{
    f64::consts::PI,
    ops::ControlFlow::{self, Break, Continue},
    time::Duration,
};

const HOLD: u64 = 3 * HZ as u64;
/// Stop the simulation if the race does not finish in 240 simulated seconds.
pub const LIMIT: u64 = 240 * HZ as u64;

/// Number of 400 Hz steps between regular display frames.
pub const FRAME_TICKS: u64 = 16;
const LINE_M: f64 = 100.;

fn time_ms(tick: u64) -> u64 {
    // Within this four-minute run, each 2.5 ms tick is exact in f64.
    // Use the same rule as the lap clock at a half millisecond.
    (tick as f64 * 1000. / f64::from(HZ)).round_ties_even() as u64
}

#[test]
fn green_time_rounds_half_milliseconds_to_even() {
    assert_eq!(time_ms(401), 1002);
    assert_eq!(time_ms(402), 1005);
    assert_eq!(time_ms(403), 1008);
}

#[derive(Debug, PartialEq)]
pub struct Finish {
    pub green: u64,
    pub pass_tick: u64,
    pub return_tick: u64,
    pub last: u64,
    pub rows: Vec<Row>,
}

struct Race<'a> {
    field: PassingField<'a>,
    check: PassCheck,
    timing: FieldTiming<'a>,
    pole: usize,
    distance: f64,
    green: Option<(u64, Classification)>,
    race_starts: [Option<u64>; 24],
    last_finish: Option<u64>,
}

impl<'a> Race<'a> {
    fn new(slots: &[u8; 24], centre: &[[f64; 2]], road: &'a Road) -> Result<Self, String> {
        // The timing line is 100 m after the green signal.
        let gates = [
            Gate::new([LINE_M, 0.], 0., 5.)?,
            Gate::new([200., 120.], PI, 5.)?,
            Gate::new([-300., 120.], PI, 5.)?,
        ];
        Ok(Self {
            field: PassingField::new(slots, centre, 140., road, &[(21, 29.)])?,
            check: PassCheck::default(),
            timing: FieldTiming::new(slots, road, gates)?,
            pole: slots
                .iter()
                .position(|&s| s == 1)
                .ok_or("missing pole car")?,
            green: None,
            distance: 0.,
            race_starts: [None; 24],
            last_finish: None,
        })
    }

    fn step(&mut self, tick: u64) -> Result<ControlFlow<()>, String> {
        let phase = if self.green.is_some() {
            Phase::Green
        } else if tick <= HOLD {
            Phase::Hold
        } else {
            Phase::Formation
        };
        let before = self.field.samples()[self.pole].center[0];
        self.field.step(phase)?;
        let cars = self.field.samples();
        if phase == Phase::Green {
            self.check.observe(cars)?;
        }
        let reports = self.timing.observe(cars)?;
        if reports.len() != 24
            || reports
                .iter()
                .any(|s| s.motion.tick != tick || s.surface != Surface::Road)
        {
            return Err(format!(
                "incomplete field or car off the road at tick {tick}"
            ));
        }
        if phase == Phase::Formation {
            let [x, y] = cars[self.pole].center;
            // Unwrap the distance. The first movement can cross x = 0
            // when the grid position is a fraction behind the line.
            let s = station(x, y, 1.).0;
            let advance = (s - self.distance + LAP_M * 0.5).rem_euclid(LAP_M) - LAP_M * 0.5;
            if !(-1e-6..=21.0 / f64::from(HZ)).contains(&advance) {
                return Err(format!("incorrect pole movement at tick {tick}"));
            }
            self.distance += advance;
            let approach = self.distance >= LAP_M - 100.;
            if approach
                && cars
                    .iter()
                    .any(|s| !(69.8..=70.).contains(&(s.speed_mps * 3.6)))
            {
                return Err(format!(
                    "formation speed outside the target range at tick {tick}"
                ));
            }
            if approach && before < 0. && x >= 0. && y.abs() < 5. {
                self.green = Some((tick, Classification::new(time_ms(tick))));
            }
        }
        for report in reports {
            let Some(lap) = report.lap else { continue };
            let (green, score) = self.green.as_mut().ok_or("lap before green")?;
            if lap.start_ms <= time_ms(*green) {
                let start = &mut self.race_starts[usize::from(lap.slot - 1)];
                if start.is_some() || lap.invalid.is_some() {
                    return Err(format!("incorrect formation lap in slot {}", lap.slot));
                }
                *start = Some(lap.finish_ms);
            }
            score.record(lap)?;
            if score.complete() {
                self.last_finish.get_or_insert(report.motion.tick);
            }
        }
        if self.last_finish.is_some() {
            return Ok(Break(()));
        }
        Ok(Continue(()))
    }
}

// Check the change of order directly from the motion samples.
// Measure both cars along the centre of the road, even in a bend.
#[derive(Default)]
struct PassCheck {
    previous: Option<f64>,
    pass_tick: Option<u64>,
    return_tick: Option<u64>,
}

impl PassCheck {
    fn observe(&mut self, cars: &[Sample]) -> Result<(), String> {
        if self.return_tick.is_some() {
            return Ok(());
        }
        let locate = |slot| {
            let car = cars
                .iter()
                .find(|c| c.slot == slot)
                .ok_or("missing race car")?;
            Ok::<_, String>(station(car.center[0], car.center[1], 1.))
        };
        let (lead, first) = locate(21)?;
        let (chase, second) = locate(23)?;
        let gap = (chase - lead + LAP_M * 0.5).rem_euclid(LAP_M) - LAP_M * 0.5;
        if self.previous.is_some_and(|d| (d - gap).abs() > 0.4)
            || (self.previous.is_none() && gap >= -4.8)
        {
            return Err("unexpected gap between slots 21 and 23".into());
        }
        if gap.abs() <= 4.8 && first - second < 2.5 {
            return Err("insufficient side clearance during the race pass".into());
        }
        if self.previous.is_some_and(|d| d < 0.) && gap >= 0. {
            self.pass_tick = Some(cars[0].tick);
        }
        if self.pass_tick.is_some() && gap >= 12. && (second - 1.75).abs() < 0.15 {
            self.return_tick = Some(cars[0].tick);
        }
        self.previous = Some(gap);
        Ok(())
    }
}

fn drive(
    slots: &[u8; 24],
    centre: &[[f64; 2]],
    road: &Road,
    pause_before: Option<u64>,
) -> Result<Finish, String> {
    let mut race = Race::new(slots, centre, road)?;
    let mut pacer = Pacer::new(LIMIT);
    // In the second run, stop calls 97 ticks before the last finish.
    // Resume with 300 ticks due. The second batch must end at the finish.
    let pause = pause_before.map(|tick| tick - 97);
    let mut elapsed = Duration::ZERO;
    while let Some(deadline) = pacer.next_deadline() {
        elapsed = if pause == Some(pacer.completed()) {
            elapsed + Duration::from_millis(750)
        } else {
            elapsed.max(deadline)
        };
        let batch = pacer.advance_until(elapsed, |tick, _| race.step(tick))?;
        if pacer.next_deadline().is_none()
            && pause.is_some()
            && (batch.steps != 33 || batch.pending != 0)
        {
            return Err("clock did not stop at the last finish in the delayed batch".into());
        }
    }
    result(&race, pacer.completed())
}

fn result(race: &Race<'_>, last: u64) -> Result<Finish, String> {
    let (green, score) = race.green.as_ref().ok_or("no green signal")?;
    if race.last_finish != Some(last) {
        return Err("the clock did not stop on the final lap report".into());
    }
    let rows = score.standings()?;
    let return_tick = race
        .check
        .return_tick
        .ok_or("slot 23 did not return to its lane")?;
    let finish_ms = rows
        .iter()
        .find(|r| r.slot == 23)
        .ok_or("missing slot 23")?
        .laps[1]
        .finish_ms;
    if time_ms(return_tick) > finish_ms {
        return Err("slot 23 returned after its own finish".into());
    }
    if rows
        .iter()
        .find(|r| r.slot == 21 || r.slot == 23)
        .map(|r| r.slot)
        != Some(23)
    {
        return Err("slot 23 did not finish ahead of slot 21".into());
    }
    for row in &rows {
        if race.race_starts[usize::from(row.slot - 1)] != Some(row.laps[0].start_ms) {
            return Err(format!("missing lap after formation in slot {}", row.slot));
        }
    }
    Ok(Finish {
        green: *green,
        pass_tick: race.check.pass_tick.ok_or("slot 23 did not pass slot 21")?,
        return_tick,
        last,
        rows,
    })
}

/// Repeat the race with the input order reversed and a delayed clock call.
pub fn verify() -> Result<Finish, String> {
    // Allow one extra lap so the leaders can continue while other cars finish.
    let centre = course_with_laps(1., 4);
    let road = Road::new(&centre, 5.)?;
    let mut slots = std::array::from_fn(|i| (i + 1) as u8);
    let finish = drive(&slots, &centre, &road, None)?;
    slots.reverse();
    let delayed = drive(&slots, &centre, &road, Some(finish.last))?;
    if delayed != finish {
        return Err("race results changed after a delay and a change to the input order".into());
    }
    Ok(finish)
}

/// Return one closed lap of the centre line in metres. Each segment is
/// at most one metre long. The first point is the green signal.
pub fn outline() -> Vec<[f64; 2]> {
    let n = LAP_M.ceil() as u32;
    let mut points: Vec<_> = (0..n)
        .map(|i| point(LAP_M * f64::from(i) / f64::from(n), 1.))
        .collect();
    points.push(points[0]);
    points
}

/// Simulate a complete race at 400 Hz without waiting for a wall clock.
/// Publish the grid, every 16th step, green, the pass and the final finish.
/// Send only one frame if an event occurs on a regular display step.
/// Return false from the callback to stop without taking another step.
pub fn run_preview(mut publish: impl FnMut(Frame) -> bool) -> Result<(), String> {
    let centre = course_with_laps(1., 4);
    let road = Road::new(&centre, 5.)?;
    let slots = std::array::from_fn(|i| (i + 1) as u8);
    let mut race = Race::new(&slots, &centre, &road)?;
    if !publish(race.frame()) {
        return Ok(());
    }
    for tick in 1..=LIMIT {
        if race.step(tick)?.is_break() {
            result(&race, tick)?;
            publish(race.frame());
            return Ok(());
        }
        let event = race.green.as_ref().is_some_and(|(t, _)| *t == tick)
            || race.check.pass_tick == Some(tick);
        if (event || tick.is_multiple_of(FRAME_TICKS)) && !publish(race.frame()) {
            return Ok(());
        }
    }
    Err("race did not finish within 240 seconds".into())
}
