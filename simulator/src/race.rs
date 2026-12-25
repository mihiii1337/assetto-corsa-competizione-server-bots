//! Offline races with a common green signal. Use an assigned field for
//! caller-controlled starts or run a full field through two timed laps.
mod assigned;
mod classification;
mod closed;
mod frame;
pub(crate) mod recorded;
#[cfg(test)]
mod wrap_pass;

pub use assigned::{AssignedCar, AssignedField};
pub use classification::Row;
pub use closed::{
    ClosedCourse, PitClearance, PitLane, PitLayout, PitRoute, PracticeField, RaceResult,
};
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
const APPROACH_M: f64 = 120.;
/// Stop the simulation if the race does not finish in 240 simulated seconds.
pub const LIMIT: u64 = 240 * HZ as u64;

/// Number of 400 Hz steps between regular display frames.
pub const FRAME_TICKS: u64 = 16;
const LINE_M: f64 = 100.;

fn road_speed_mps([vx, vz]: [f64; 2], yaw: f64, grade: f64) -> f64 {
    let (sin, cos) = yaw.sin_cos();
    let vy = (vx * cos + vz * sin) * grade;
    vx.hypot(vz).hypot(vy)
}

fn time_ms(tick: u64) -> u64 {
    // Each 2.5 ms tick is exact in f64 for the supported race lengths.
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
    layout: Layout<'a>,
    check: PassCheck,
    timing: FieldTiming<'a>,
    pole: usize,
    distance: f64,
    approach_kmh: [f64; 2],
    green: Option<(u64, Classification)>,
    race_starts: [Option<u64>; 24],
    last_finish: Option<u64>,
}

// Only the oval regression requires a specific pass between slots 23 and 21.
enum Layout<'a> {
    Oval,
    Closed(&'a ClosedCourse),
}

impl<'a> Race<'a> {
    fn new(
        slots: &[u8; 24],
        centre: &[[f64; 2]],
        road: &'a Road,
        gearing: Option<crate::gearing::Calibration>,
    ) -> Result<Self, String> {
        // The timing line is 100 m after the green signal.
        let gates = [
            Gate::new([LINE_M, 0.], 0., 5.)?,
            Gate::new([200., 120.], PI, 5.)?,
            Gate::new([-300., 120.], PI, 5.)?,
        ];
        Self::start(
            slots,
            PassingField::with_gearing(
                slots,
                centre,
                140.,
                road,
                &[(21, 29.)],
                gearing,
                crate::rolling::GridLayout::Paired,
            )?,
            FieldTiming::new(slots, road, gates)?,
            Layout::Oval,
        )
    }

    fn start(
        slots: &[u8; 24],
        field: PassingField<'a>,
        timing: FieldTiming<'a>,
        layout: Layout<'a>,
    ) -> Result<Self, String> {
        Ok(Self {
            field,
            layout,
            check: PassCheck::default(),
            timing,
            pole: slots
                .iter()
                .position(|&s| s == 1)
                .ok_or("missing pole car")?,
            green: None,
            distance: 0.,
            approach_kmh: [f64::INFINITY, 0.],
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
        let before = self.field.samples()[self.pole].center;
        if let Layout::Closed(course) = self.layout {
            if phase == Phase::Formation && self.distance >= course.length_m() - APPROACH_M {
                self.field.approach_signal();
            }
        }
        self.field.step(phase)?;
        let cars = self.field.samples();
        if phase == Phase::Green && matches!(self.layout, Layout::Oval) {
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
            let (lap_m, signal) = match self.layout {
                Layout::Oval => {
                    let s = station(x, y, 1.).0;
                    let advance = (s - self.distance + LAP_M * 0.5).rem_euclid(LAP_M) - LAP_M * 0.5;
                    if !(-1e-6..=21.0 / f64::from(HZ)).contains(&advance) {
                        return Err(format!("incorrect pole movement at tick {tick}"));
                    }
                    self.distance += advance;
                    (LAP_M, before[0] < 0. && x >= 0. && y.abs() < 5.)
                }
                Layout::Closed(course) => {
                    self.distance = self.field.station(self.pole) - course.pole_m;
                    let crossed = course
                        .signal
                        .crossing(before, [x, y])
                        .is_some_and(|(forward, _)| forward);
                    (course.length_m(), crossed)
                }
            };
            let approach = self.distance >= lap_m - 100.;
            if approach {
                for (i, s) in cars.iter().enumerate() {
                    let speed = match self.layout {
                        Layout::Oval => s.speed_mps,
                        Layout::Closed(course) => {
                            let station = self.field.station(i) - course.pole_m;
                            let (_, grade) = course.profile_at(station);
                            road_speed_mps(self.field.velocity_mps(i), s.yaw_rad, grade)
                        }
                    } * 3.6;
                    self.approach_kmh[0] = self.approach_kmh[0].min(speed);
                    self.approach_kmh[1] = self.approach_kmh[1].max(speed);
                    if !(69.8..=70.).contains(&speed) {
                        return Err(format!(
                        "slot {} outside formation speed range at tick {tick}: {:.4} km/h, {:.2} m to green",
                        s.slot, speed, lap_m-self.distance,
                    ));
                    }
                }
            }
            if approach && signal {
                self.green = Some((tick, Classification::new(time_ms(tick))));
            }
            if self.distance > lap_m + 5. && self.green.is_none() {
                return Err("pole car missed the start signal".into());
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
    let mut race = Race::new(slots, centre, road, None)?;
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
    let RaceResult { green, rows, .. } = race.classify(last)?;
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
    Ok(Finish {
        green,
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
pub fn run_preview(publish: impl FnMut(Frame) -> bool) -> Result<(), String> {
    run_preview_with_gearing(None, publish)
}

/// Use the selected transmission for the complete oval preview.
pub fn run_preview_with_gearing(
    gearing: Option<crate::gearing::Calibration>,
    publish: impl FnMut(Frame) -> bool,
) -> Result<(), String> {
    let centre = course_with_laps(1., 4);
    let road = Road::new(&centre, 5.)?;
    let slots = std::array::from_fn(|i| (i + 1) as u8);
    let race = Race::new(&slots, &centre, &road, gearing)?;
    display(race, LIMIT, publish, result).map(|_| ())
}

fn display<T>(
    mut race: Race<'_>,
    limit: u64,
    mut publish: impl FnMut(Frame) -> bool,
    finish: impl FnOnce(&Race<'_>, u64) -> Result<T, String>,
) -> Result<Option<T>, String> {
    if !publish(race.frame()) {
        return Ok(None);
    }
    for tick in 1..=limit {
        if race.step(tick)?.is_break() {
            let result = finish(&race, tick)?;
            publish(race.frame());
            return Ok(Some(result));
        }
        let event = race.green.as_ref().is_some_and(|(t, _)| *t == tick)
            || race.check.pass_tick == Some(tick);
        if (event || tick.is_multiple_of(FRAME_TICKS)) && !publish(race.frame()) {
            return Ok(None);
        }
    }
    Err(format!(
        "race did not finish within {} seconds",
        limit / u64::from(HZ)
    ))
}
