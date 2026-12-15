//! Run the 24-car exercise on the left-hand test course.
use crate::test_course::station;
use server_bots_sim::{
    dynamics::{HZ, WHEEL_RADIUS},
    formation::TARGET_KMH,
    motion::Sample,
    road::{Road, Surface},
    rolling::{Phase, RollingField},
    timing::{FieldTiming, Gate, Lap, TimedSample},
};
use std::f64::consts::PI;

const SLOTS: [u8; 24] = [
    8, 2, 21, 12, 4, 24, 16, 9, 5, 7, 10, 3, 13, 23, 11, 1, 6, 15, 17, 14, 20, 18, 22, 19,
];
const HOLD: u64 = 3 * HZ as u64;
const FORMATION_END: u64 = 9 * HZ as u64;
pub(super) const END: u64 = 60 * HZ as u64;

#[derive(Clone, Copy, Default)]
struct Checks {
    fast: bool,
    braked: bool,
    turned: bool,
    lap: Option<Lap>,
}

pub(super) struct Exercise<'a> {
    field: RollingField,
    timing: FieldTiming<'a>,
    previous: Vec<Sample>,
    checks: [Checks; SLOTS.len()],
    tick: u64,
}

fn continuous(last: &Sample, car: &Sample) -> bool {
    let dx = car.center[0] - last.center[0];
    let dy = car.center[1] - last.center[1];
    let travel = (last.speed_mps + car.speed_mps) * 0.5 / f64::from(HZ);
    let a = last.wheel_centers();
    let b = car.wheel_centers();
    (dx.hypot(dy) - travel).abs() < 1e-4
        && (car.speed_mps - last.speed_mps).abs() < 0.1
        && (car.yaw_rad - last.yaw_rad).abs() < 0.01
        && (0..4).all(|i| {
            let rolled = (car.wheel_rad[i] - last.wheel_rad[i]) * WHEEL_RADIUS;
            let distance = (b[i][0] - a[i][0]).hypot(b[i][1] - a[i][1]);
            rolled >= 0.0 && (rolled - distance).abs() < 1e-8
        })
}

impl<'a> Exercise<'a> {
    pub(super) fn new(road: &'a Road, centre: &[[f64; 2]]) -> Result<Self, String> {
        // Move the timing line 100 m past the grid so all cars cross after green.
        let gates = [
            Gate::new([100., 0.], 0., 5.)?,
            Gate::new([200., 120.], PI, 5.)?,
            Gate::new([-300., 120.], PI, 5.)?,
        ];
        let field = RollingField::new(&SLOTS, centre, 140., road)?;
        Ok(Self {
            previous: field.samples().to_vec(),
            field,
            timing: FieldTiming::new(&SLOTS, road, gates)?,
            checks: [Checks::default(); SLOTS.len()],
            tick: 0,
        })
    }

    pub(super) fn step(&mut self, tick: u64) -> Result<&[TimedSample], String> {
        if tick != self.tick + 1 || tick > END {
            return Err(format!(
                "unexpected exercise tick {tick} after {}",
                self.tick
            ));
        }
        let phase = if tick <= HOLD {
            Phase::Hold
        } else if tick <= FORMATION_END {
            Phase::Formation
        } else {
            Phase::Green
        };
        self.field.step(phase)?;
        let samples = self.timing.observe(self.field.samples())?;
        if samples.len() != SLOTS.len() || self.field.commands().len() != SLOTS.len() {
            return Err(format!("incomplete field at tick {tick}"));
        }
        for (i, sample) in samples.iter().enumerate() {
            let slot = SLOTS[i];
            let last = &self.previous[i];
            let car = sample.motion;
            let [x, y] = car.center;
            let offset = if slot % 2 == 1 { 1.75 } else { -1.75 };
            let kmh = car.speed_mps * 3.6;
            if car.tick != tick
                || car.slot != slot
                || sample.surface != Surface::Road
                || (station(x, y, 1.).1 - offset).abs() > 1.
                || !continuous(last, &car)
                || (tick <= HOLD
                    && (kmh != 0.
                        || car.center != last.center
                        || car.yaw_rad != last.yaw_rad
                        || car.wheel_rad != [0.; 4]))
                || (tick <= FORMATION_END && kmh > TARGET_KMH)
                || (tick == FORMATION_END && kmh < TARGET_KMH - 1.)
            {
                return Err(format!("invalid motion in slot {slot} at tick {tick}"));
            }
            let checks = &mut self.checks[i];
            if phase == Phase::Green {
                let cmd = self.field.commands()[i];
                checks.fast |= kmh > 160. && cmd.throttle > 0.1 && car.speed_mps > last.speed_mps;
                checks.braked |= cmd.brake > 0.1 && last.speed_mps > car.speed_mps;
                checks.turned |= cmd.steer.abs() > 0.05
                    && (car.yaw_rad - last.yaw_rad).abs() * f64::from(HZ) > 0.1;
            }
            if let Some(lap) = sample.lap {
                // The crossing time is rounded to the nearest millisecond.
                let hz = u64::from(HZ);
                let window = ((tick - 1) * 1000 / hz)..=(tick * 1000).div_ceil(hz);
                if lap.slot != slot
                    || lap.invalid.is_some()
                    || lap.start_ms <= FORMATION_END * 1000 / hz
                    || !window.contains(&lap.finish_ms)
                    || lap.finish_ms <= lap.start_ms
                    || lap.sectors_ms.contains(&0)
                    || lap.sectors_ms.iter().sum::<u64>() != lap.elapsed_ms()
                    || checks.lap.is_some()
                {
                    return Err(format!("invalid lap in slot {slot} at tick {tick}"));
                }
                checks.lap = Some(lap);
            }
            self.previous[i] = car;
        }
        self.tick = tick;
        Ok(samples)
    }

    pub(super) fn finish(&self) -> Result<(), String> {
        if self.tick != END {
            return Err(format!("completed {} of {END} ticks", self.tick));
        }
        for (slot, checks) in SLOTS.into_iter().zip(&self.checks) {
            let clock = self.timing.clock(slot).ok_or("missing clock")?;
            if !checks.fast || !checks.braked || !checks.turned {
                return Err(format!("incomplete driving exercise in slot {slot}"));
            }
            if checks.lap.is_none()
                || clock.completed() != 1
                || clock.last() != checks.lap
                || clock.best() != checks.lap
            {
                return Err(format!("expected one valid lap in slot {slot}"));
            }
        }
        Ok(())
    }
}

#[test]
fn rejected_tick_does_not_advance_the_field() {
    use crate::test_course::course;
    let centre = course(1.);
    let road = Road::new(&centre, 5.).unwrap();
    let mut exercise = Exercise::new(&road, &centre).unwrap();
    assert!(exercise.step(2).is_err());
    exercise.step(1).unwrap();
    assert!(exercise.step(1).is_err());
    assert!(exercise.step(2).unwrap().iter().all(|s| s.motion.tick == 2));
    assert!(exercise.finish().is_err());
}
