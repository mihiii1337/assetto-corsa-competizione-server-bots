//! Motion on the simulation clock. A failed batch cannot publish samples.
use super::{AssignedCar, Entry, Observation, Worker, HZ};
use serde::Serialize;

/// One complete field sample, in assignment order. The tick is relative
/// to the session. The caller clock wraps at 2^32 milliseconds.
#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct MotionFrame {
    pub epoch: u64,
    pub tick: u64,
    pub stamp_ms: f64,
    pub cars: Vec<MotionCar>,
}

/// X and Z use the coordinate system of the input circuit. Y includes
/// the filtered elevation at green. The model has no suspension travel.
#[derive(Clone, Copy, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct MotionCar {
    #[serde(flatten)]
    pub observation: Observation,
    pub slot: u8,
    pub y_m: f64,
    pub height_m: f64,
    pub grade: f64,
    pub station_m: f64,
    pub speed_kmh: f64,
    /// Cumulative rotations, front left, front right, rear left, rear right.
    pub wheel_rad: [f64; 4],
    /// Use the same tyre response for the speed codes and the angles.
    #[serde(skip)]
    pub wheel_factors: [f64; 2],
    /// Scale for the rear wheel speed difference under power.
    #[serde(skip)]
    pub rear_transfer: f64,
    pub gear: u8,
    pub rpm: f64,
    pub throttle: f64,
    pub brake: f64,
    pub steer: f64,
}

impl MotionCar {
    fn new(number: u16, car: &AssignedCar, green_y_m: f64) -> Self {
        Self {
            observation: Observation::from_car(number, car),
            slot: car.motion.slot,
            y_m: green_y_m + car.elevation_m,
            height_m: car.elevation_m,
            grade: car.grade,
            station_m: car.station_m,
            speed_kmh: car.motion.speed_mps * 3.6,
            wheel_rad: car.motion.wheel_rad,
            wheel_factors: car.wheel_factors,
            rear_transfer: car.rear_transfer,
            gear: car.state.gear,
            rpm: car.state.rpm,
            throttle: car.controls.throttle,
            brake: car.controls.brake,
            steer: car.controls.steer,
        }
    }
}

// Reuse both sets of car vectors across commands. Only expose the
// occupied prefix. Each buffer holds at most one second of samples.
#[derive(Default)]
struct Batch {
    frames: Vec<MotionFrame>,
    count: usize,
}

pub(super) struct Sampler {
    interval: u64,
    green_y_m: f64,
    published: Batch,
    pending: Batch,
}

impl Sampler {
    pub(super) fn new(ticks: u32, green_y_m: f64) -> Result<Self, String> {
        if !(1..=HZ).contains(&ticks) {
            return Err(format!("Use a motion interval of 1 to {HZ} ticks."));
        }
        Ok(Self {
            interval: u64::from(ticks),
            green_y_m,
            published: Batch::default(),
            pending: Batch::default(),
        })
    }

    pub(super) fn record(
        &mut self,
        epoch: u64,
        tick: u64,
        start_ms: u32,
        entries: &[Entry],
        cars: &[AssignedCar],
    ) {
        if !tick.is_multiple_of(self.interval) {
            return;
        }
        let stamp_ms = super::stamp_ms(start_ms, tick);
        let batch = &mut self.pending;
        if batch.frames.len() == batch.count {
            batch.frames.push(MotionFrame {
                epoch,
                tick,
                stamp_ms,
                cars: Vec::with_capacity(cars.len()),
            });
        }
        let frame = &mut batch.frames[batch.count];
        frame.tick = tick;
        frame.stamp_ms = stamp_ms;
        frame.cars.clear();
        frame.cars.extend(
            entries
                .iter()
                .zip(cars)
                .map(|(e, c)| MotionCar::new(e.number, c, self.green_y_m)),
        );
        batch.count += 1;
    }

    pub(super) fn publish(&mut self) {
        std::mem::swap(&mut self.published, &mut self.pending);
        self.pending.count = 0;
    }

    pub(super) fn frames(&self) -> &[MotionFrame] {
        &self.published.frames[..self.published.count]
    }

    pub(super) fn clear(&mut self) {
        self.published.count = 0;
        self.pending.count = 0;
    }
}

impl Worker<'_> {
    /// Record motion at positive multiples of the interval. Switching
    /// intervals clears the old samples and keeps the session clock.
    pub fn sample_motion(&mut self, interval_ticks: u32) -> Result<(), String> {
        if self
            .session
            .sampler
            .as_ref()
            .is_some_and(|s| s.interval == u64::from(interval_ticks))
        {
            return Ok(());
        }
        self.session.sampler = Some(Sampler::new(interval_ticks, self.course.green_y_m())?);
        Ok(())
    }

    /// All motion samples in the last successful batch. An assignment
    /// change clears these samples, as it does the lap reports.
    pub fn motion(&self) -> &[MotionFrame] {
        self.session.sampler.as_ref().map_or(&[], Sampler::frames)
    }
}
