//! In-memory motion samples for the offline field. Each car keeps its
//! assigned slot until it leaves. Callers must preserve vehicle order.

use crate::dynamics::{Vehicle, FRONT_ARM, REAR_ARM, WHEEL_RADIUS};
use crate::field::MAX_CARS;

// The single-track model has no track width. Assume 1.6 m on both axles.
pub(crate) const TRACK_WIDTH: f64 = 1.6;
const HALF_TRACK: f64 = TRACK_WIDTH * 0.5;
const WHEELS: [[f64; 2]; 4] = [
    [FRONT_ARM, HALF_TRACK],
    [FRONT_ARM, -HALF_TRACK],
    [-REAR_ARM, HALF_TRACK],
    [-REAR_ARM, -HALF_TRACK],
];

/// Instantaneous angular speeds with the front wheels straight.
/// Use steered_wheel_rates for a nonzero front wheel angle.
pub fn wheel_rates(yaw_rad: f64, velocity_mps: [f64; 2], yaw_rate_rps: f64) -> [f64; 4] {
    steered_wheel_rates(yaw_rad, velocity_mps, yaw_rate_rps, 0.)
}

/// Free rolling rates in the order of Sample::wheel_rad.
/// The front wheel angle is in radians. Positive angles turn left.
pub fn steered_wheel_rates(
    yaw_rad: f64,
    velocity_mps: [f64; 2],
    yaw_rate_rps: f64,
    front_rad: f64,
) -> [f64; 4] {
    wheel_roll(
        yaw_rad.sin_cos(),
        velocity_mps,
        yaw_rate_rps,
        front_rad.sin_cos(),
    )
}

// Use the same projection for instantaneous velocity and for the
// displacement over one step. Only motion along a wheel turns it.
fn wheel_roll(
    (sin, cos): (f64, f64),
    [dx, dy]: [f64; 2],
    turn: f64,
    (steer_sin, steer_cos): (f64, f64),
) -> [f64; 4] {
    let forward = dx * cos + dy * sin;
    let lateral = dy * cos - dx * sin;
    WHEELS.map(|[x, y]| {
        let along = forward - turn * y;
        let roll = if x > 0. {
            along * steer_cos + (lateral + turn * x) * steer_sin
        } else {
            along
        };
        roll / WHEEL_RADIUS
    })
}

/// Apply the same response to wheel angles and angular speeds.
/// Keep the sum at the rear. Under power, keep each rear wheel
/// between free rolling and 110 percent of its free rolling speed.
pub fn loaded_wheels(free: [f64; 4], factors: [f64; 2], rear_transfer: f64) -> [f64; 4] {
    let [front, rear] = factors;
    let [fl, fr, rl, rr] = free;
    let mut result = [fl * front, fr * front, rl * rear, rr * rear];
    if rear_transfer > 0. && rl > 0. && rr > 0. && (1.0..1.10).contains(&rear) {
        // Use only the available drive increment and the remaining
        // increase up to the limit. The inner wheel can turn faster.
        let change = (rr - rl) * 0.5 * rear_transfer;
        let left = (rr * (1.10 - rear)).min(rl * (rear - 1.));
        let right = (rl * (1.10 - rear)).min(rr * (rear - 1.));
        let transfer = change.clamp(-left, right);
        result[2] += transfer;
        result[3] -= transfer;
    }
    result
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    pub slot: u8,
    pub tick: u64,
    /// Centre of gravity in metres, in the model's world axes.
    pub center: [f64; 2],
    pub yaw_rad: f64,
    pub speed_mps: f64,
    /// Cumulative rotation from the initial pose, positive forward.
    /// Order is front left, front right, rear left, rear right.
    pub wheel_rad: [f64; 4],
}

impl Sample {
    /// World positions in the same order as wheel_rad. At zero heading
    /// the front left wheel is offset towards positive X and positive Y.
    pub fn wheel_centers(&self) -> [[f64; 2]; 4] {
        let [x, y] = self.center;
        let (sin, cos) = self.yaw_rad.sin_cos();
        WHEELS.map(|[forward, left]| {
            [
                x + cos * forward - sin * left,
                y + sin * forward + cos * left,
            ]
        })
    }

    pub(crate) fn new(slot: u8, tick: u64, car: &Vehicle) -> Result<Self, String> {
        let s = car.state();
        if ![s.x_m, s.y_m, s.yaw_rad, s.speed_mps]
            .into_iter()
            .all(f64::is_finite)
        {
            return Err(format!("invalid motion in slot {slot}"));
        }
        Ok(Self {
            slot,
            tick,
            center: [s.x_m, s.y_m],
            yaw_rad: s.yaw_rad,
            speed_mps: s.speed_mps,
            wheel_rad: [0.0; 4],
        })
    }

    fn roll_from(
        &mut self,
        previous: &Self,
        factors: [f64; 2],
        rear_transfer: f64,
        front_direction: (f64, f64),
    ) -> Result<(), String> {
        let dx = self.center[0] - previous.center[0];
        let dy = self.center[1] - previous.center[1];
        // Reject overflow even if the motion is entirely sideways.
        if !(dx.abs().max(dy.abs()) / WHEEL_RADIUS).is_finite() {
            return Err(format!("invalid wheel motion in slot {}", self.slot));
        }
        // In the mean body frame the change of each wheel offset
        // is 2 sin(half turn) times the perpendicular offset. Choose
        // the short turn when the heading crosses the angle boundary.
        let half = (self.yaw_rad - previous.yaw_rad) * 0.5;
        let (s, c) = half.sin_cos();
        let sign = c.signum();
        let (sin, cos) = (previous.yaw_rad + half).sin_cos();
        let roll = wheel_roll(
            (sign * sin, sign * cos),
            [dx, dy],
            sign * 2. * s,
            front_direction,
        );
        for (i, angle) in loaded_wheels(roll, factors, rear_transfer)
            .into_iter()
            .enumerate()
        {
            self.wheel_rad[i] = previous.wheel_rad[i] + angle;
            if !self.wheel_rad[i].is_finite() {
                return Err(format!("invalid wheel rotation in slot {}", self.slot));
            }
        }
        Ok(())
    }
}

pub struct MotionSink {
    tick: u64,
    current: Vec<Sample>,
    next: Vec<Sample>,
}

impl MotionSink {
    /// Assign one unique slot in 1..=24 to each initial pose. Gaps are valid.
    pub fn new(slot_by_car: &[u8], initial: &[Vehicle]) -> Result<Self, String> {
        let count = slot_by_car.len();
        if !(1..=MAX_CARS).contains(&count) || count != initial.len() {
            return Err(format!(
                "expected 1 to {MAX_CARS} cars and one slot per car"
            ));
        }
        let mut sink = Self::empty();
        for (&slot, car) in slot_by_car.iter().zip(initial) {
            sink.append(slot, car)?;
        }
        Ok(sink)
    }

    pub(crate) fn empty() -> Self {
        Self {
            tick: 0,
            current: Vec::with_capacity(MAX_CARS),
            next: Vec::with_capacity(MAX_CARS),
        }
    }

    /// Set the time of a replacement grid before its first step. Drivers
    /// and timing gates must use the same ticks as the published samples.
    pub(crate) fn set_grid_tick(&mut self, tick: u64) -> Result<(), String> {
        if self.tick != 0 {
            return Err("cannot move the clock of an active field".into());
        }
        self.tick = tick;
        for sample in &mut self.current {
            sample.tick = tick;
        }
        Ok(())
    }

    /// Start wheel rotation at zero at the current session tick.
    pub(crate) fn append(&mut self, slot: u8, car: &Vehicle) -> Result<(), String> {
        if !(1..=MAX_CARS).contains(&usize::from(slot)) {
            return Err(format!("slot {slot} outside 1..={MAX_CARS}"));
        }
        if self.current.iter().any(|sample| sample.slot == slot) {
            return Err(format!("duplicate slot {slot}"));
        }
        self.current.push(Sample::new(slot, self.tick, car)?);
        self.next.clear();
        Ok(())
    }

    pub(crate) fn remove(&mut self, index: usize) {
        self.current.remove(index);
        self.next.clear();
    }

    /// Record one complete 400 Hz step after the current tick. If the step
    /// fails, the previous samples remain valid. Retry with the same tick.
    pub fn record(&mut self, tick: u64, cars: &[Vehicle]) -> Result<&[Sample], String> {
        if self.tick.checked_add(1) != Some(tick) {
            return Err(format!("tick {tick} does not follow {}", self.tick));
        }
        if cars.len() != self.current.len() {
            return Err("expected one vehicle per assigned slot".into());
        }
        self.next.clear();
        for (previous, car) in self.current.iter().zip(cars) {
            let mut sample = Sample::new(previous.slot, tick, car)?;
            sample.roll_from(
                previous,
                car.wheel_factors(),
                car.rear_transfer(),
                car.front_direction,
            )?;
            self.next.push(sample);
        }
        std::mem::swap(&mut self.current, &mut self.next);
        self.tick = tick;
        Ok(&self.current)
    }

    /// Current poses in vehicle order. Before the first step, this gives
    /// the initial poses at the grid tick with zero wheel rotation.
    pub fn current(&self) -> &[Sample] {
        &self.current
    }

    /// Samples in vehicle order. Empty at tick zero.
    pub fn latest(&self) -> &[Sample] {
        if self.tick == 0 {
            &[]
        } else {
            &self.current
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamics::{Controls, HZ};

    #[test]
    fn wheel_rates_match_the_change_in_rotation_in_a_turn() {
        let mut previous = Sample::new(1, 0, &Vehicle::default()).unwrap();
        previous.yaw_rad = 0.72;
        let mut next = previous;
        let dt = 1.0 / f64::from(HZ);
        let rate = 0.4;
        next.yaw_rad += rate * dt;
        next.center = [10. * dt, 8. * dt];
        next.roll_from(&previous, [1.; 2], 0., (0., 1.)).unwrap();
        let speeds = wheel_rates(previous.yaw_rad + rate * dt / 2., [10., 8.], rate);
        for (angle, speed) in next.wheel_rad.into_iter().zip(speeds) {
            assert!((angle / dt - speed).abs() < 1e-6);
        }
        assert!(speeds[1] > speeds[0] && speeds[3] > speeds[2]);
        assert_eq!(wheel_rates(0., [-WHEEL_RADIUS, 0.], 0.), [-1.; 4]);
    }

    #[test]
    fn stationary_cars_keep_sparse_slots_and_input_order() {
        let mut cars = [Vehicle::default(), Vehicle::default()];
        cars[0].place(-5.0, 2.0, 0.7);
        cars[1].place(4.0, -3.0, -1.1);
        let slots = [24, 2];
        let mut sink = MotionSink::new(&slots, &cars).unwrap();
        assert!(sink.latest().is_empty());
        for tick in 1..=2 {
            let samples = sink.record(tick, &cars).unwrap();
            assert_eq!(samples.len(), cars.len());
            for (i, sample) in samples.iter().enumerate() {
                let s = cars[i].state();
                assert_eq!((sample.slot, sample.tick), (slots[i], tick));
                assert_eq!(sample.center, [s.x_m, s.y_m]);
                assert_eq!(sample.yaw_rad, s.yaw_rad);
                assert_eq!(sample.speed_mps, 0.0);
                assert_eq!(sample.wheel_rad, [0.0; 4]);
            }
        }
    }

    #[test]
    fn launch_and_braking_follow_distance_through_the_last_moving_step() {
        let mut cars = [Vehicle::default()];
        let mut sink = MotionSink::new(&[1], &cars).unwrap();
        let mut speed = 0.0;
        let hz = u64::from(HZ);
        for tick in 1..=2 * hz {
            let (throttle, brake) = if tick <= hz { (1.0, 0.0) } else { (0.0, 1.0) };
            cars[0].step(Controls {
                throttle,
                brake,
                steer: 0.0,
            });
            let sample = sink.record(tick, &cars).unwrap()[0];
            let s = cars[0].state();
            assert_eq!(sample.speed_mps, s.speed_mps);
            assert_eq!(sample.center, [s.x_m, 0.0]);
            assert_eq!(sample.yaw_rad, 0.0);
            for angle in sample.wheel_rad {
                assert!((angle * WHEEL_RADIUS - s.x_m).abs() < 1e-10);
            }
            if tick <= hz {
                assert!(sample.speed_mps > speed);
            } else {
                assert!(sample.speed_mps <= speed);
            }
            speed = sample.speed_mps;
        }
        assert_eq!(speed, 0.0);
        assert!(sink.latest()[0].wheel_rad[0] > std::f64::consts::TAU);
    }

    #[test]
    fn straight_wheels_roll_along_the_mean_heading_in_both_turns() {
        let radius = 10.0;
        let speed = 12.0;
        for side in [1.0, -1.0] {
            let mut cars = [Vehicle::rolling(speed, 1).unwrap()];
            let mut sink = MotionSink::new(&[4], &cars).unwrap();
            let yaw = side * speed / radius / f64::from(HZ);
            cars[0].place(
                radius * yaw.abs().sin(),
                side * radius * (1.0 - yaw.cos()),
                yaw,
            );
            let sample = sink.record(1, &cars).unwrap()[0];
            assert_eq!(sample.yaw_rad, yaw);
            assert_eq!(sample.speed_mps, speed);
            let left = radius - side * HALF_TRACK;
            let right = radius + side * HALF_TRACK;
            let radii = [left, right, left, right];
            for (angle, r) in sample.wheel_rad.into_iter().zip(radii) {
                let chord = 2.0 * r * (yaw.abs() * 0.5).sin();
                assert!((angle * WHEEL_RADIUS - chord).abs() < 1e-12);
            }
        }
    }

    #[test]
    fn reject_bad_assignments_and_initial_poses() {
        let mut cars = [Vehicle::default(), Vehicle::default()];
        assert!(MotionSink::new(&[], &[]).is_err());
        assert!(MotionSink::new(&[1], &cars).is_err());
        for slots in [[0, 1], [2, 25], [3, 3]] {
            assert!(MotionSink::new(&slots, &cars).is_err());
        }
        cars[1].place(0.0, 0.0, f64::INFINITY);
        assert!(MotionSink::new(&[1, 2], &cars).is_err());
    }

    #[test]
    fn a_reused_slot_starts_at_zero_while_the_other_car_keeps_rolling() {
        let mut cars = [Vehicle::default(), Vehicle::default()];
        let mut sink = MotionSink::new(&[24, 3], &cars).unwrap();
        cars[0].place(0.1, 0.0, 0.0);
        cars[1].place(0.2, 0.0, 0.0);
        let first = sink.record(1, &cars).unwrap().to_vec();
        for slot in [0, 25, 3] {
            assert!(sink.append(slot, &cars[0]).is_err());
        }
        cars[0].place(f64::NAN, 0.0, 0.0);
        assert!(sink.append(5, &cars[0]).is_err());
        assert_eq!(sink.current(), first);

        sink.remove(0);
        cars[0].place(20.0, 0.0, 0.0);
        sink.append(24, &cars[0]).unwrap();
        assert_eq!(sink.current()[0], first[1]);
        assert_eq!(sink.current()[1].tick, 1);
        assert_eq!(sink.current()[1].wheel_rad, [0.0; 4]);

        cars.swap(0, 1);
        cars[0].place(0.4, 0.0, 0.0);
        let second = sink.record(2, &cars).unwrap();
        assert_eq!(second[0].slot, 3);
        assert_eq!(second[0].wheel_rad, first[1].wheel_rad.map(|a| 2.0 * a));
        assert_eq!(second[1].slot, 24);
        assert_eq!(second[1].wheel_rad, [0.0; 4]);
    }

    #[test]
    fn empty_steps_keep_the_session_tick() {
        let mut sink = MotionSink::empty();
        assert!(sink.latest().is_empty());
        assert!(sink.record(1, &[]).unwrap().is_empty());
        let car = Vehicle::default();
        sink.append(1, &car).unwrap();
        assert_eq!(sink.current()[0].tick, 1);
        sink.record(2, std::slice::from_ref(&car)).unwrap();
        sink.remove(0);
        assert!(sink.latest().is_empty());
        assert!(sink.record(4, &[]).is_err());
        assert!(sink.record(3, &[]).unwrap().is_empty());
        sink.append(1, &car).unwrap();
        assert_eq!(sink.current()[0].tick, 3);
        sink.record(4, &[car]).unwrap();
    }

    #[test]
    fn failed_ticks_leave_the_previous_pose_and_rotation_for_a_retry() {
        let mut cars = [Vehicle::default(), Vehicle::default()];
        let mut sink = MotionSink::new(&[7, 3], &cars).unwrap();
        assert!(sink.record(0, &cars).is_err());
        assert!(sink.record(2, &cars).is_err());
        assert!(sink.latest().is_empty());
        cars[0].place(0.02, 0.0, 0.0);
        let first = sink.record(1, &cars).unwrap().to_vec();
        assert!(sink.record(1, &cars).is_err());
        assert!(sink.record(3, &cars).is_err());
        assert!(sink.record(2, &cars[..1]).is_err());
        cars[0].place(0.03, 0.01, 0.1);
        for bad in [f64::NAN, f64::MAX] {
            cars[1].place(0.0, bad, 0.0);
            assert!(sink.record(2, &cars).is_err());
            assert_eq!(sink.latest(), first);
        }
        // Reverse by the same distance as the first step.
        let second = sink
            .record(2, &[Vehicle::default(), Vehicle::default()])
            .unwrap();
        assert_eq!(second[0].wheel_rad, [0.0; 4]);
        assert_eq!(second[1].wheel_rad, [0.0; 4]);
    }
}
