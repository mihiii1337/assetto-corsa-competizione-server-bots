//! Copy a consistent display frame after a complete physics and timing step.
use super::{station, Layout, Race, LAP_M, LINE_M};
use std::cmp::Ordering;

/// One 400 Hz field sample. The cars are in race order, independent
/// of their original order in the vehicle array.
#[derive(Clone, Debug, PartialEq)]
pub struct Frame {
    pub tick: u64,
    pub green_tick: Option<u64>,
    /// The tick on which slot 23 passed slot 21 in the oval test.
    pub pass_tick: Option<u64>,
    /// The tick on which slot 23 returned to its original lane in the oval test.
    pub return_tick: Option<u64>,
    pub finished: bool,
    pub cars: [Car; 24],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Car {
    pub slot: u8,
    /// Position in metres on the same axes as the circuit outline.
    pub center: [f64; 2],
    pub yaw_rad: f64,
    pub speed_mps: f64,
    /// Estimated road height above the green signal in metres.
    pub elevation_m: f64,
    /// Rise per horizontal metre. Positive is uphill.
    pub grade: f64,
    pub gear: u8,
    pub rpm: f64,
    pub throttle: f64,
    pub brake: f64,
    /// Normalized steering. Positive is left.
    pub steer: f64,
    /// True after this car crosses the timing line for the first time after green.
    pub timing_started: bool,
    /// Elapsed time of each complete race lap, excluding formation.
    pub laps_ms: [Option<u64>; 2],
    /// Elapsed time from the green signal to this car's second finish.
    pub finish_ms: Option<u64>,
}

impl Race<'_> {
    pub(super) fn frame(&self) -> Frame {
        let green_tick = self.green.as_ref().map(|(tick, _)| *tick);
        let mut entries: [(Car, f64); 24] = std::array::from_fn(|i| {
            let motion = self.field.samples()[i];
            let command = self.field.commands()[i];
            let state = self.field.state(i);
            let slot = motion.slot;
            let laps = self
                .green
                .as_ref()
                .map_or([None; 2], |(_, score)| score.laps(slot));
            let mut car = Car {
                slot,
                elevation_m: 0.,
                grade: 0.,
                center: motion.center,
                yaw_rad: motion.yaw_rad,
                speed_mps: motion.speed_mps,
                gear: state.gear,
                rpm: state.rpm,
                throttle: command.throttle,
                brake: command.brake,
                steer: command.steer,
                timing_started: self.race_starts[usize::from(slot - 1)].is_some(),
                laps_ms: laps.map(|lap| lap.map(|l| l.elapsed_ms())),
                finish_ms: laps[1]
                    .zip(green_tick)
                    .map(|(lap, green)| lap.finish_ms - super::time_ms(green)),
            };
            let distance = match self.layout {
                Layout::Oval => self.progress(&car),
                // The assigned lane extends past the last lap. Its station
                // already includes the distance of each previous lap.
                Layout::Closed(course) => {
                    let s = self.field.station(i);
                    (car.elevation_m, car.grade) = course.profile_at(s - course.pole_m);
                    s
                }
            };
            (car, distance)
        });
        // The leaders keep moving while others finish. Their finish
        // times determine their final positions from that point on.
        entries.sort_unstable_by(|(a, da), (b, db)| {
            match (a.finish_ms, b.finish_ms) {
                (Some(first), Some(second)) => first.cmp(&second),
                (Some(_), None) => Ordering::Less,
                (None, Some(_)) => Ordering::Greater,
                (None, None) => db.total_cmp(da),
            }
            .then(a.slot.cmp(&b.slot))
        });
        Frame {
            tick: self.field.samples()[0].tick,
            green_tick,
            pass_tick: self.check.pass_tick,
            return_tick: self.check.return_tick,
            finished: self.last_finish.is_some(),
            cars: entries.map(|(car, _)| car),
        }
    }

    fn progress(&self, car: &Car) -> f64 {
        let [x, y] = car.center;
        let s = station(x, y, 1.).0;
        if self.green.is_none() {
            // During formation the entire grid is within half a lap of pole.
            return (s - self.distance + LAP_M * 0.5).rem_euclid(LAP_M) - LAP_M * 0.5;
        }
        let to_line = (s - LINE_M).rem_euclid(LAP_M);
        if !car.timing_started {
            // The timing line is still ahead of this car after green.
            return to_line - LAP_M;
        }
        to_line + car.laps_ms.iter().flatten().count() as f64 * LAP_M
    }
}
