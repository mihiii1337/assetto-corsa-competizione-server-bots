//! Keep each local group behind its assigned predecessor when two
//! controllers use different lines for the same staggered grid.
use super::{Body, Lane, TrafficStep, STOP_GAP_M};
use crate::{
    dynamics::{State, HZ},
    guidance::project_near,
};

const HOLD_STEPS: u32 = 3 * HZ;
const STALL_STEPS: u32 = 15 * HZ;
const RESPONSE_S: f64 = 1.2;

pub(super) struct Group {
    pub(super) lead: Lead,
    pub(super) members: Vec<usize>,
}

pub(super) struct Lead {
    id: u16,
    pub(super) front: usize,
    remaining: u32,
    cap: f64,
    speed: f64,
    stopped: u32,
}

impl Lead {
    pub(super) fn new(id: u16, front: usize) -> Self {
        Self {
            id,
            front,
            remaining: 0,
            cap: f64::INFINITY,
            speed: f64::INFINITY,
            stopped: 0,
        }
    }

    pub(super) fn limit(
        &mut self,
        lane: &Lane,
        station: f64,
        traffic: &[Body],
        step: TrafficStep<'_>,
    ) -> f64 {
        // Reuse the limit between reports. A projected position is not
        // a new observation. Never extend the timer on a missing report.
        if self.remaining > 0 {
            self.remaining -= 1;
            // Do not continue to close a gap on an old position.
            // After 100 ms, also limit the pace to the observed speed.
            if self.remaining <= HOLD_STEPS - HZ / 10 {
                self.cap = self.cap.min(self.speed);
            }
        } else {
            self.cap = f64::INFINITY;
            self.stopped = 0;
        }
        if self.stopped > 0 {
            self.stopped = self.stopped.saturating_add(1);
        }
        let TrafficStep::Relay(_, reports) = step else {
            return self.cap;
        };
        let mut matches = reports
            .iter()
            .enumerate()
            .filter(|(_, r)| r.server_id == self.id);
        let Some((i, _)) = matches.next() else {
            return self.cap;
        };
        if matches.next().is_some() {
            return self.cap;
        }
        let car = &traffic[i];
        let state = State {
            x_m: car.center[0],
            y_m: car.center[1],
            ..State::default()
        };
        // Use the local lane for both positions. Allow for a different
        // path through the bend and for the offset of the adjacent box.
        let (at, error) = project_near(&lane.path, state, station, 40.);
        let gap = at - station;
        let heading = lane.line.heading(lane.distance(at));
        if error > 12. || !(-10.0..35.).contains(&gap) || (heading - car.yaw).cos() < 0.75 {
            return self.cap;
        }
        let (sin, cos) = heading.sin_cos();
        let speed = car.velocity[0] * cos + car.velocity[1] * sin;
        if speed > 0.2 {
            self.stopped = 0;
        } else {
            self.stopped = self.stopped.max(1);
        }
        self.remaining = HOLD_STEPS;
        self.speed = speed.max(0.);
        // Allow the column to move past a stalled car. The normal
        // collision checks still apply to all cars on every step.
        self.cap = if self.stopped >= STALL_STEPS {
            self.speed = f64::INFINITY;
            f64::INFINITY
        } else {
            (speed + (gap - STOP_GAP_M) / RESPONSE_S).max(0.)
        };
        self.cap
    }
}
