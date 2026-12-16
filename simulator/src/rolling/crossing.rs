//! Keep a rear row from braking a driver into the path of a car
//! that is crossing behind it. All distances refer to vehicle centres.
use super::{Body, RollingField, OFFSET_M, ROW_M};
use crate::driver::{LANE_SPEED, STOP_GAP_M};
use crate::field::MAX_CARS;

pub(super) struct FrontRows {
    last_row_m: f64,
    request: f64,
    correction: f64,
}

impl FrontRows {
    // Keep the speed limits and the relative spacing of the front rows.
    // Only the demand to wait for a row behind the crossing can change.
    pub fn limit(&mut self, row_m: f64, cap: f64, correction: f64) {
        if row_m <= self.last_row_m {
            self.request = self.request.min(cap);
            self.correction = self.correction.min(correction);
        }
    }

    pub fn target(&self, row_m: f64, correction: f64, approach: f64) -> f64 {
        if row_m > self.last_row_m {
            return 0.;
        }
        self.request.min(approach) - (correction - self.correction)
    }
}

impl RollingField {
    pub(super) fn crossing_rows(
        &self,
        traffic: &[Body],
        steer_out: &mut [bool; MAX_CARS],
    ) -> Option<FrontRows> {
        let plan = self.schedule.as_ref()?;
        if traffic.is_empty() || self.positions.len() < 2 {
            return None;
        }
        let last = self.positions.iter().map(|p| p.row_m).fold(0., f64::max);
        let mut front: Option<FrontRows> = None;
        for (i, pos) in self.positions.iter().enumerate() {
            let Some(report) = plan.partner_report(self.samples()[i].slot) else {
                continue;
            };
            let car = &self.field.cars()[i];
            let speed = car.state().speed_mps;
            let body = car.body();
            let other = traffic[report.index];
            let lane = &self.lanes[pos.lane];
            let (sin, cos) = lane.line.heading(lane.distance(pos.s)).sin_cos();
            let dx = body.center[0] - other.center[0];
            let dy = body.center[1] - other.center[1];
            let side = if pos.lane == 0 { -1. } else { 1. };
            let lead = dx * cos + dy * sin;
            let lateral = side * (dx * sin - dy * cos);
            let forward = other.velocity[0] * cos + other.velocity[1] * sin;
            let closing = side * (other.velocity[0] * sin - other.velocity[1] * cos);
            if forward <= 5. || lateral.abs() >= 2. * OFFSET_M {
                continue;
            }

            // Even in the last row the tail can touch a car that turns
            // across the lane. Lane::clearance checks the outside space.
            steer_out[i] = (1.0..STOP_GAP_M).contains(&lead)
                && (0.5..2. * OFFSET_M - 0.1).contains(&lateral)
                && closing > 0.5
                && forward + 5. < speed
                && speed > LANE_SPEED;

            if pos.row_m >= last || front.as_ref().is_some_and(|f| pos.row_m <= f.last_row_m) {
                continue;
            }
            // If the other car will fall a full stop gap behind within
            // one second, do not wait for the rear driver to catch up.
            let clear = lead > 0.
                && (lead + (speed - forward) > STOP_GAP_M
                    || lead > body.half_length + other.half_length)
                && (closing > 0.3 || lateral.abs() < body.half_width + other.half_width + 0.5)
                && lateral.abs() < 2. * OFFSET_M - 0.1;

            // The car directly behind the other driver can brake before
            // the gap opens. Allow for a sudden stop or for a car that
            // falls behind with little sideways movement.
            let early = lead < 3.
                && speed > LANE_SPEED
                && forward < speed - 0.6
                && ((report.hard_braking && closing > 0. && lead > -0.25)
                    || (lead > 0.25
                        // Overlap the 0.3 m/s test above. The turn of
                        // the road can raise the measured closing speed
                        // before the longitudinal gap reaches 6 m.
                        && closing.abs() < 0.5
                        && other.yaw_rate.abs() < 0.08
                        && forward < LANE_SPEED))
                && self
                    .positions
                    .iter()
                    .any(|p| p.row_m == pos.row_m + ROW_M && p.lane != pos.lane);

            // Let normal row correction resume as the gap opens. Request
            // only the speed needed for a stop gap 0.2 seconds from now.
            let request = forward + (STOP_GAP_M - lead) / 0.2;
            if (clear || early) && request > 0. {
                front = Some(FrontRows {
                    last_row_m: pos.row_m,
                    request,
                    correction: f64::INFINITY,
                });
            }
        }
        front
    }
}
