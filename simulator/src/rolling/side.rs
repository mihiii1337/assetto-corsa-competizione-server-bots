//! Allow space for the tail of a fast car before it turns away.
//! This correction changes only the steering target on a straight.

use super::{Body, RollingField, STOP_GAP_M, TARGET_KMH};
use crate::driver::{CROSSING_TIME_S, PARALLEL_CLEARANCE_M};

const ROOM_M: f64 = 0.06;
const STEER_S: f64 = 0.30;
const PREVIEW_S: f64 = 0.5;
const PARALLEL: f64 = 1e-6;

struct Approach {
    gap: f64,
    inside: f64,
    gain: f64,
    closing: f64,
    width: f64,
}

impl Approach {
    // Other traffic must stay clear during the steering input.
    // On the inside, also allow for rotation of the body.
    fn clear(&self, other: &Body) -> bool {
        let end = self.gap + PREVIEW_S * self.gain;
        if self.gap.min(end) >= STOP_GAP_M || self.gap.max(end) <= -STOP_GAP_M {
            return true;
        }
        let swing = other.half_length.hypot(other.half_width) * other.yaw_rate.abs() * PREVIEW_S;
        let side = self.inside - PREVIEW_S * self.closing.max(0.);
        side > self.width + 0.30 + swing
    }

    // Do not move into a gap beside a reported car. A car behind us
    // must already be in our lane. It must stay behind the stop gap.
    fn in_line(&self) -> bool {
        self.gap >= STOP_GAP_M
            || (self.gap < -STOP_GAP_M && self.inside.abs() < self.width - PARALLEL_CLEARANCE_M)
    }
}

impl RollingField {
    pub(super) fn side_room(
        &self,
        i: usize,
        traffic: &[Body],
        numbers: &[u16],
    ) -> Option<(u16, f64)> {
        let pos = &self.positions[i];
        let car = &self.field.cars()[i];
        let speed = car.state().speed_mps;
        if speed < 5. || traffic.len() != numbers.len() {
            return None;
        }

        // Measure from the lane centre. Using the car position here
        // would reduce the correction as soon as the driver moves.
        let lane = &self.lanes[pos.lane];
        let progress = lane.distance(pos.s);
        let heading = lane.line.heading(progress);
        let (sin, cos) = heading.sin_cos();
        let [x, y] = lane.line.point(progress);
        let side = if pos.lane == 0 { -1. } else { 1. };
        let width = car.body().half_width;
        let relative = |other: &Body| {
            let dx = other.center[0] - x;
            let dy = other.center[1] - y;
            Approach {
                gap: dx * cos + dy * sin,
                inside: side * (dy * cos - dx * sin),
                gain: other.velocity[0] * cos + other.velocity[1] * sin - speed,
                closing: side * (other.velocity[0] * sin - other.velocity[1] * cos),
                width: width + other.half_width,
            }
        };
        let mut pass = None;
        for (other, &number) in traffic.iter().zip(numbers) {
            let a = relative(other);
            let margin = -a.inside - a.width;
            if !(0.0..ROOM_M).contains(&margin)
                || a.gain <= 2.
                || a.gain + speed <= TARGET_KMH / 3.6 + 2.
                || a.gap >= STOP_GAP_M
                || a.gap + a.gain * CROSSING_TIME_S <= -STOP_GAP_M
                || a.closing.abs() >= PARALLEL
                || other.yaw_rate != 0.
                || (other.yaw - heading).sin().abs() >= PARALLEL
                || (other.yaw - heading).cos() <= 0.
            {
                if !a.in_line() || !a.clear(other) {
                    return None;
                }
                continue;
            }
            // The first steering input moves our own tail out. Do not
            // start when the other car can reach us during this input.
            if pass.is_some()
                || (a.gap + STEER_S * a.gain >= -STOP_GAP_M && pos.side_pass != Some(number))
            {
                return None;
            }
            pass = Some((number, side * (ROOM_M - margin)));
        }
        let pass = pass?;
        if !lane.straight_for(progress, sin, cos, 2. * speed) {
            return None;
        }
        self.field
            .cars()
            .iter()
            .enumerate()
            .all(|(j, other)| {
                if i == j {
                    return true;
                }
                let body = other.body();
                relative(&body).clear(&body)
            })
            .then_some(pass)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rolling::{Phase, Road};

    #[test]
    fn start_only_with_clear_space_and_continue_only_for_the_same_car() {
        let line = [[0., 0.], [500., 0.]];
        let road = Road::new(&line, 6.).unwrap();
        for (slot, side) in [(1, -1.), (2, 1.)] {
            let mut field = RollingField::new(&[slot], &line, 120., &road).unwrap();
            for _ in 0..3 * crate::dynamics::HZ {
                field.step(Phase::Formation).unwrap();
            }
            let car = field.field.cars()[0].body();
            let at = |gap: f64, offset: f64| Body {
                center: [car.center[0] + gap, car.center[1] + side * offset],
                velocity: [27., 0.],
                ..car
            };
            let far = at(-10. - 0.5 * (27. - car.velocity[0]), -2.02);
            let near = at(-6.1, -2.02);
            let beside = at(1., -2.02);
            let inside = at(0., 2.1);
            let front = at(12., 1.);
            let check = |f: &RollingField, b: Body, n: u16| f.side_room(0, &[b], &[n]);
            let (number, target) = check(&field, far, 20).unwrap();
            assert_eq!(number, 20);
            assert!((target - side * 0.04).abs() < 1e-9);
            assert!(check(&field, near, 20).is_none());
            assert!(check(&field, beside, 20).is_none());
            field.positions[0].side_pass = Some(20);
            assert!(check(&field, near, 20).is_some());
            assert!(check(&field, beside, 21).is_none());
            assert!(field.side_room(0, &[beside, inside], &[20, 30]).is_none());
            assert!(field.side_room(0, &[beside, far], &[20, 21]).is_none());
            assert!(field.side_room(0, &[front, beside], &[30, 20]).is_some());
            assert!(check(&field, at(6.1, -2.02), 20).is_none());
            assert!(check(&field, at(1., -2.09), 20).is_none());
            assert!(check(
                &field,
                Body {
                    yaw_rate: 0.2,
                    ..beside
                },
                20
            )
            .is_none());
            assert!(check(
                &field,
                Body {
                    velocity: [27., 0.5],
                    ..beside
                },
                20
            )
            .is_none());
            field.step(Phase::Formation).unwrap();
            assert_eq!(field.positions[0].side_pass, None);
        }
    }
}
