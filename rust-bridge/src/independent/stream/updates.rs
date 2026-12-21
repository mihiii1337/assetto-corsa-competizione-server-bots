//! Encode local samples for a controller. The controller supplies the first
//! sequence byte. Keep only the last location for each active assignment.
use super::{relay::Relay, Active, ClosedCourse, MotionFrame, Named};
use crate::independent::{Entry, MotionCar};
use serde::{Deserialize, Serialize, Serializer};
use serde_json::{json, Value};
use server_bots_sim::{
    dynamics::MAX_STEER_RAD,
    motion::{loaded_wheels, steered_wheel_rates},
};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

#[derive(Deserialize)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub(super) struct Destination {
    number: u16,
    connection_id: u16,
    car_id: u16,
    sequence: u8,
}

#[derive(PartialEq)]
struct Location {
    entry: Entry,
    connection: u16,
    car: u16,
    code: u8,
}

#[derive(Default)]
pub(super) struct Locations {
    epoch: Option<u64>,
    last: Vec<Location>,
}

impl Locations {
    // A car can leave and join again between two motion requests.
    pub(super) fn retain(&mut self, active: &Active<'_>) {
        let session = active.session();
        if self.epoch != Some(session.epoch) {
            self.last.clear();
            self.epoch = Some(session.epoch);
        } else {
            self.last.retain(|l| session.entries.contains(&l.entry));
        }
    }

    // Called only after a successful advance with validated destinations.
    // The limit marker separates the pit stage from the out lap.
    pub(super) fn changes(&mut self, active: &Active<'_>, ordered: &[Destination]) -> Value {
        let mut frames = Vec::new();
        for (i, d) in ordered.iter().enumerate() {
            let entry = active.session().entries[i];
            let code = match active {
                Active::Pits(_, w) if w.field.stage(i) == "pit" => 2,
                _ => 1,
            };
            let current = Location {
                entry,
                connection: d.connection_id,
                car: d.car_id,
                code,
            };
            if self.last.contains(&current) {
                continue;
            }
            self.last.retain(|l| l.entry != entry);
            self.last.push(current);
            let [lo, hi] = d.car_id.to_le_bytes();
            frames.push(
                json!({"number":entry.number,"slot":entry.slot,"bytes":[4,0,0x32,lo,hi,code]}),
            );
        }
        Value::Array(frames)
    }
}

#[derive(Serialize)]
pub(super) struct Packet {
    tick: u64,
    pub(super) number: u16,
    #[serde(serialize_with = "array")]
    pub(super) bytes: [u8; 68],
}

fn array<S: Serializer>(bytes: &[u8; 68], output: S) -> Result<S::Ok, S::Error> {
    bytes.as_slice().serialize(output)
}

// Resolve the complete roster before the first step. A change in slot
// order cannot transfer a connection to another car.
pub(super) fn validate(
    active: &Active<'_>,
    list: Vec<Named<Destination>>,
    relay: Option<&Relay>,
) -> Result<Vec<Destination>, String> {
    let session = active.session();
    if session.sampler.is_none() {
        return Err("Set --motion to request car updates.".into());
    }
    if list.is_empty() || list.len() != session.entries.len() {
        return Err("Give one destination for each local car.".into());
    }
    let mut ordered: Vec<_> = list.into_iter().map(|Named(d)| d).collect();
    for (i, entry) in session.entries.iter().enumerate() {
        let index = ordered[i..]
            .iter()
            .position(|d| d.number == entry.number)
            .ok_or("Check the local car numbers in updates.")?;
        ordered.swap(i, i + index);
        let d = &ordered[i];
        if ordered[..i]
            .iter()
            .any(|old| old.connection_id == d.connection_id || old.car_id == d.car_id)
            || relay.is_some_and(|r| r.contains(d.car_id))
        {
            return Err("Use a different car ID and connection ID for each local car. Exclude observed cars.".into());
        }
        if let Active::Race(worker) = active {
            if let Some(server) = &worker.server {
                if !server
                    .local
                    .iter()
                    .any(|car| car.number == d.number && car.car_id == d.car_id)
                {
                    return Err("Use the local car IDs from the race command.".into());
                }
            }
        }
    }
    Ok(ordered)
}

pub(super) fn encode(
    course: &ClosedCourse,
    frames: &[MotionFrame],
    destinations: &[Destination],
) -> Vec<Packet> {
    let mut out = Vec::with_capacity(frames.len() * destinations.len());
    for (i, frame) in frames.iter().enumerate() {
        for (car, d) in frame.cars.iter().zip(destinations) {
            debug_assert_eq!(car.observation.number, d.number);
            let mut b = [0; 68];
            b[0] = 0x1e;
            b[1..3].copy_from_slice(&d.connection_id.to_le_bytes());
            b[3..5].copy_from_slice(&d.car_id.to_le_bytes());
            b[5] = d.sequence.wrapping_add(i as u8);
            b[6..10].copy_from_slice(&(frame.stamp_ms as u32).to_le_bytes());
            motion(&mut b, car, course);
            out.push(Packet {
                tick: frame.tick,
                number: d.number,
                bytes: b,
            });
        }
    }
    out
}

fn motion(b: &mut [u8; 68], c: &MotionCar, course: &ClosedCourse) {
    let o = c.observation;
    let (sin, cos) = o.yaw_rad.sin_cos();
    let along = o.vx_mps * cos + o.vz_mps * sin;
    let yaw = (o.yaw_rad - FRAC_PI_2 + PI).rem_euclid(TAU) - PI;
    // Estimate pitch and vertical speed from the road. The planar car
    // has no suspension roll or separate pit surface.
    let vectors = [
        o.x_m,
        c.y_m,
        o.z_m,
        yaw,
        c.grade.atan(),
        0.,
        o.vx_mps,
        c.grade * along,
        o.vz_mps,
    ];
    for (dst, value) in b[10..46].as_chunks_mut::<4>().0.iter_mut().zip(vectors) {
        dst.copy_from_slice(&(value as f32).to_le_bytes());
    }
    // Apply the front and rear factors to the free wheel speeds. The first wheel
    // on each axle is on the right in the simulator's coordinate system.
    let steer = c.steer.clamp(-1., 1.) * MAX_STEER_RAD;
    let rates = steered_wheel_rates(o.yaw_rad, [o.vx_mps, o.vz_mps], o.yaw_rate_rps, steer);
    let rates = loaded_wheels(rates, c.wheel_factors, c.rear_transfer);
    for (dst, i) in b[46..50].iter_mut().zip([1, 0, 3, 2]) {
        let rate = rates[i].clamp(-300., 300.);
        let code = 127. * rate.signum() * rate.abs().ln_1p() / 301_f64.ln();
        *dst = (127. + code.round()) as u8;
    }
    // Estimates from local observations. Leave slip and unknown data at zero.
    b[50] = (127. + 1159. * steer).round().clamp(0., 254.) as u8;
    b[51] = (127. + 127. * steer).clamp(0., 254.) as u8;
    b[52..54].copy_from_slice(&(c.rpm.round() as u16).to_le_bytes());
    b[54] = c.gear + 1;
    b[55] = (255. * c.throttle).round() as u8;
    b[56] = (255. * c.brake).round() as u8;
    // The station is relative to green. Encode the fraction from the
    // local finish. Rounding to f32 must not produce 1.0 before the line.
    let lap = (c.station_m - course.finish_m()) / course.length_m();
    let position = (lap.rem_euclid(1.) as f32).min(1_f32.next_down());
    b[57..61].copy_from_slice(&position.to_le_bytes());
    b[65] = 127;
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::independent::{Entry, Worker};

    #[test]
    fn report_side_motion_only_along_the_steered_wheels() {
        let course = ClosedCourse::mixed().unwrap();
        let mut worker = Worker::new(
            &course,
            vec![Entry { number: 7, slot: 1 }],
            1,
            0,
            1000,
            4000,
        )
        .unwrap();
        worker.sample_motion(1).unwrap();
        worker.advance(1, 1).unwrap();
        let mut car = worker.motion()[0].cars[0];
        car.observation.yaw_rad = 0.;
        car.observation.vx_mps = 0.;
        car.observation.vz_mps = 10.;
        car.observation.yaw_rate_rps = 0.;
        let mut b = [0; 68];
        for steer in [0., 0.5, -0.5] {
            car.steer = steer;
            motion(&mut b, &car, &course);
            let rate =
                10. * (steer * MAX_STEER_RAD).sin() / server_bots_sim::dynamics::WHEEL_RADIUS;
            let code =
                (127. + (127. * rate.signum() * rate.abs().ln_1p() / 301_f64.ln()).round()) as u8;
            assert_eq!(&b[46..50], &[code, code, 127, 127]);
        }
    }

    #[test]
    fn change_only_the_rear_codes_for_a_calibrated_turn() {
        let course = ClosedCourse::mixed().unwrap();
        let mut worker = Worker::new(
            &course,
            vec![Entry { number: 7, slot: 1 }],
            1,
            0,
            1000,
            4000,
        )
        .unwrap();
        worker.sample_motion(1).unwrap();
        worker.advance(1, 1).unwrap();
        let mut car = worker.motion()[0].cars[0];
        car.observation.yaw_rad = 0.;
        car.observation.vx_mps = 20.;
        car.observation.vz_mps = 0.;
        car.wheel_factors = [1., 1.05];
        for sign in [1., -1.] {
            car.observation.yaw_rate_rps = sign * 0.6;
            let mut old = [0; 68];
            let mut new = [0; 68];
            car.rear_transfer = 0.;
            motion(&mut old, &car, &course);
            car.rear_transfer = 1.8;
            motion(&mut new, &car, &course);
            assert_eq!(old[..48], new[..48]);
            assert_eq!(old[50..], new[50..]);
            let pair = if sign > 0. { [220, 219] } else { [219, 220] };
            assert_eq!(old[48..50], pair);
            assert_eq!(new[48..50], [pair[1], pair[0]]);
        }
    }

    #[test]
    fn keep_the_height_and_turn_direction_on_a_slope() {
        let course = ClosedCourse::mixed().unwrap();
        let mut worker = Worker::new(
            &course,
            vec![Entry { number: 7, slot: 1 }],
            1,
            0,
            1000,
            4000,
        )
        .unwrap();
        worker.sample_motion(1).unwrap();
        worker.advance(1, 1).unwrap();
        let mut car = worker.motion()[0].cars[0];
        car.observation.yaw_rad = FRAC_PI_2;
        car.observation.vx_mps = 0.;
        car.observation.vz_mps = 10.;
        car.observation.yaw_rate_rps = 1.;
        car.steer = 0.4;
        car.y_m = 245.;
        car.grade = 0.05;
        car.station_m = course.finish_m() - 1e-8;
        let mut b = [0; 68];
        motion(&mut b, &car, &course);
        let value = |i: usize| f32::from_le_bytes(b[i..i + 4].try_into().unwrap());
        assert_eq!(value(14), 245.);
        assert_eq!(value(22), 0.);
        assert!((value(26) - 0.05_f32.atan()).abs() < 1e-6);
        assert_eq!(value(38), 0.5);
        assert_eq!(value(57), 1_f32.next_down());
        assert!(b[46] > b[47] && b[48] > b[49]);
        assert!(b[50] > 127 && b[51] > 127);
        // Only the wheel codes must change when the tyre response changes.
        let original = b;
        car.wheel_factors = [0.9, 1.08];
        motion(&mut b, &car, &course);
        assert_eq!(&b[..46], &original[..46]);
        assert_eq!(&b[50..], &original[50..]);
        for i in 46..48 {
            assert!(b[i] < original[i] && b[i + 2] > original[i + 2]);
        }
        car.wheel_factors = [1.; 2];
        car.station_m = course.finish_m();
        car.observation.yaw_rate_rps = -1.;
        car.steer = -0.4;
        motion(&mut b, &car, &course);
        assert_eq!(&b[57..61], &[0; 4]);
        assert!(b[46] < b[47] && b[48] < b[49]);
        assert!(b[50] < 127 && b[51] < 127);
    }
}
