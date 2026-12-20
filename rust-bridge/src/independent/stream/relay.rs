//! Read complete server motion messages from the local controller.
//! The receiver's clock and coordinate system must match the field.
use super::{Active, LocalCar, Named, Observation, Traffic, HZ};
use crate::independent::traffic::MAX_OBSERVED;
use serde::Deserialize;
use std::f64::consts::FRAC_PI_2;

const SIZE: usize = 63;

pub(super) fn rows(packet: &[u8]) -> Result<&[[u8; SIZE]], String> {
    let body = match packet {
        [0x1e, body @ ..] if body.len() == SIZE => body,
        [0x39, count @ 1..=8, body @ ..] if body.len() == usize::from(*count) * SIZE => body,
        _ => return Err("Supply a complete server motion message.".into()),
    };
    Ok(body.as_chunks::<SIZE>().0)
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Relay {
    tick: u64,
    observed: Vec<Named<LocalCar>>,
    packets: Vec<Vec<u8>>,
}

impl Relay {
    pub(super) fn contains(&self, id: u16) -> bool {
        self.observed.iter().any(|Named(car)| car.car_id == id)
    }

    pub(super) fn decode(self, active: &Active<'_>, ticks: u32) -> Result<Traffic, String> {
        let n = self.observed.len();
        if !(1..=MAX_OBSERVED).contains(&n) || !(1..=n).contains(&self.packets.len()) {
            return Err("Supply motion for 1 to 24 observed cars.".into());
        }
        if let Active::Race(worker) = active {
            if let Some(server) = &worker.server {
                if server.local.iter().any(|car| self.contains(car.car_id)) {
                    return Err("Remove local car IDs from the relay.".into());
                }
            }
        }
        let now = active.session().stamp_ms(self.tick);
        let mut cars = vec![None; n];
        for packet in &self.packets {
            for row in rows(packet)? {
                let id = u16::from_le_bytes([row[0], row[1]]);
                let slot = self
                    .observed
                    .iter()
                    .position(|Named(car)| car.car_id == id)
                    .ok_or("Unknown car ID in the relay.")?;
                if cars[slot].is_some() {
                    return Err("Supply only one report for each car ID.".into());
                }
                cars[slot] = Some(observe(row, self.observed[slot].0.number, now, ticks)?);
            }
        }
        // Preserve roster order. A duplicate ID in the roster cannot fill
        // both slots. A missing report must never clear a previous obstacle.
        let cars = cars
            .into_iter()
            .collect::<Option<Vec<_>>>()
            .ok_or("Supply a report for each different car in the relay.")?;
        Ok(Traffic {
            tick: self.tick,
            cars,
        })
    }
}

pub(super) fn observe(
    row: &[u8; SIZE],
    number: u16,
    now: f64,
    ticks: u32,
) -> Result<Observation, String> {
    let stamp = u32::from_le_bytes(row[3..7].try_into().unwrap());
    // Keep the half millisecond at odd ticks. Include the requested batch
    // in the same 100 ms projection limit as a direct observation.
    let age_ms = f64::from((now as u32).wrapping_sub(stamp)) + now.fract();
    if age_ms + f64::from(ticks) * 1000. / f64::from(HZ) > 100. {
        return Err("Check the relay time and the number of steps.".into());
    }
    let value = |i: usize| f64::from(f32::from_le_bytes(row[i..i + 4].try_into().unwrap()));
    let vx_mps = value(33);
    let vz_mps = value(41);
    let dt = age_ms / 1000.;
    // A relay heading of zero points along +Z. The field measures yaw
    // from +X towards +Z. Keep the direction of a stopped car.
    Ok(Observation {
        number,
        x_m: value(9) + dt * vx_mps,
        z_m: value(17) + dt * vz_mps,
        yaw_rad: value(21) + FRAC_PI_2,
        vx_mps,
        vz_mps,
        yaw_rate_rps: 0.,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn project_position_on_the_receiver_clock_without_turning_the_car() {
        let mut row = [0; SIZE];
        row[3..7].copy_from_slice(&(u32::MAX - 9).to_le_bytes());
        for (offset, value) in [(9, 10_f32), (17, -20.), (21, -0.25), (33, 12.), (41, -30.)] {
            row[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
        }
        let car = observe(&row, 17, 15., 30).unwrap();
        assert_eq!(car.number, 17);
        assert_eq!((car.x_m, car.z_m), (10.3, -20.75));
        assert_eq!((car.vx_mps, car.vz_mps), (12., -30.));
        assert_eq!(car.yaw_rad, FRAC_PI_2 - 0.25);
        assert_eq!(car.yaw_rate_rps, 0.);
    }
}
