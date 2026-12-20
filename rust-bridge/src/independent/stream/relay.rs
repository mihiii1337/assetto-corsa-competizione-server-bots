//! Read complete server motion messages from the local controller.
//! The receiver's clock and coordinate system must match the field.
use super::{Active, LocalCar, Named, Observation, Traffic, HZ};
use crate::independent::traffic::{RelaySample, MAX_OBSERVED};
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

    pub(super) fn decode(
        self,
        active: &Active<'_>,
        ticks: u32,
    ) -> Result<(Traffic, Vec<RelaySample>), String> {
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
        let traffic = Traffic {
            tick: self.tick,
            cars: cars.iter().map(|s| s.projected()).collect(),
        };
        Ok((traffic, cars))
    }
}

pub(super) fn observe(
    row: &[u8; SIZE],
    number: u16,
    now: f64,
    ticks: u32,
) -> Result<RelaySample, String> {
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
    Ok(RelaySample {
        id: u16::from_le_bytes([row[0], row[1]]),
        stamp_ms: stamp,
        age_s: dt,
        pose: Observation {
            number,
            x_m: value(9),
            z_m: value(17),
            yaw_rad: value(21) + FRAC_PI_2,
            vx_mps,
            vz_mps,
            yaw_rate_rps: 0.,
        },
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    use crate::independent::traffic::EntryHistory;

    fn turn(id: u16, stamp: u32, time: f64, rate: f64) -> RelaySample {
        let mut row = [0; SIZE];
        row[..2].copy_from_slice(&id.to_le_bytes());
        row[3..7].copy_from_slice(&stamp.to_le_bytes());
        let angle = rate * time;
        let (sin, cos) = angle.sin_cos();
        for (offset, value) in [
            (9, 15. * sin / rate),
            (17, 15. * (1. - cos) / rate),
            (21, angle - FRAC_PI_2),
            (33, 15. * cos),
            (41, 15. * sin),
        ] {
            row[offset..offset + 4].copy_from_slice(&(value as f32).to_le_bytes());
        }
        observe(&row, id + 1, f64::from(stamp), 12).unwrap()
    }

    #[test]
    fn use_each_turn_once_across_clock_wrap_and_report_order_changes() {
        let mut history = EntryHistory::default();
        let a = turn(11, u32::MAX - 14, 0., 0.06);
        let b = turn(12, 50, 0., -0.06);
        let first = history.update(&[a, b]);
        assert!(first.iter().all(|t| t.rate_rps == 0.));
        assert_eq!([first[0].server_id, first[1].server_id], [11, 12]);
        let mut next = turn(11, 15, 0.03, 0.06);
        next.age_s = 0.06;
        let arrived = turn(12, 80, 0.03, -0.06);
        let rates = history.update(&[arrived, next]);
        assert!((rates[0].rate_rps + 0.06).abs() < 1e-5);
        assert!((rates[1].rate_rps - 0.06).abs() < 1e-5);
        assert_eq!(rates[1].age_s, 0.06);
        assert_eq!(next.projected().yaw_rate_rps, 0.);
        assert_eq!(history.update(&[next])[0].rate_rps, 0.);
        assert_eq!(history.update(&[a])[0].rate_rps, 0.);
        assert_eq!(history.update(&[next])[0].rate_rps, 0.);
        assert!(history.update(&[turn(11, 45, 0.06, 0.06)])[0].rate_rps > 0.);
        history.update(&[]);
        assert_eq!(history.update(&[turn(11, 75, 0.09, 0.06)])[0].rate_rps, 0.);
    }

    #[test]
    fn reject_a_changed_identity_a_slide_a_jump_and_old_samples() {
        let first = turn(1, 20, 0., 0.06);
        let second = turn(1, 50, 0.03, 0.06);
        let mut changed = second;
        changed.pose.number += 1;
        let mut slip = second;
        slip.pose.yaw_rad *= 2.;
        let mut jump = second;
        jump.pose.x_m += 0.1;
        for car in [
            changed,
            RelaySample { id: 2, ..second },
            slip,
            jump,
            RelaySample {
                age_s: 0.071,
                ..second
            },
            turn(1, 121, 0.101, 0.06),
        ] {
            let mut history = EntryHistory::default();
            history.update(&[first]);
            assert_eq!(history.update(&[car])[0].rate_rps, 0.);
        }
    }

    #[test]
    fn project_position_on_the_receiver_clock_without_turning_the_car() {
        let mut row = [0; SIZE];
        row[3..7].copy_from_slice(&(u32::MAX - 9).to_le_bytes());
        for (offset, value) in [(9, 10_f32), (17, -20.), (21, -0.25), (33, 12.), (41, -30.)] {
            row[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
        }
        let car = observe(&row, 17, 15., 30).unwrap().projected();
        assert_eq!(car.number, 17);
        assert_eq!((car.x_m, car.z_m), (10.3, -20.75));
        assert_eq!((car.vx_mps, car.vz_mps), (12., -30.));
        assert_eq!(car.yaw_rad, FRAC_PI_2 - 0.25);
        assert_eq!(car.yaw_rate_rps, 0.);
    }
}
