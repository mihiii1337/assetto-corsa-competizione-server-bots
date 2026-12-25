//! An observed car has its own controller. Resolve the local share of the
//! impact against a copy. Do not change the report or send a force to the peer.
use super::{overlap_possible, Body, RoadSamples, MAX_CARS};
use crate::{
    contact::Constraint,
    dynamics::{Vehicle, HZ},
};

#[cfg(test)]
mod tests;

/// Data for the same observation as the planar body.
#[derive(Clone, Copy, Debug, Default)]
pub struct RemoteReport {
    pub id: u16,
    pub stamp_ms: u32,
    pub age_s: f64,
    /// Height relative to the green signal of this circuit.
    pub height_m: f64,
}

#[derive(Default)]
pub(super) struct Contacts {
    tracks: Vec<Track>,
}

struct Track {
    number: u16,
    report: RemoteReport,
    center: [f64; 2],
    confirmed: bool,
    steps: u32,
    // One bit per local car. Each report can cause one impact per pair.
    hit: u32,
}

impl Track {
    fn update(&mut self, report: RemoteReport, center: [f64; 2]) -> bool {
        let dt = report.stamp_ms.wrapping_sub(self.report.stamp_ms);
        if dt > i32::MAX as u32 {
            self.confirmed = false;
            return false;
        }
        self.steps = self.steps.saturating_add(1);
        // Both centres include the motion since the report. Compare consecutive
        // physics steps, not consecutive positions on the network.
        let close = (center[0] - self.center[0]).hypot(center[1] - self.center[1]) <= 1.
            && (report.height_m - self.report.height_m).abs() <= 1.;
        if dt != 0 {
            self.confirmed = dt <= 100 && close && self.steps <= HZ / 10;
            self.steps = 0;
            self.hit = 0;
        } else if !close || self.steps >= HZ / 10 {
            self.confirmed = false;
        }
        self.center = center;
        self.report = report;
        self.confirmed
    }
}

impl Contacts {
    pub(super) fn remove(&mut self, index: usize) {
        let low = (1 << index) - 1;
        for t in &mut self.tracks {
            t.hit = (t.hit & low) | ((t.hit >> 1) & !low);
        }
    }

    pub(super) fn apply(
        &mut self,
        cars: &mut [Body],
        road: &RoadSamples,
        traffic: &[Body],
        reports: &[RemoteReport],
        numbers: &[u16],
    ) -> Result<u32, String> {
        // A replacement can use the same server slot on the next report.
        self.tracks.retain(|t| {
            reports
                .iter()
                .zip(numbers)
                .any(|(r, &number)| r.id == t.report.id && number == t.number)
        });
        let mut changed = 0;
        if reports.is_empty() {
            return Ok(0);
        }
        // Fix the order before the first impulse changes a local velocity.
        let mut indices: [usize; MAX_CARS] = std::array::from_fn(|i| i);
        let order = &mut indices[..reports.len()];
        order.sort_unstable_by(|&i, &j| {
            let (a, b) = (&traffic[i], &traffic[j]);
            a.center[0]
                .total_cmp(&b.center[0])
                .then_with(|| a.center[1].total_cmp(&b.center[1]))
                .then_with(|| a.yaw.total_cmp(&b.yaw))
                .then_with(|| a.velocity[0].total_cmp(&b.velocity[0]))
                .then_with(|| a.velocity[1].total_cmp(&b.velocity[1]))
                .then_with(|| a.yaw_rate.total_cmp(&b.yaw_rate))
                .then_with(|| reports[i].id.cmp(&reports[j].id))
        });
        for &j in order.iter() {
            let (pose, report) = (traffic[j], reports[j]);
            if !(0.0..=0.1).contains(&report.age_s) || !report.height_m.is_finite() {
                self.tracks.retain(|t| t.report.id != report.id);
                continue;
            }
            let mut peer = pose;
            for (x, v) in peer.center.iter_mut().zip(peer.velocity) {
                *x += v / f64::from(HZ);
            }
            peer.yaw += peer.yaw_rate / f64::from(HZ);
            let Some(track) = self.tracks.iter_mut().find(|t| t.report.id == report.id) else {
                self.tracks.push(Track {
                    number: numbers[j],
                    report,
                    center: peer.center,
                    steps: 0,
                    confirmed: false,
                    hit: 0,
                });
                continue;
            };
            if !track.update(report, peer.center) {
                continue;
            }
            for (i, car) in cars.iter_mut().enumerate() {
                if (road.heights_m[i] + road.rise_m[i] - report.height_m).abs() > 3.
                    || !overlap_possible(car, &peer)
                {
                    continue;
                }
                let mut other = Body {
                    inv_mass: car.inv_mass,
                    inv_inertia: car.inv_inertia,
                    ..peer
                };
                let Some(mut plane) = Constraint::new(car, &other)? else {
                    continue;
                };
                // A discontinuity or a new car inside our body is not an impact.
                // Two cars at 150 m/s can close at most 0.75 m in a 2.5 ms step.
                if plane.contact.penetration > 0.75 {
                    continue;
                }
                plane.separate(car, &mut other)?;
                let bit = 1 << i;
                if track.hit & bit == 0 {
                    plane.impulse(car, &mut other)?;
                    if plane.contact.impulse > 0. {
                        track.hit |= bit;
                    }
                }
                changed |= bit;
            }
        }
        Ok(changed)
    }
}

// The clock accepts at most 120 m/s. Leave a margin for the next free
// step. Limit the total correction from the last published centre, including
// normal travel and all contacts. The next step can remove residual overlap.
pub(super) fn limit_motion(previous: &Vehicle, body: &mut Body) {
    const SPEED: f64 = 119.9;
    let origin = previous.body().center;
    let dx = body.center[0] - origin[0];
    let dy = body.center[1] - origin[1];
    let distance = dx.hypot(dy);
    let step = SPEED / f64::from(HZ);
    if distance > step {
        let k = step / distance;
        body.center = [origin[0] + k * dx, origin[1] + k * dy];
    }
    let speed = body.velocity[0].hypot(body.velocity[1]);
    if speed > SPEED {
        body.velocity = body.velocity.map(|v| v * (SPEED / speed));
    }
}
