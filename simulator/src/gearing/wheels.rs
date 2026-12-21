//! Estimate the rotation of each axle from a local drive. This is a
//! response to tyre forces. It does not set the forces or change grip.
use super::{median, Evidence, Recording, GUARD};
use crate::{dynamics::drive_load, recording::WheelChannels};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelResponse {
    braking: [f64; 2],
    drive: f64,
    rear_turn_m: Option<f64>,
}

impl WheelResponse {
    /// Fractional reduction at full braking, front and rear.
    pub fn braking(self) -> [f64; 2] {
        self.braking
    }

    /// Rear increase when drive force equals rear normal load.
    pub fn drive(self) -> f64 {
        self.drive
    }

    /// Estimate (right rear speed - left rear speed) / yaw rate
    /// during a turn under power. This is not the track width.
    pub fn rear_turn_m(self) -> Option<f64> {
        self.rear_turn_m
    }

    // Scale half the free difference between the rear wheels. Zero
    // keeps the same response on both sides. Use only forward drive.
    pub(crate) fn transfer(self, factor: f64, speed: f64, yaw: f64, throttle: f64) -> f64 {
        let Some(turn) = self.rear_turn_m else {
            return 0.;
        };
        if factor <= 1. || speed <= 12. || throttle <= 0.4 {
            return 0.;
        }
        let weight = ((throttle - 0.4) / 0.4).min(1.)
            * ((speed - 12.) / 8.).min(1.)
            * ((yaw.abs() * speed - 2.) / 3.).clamp(0., 1.);
        weight * (factor - turn / crate::motion::TRACK_WIDTH)
    }

    pub(crate) fn factors(self, coupled: f64, front: f64, rear: f64) -> [f64; 2] {
        let brake = |load: f64| (-load / 1.38).clamp(0., 1.);
        [
            1. - coupled * self.braking[0] * brake(front),
            1. + coupled * (self.drive * rear.max(0.)).min(0.10)
                - coupled * self.braking[1] * brake(rear),
        ]
    }
}

// A gear sample spans three speed samples and ten samples per wheel.
// For each group of nine speed samples use only the 27 wheel samples
// inside its endpoints. Do not extrapolate into the next group.
fn relative_speed(channel: &[[u8; 4]], start: usize, speed: &[f64]) -> Option<f64> {
    let mut values = [0.; 27];
    for (i, x) in values.iter_mut().enumerate() {
        let j = i * 3 / 10;
        let t = (i * 3 % 10) as f64 / 10.;
        let v = speed[j] + (speed[j + 1] - speed[j]) * t;
        *x = f64::from(f32::from_le_bytes(*channel.get(start + i)?)) / v - 1.;
        if !(-0.35..=0.35).contains(x) {
            return None;
        }
    }
    Some(median(&mut values))
}

// Take the difference at the same time on both sides. A shift in
// the time base during acceleration would look like a change of slip.
fn difference(left: &[[u8; 4]], right: &[[u8; 4]], start: usize, speed: f64) -> Option<f64> {
    let mut values = [0.; 27];
    for (i, x) in values.iter_mut().enumerate() {
        let l = f64::from(f32::from_le_bytes(*left.get(start + i)?));
        let r = f64::from(f32::from_le_bytes(*right.get(start + i)?));
        let range = 0.85 * speed..=1.25 * speed;
        if !range.contains(&l) || !range.contains(&r) {
            return None;
        }
        *x = r - l;
    }
    Some(median(&mut values))
}

#[derive(Default)]
struct Turns([Evidence; 2]);

impl Turns {
    fn observe(&mut self, run: &Recording, wheels: WheelChannels<'_>, j: usize, speed: f64) {
        let start = j * 3;
        if (start..start + 9).any(|i| run.throttle[i] < 0.8 || run.brake[i] > 0.02) {
            return;
        }
        let [a, b, c] = run.yaw_rate_rps[j..j + 3] else {
            return;
        };
        let rate = median(&mut [a, b, c]);
        if !(0.18..=1.).contains(&rate.abs())
            || rate.abs() * speed < 5.
            || a.max(b).max(c) - a.min(b).min(c) > 0.1
        {
            return;
        }
        let [fl, fr, rl, rr] = wheels;
        let Some(front) = difference(fl, fr, j * 10, speed) else {
            return;
        };
        // The front wheels must confirm the direction of the turn.
        if !(0.8..=3.5).contains(&(front / rate)) {
            return;
        }
        if let Some(rear) = difference(rl, rr, j * 10, speed) {
            self.0[usize::from(rate > 0.)]
                .0
                .push((run.gear[j], rear / rate));
        }
    }

    fn fit(&self) -> Option<f64> {
        let side = |samples: &Evidence| {
            if samples.0.iter().filter(|(_, v)| *v < 0.).count() * 4 < samples.0.len() * 3 {
                return None;
            }
            samples.fit(-2.4, -0.1, 1.5)
        };
        let [a, b] = &self.0;
        let (a, b) = (side(a)?, side(b)?);
        ((a - b).abs() <= 1.).then_some((a + b) * 0.5)
    }
}

pub(super) fn estimate(run: &Recording, wheels: WheelChannels<'_>) -> Option<WheelResponse> {
    if wheels
        .iter()
        .any(|w| w.iter().any(|&v| !f32::from_le_bytes(v).is_finite()))
    {
        return None;
    }
    let mut turns = Turns::default();
    let mut drive = Evidence::default();
    let mut front = Evidence::default();
    let mut rear = Evidence::default();
    for j in (GUARD..run.gear.len().saturating_sub(GUARD + 2)).step_by(3) {
        let gear = run.gear[j];
        let start = 3 * j;
        let end = start + 9;
        let speed = run.speed_mps.get(start..end)?;
        if !(1..=6).contains(&gear)
            || run.gear[j - GUARD..j + 3 + GUARD]
                .iter()
                .any(|&g| g != gear)
            || speed.windows(2).any(|s| (s[1] - s[0]).abs() > 0.6)
            || (start..end)
                .any(|i| !(20.0..=100.).contains(&run.speed_mps[i]) || run.clutch[i] > 0.01)
        {
            continue;
        }
        turns.observe(run, wheels, j, speed[4]);
        if run.steer_deg[start..end].iter().any(|s| s.abs() > 12.) {
            continue;
        }
        let accel = (speed[8] - speed[0]) * 7.5;
        let braking = (-25.0..=-5.).contains(&accel) && (start..end).all(|i| run.brake[i] >= 0.85);
        let driving = (0.8..=11.).contains(&accel)
            && (start..end).all(|i| run.throttle[i] >= 0.95 && run.brake[i] <= 0.02);
        if !braking && !driving {
            continue;
        }
        let [Some(fl), Some(fr), Some(rl), Some(rr)] =
            wheels.map(|w| relative_speed(w, j * 10, speed))
        else {
            continue;
        };
        if (fl - fr).abs() > 0.05 || (rl - rr).abs() > 0.05 {
            continue;
        }
        if braking {
            front.0.push((gear, -(fl + fr) * 0.5));
            rear.0.push((gear, -(rl + rr) * 0.5));
        } else if fl.abs() <= 0.02 && fr.abs() <= 0.02 {
            drive
                .0
                .push((gear, (rl + rr) * 0.5 / drive_load(speed[4], accel)));
        }
    }
    Some(WheelResponse {
        rear_turn_m: turns.fit(),
        braking: [front.fit(0.01, 0.12, 0.04)?, rear.fit(0.01, 0.12, 0.04)?],
        drive: drive.fit(0.01, 0.08, 0.02)?,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reject_one_gear_or_opposite_results_from_the_two_sides() {
        let side = |value: f64| Evidence((0..10).map(|i| (1 + i % 2, value)).collect());
        assert_eq!(Turns([side(-1.), side(-1.5)]).fit(), Some(-1.25));
        assert_eq!(Turns([side(-1.), side(-2.1)]).fit(), None);
        assert_eq!(Turns([side(-1.), side(1.)]).fit(), None);
        assert_eq!(Turns([side(-1.), Evidence(vec![(3, -1.); 20])]).fit(), None);
        let mut mixed = side(-0.4);
        mixed.0[..3].fill((1, 0.1));
        assert_eq!(Turns([side(-0.4), mixed]).fit(), None);
    }

    #[test]
    fn transfer_only_during_forward_drive_in_a_turn() {
        let model = WheelResponse {
            braking: [0.06, 0.04],
            drive: 0.03,
            rear_turn_m: Some(-0.8),
        };
        for sign in [1., -1.] {
            assert_eq!(model.transfer(1.04, 20., sign * 0.4, 0.8), 1.54);
            assert_eq!(model.transfer(1., 20., sign * 0.4, 1.), 0.);
            assert_eq!(model.transfer(1.04, 12., sign * 0.4, 1.), 0.);
            assert_eq!(model.transfer(1.04, 20., sign * 0.1, 1.), 0.);
            assert_eq!(model.transfer(1.04, 20., sign * 0.4, 0.4), 0.);
        }
    }

    #[test]
    fn keep_the_response_in_range_and_release_it_at_rest() {
        let model = WheelResponse {
            braking: [0.12, 0.105],
            drive: 0.08,
            rear_turn_m: None,
        };
        assert_eq!(model.factors(1., -2., -2.), [0.88, 0.895]);
        assert_eq!(model.factors(1., 0., 1.7), [1., 1.10]);
        assert_eq!(model.factors(0.5, 0., 1.7), [1., 1.05]);
        assert_eq!(model.factors(0., -1., 1.), [1.; 2]);
    }
}
