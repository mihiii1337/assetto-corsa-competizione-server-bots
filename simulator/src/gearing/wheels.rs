//! Estimate the rotation of each axle from a local drive. This is a
//! response to tyre forces. It does not set the forces or change grip.
use super::{median, Evidence, Recording, GUARD};
use crate::{dynamics::drive_load, recording::WheelChannels};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelResponse {
    braking: [f64; 2],
    drive: f64,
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

pub(super) fn estimate(run: &Recording, wheels: WheelChannels<'_>) -> Option<WheelResponse> {
    if wheels
        .iter()
        .any(|w| w.iter().any(|&v| !f32::from_le_bytes(v).is_finite()))
    {
        return None;
    }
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
            || (start..end).any(|i| {
                !(20.0..=100.).contains(&run.speed_mps[i])
                    || run.steer_deg[i].abs() > 12.
                    || run.clutch[i] > 0.01
            })
        {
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
        braking: [front.fit(0.01, 0.12, 0.04)?, rear.fit(0.01, 0.12, 0.04)?],
        drive: drive.fit(0.01, 0.08, 0.02)?,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keep_the_response_in_range_and_release_it_at_rest() {
        let model = WheelResponse {
            braking: [0.12, 0.105],
            drive: 0.08,
        };
        assert_eq!(model.factors(1., -2., -2.), [0.88, 0.895]);
        assert_eq!(model.factors(1., 0., 1.7), [1., 1.10]);
        assert_eq!(model.factors(0.5, 0., 1.7), [1., 1.05]);
        assert_eq!(model.factors(0., -1., 1.), [1.; 2]);
    }
}
