//! A local speed reference can reduce throttle and add brake on one approach.
//! All fractions increase in the direction of travel. Speed is in km/h.
pub const SAMPLES: usize = 31;
pub const WIDTH: usize = SAMPLES + 4;
pub type Reference = [f64; WIDTH];
pub const MAX_ZONES: usize = 8;
pub type Zones = [Reference; MAX_ZONES];
pub const EMPTY: Zones = [[0.; WIDTH]; MAX_ZONES];

// One independent state per driver. No race number or grid rank selects a curve.
#[derive(Clone, Copy, Default)]
pub struct Control {
    zone: usize,
    previous: f64,
    lift: f64,
    brake: f64,
    active: bool,
}
impl Control {
    pub const NEW: Self = Self {
        zone: 0,
        previous: 0.,
        lift: 0.,
        brake: 0.,
        active: false,
    };

    pub fn inputs(
        &mut self,
        zones: &Zones,
        fraction: f64,
        speed: f64,
        throttle: f32,
        brake: f32,
    ) -> (f32, f32) {
        // The host supplies ordered intervals. A zero scale ends the list.
        for (zone, curve) in zones.iter().enumerate() {
            if curve[1] == 0. || fraction < curve[0] {
                break;
            }
            if (fraction - curve[0]) * curve[1] < 30. {
                if self.zone != zone {
                    *self = Self { zone, ..Self::NEW };
                }
                return self.pedals(curve, fraction, speed, throttle, brake);
            }
        }
        *self = Self::NEW;
        (throttle, brake)
    }

    pub fn pedals(
        &mut self,
        curve: &Reference,
        fraction: f64,
        speed: f64,
        throttle: f32,
        brake: f32,
    ) -> (f32, f32) {
        let original = (throttle, brake);
        let index = (fraction - curve[0]) * curve[1];
        if !speed.is_finite()
            || speed < 10.
            || !(0.0..30.).contains(&index)
            || index < self.previous
            || !throttle.is_finite()
            || !brake.is_finite()
        {
            *self = Self::NEW;
            return original;
        }
        self.previous = index;
        // A slow entry, e.g. in traffic, must not arm the control mid-corner.
        if index < 3. && speed > curve[2] {
            self.active = true;
        }
        if !self.active {
            return original;
        }
        let i = (index as usize).min(SAMPLES - 2);
        let a = curve[4 + i];
        let reference = a + (curve[5 + i] - a) * (index - i as f64);
        let error = speed - reference + curve[3];
        let blend = ((index - 1.) / 2.).clamp(0., 1.) * ((28. - index) / 4.).clamp(0., 1.);
        let target = (error / 5.).clamp(0., 1.) * blend;
        // The simulation calls this control at 400 Hz. Close the throttle
        // gradually before adding brake. Never reduce the driver's brake.
        let lift = if target > 0. || self.brake > 0. {
            1.
        } else {
            ((error + 1.5) / 1.5).clamp(0., 1.) * blend
        };
        self.lift = lift.max(self.lift - 0.025).min(self.lift + 0.025);
        self.brake = if self.lift >= 1. {
            target.max(self.brake - 0.025).min(self.brake + 0.015)
        } else {
            0.
        };
        (
            throttle.min((1. - self.lift) as f32),
            brake.max(self.brake as f32),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn example() -> Reference {
        let mut c = [150.; WIDTH];
        c[..4].copy_from_slice(&[0.25, 1024., 145., 0.]);
        c
    }
    #[test]
    fn keep_the_original_inputs_after_a_slow_entry_or_reset() {
        let mut driver = Control::NEW;
        let c = example();
        let regular = (0.9, 0.);
        for i in 0..100 {
            let speed = if i < 4 { 110. } else { 200. };
            assert_eq!(
                driver.pedals(&c, 0.25 + i as f64 / 1024., speed, 0.9, 0.),
                regular
            );
        }
        for reset in [0.253, 0.5, f64::NAN] {
            for i in 0..200 {
                driver.pedals(&c, 0.25 + i as f64 / 16384., 180., 0.9, 0.);
            }
            assert!(driver.brake > 0.);
            assert_eq!(driver.pedals(&c, reset, 190., 0.9, 0.), regular);
            assert_eq!(driver.pedals(&c, 0.26, 190., 0.9, 0.), regular);
        }
    }
    #[test]
    fn keep_emergency_braking_and_release_the_throttle_first() {
        let c = example();
        let mut driver = Control::NEW;
        let mut previous = (1., 0.);
        for i in 0..240 {
            let u = 0.25 + i as f64 / 16384.;
            let (t, b) = driver.pedals(&c, u, 160., 1., 0.);
            assert!(t == 0. || b == 0.);
            assert!(previous.0 - t <= 0.0251 && b - previous.1 <= 0.0151);
            previous = (t, b);
        }
        assert!(previous.1 > 0.9);
        assert_eq!(driver.pedals(&c, 0.268, 160., 0., 1.), (0., 1.));
        assert_eq!(driver.pedals(&c, 0.269, 0., 0.2, 0.), (0.2, 0.));
    }

    #[test]
    fn retain_the_original_control_in_each_zone_and_reset_between_zones() {
        let mut zones = EMPTY;
        for (i, c) in zones.iter_mut().enumerate() {
            *c = example();
            c[0] = (i + 1) as f64 / 10.;
        }
        let mut driver = Control::NEW;
        for c in &zones {
            let mut single = Control::NEW;
            for i in 0..220 {
                let u = c[0] + i as f64 / 16384.;
                assert_eq!(
                    driver.inputs(&zones, u, 170., 1., 0.),
                    single.pedals(c, u, 170., 1., 0.)
                );
            }
            assert!(driver.brake > 0.9);
            assert_eq!(driver.inputs(&zones, c[0] + 0.05, 175., 0.8, 0.), (0.8, 0.));
            assert_eq!(driver.brake, 0.);
        }
        assert_eq!(driver.inputs(&EMPTY, 0.2, 150., 0.5, 0.), (0.5, 0.));
    }

    #[test]
    fn never_transfer_an_active_brake_to_another_zone() {
        let mut zones = EMPTY;
        zones[0] = example();
        zones[1] = example();
        zones[1][0] = 0.6;
        let mut driver = Control::NEW;
        for i in 0..220 {
            driver.inputs(&zones, 0.25 + i as f64 / 16384., 180., 1., 0.);
        }
        assert!(driver.brake > 0.9);
        // The next observation skips the gap and the entry window.
        assert_eq!(driver.inputs(&zones, 0.6135, 180., 1., 0.), (1., 0.));
        assert_eq!(driver.inputs(&zones, 0.6145, 180., 1., 0.), (1., 0.));
        assert_eq!(driver.inputs(&zones, f64::NAN, 180., 1., 0.), (1., 0.));
    }
}
