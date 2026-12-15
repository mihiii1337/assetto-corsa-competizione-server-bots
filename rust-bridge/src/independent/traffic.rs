//! A complete observation set for the start of one batch. The controller
//! owns these cars. Only the local drivers consume the projected poses.
use super::Entry;
use server_bots_sim::{contact::Body, dynamics::HZ};

pub(super) const MAX_OBSERVED: usize = 24;

#[derive(Clone, Copy, Debug)]
pub struct Observation {
    pub number: u16,
    pub x_m: f64,
    pub z_m: f64,
    pub yaw_rad: f64,
    pub vx_mps: f64,
    pub vz_mps: f64,
    pub yaw_rate_rps: f64,
}

#[derive(Debug)]
pub struct Traffic {
    pub tick: u64,
    pub cars: Vec<Observation>,
}

impl Traffic {
    pub(super) fn prepare(
        &self,
        tick: u64,
        ticks: u32,
        entries: &[Entry],
    ) -> Result<Vec<Body>, String> {
        if self.tick != tick {
            return Err("Supply traffic at the current field tick.".into());
        }
        if self.cars.len() > MAX_OBSERVED || (!self.cars.is_empty() && ticks > HZ / 10) {
            return Err(
                "Supply at most 24 other cars and advance at most 40 ticks with traffic.".into(),
            );
        }
        let mut bodies = Vec::with_capacity(self.cars.len());
        for (i, c) in self.cars.iter().enumerate() {
            if !(1..=999).contains(&c.number)
                || entries.iter().any(|e| e.number == c.number)
                || self.cars[..i].iter().any(|p| p.number == c.number)
            {
                return Err("Each observed car needs a unique number from 1 to 999 outside the local roster.".into());
            }
            if !(c.x_m.abs() <= 1e6
                && c.z_m.abs() <= 1e6
                && c.yaw_rad.abs() <= 1e6
                && c.vx_mps.hypot(c.vz_mps) <= 150.
                && c.yaw_rate_rps.abs() <= 20.)
            {
                return Err(format!("Invalid pose or velocity for car {}.", c.number));
            }
            bodies.push(Body {
                center: [c.x_m, c.z_m],
                velocity: [c.vx_mps, c.vz_mps],
                yaw: c.yaw_rad % std::f64::consts::TAU,
                yaw_rate: c.yaw_rate_rps,
                half_length: 2.4,
                half_width: 1.,
                inv_mass: 0.,
                inv_inertia: 0.,
            });
        }
        Ok(bodies)
    }
}

// Use the initial measurements on the first step. Subsequent steps move
// the observations with constant world velocity and angular rate.
pub(super) fn project(bodies: &mut [Body]) {
    const DT: f64 = 1. / HZ as f64;
    for b in bodies {
        b.center[0] += b.velocity[0] * DT;
        b.center[1] += b.velocity[1] * DT;
        b.yaw += b.yaw_rate * DT;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn first_sample_and_last_prediction_use_the_same_clock() {
        let mut t = Traffic {
            tick: 30,
            cars: vec![Observation {
                number: 10,
                x_m: 12.,
                z_m: -5.,
                yaw_rad: 1.,
                vx_mps: -10.,
                vz_mps: 30.,
                yaw_rate_rps: -2.,
            }],
        };
        let mut bodies = t.prepare(30, 40, &[]).unwrap();
        for i in 0..40 {
            let dt = f64::from(i) / 400.;
            let b = bodies[0];
            assert!((b.center[0] - (12. - 10. * dt)).abs() < 1e-12);
            assert!((b.center[1] - (-5. + 30. * dt)).abs() < 1e-12);
            assert!((b.yaw - (1. - 2. * dt)).abs() < 1e-12);
            project(&mut bodies);
        }
        t.cars[0].vx_mps = f64::NAN;
        assert!(t.prepare(30, 1, &[]).is_err());
    }
}
