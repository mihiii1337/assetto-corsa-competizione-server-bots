//! A complete observation set for the start of one batch. The controller
//! owns these cars. Only the local drivers consume the projected poses.
use super::Entry;
use server_bots_sim::{contact::Body, dynamics::HZ, race::AssignedCar};

pub(super) const MAX_OBSERVED: usize = 24;
const MIN_TURN_RPS: f64 = 0.02;
// Match the angle used to predict a crossing on a bend.
const CONFIRM_RAD: f64 = 0.15;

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

// Keep the last report and the angle through which each car has turned
// with a low reported rate. Match observations by number on each update.
#[derive(Default)]
pub(super) struct FormationTurns {
    tick: u64,
    last: Vec<Observation>,
    low_angle: [f64; MAX_OBSERVED],
}

impl FormationTurns {
    pub(super) fn update(
        &mut self,
        bodies: &mut [Body],
        report: Option<&Traffic>,
        local: &[AssignedCar],
    ) {
        let Some(now) = report else {
            self.last.clear();
            self.low_angle.fill(0.);
            return;
        };
        let ticks = now.tick.saturating_sub(self.tick);
        let mut low_angle = [0.; MAX_OBSERVED];
        if (1..=u64::from(HZ / 10)).contains(&ticks) {
            let dt = ticks as f64 / f64::from(HZ);
            for (i, (body, car)) in bodies.iter_mut().zip(&now.cars).enumerate() {
                let Some(j) = self.last.iter().position(|o| o.number == car.number) else {
                    continue;
                };
                let old = &self.last[j];
                let rate = turn_rate(old, car, dt);
                if rate == 0. {
                    continue;
                }
                if car.yaw_rate_rps != 0. {
                    if !low_readings(old, car, rate) {
                        continue;
                    }
                    // A brief decrease can indicate a lane change.
                    low_angle[i] = (self.low_angle[j] + rate.abs() * dt).min(CONFIRM_RAD);
                    if low_angle[i] < CONFIRM_RAD {
                        continue;
                    }
                }
                if turns_away(car, rate, local) {
                    body.yaw_rate = rate;
                }
            }
        }
        self.low_angle = low_angle;
        self.last.clone_from(&now.cars);
        self.tick = now.tick;
    }

    pub(super) fn end(&self, bodies: &mut [Body], age: u32) {
        for (body, car) in bodies.iter_mut().zip(&self.last) {
            if body.yaw_rate != car.yaw_rate_rps {
                // Repeat the same additions as project. The first racing
                // step must see the exact heading from the measured rate.
                body.yaw = car.yaw_rad % std::f64::consts::TAU;
                body.yaw_rate = car.yaw_rate_rps;
                for _ in 0..age {
                    body.yaw += body.yaw_rate * DT;
                }
            }
        }
    }
}

// A single small reading can mean the car is leaving the bend. Require
// both readings to agree on direction and both to explain less than
// half of the measured change in heading.
fn low_readings(old: &Observation, car: &Observation, rate: f64) -> bool {
    old.yaw_rate_rps * car.yaw_rate_rps > 0.
        && car.yaw_rate_rps * rate > 0.
        && old.yaw_rate_rps.abs().max(car.yaw_rate_rps.abs()) < 0.5 * rate.abs()
}

// Predict only for a car on the inside of the same bend. A turn towards
// the local lane can be a lane change. Keep the normal brake checks then.
fn turns_away(car: &Observation, rate: f64, local: &[AssignedCar]) -> bool {
    let (sin, cos) = car.yaw_rad.sin_cos();
    local.iter().any(|other| {
        let dx = car.x_m - other.motion.center[0];
        let dz = car.z_m - other.motion.center[1];
        let side = dz * cos - dx * sin;
        // The two lane centres are 3.5 m apart.
        (dx * cos + dz * sin).abs() < 1.
            && (side.abs() - 3.5).abs() < 0.3
            && side * rate > 0.
            && other.state.yaw_rate_rps * rate > 0.
            && (other.motion.yaw_rad - car.yaw_rad).cos() > 0.995
            // Keep a nonzero report if the inside car points towards us
            // or turns more slowly. Either can indicate a wider path.
            && (car.yaw_rate_rps == 0.
                || ((car.yaw_rad - other.motion.yaw_rad).sin() * rate >= 0.
                    && rate.abs() + MIN_TURN_RPS >= other.state.yaw_rate_rps.abs()))
    })
}

fn turn_rate(old: &Observation, car: &Observation, dt: f64) -> f64 {
    // Reject small heading changes and large rotations. Use the short
    // angle so that crossing the boundary at +/- pi preserves the sign.
    let angle = car.yaw_rad - old.yaw_rad;
    let rate = angle.sin().atan2(angle.cos()) / dt;
    if !(MIN_TURN_RPS..=1.).contains(&rate.abs()) {
        return 0.;
    }
    let a = old.vx_mps.hypot(old.vz_mps);
    let b = car.vx_mps.hypot(car.vz_mps);
    if a.min(b) < 1. || (a - b).abs() > 15. * dt {
        return 0.;
    }
    // The velocity must turn in the same direction as the car. Reject
    // a slide or a change in position that the velocities cannot explain.
    let cross = old.vx_mps * car.vz_mps - old.vz_mps * car.vx_mps;
    let dot = old.vx_mps * car.vx_mps + old.vz_mps * car.vz_mps;
    let turn = cross.atan2(dot) / dt;
    let dx = car.x_m - old.x_m - (car.vx_mps + old.vx_mps) * dt * 0.5;
    let dz = car.z_m - old.z_m - (car.vz_mps + old.vz_mps) * dt * 0.5;
    if turn * rate <= 0. || (turn - rate).abs() > 0.20 || dx.hypot(dz) > 0.05 {
        return 0.;
    }
    rate
}

const DT: f64 = 1. / HZ as f64;

// Use the initial measurements on the first step. Subsequent steps move
// the observations with constant world velocity and angular rate.
pub(super) fn project(bodies: &mut [Body]) {
    for b in bodies {
        b.center[0] += b.velocity[0] * DT;
        b.center[1] += b.velocity[1] * DT;
        b.yaw += b.yaw_rate * DT;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn outside_car() -> AssignedCar {
        use server_bots_sim::race::{AssignedField, ClosedCourse};
        let course = ClosedCourse::mixed().unwrap();
        let mut local = AssignedField::new(&course, &[2]).unwrap().cars()[0];
        local.motion.center = [0., 3.5];
        local.motion.yaw_rad = std::f64::consts::PI;
        local.state.yaw_rate_rps = 0.2;
        local
    }

    // Two reports 100 ms apart straddle the angle boundary.
    fn car(t: f64) -> Observation {
        Observation {
            number: 10,
            x_m: -75. * (0.2 * t).sin(),
            z_m: 75. * ((0.2 * t).cos() - 1.),
            yaw_rad: 0.2 * t - t.signum() * std::f64::consts::PI,
            vx_mps: -15. * (0.2 * t).cos(),
            vz_mps: -15. * (0.2 * t).sin(),
            yaw_rate_rps: 0.,
        }
    }

    #[test]
    fn project_only_a_confirmed_turn_and_end_it_at_green() {
        let local = outside_car();
        let mut turns = FormationTurns::default();
        let first = Traffic {
            tick: 0,
            cars: vec![car(-0.05)],
        };
        let mut bodies = first.prepare(0, 40, &[]).unwrap();
        turns.update(&mut bodies, Some(&first), &[local]);
        assert_eq!(bodies[0].yaw_rate, 0.);
        let second = Traffic {
            tick: 40,
            cars: vec![
                Observation {
                    number: 20,
                    yaw_rate_rps: -0.4,
                    ..car(0.05)
                },
                car(0.05),
            ],
        };
        let mut bodies = second.prepare(40, 40, &[]).unwrap();
        turns.update(&mut bodies, Some(&second), &[local]);
        assert!((bodies[1].yaw_rate - 0.2).abs() < 1e-10);
        project(&mut bodies);
        let measured = bodies[0].yaw;
        turns.end(&mut bodies, 1);
        assert_eq!((bodies[0].yaw, bodies[0].yaw_rate), (measured, -0.4));
        assert_eq!((bodies[1].yaw, bodies[1].yaw_rate), (car(0.05).yaw_rad, 0.));
        turns.update(&mut [], None, &[local]);
        assert!(turns.last.is_empty());
    }

    #[test]
    fn confirm_low_readings_by_number_and_restore_the_heading_at_green() {
        let report = |tick, t| Traffic {
            tick,
            cars: vec![Observation {
                yaw_rate_rps: 0.04,
                ..car(t)
            }],
        };
        let mut turns = FormationTurns::default();
        let mut local = [outside_car()];
        for i in 0..8 {
            // Each interval gives 0.02 rad. Seven are not sufficient.
            let sample = report(i * 40, i as f64 / 10. - 0.75);
            let inside = sample.cars[0];
            let (sin, cos) = inside.yaw_rad.sin_cos();
            local[0].motion.center = [inside.x_m + 3.5 * sin, inside.z_m - 3.5 * cos];
            local[0].motion.yaw_rad = inside.yaw_rad;
            assert!(turns_away(&inside, 0.2, &local));
            let mut bodies = sample.prepare(sample.tick, 40, &[]).unwrap();
            turns.update(&mut bodies, Some(&sample), &local);
            assert_eq!(bodies[0].yaw_rate, 0.04);
        }
        assert!((turns.low_angle[0] - 0.14).abs() < 1e-10);
        local[0] = outside_car();
        let mut last = report(320, 0.05);
        last.cars.insert(
            0,
            Observation {
                number: 20,
                ..last.cars[0]
            },
        );
        let mut bodies = last.prepare(320, 40, &[]).unwrap();
        let mut measured = bodies.clone();
        turns.update(&mut bodies, Some(&last), &local);
        assert_eq!(bodies[0].yaw_rate, 0.04);
        assert!((bodies[1].yaw_rate - 0.2).abs() < 1e-10);
        for _ in 0..39 {
            project(&mut bodies);
            project(&mut measured);
        }
        assert_ne!(bodies[1].yaw, measured[1].yaw);
        turns.end(&mut bodies, 39);
        assert_eq!(bodies[1].yaw, measured[1].yaw);
        assert_eq!(bodies[1].yaw_rate, measured[1].yaw_rate);
    }

    #[test]
    fn keep_the_report_if_the_inside_car_widens_its_turn() {
        let old = Observation {
            yaw_rate_rps: 0.03,
            ..car(-0.05)
        };
        let now = Observation {
            yaw_rate_rps: 0.03,
            ..car(0.05)
        };
        let rate = turn_rate(&old, &now, 0.1);
        assert!(low_readings(&old, &now, rate));
        // A correct high reading followed by a low one can indicate
        // that the car is now leaving the bend.
        for previous in [0., -0.03, 0.2] {
            assert!(!low_readings(
                &Observation {
                    yaw_rate_rps: previous,
                    ..old
                },
                &now,
                rate
            ));
        }
        let mut local = outside_car();
        assert!(turns_away(&now, rate, &[local]));
        local.state.yaw_rate_rps = 0.25;
        assert!(!turns_away(&now, rate, &[local]));
        local.state.yaw_rate_rps = 0.2;
        local.motion.yaw_rad += 0.02;
        assert!(!turns_away(&now, rate, &[local]));
    }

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
