//! A complete observation set for the start of one batch. The controller
//! owns these cars. Only the local drivers consume the projected poses.
use super::Entry;
use serde::Serialize;
use server_bots_sim::{contact::Body, dynamics::HZ, race::AssignedCar};

pub(super) const MAX_OBSERVED: usize = 24;
const MIN_TURN_RPS: f64 = 0.02;
// Match the angle used to predict a crossing on a bend.
const CONFIRM_RAD: f64 = 0.15;

#[derive(Clone, Copy, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Observation {
    pub number: u16,
    pub x_m: f64,
    pub z_m: f64,
    pub yaw_rad: f64,
    pub vx_mps: f64,
    pub vz_mps: f64,
    pub yaw_rate_rps: f64,
}

impl Observation {
    /// Copy the measured pose and velocity for another controller.
    pub fn from_car(number: u16, car: &AssignedCar) -> Self {
        Self {
            number,
            x_m: car.motion.center[0],
            z_m: car.motion.center[1],
            yaw_rad: car.motion.yaw_rad,
            vx_mps: car.velocity_mps[0],
            vz_mps: car.velocity_mps[1],
            yaw_rate_rps: car.state.yaw_rate_rps,
        }
    }
}

#[derive(Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Traffic {
    pub tick: u64,
    pub cars: Vec<Observation>,
}

impl super::Worker<'_> {
    /// Capture all local cars before either controller advances.
    pub fn snapshot(&self) -> Traffic {
        Traffic::from_cars(self.tick(), self.cars())
    }
}

impl Traffic {
    /// Collect cars from the same tick in the order the caller provides.
    pub fn from_cars<'a>(tick: u64, cars: impl Iterator<Item = (u16, &'a AssignedCar)>) -> Self {
        Self {
            tick,
            cars: cars
                .map(|(number, car)| Observation::from_car(number, car))
                .collect(),
        }
    }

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

// Keep the raw sample separate from the projected body. The source
// clock can wrap and need not have the same origin as the field clock.
#[derive(Clone, Copy)]
pub(super) struct RelaySample {
    pub id: u16,
    pub sequence: u8,
    pub stamp_ms: u32,
    pub y_m: f64,
    pub vy_mps: f64,
    pub pose: Observation,
    pub age_s: f64,
}

impl RelaySample {
    // The relay can give consecutive reports the same receiver time.
    // Use the sequence only to break a tie. Half a cycle is ambiguous.
    pub fn newer_than(&self, old: &Self) -> bool {
        match self.stamp_ms.wrapping_sub(old.stamp_ms) {
            0 => (1..128).contains(&self.sequence.wrapping_sub(old.sequence)),
            delta => delta <= i32::MAX as u32,
        }
    }

    pub fn projected(self) -> Observation {
        let mut car = self.pose;
        car.x_m += self.age_s * car.vx_mps;
        car.z_m += self.age_s * car.vz_mps;
        car
    }
}

#[derive(Default)]
pub(super) struct EntryHistory(Vec<RelaySample>);

impl EntryHistory {
    pub fn update(
        &mut self,
        reports: &[RelaySample],
    ) -> [server_bots_sim::rolling::EntryTurn; MAX_OBSERVED] {
        let mut turns = [server_bots_sim::rolling::EntryTurn::default(); MAX_OBSERVED];
        let mut next = Vec::with_capacity(reports.len());
        for (turn, &new) in turns.iter_mut().zip(reports) {
            turn.server_id = new.id;
            let Some(&old) = self
                .0
                .iter()
                .find(|p| p.id == new.id && p.pose.number == new.pose.number)
            else {
                next.push(new);
                continue;
            };
            if !new.newer_than(&old) {
                next.push(old);
                continue;
            }
            next.push(new);
            // A new position at the same time supplies a reference only.
            let elapsed = new.stamp_ms.wrapping_sub(old.stamp_ms);
            if elapsed == 0 || elapsed > 100 || new.age_s > 0.07 {
                continue;
            }
            let dt = f64::from(elapsed) / 1000.;
            // For a small lane correction the normal bend tolerance
            // can be larger than the turn itself.
            let rate = checked_rate(&old.pose, &new.pose, dt, |rate| 0.01 + 0.1 * rate.abs());
            if rate != 0. {
                turn.rate_rps = rate;
                turn.age_s = new.age_s;
            }
        }
        self.0 = next;
        turns
    }
}

// Hold the angle during a short gap in turn rate data. Each report
// must still give a consistent position, velocity and heading. Require
// low nonzero readings on both sides before we count this angle.
#[derive(Clone, Copy)]
struct RateGap {
    first_tick: u64,
    previous: f64,
    min: f64,
    max: f64,
    angle: f64,
}

impl RateGap {
    fn extend(mut self, tick: u64, rate: f64) -> Option<Self> {
        self.min = self.min.min(rate.abs());
        self.max = self.max.max(rate.abs());
        if tick.saturating_sub(self.first_tick) > u64::from(HZ / 100)
            || self.previous * rate <= 0.
            || self.previous.abs() >= 0.5 * self.min
            || self.max - self.min > 0.05_f64.min(0.25 * self.min)
        {
            return None;
        }
        Some(self)
    }
}

// Keep the last report and the angle through which each car has turned
// with a low reported rate. Match observations by number on each update.
#[derive(Default)]
pub(super) struct FormationTurns {
    tick: u64,
    last: Vec<Observation>,
    low_angle: [f64; MAX_OBSERVED],
    gaps: [Option<RateGap>; MAX_OBSERVED],
}

impl FormationTurns {
    pub(super) fn update(
        &mut self,
        bodies: &mut [Body],
        report: Option<&Traffic>,
        local: &[AssignedCar],
    ) {
        for (body, rate) in bodies.iter_mut().zip(self.estimates(report, local)) {
            if rate != 0. {
                body.yaw_rate = rate;
            }
        }
    }

    // Return zero for each car without a confirmed turn. The order is
    // that of the new report. Leave all measured bodies unchanged.
    pub(super) fn estimates(
        &mut self,
        report: Option<&Traffic>,
        local: &[AssignedCar],
    ) -> [f64; MAX_OBSERVED] {
        let mut rates = [0.; MAX_OBSERVED];
        let Some(now) = report else {
            self.last.clear();
            self.low_angle.fill(0.);
            self.gaps.fill(None);
            return rates;
        };
        let ticks = now.tick.saturating_sub(self.tick);
        let mut low_angle = [0.; MAX_OBSERVED];
        let mut gaps = [None; MAX_OBSERVED];
        if (1..=u64::from(HZ / 10)).contains(&ticks) {
            let dt = ticks as f64 / f64::from(HZ);
            for (i, car) in now.cars.iter().enumerate() {
                let Some(j) = self.last.iter().position(|o| o.number == car.number) else {
                    continue;
                };
                let old = &self.last[j];
                let rate = turn_rate(old, car, dt);
                if rate == 0. {
                    continue;
                }
                let angle = rate.abs() * dt;
                if car.yaw_rate_rps == 0. {
                    let pending = self.gaps[j].unwrap_or(RateGap {
                        first_tick: now.tick,
                        previous: old.yaw_rate_rps,
                        min: rate.abs(),
                        max: rate.abs(),
                        angle: self.low_angle[j],
                    });
                    gaps[i] = pending.extend(now.tick, rate).map(|mut gap| {
                        gap.angle += angle;
                        gap
                    });
                } else {
                    let previous = if let Some(pending) = self.gaps[j] {
                        let Some(gap) = pending.extend(now.tick, rate) else {
                            continue;
                        };
                        if car.yaw_rate_rps * rate <= 0. || car.yaw_rate_rps.abs() >= 0.5 * gap.min
                        {
                            continue;
                        }
                        gap.angle
                    } else if low_readings(old, car, rate) {
                        self.low_angle[j]
                    } else {
                        continue;
                    };
                    // A brief decrease can indicate a lane change.
                    low_angle[i] = (previous + angle).min(CONFIRM_RAD);
                    if low_angle[i] < CONFIRM_RAD {
                        continue;
                    }
                }
                if turns_away(car, rate, local) {
                    rates[i] = rate;
                }
            }
        }
        self.low_angle = low_angle;
        self.gaps = gaps;
        self.last.clone_from(&now.cars);
        self.tick = now.tick;
        rates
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
    checked_rate(old, car, dt, |_| 0.20)
}

fn checked_rate(
    old: &Observation,
    car: &Observation,
    dt: f64,
    tolerance: impl FnOnce(f64) -> f64,
) -> f64 {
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
    if turn * rate <= 0. || (turn - rate).abs() > tolerance(rate) || dx.hypot(dz) > 0.05 {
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
    fn a_rate_gap_requires_consistent_motion_and_expires_after_10_ms() {
        let gap = RateGap {
            first_tick: 5,
            previous: 0.04,
            min: 0.2,
            max: 0.2,
            angle: 0.1,
        };
        assert!(gap.extend(9, 0.18).is_some());
        assert!(gap.extend(10, 0.18).is_none());
        assert!(gap.extend(6, -0.2).is_none());
        assert!(gap.extend(6, 0.15).is_none());
        assert!(gap.extend(6, 0.26).is_none());
        assert!(RateGap {
            previous: 0.1,
            ..gap
        }
        .extend(6, 0.2)
        .is_none());
        assert!(RateGap {
            previous: 0.,
            ..gap
        }
        .extend(6, 0.2)
        .is_none());
    }

    #[test]
    fn match_missing_rates_by_number_and_reject_a_change_of_direction() {
        let mut turns = FormationTurns::default();
        // Report a low rate, two zeros and a low rate. Change the order
        // and include a second driver with an opposite first rate.
        for (tick, rate) in [(0, 0.04), (40, 0.), (41, 0.), (42, 0.04)] {
            let sample = Observation {
                yaw_rate_rps: rate,
                ..car(tick as f64 / 400.)
            };
            let other = Observation {
                number: 20,
                yaw_rate_rps: if tick == 0 { -rate } else { rate },
                ..sample
            };
            let cars = if tick % 2 == 0 {
                vec![sample, other]
            } else {
                vec![other, sample]
            };
            turns.estimates(Some(&Traffic { tick, cars }), &[]);
        }
        assert!((turns.low_angle[0] - 0.021).abs() < 1e-10);
        assert_eq!(turns.low_angle[1], 0.);
        let sample = Traffic {
            tick: 44,
            cars: vec![car(0.11)],
        };
        turns.estimates(Some(&sample), &[]);
        assert!(turns.gaps[0].is_some());
        turns.estimates(None, &[]);
        assert!(turns.gaps.iter().all(Option::is_none));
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
