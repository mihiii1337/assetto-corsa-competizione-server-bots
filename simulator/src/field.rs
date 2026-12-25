//! A small offline field with discrete contact at 400 Hz.
//! Each step has a fixed limit on overlap and velocity corrections.

mod impact;
mod remote;
pub use remote::RemoteReport;

use crate::contact::{resolve, Body, Contact};
use crate::dynamics::{Controls, Vehicle};

pub(crate) const MAX_CARS: usize = 24;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Target {
    Car(usize),
    Wall(usize),
}

/// Indices refer to the original input order, starting from zero.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FieldContact {
    pub car: usize,
    pub other: Target,
    pub contact: Contact,
}

/// Road samples in the current field order at the start of one tick.
/// Without a measured profile, all cars use the same level.
#[derive(Default)]
pub(crate) struct RoadSamples {
    pub heights_m: [f64; MAX_CARS],
    // Height change to the end of the step for a comparison with a report.
    pub rise_m: [f64; MAX_CARS],
    pub grades: [f64; MAX_CARS],
}

pub struct Field {
    cars: Vec<Vehicle>,
    restarts: [u64; MAX_CARS],
    walls: Vec<Body>,
    next: Vec<Vehicle>,
    bodies: Vec<Body>,
    events: Vec<FieldContact>,
    contacts: impact::Solver,
    remote: remote::Contacts,
    pub(crate) recovering: u32,
    pub(crate) impact_now: u32,
}

// The sum of the half extents bounds either projected radius at any yaw.
// The narrow phase still tests the actual rotated rectangles.
fn overlap_possible(a: &Body, b: &Body) -> bool {
    let span = a.half_length + a.half_width + b.half_length + b.half_width;
    (a.center[0] - b.center[0]).abs() <= span && (a.center[1] - b.center[1]).abs() <= span
}

impl Field {
    pub fn new(cars: Vec<Vehicle>, walls: Vec<Body>) -> Result<Self, String> {
        if !(1..=MAX_CARS).contains(&cars.len()) {
            return Err(format!("expected 1 to {MAX_CARS} cars"));
        }
        Self::build(cars, walls)
    }

    pub(crate) fn empty(walls: Vec<Body>) -> Result<Self, String> {
        Self::build(vec![], walls)
    }

    fn build(cars: Vec<Vehicle>, walls: Vec<Body>) -> Result<Self, String> {
        let bodies: Vec<_> = cars.iter().map(Vehicle::body).collect();
        if let Some(i) = bodies.iter().position(|body| !body.valid()) {
            return Err(format!("invalid initial pose for car {i}"));
        }
        for (i, wall) in walls.iter().enumerate() {
            if !wall.valid()
                || wall.inv_mass != 0.0
                || wall.inv_inertia != 0.0
                || wall.velocity != [0.0; 2]
                || wall.yaw_rate != 0.0
            {
                return Err(format!("wall {i} must be a static rectangle"));
            }
        }
        Ok(Self {
            next: cars.clone(),
            cars,
            restarts: [0; MAX_CARS],
            walls,
            bodies,
            events: Vec::new(),
            contacts: impact::Solver::default(),
            remote: remote::Contacts::default(),
            recovering: 0,
            impact_now: 0,
        })
    }

    pub fn cars(&self) -> &[Vehicle] {
        &self.cars
    }

    /// Check copies so an invalid pit assignment cannot move any car.
    pub(crate) fn check_box(&self, car: &Vehicle) -> Result<(), String> {
        if self.cars.len() >= MAX_CARS || !car.body().valid() {
            return Err("full field or invalid initial pose".into());
        }
        for mut other in self
            .cars
            .iter()
            .map(Vehicle::body)
            .chain(self.walls.iter().copied())
        {
            if resolve(&mut car.body(), &mut other)?.is_some() {
                return Err("box overlaps a vehicle or wall".into());
            }
        }
        Ok(())
    }

    pub(crate) fn append_checked(&mut self, car: Vehicle) {
        self.events.clear();
        self.restarts[self.cars.len()] = 0;
        self.bodies.push(car.body());
        self.next.push(car.clone());
        self.cars.push(car);
    }

    pub(crate) fn remove(&mut self, index: usize) {
        self.events.clear();
        self.remote.remove(index);
        self.impact_now = 0;
        let low = (1 << index) - 1;
        self.recovering = (self.recovering & low) | ((self.recovering >> 1) & !low);
        self.restarts.copy_within(index + 1..self.cars.len(), index);
        self.bodies.remove(index);
        self.next.remove(index);
        self.cars.remove(index);
    }

    /// Count accepted starter requests since this car entered the field.
    pub fn restart_count(&self, index: usize) -> Option<u64> {
        self.restarts[..self.cars.len()].get(index).copied()
    }

    /// Advance one 400 Hz tick and return contacts for just this step.
    /// At rest, positive throttle with no brake starts a stalled engine.
    /// The starter takes 400 ms. A failed step leaves vehicle states and
    /// restart counts unchanged. The buffer holds at most one entry per pair.
    pub fn step(&mut self, controls: &[Controls]) -> Result<&[FieldContact], String> {
        self.step_on_road(controls, &RoadSamples::default())
    }

    pub(crate) fn step_on_road(
        &mut self,
        controls: &[Controls],
        road: &RoadSamples,
    ) -> Result<&[FieldContact], String> {
        self.step_with_launch(controls, road, false, (&[], &[], &[]))
    }

    pub(crate) fn step_with_launch(
        &mut self,
        controls: &[Controls],
        road: &RoadSamples,
        timed_formation: bool,
        remote: (&[Body], &[RemoteReport], &[u16]),
    ) -> Result<&[FieldContact], String> {
        if controls.len() != self.cars.len() {
            return Err("expected one set of controls per car".into());
        }
        self.events.clear();
        self.next.clone_from_slice(&self.cars);
        let mut restarts = self.restarts;
        for (i, (car, &command)) in self.next.iter_mut().zip(controls).enumerate() {
            if command.throttle.is_finite()
                && command.throttle > 0.0
                && command.brake == 0.0
                && car.start_if_stopped()
            {
                restarts[i] += 1;
            }
            car.step_with_launch(command, road.grades[i], timed_formation);
            self.bodies[i] = car.body();
            if !self.bodies[i].valid() {
                return Err(format!("invalid motion for car {i}"));
            }
        }

        let (traffic, reports, numbers) = remote;
        let affected = self
            .remote
            .apply(&mut self.bodies, road, traffic, reports, numbers)?;
        let changed = self.contacts.solve(
            &mut self.bodies,
            &self.walls,
            &mut self.events,
            &road.heights_m,
        )?;
        self.recovering |= affected;
        // A car can transmit an external impact to a local neighbour.
        // Include the whole contact group, independent of the pair order.
        if self.recovering != 0 && !self.events.is_empty() {
            loop {
                let before = self.recovering;
                for event in &self.events {
                    if let Target::Car(j) = event.other {
                        let pair = (1 << event.car) | (1 << j);
                        if self.recovering & pair != 0 {
                            self.recovering |= pair;
                        }
                    }
                }
                if self.recovering == before {
                    break;
                }
            }
        }
        self.impact_now = 0;
        for (i, body) in self.bodies.iter_mut().enumerate() {
            if changed[i] || affected & (1 << i) != 0 {
                if self.recovering & (1 << i) != 0 {
                    self.impact_now |= 1 << i;
                    remote::limit_motion(&self.cars[i], body);
                }
                self.next[i].apply_body(*body);
            }
        }
        std::mem::swap(&mut self.cars, &mut self.next);
        self.restarts = restarts;
        Ok(&self.events)
    }

    pub(crate) fn unexpected_contact(&self) -> bool {
        self.events.iter().any(|event| {
            self.recovering & (1 << event.car) == 0 || matches!(event.other, Target::Wall(_))
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamics::HZ;

    const GAS: Controls = Controls {
        throttle: 1.0,
        brake: 0.0,
        steer: 0.0,
    };

    fn wall() -> Body {
        let car = Vehicle::default().body();
        Body {
            center: [car.half_length + 0.25, 0.0],
            half_length: 0.25,
            half_width: 6.0,
            inv_mass: 0.0,
            inv_inertia: 0.0,
            ..car
        }
    }

    #[test]
    fn two_stalled_cars_wait_for_release_and_restart_once_each() {
        use crate::formation::{Formation, Start};
        let mut grid = Formation::new(&[3, 4]).unwrap();
        let mut cars = grid.cars(Start::Standing).unwrap();
        let initial = [cars[0].body(), cars[1].body()];
        for car in &mut cars {
            car.stall();
            assert_eq!(car.state().rpm, 0.0);
        }
        let mut field = Field::new(cars, vec![]).unwrap();
        assert_eq!(field.restart_count(2), None);
        for _ in 0..HZ {
            let commands = grid.controls(field.cars(), false).unwrap();
            field.step(commands).unwrap();
        }
        for command in [
            Controls::default(),
            Controls { brake: 0.01, ..GAS },
            Controls {
                throttle: f64::INFINITY,
                ..GAS
            },
        ] {
            field.step(&[command; 2]).unwrap();
        }
        for (i, car) in field.cars().iter().enumerate() {
            assert_eq!(field.restart_count(i), Some(0));
            assert!(!car.engine_running());
            assert_eq!(car.state().rpm, 0.0);
        }

        let spin_up = HZ * 400 / 1000;
        for tick in 1..=HZ {
            let commands = grid.controls(field.cars(), true).unwrap();
            assert!(field.step(commands).unwrap().is_empty());
            for (i, car) in field.cars().iter().enumerate() {
                assert_eq!(field.restart_count(i), Some(1));
                assert_eq!(car.engine_running(), tick >= spin_up);
                assert!(car.state().rpm > 0.0);
                if tick <= spin_up {
                    assert_eq!(car.body(), initial[i]);
                } else {
                    assert!(car.state().speed_mps > 0.0);
                    assert!(car.state().x_m > initial[i].center[0]);
                }
            }
        }
    }

    #[test]
    fn stalled_car_rolls_without_drive_or_engine_braking_until_stationary() {
        let mut coasting = Vehicle::rolling(12.0, 1).unwrap();
        let mut stalled = coasting.clone();
        stalled.stall();
        assert_eq!(stalled.body(), coasting.body());
        let mut field = Field::new(vec![stalled.clone()], vec![]).unwrap();
        for _ in 0..HZ {
            field.step(&[GAS]).unwrap();
            stalled.step(Controls::default());
            coasting.step(Controls::default());
            assert_eq!(field.restart_count(0), Some(0));
            assert_eq!(field.cars()[0].state(), stalled.state());
            assert_eq!(stalled.state().rpm, 0.0);
        }
        assert!(stalled.state().speed_mps > coasting.state().speed_mps);
        assert!(stalled.state().speed_mps < 12.0);
        for _ in 0..HZ {
            field.step(&[Controls { brake: 1.0, ..GAS }]).unwrap();
        }
        assert_eq!(field.cars()[0].state().speed_mps, 0.0);
        assert_eq!(field.restart_count(0), Some(0));
        field.step(&[GAS]).unwrap();
        assert_eq!(field.restart_count(0), Some(1));
    }

    #[test]
    fn late_contact_error_discards_starter_progress_and_request() {
        let mut car = Vehicle::default();
        car.stall();
        // The diagonal projection overflows after the starter advances.
        let barrier = Body {
            half_length: f64::MAX,
            half_width: f64::MAX,
            yaw: std::f64::consts::FRAC_PI_4,
            ..wall()
        };
        let mut field = Field::new(vec![car], vec![barrier]).unwrap();
        assert!(field.step(&[GAS]).is_err());
        assert_eq!(field.restart_count(0), Some(0));
        assert_eq!(field.cars()[0].state().rpm, 0.0);
        field.walls.clear();
        field.step(&[GAS]).unwrap();
        assert_eq!(field.restart_count(0), Some(1));
    }

    #[test]
    fn overpass_keeps_both_paths_clear_and_preserves_contact_on_one_level() {
        for height in [-6., 6., -3.01, 3.01, -3., 3., 0., 1.] {
            let mut a = Vehicle::rolling(18., 1).unwrap();
            let mut b = a.clone();
            a.place(-9., 0., 0.);
            b.place(0., -9., std::f64::consts::FRAC_PI_2);
            let mut field = Field::new(vec![a.clone(), b.clone()], vec![]).unwrap();
            let mut road = RoadSamples::default();
            road.heights_m[1] = height;
            let mut hit = false;
            for _ in 0..HZ {
                a.step(GAS);
                b.step(GAS);
                if !field.step_on_road(&[GAS; 2], &road).unwrap().is_empty() {
                    hit = true;
                    break;
                }
                assert_eq!(field.cars()[0].state(), a.state());
                assert_eq!(field.cars()[1].state(), b.state());
            }
            assert_eq!(hit, height.abs() <= 3.);
            if !hit {
                assert!(a.state().x_m > 4. && b.state().y_m > 4.);
            }
        }
    }

    #[test]
    fn narrow_pass_preserves_both_free_runs_exactly() {
        let mut car = Vehicle::rolling(18.0, 1).unwrap();
        let mut stopped = Vehicle::default();
        stopped.place(10.0, 2.0 * car.body().half_width + 0.001, 0.0);
        let mut field = Field::new(vec![car.clone(), stopped.clone()], vec![]).unwrap();
        for _ in 0..HZ {
            car.step(GAS);
            stopped.step(Controls::default());
            assert!(field.step(&[GAS, Controls::default()]).unwrap().is_empty());
            assert_eq!(field.cars()[0].state(), car.state());
            assert_eq!(field.cars()[1].state(), stopped.state());
        }
        assert!(car.state().x_m > stopped.state().x_m + 2.0 * car.body().half_length);
    }

    #[test]
    fn glancing_hit_spins_both_cars_and_leaves_the_third_alone() {
        let a = Vehicle::rolling(12.0, 1).unwrap();
        let mut b = Vehicle::default();
        b.place(
            2.0 * a.body().half_length + 0.01,
            1.5 * a.body().half_width,
            0.0,
        );
        let mut other = Vehicle::rolling(16.0, 1).unwrap();
        other.place(0.0, 15.0, 0.1);
        let mut field = Field::new(vec![a, b, other.clone()], vec![]).unwrap();
        let hits = field.step(&[Controls::default(); 3]).unwrap();
        assert_eq!(hits.len(), 1);
        assert_eq!((hits[0].car, hits[0].other), (0, Target::Car(1)));
        assert!(hits[0].contact.impulse > 0.0);
        assert!(field.cars()[0].state().speed_mps < 11.9);
        assert!(field.cars()[1].state().speed_mps > 0.1);
        assert!(field.cars()[..2]
            .iter()
            .all(|c| c.state().yaw_rate_rps.abs() > 0.1));
        other.step(Controls::default());
        assert_eq!(field.cars()[2].state(), other.state());
    }

    #[test]
    fn a_minute_of_wall_pressure_reuses_one_step_of_events() {
        let barrier = wall();
        let mut field = Field::new(vec![Vehicle::default()], vec![barrier]).unwrap();
        let mut storage = None;
        let mut capacity = None;
        for _ in 0..60 * HZ {
            let hits = field.step(&[GAS]).unwrap();
            assert_eq!(hits.len(), 1);
            assert_eq!(hits[0].other, Target::Wall(0));
            assert!(hits[0].contact.impulse.is_finite() && hits[0].contact.impulse > 0.0);
            assert_eq!(*storage.get_or_insert(hits.as_ptr()), hits.as_ptr());
            // A buffer can grow in place without a change of address.
            let size = field.events.capacity();
            assert_eq!(*capacity.get_or_insert(size), size);
            let state = field.cars()[0].state();
            assert!(state.speed_mps < 1e-9 && state.x_m.abs() < 1e-9);
        }
        assert_eq!(field.walls[0], barrier);
        assert!(field.step(&[Controls::default()]).unwrap().is_empty());
    }

    #[test]
    fn ideal_two_columns_roll_just_below_seventy_kmh() {
        use crate::formation::Formation;
        let target = 70.0 / 3.6;
        let mut formation = Formation::new(&(1..=MAX_CARS).collect::<Vec<_>>()).unwrap();
        let cars = (0..MAX_CARS)
            .map(|i| {
                let mut car = Vehicle::rolling(target, 2).unwrap();
                car.place(-9.0 * (i / 2) as f64, 3.5 * (i % 2) as f64, 0.0);
                car
            })
            .collect();
        let mut field = Field::new(cars, vec![]).unwrap();
        for _ in 0..10 * HZ {
            let commands = formation.controls(field.cars(), true).unwrap();
            assert!(field.step(commands).unwrap().is_empty());
            let lead = field.cars()[0].state().x_m;
            for (i, car) in field.cars().iter().enumerate() {
                let state = car.state();
                assert!((69.8..=70.0).contains(&(state.speed_mps * 3.6)));
                assert!((lead - state.x_m - 9.0 * (i / 2) as f64).abs() < 1e-8);
            }
        }
    }

    #[test]
    fn invalid_layouts_and_controls_are_rejected_before_advancing() {
        assert!(Field::new(vec![], vec![]).is_err());
        assert!(Field::new(vec![Vehicle::default(); MAX_CARS + 1], vec![]).is_err());
        let mut bad = Vehicle::default();
        bad.place(f64::NAN, 0.0, 0.0);
        assert!(Field::new(vec![bad], vec![]).is_err());
        let mut moving = wall();
        moving.velocity[0] = 1.0;
        assert!(Field::new(vec![Vehicle::default()], vec![moving]).is_err());
        let car = Vehicle::rolling(20.0, 2).unwrap();
        let mut field = Field::new(vec![car.clone()], vec![]).unwrap();
        assert!(field.step(&[]).is_err());
        assert_eq!(field.cars()[0].state(), car.state());
    }
}
