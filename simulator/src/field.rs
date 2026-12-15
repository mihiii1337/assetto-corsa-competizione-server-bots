//! A small offline field with discrete, single-pass contact resolution.
//! Each car pair is visited once in index order, followed by static walls.
//! Deep pileups can require further steps to separate.

use crate::contact::{resolve, Body, Contact};
use crate::dynamics::{Controls, Vehicle};

const MAX_CARS: usize = 24;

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

pub struct Field {
    cars: Vec<Vehicle>,
    walls: Vec<Body>,
    next: Vec<Vehicle>,
    bodies: Vec<Body>,
    events: Vec<FieldContact>,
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
            walls,
            bodies,
            events: Vec::new(),
        })
    }

    pub fn cars(&self) -> &[Vehicle] {
        &self.cars
    }

    /// Advance one 400 Hz tick and return contacts for just this step.
    /// The reusable buffer holds at most one entry per pair. A failed
    /// step leaves the externally visible vehicle states unchanged.
    pub fn step(&mut self, controls: &[Controls]) -> Result<&[FieldContact], String> {
        if controls.len() != self.cars.len() {
            return Err("expected one set of controls per car".into());
        }
        self.events.clear();
        self.next.clone_from_slice(&self.cars);
        for (i, (car, &command)) in self.next.iter_mut().zip(controls).enumerate() {
            car.step(command);
            self.bodies[i] = car.body();
            if !self.bodies[i].valid() {
                return Err(format!("invalid motion for car {i}"));
            }
        }

        let mut changed = [false; MAX_CARS];
        for i in 0..self.bodies.len() {
            let (left, right) = self.bodies.split_at_mut(i + 1);
            let a = &mut left[i];
            for (offset, b) in right.iter_mut().enumerate() {
                if !overlap_possible(a, b) {
                    continue;
                }
                if let Some(contact) = resolve(a, b)? {
                    let j = i + 1 + offset;
                    changed[i] = true;
                    changed[j] = true;
                    self.events.push(FieldContact {
                        car: i,
                        other: Target::Car(j),
                        contact,
                    });
                }
            }
        }
        for (i, a) in self.bodies.iter_mut().enumerate() {
            for (j, wall) in self.walls.iter().enumerate() {
                if !overlap_possible(a, wall) {
                    continue;
                }
                let mut fixed = *wall;
                if let Some(contact) = resolve(a, &mut fixed)? {
                    changed[i] = true;
                    self.events.push(FieldContact {
                        car: i,
                        other: Target::Wall(j),
                        contact,
                    });
                }
            }
            // Skip the velocity frame round trip entirely for untouched cars.
            if changed[i] {
                self.next[i].apply_body(*a);
            }
        }
        std::mem::swap(&mut self.cars, &mut self.next);
        Ok(&self.events)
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
        for _ in 0..60 * HZ {
            let hits = field.step(&[GAS]).unwrap();
            assert_eq!(hits.len(), 1);
            assert_eq!(hits[0].other, Target::Wall(0));
            assert!(hits[0].contact.impulse.is_finite() && hits[0].contact.impulse > 0.0);
            assert_eq!(*storage.get_or_insert(hits.as_ptr()), hits.as_ptr());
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
