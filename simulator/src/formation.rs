//! Synthetic two-column grid and straight-line speed controller.
//! The caller assigns one slot per vehicle and controls the release signal. This
//! experiment has no session protocol, track geometry or traffic decisions.

use crate::dynamics::{Controls, Vehicle};

pub const TARGET_KMH: f64 = 70.0;
pub(crate) const ROW_M: f64 = 9.0;
pub(crate) const OFFSET_M: f64 = 1.75;
const TARGET_MPS: f64 = TARGET_KMH / 3.6;
const MAX_CARS: usize = 24;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Start {
    /// Cars begin stopped. Keep the release signal false to hold the grid.
    Standing,
    /// Initialize an already moving test field at the target speed.
    Rolling,
}

pub struct Formation {
    slots: Vec<usize>,
    commands: Vec<Controls>,
}

impl Formation {
    /// Supply unique slots in 1..=24 in vehicle order. Gaps are preserved
    /// for drivers outside this field. For example, [3, 15, 24] places
    /// three vehicles in rows 2, 8 and 12.
    pub fn new(slot_by_car: &[usize]) -> Result<Self, String> {
        let n = slot_by_car.len();
        if !(1..=MAX_CARS).contains(&n) {
            return Err(format!("expected 1 to {MAX_CARS} assigned slots"));
        }
        let mut seen = [false; MAX_CARS];
        for &slot in slot_by_car {
            if !(1..=MAX_CARS).contains(&slot) {
                return Err(format!("slot {slot} outside 1..={MAX_CARS}"));
            }
            if seen[slot - 1] {
                return Err(format!("duplicate slot {slot}"));
            }
            seen[slot - 1] = true;
        }
        Ok(Self {
            slots: slot_by_car.to_vec(),
            commands: vec![Controls::default(); n],
        })
    }

    pub fn slots(&self) -> &[usize] {
        &self.slots
    }

    /// Create the initial poses once. Odd slots start on the left. Row
    /// spacing is 9 m and column spacing is 3.5 m in this artificial grid.
    pub fn cars(&self, start: Start) -> Result<Vec<Vehicle>, String> {
        let prototype = match start {
            Start::Standing => Vehicle::default(),
            Start::Rolling => Vehicle::rolling(TARGET_MPS, 2)?,
        };
        Ok(self
            .slots
            .iter()
            .map(|&slot| {
                let row = (slot - 1) / 2;
                let y = if slot % 2 == 1 { OFFSET_M } else { -OFFSET_M };
                let mut car = prototype.clone();
                car.place(-ROW_M * row as f64, y, 0.0);
                car
            })
            .collect())
    }

    /// Send brake hold until released, then regulate speed independently.
    /// The controller cannot reset pose or velocity. It assumes a clear,
    /// level straight and cannot recover spacing after an obstruction.
    pub fn controls(&mut self, cars: &[Vehicle], released: bool) -> Result<&[Controls], String> {
        if cars.len() != self.slots.len() {
            return Err("expected one vehicle per assigned slot".into());
        }
        for (out, car) in self.commands.iter_mut().zip(cars) {
            let error = TARGET_MPS - car.state().speed_mps;
            if !error.is_finite() {
                return Err("invalid vehicle speed".into());
            }
            *out = if released {
                Controls {
                    // Keep the speed loss from closed-throttle drag below
                    // 0.2 km/h during the controlled rolling start.
                    throttle: (5.0 * error).clamp(0.0, 1.0),
                    brake: (-error).clamp(0.0, 1.0),
                    steer: 0.0,
                }
            } else {
                Controls {
                    brake: 1.0,
                    ..Controls::default()
                }
            };
        }
        Ok(&self.commands)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamics::HZ;
    use crate::field::Field;

    #[test]
    fn reversed_and_shuffled_slots_keep_input_order() {
        for slots in [[5, 4, 3, 2, 1], [2, 3, 5, 1, 4]] {
            let formation = Formation::new(&slots).unwrap();
            let cars = formation.cars(Start::Standing).unwrap();
            let expected = [
                (0.0, 1.75),
                (0.0, -1.75),
                (-9.0, 1.75),
                (-9.0, -1.75),
                (-18.0, 1.75),
            ];
            for (car, slot) in cars.iter().zip(slots) {
                let s = car.state();
                assert_eq!((s.x_m, s.y_m), expected[slot - 1]);
                assert_eq!(s.speed_mps, 0.0);
            }
            assert_eq!(formation.slots(), &slots);
        }
    }

    #[test]
    fn sparse_slots_preserve_rows_and_vehicle_order_without_filling_gaps() {
        let slots = [24, 3, 15];
        let mut grid = Formation::new(&slots).unwrap();
        assert_eq!(grid.slots(), &slots);
        for start in [Start::Standing, Start::Rolling] {
            let cars = grid.cars(start).unwrap();
            assert_eq!(cars.len(), slots.len());
            assert_eq!(cars[0].body().center, [-99.0, -1.75]);
            assert_eq!(cars[1].body().center, [-9.0, 1.75]);
            assert_eq!(cars[2].body().center, [-63.0, 1.75]);
            assert_eq!(grid.controls(&cars, true).unwrap().len(), slots.len());
        }
    }

    #[test]
    fn a_single_vehicle_can_take_the_last_slot() {
        let grid = Formation::new(&[24]).unwrap();
        let cars = grid.cars(Start::Standing).unwrap();
        assert_eq!(cars.len(), 1);
        assert_eq!(cars[0].body().center, [-99.0, -1.75]);
    }

    #[test]
    fn held_until_release_then_approaches_target_from_below() {
        let slots = [
            8, 2, 21, 12, 4, 24, 16, 9, 5, 7, 10, 3, 13, 23, 11, 1, 6, 15, 17, 14, 20, 18, 22, 19,
        ];
        let mut grid = Formation::new(&slots).unwrap();
        let initial = grid.cars(Start::Standing).unwrap();
        let mut field = Field::new(initial.clone(), vec![]).unwrap();
        for tick in 0..8 * HZ {
            let released = tick >= 2 * HZ;
            let commands = grid.controls(field.cars(), released).unwrap();
            if !released {
                assert!(commands.iter().all(|c| c.throttle == 0.0 && c.brake == 1.0));
            }
            assert!(field.step(commands).unwrap().is_empty());
            for (car, start) in field.cars().iter().zip(&initial) {
                let s = car.state();
                if !released {
                    assert_eq!(s, start.state());
                }
                assert!(s.speed_mps * 3.6 <= TARGET_KMH);
                if tick >= 7 * HZ {
                    assert!(s.speed_mps * 3.6 >= 69.8);
                }
            }
        }
    }

    #[test]
    fn each_car_gets_its_own_speed_command() {
        let mut grid = Formation::new(&[2, 1]).unwrap();
        let cars = [Vehicle::default(), Vehicle::rolling(22.0, 2).unwrap()];
        let controls = grid.controls(&cars, true).unwrap();
        assert!(controls[0].throttle > 0.0 && controls[0].brake == 0.0);
        assert!(controls[1].throttle == 0.0 && controls[1].brake > 0.0);
    }

    #[test]
    fn malformed_assignments_and_wrong_field_size_are_rejected() {
        for bad in [
            &[][..],
            &[0],
            &[25],
            &[1, 1],
            &[3, 15, 24, 15],
            &[usize::MAX],
            &[1; 25],
        ] {
            assert!(Formation::new(bad).is_err());
        }
        let mut grid = Formation::new(&[1, 2]).unwrap();
        assert!(grid.controls(&[Vehicle::default()], true).is_err());
    }
}
