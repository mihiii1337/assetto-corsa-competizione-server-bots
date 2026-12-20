//! Project each constraint in turn. First correct the positions, then
//! solve the speeds. Keep the same pre-impact speeds for new contacts.
use super::{overlap_possible, Body, FieldContact, Target, MAX_CARS};
use crate::contact::Constraint;

const MAX_PASSES: usize = 128;

#[derive(Default)]
pub(super) struct Solver {
    pairs: Vec<Pair>,
    cars_seen: [u32; MAX_CARS],
    walls_seen: Vec<u32>,
}

struct Pair {
    car: usize,
    other: Target,
    plane: Constraint,
}

impl Pair {
    fn apply(
        &mut self,
        bodies: &mut [Body],
        walls: &[Body],
        update: fn(&mut Constraint, &mut Body, &mut Body) -> Result<f64, String>,
    ) -> Result<f64, String> {
        match self.other {
            Target::Car(j) => {
                let [a, b] = bodies
                    .get_disjoint_mut([self.car, j])
                    .expect("distinct pair");
                update(&mut self.plane, a, b)
            }
            Target::Wall(j) => {
                let mut fixed = walls[j];
                update(&mut self.plane, &mut bodies[self.car], &mut fixed)
            }
        }
    }

    fn report(&self) -> FieldContact {
        let mut contact = self.plane.contact;
        if let Target::Car(j) = self.other {
            if self.car > j {
                contact.normal = contact.normal.map(|v| -v);
                return FieldContact {
                    car: j,
                    other: Target::Car(self.car),
                    contact,
                };
            }
        }
        FieldContact {
            car: self.car,
            other: self.other,
            contact,
        }
    }
}

impl Solver {
    fn add(&mut self, car: usize, other: Target, a: &Body, b: &Body) -> Result<(), String> {
        let seen = match other {
            Target::Car(j) => &mut self.cars_seen[j],
            Target::Wall(j) => &mut self.walls_seen[j],
        };
        let bit = 1_u32 << car;
        if *seen & bit == 0 && overlap_possible(a, b) {
            if let Some(plane) = Constraint::new(a, b)? {
                *seen |= bit;
                self.pairs.push(Pair { car, other, plane });
            }
        }
        Ok(())
    }

    fn collect(
        &mut self,
        bodies: &[Body],
        walls: &[Body],
        order: &[usize],
        heights_m: &[f64; MAX_CARS],
    ) -> Result<(), String> {
        for (k, &i) in order.iter().enumerate() {
            for &j in &order[k + 1..] {
                // Use a conservative gap for separate road levels. A slope
                // of 20% across a 5 m car gives only 1 m of height change.
                if (heights_m[i] - heights_m[j]).abs() > 3. {
                    continue;
                }
                self.add(i, Target::Car(j), &bodies[i], &bodies[j])?;
            }
        }
        for &i in order {
            for (j, wall) in walls.iter().enumerate() {
                self.add(i, Target::Wall(j), &bodies[i], wall)?;
            }
        }
        Ok(())
    }

    pub(super) fn solve(
        &mut self,
        bodies: &mut [Body],
        walls: &[Body],
        events: &mut Vec<FieldContact>,
        heights_m: &[f64; MAX_CARS],
    ) -> Result<[bool; MAX_CARS], String> {
        let mut changed = [false; MAX_CARS];
        self.pairs.clear();
        self.cars_seen.fill(0);
        self.walls_seen.clear();
        self.walls_seen.resize(walls.len(), 0);
        // Do not let the roster order decide which car gets the first
        // correction. Keep the physical order fixed for the whole step.
        let mut indices: [usize; MAX_CARS] = std::array::from_fn(|i| i);
        let order = &mut indices[..bodies.len()];
        order.sort_unstable_by(|&i, &j| {
            let (a, b) = (&bodies[i], &bodies[j]);
            a.center[0]
                .total_cmp(&b.center[0])
                .then_with(|| a.center[1].total_cmp(&b.center[1]))
                .then_with(|| a.yaw.total_cmp(&b.yaw))
                .then_with(|| a.velocity[0].total_cmp(&b.velocity[0]))
                .then_with(|| a.velocity[1].total_cmp(&b.velocity[1]))
                .then_with(|| a.yaw_rate.total_cmp(&b.yaw_rate))
        });
        self.collect(bodies, walls, order, heights_m)?;
        if self.pairs.is_empty() {
            return Ok(changed);
        }
        let initial = self.pairs.len();
        // A correction can push a car into a neighbour or wall that it
        // only touched at the start. Find those contacts before applying
        // any impulses. Keep the original plane for each existing pair.
        for pass in 0..MAX_PASSES {
            let count = self.pairs.len();
            let mut movement = 0.0_f64;
            for pair in &mut self.pairs {
                movement = movement.max(pair.apply(bodies, walls, Constraint::separate)?);
            }
            if pass + 1 < MAX_PASSES {
                self.collect(bodies, walls, order, heights_m)?;
            }
            if self.pairs.len() == count && (movement < 1e-10 || count == 1) {
                break;
            }
        }
        // Always keep the overlaps from the free step. A secondary
        // contact can be temporary. Drop it if the final rectangles
        // have a gap. Retain the order of the other constraints.
        let mut keep = initial;
        for j in initial..self.pairs.len() {
            let pair = &self.pairs[j];
            let other = match pair.other {
                Target::Car(k) => &bodies[k],
                Target::Wall(k) => &walls[k],
            };
            if Constraint::still_touching(&bodies[pair.car], other)? {
                self.pairs.swap(j, keep);
                keep += 1;
            }
        }
        self.pairs.truncate(keep);
        for _ in 0..MAX_PASSES {
            let mut speed_change = 0.0_f64;
            for pair in &mut self.pairs {
                speed_change = speed_change.max(pair.apply(bodies, walls, Constraint::impulse)?);
            }
            if speed_change < 1e-10 || self.pairs.len() == 1 {
                break;
            }
        }
        for pair in &self.pairs {
            changed[pair.car] = true;
            if let Target::Car(j) = pair.other {
                changed[j] = true;
            }
            events.push(pair.report());
        }
        events.sort_unstable_by_key(|hit| match hit.other {
            Target::Car(j) => (0, hit.car, j),
            Target::Wall(j) => (1, hit.car, j),
        });
        Ok(changed)
    }
}
