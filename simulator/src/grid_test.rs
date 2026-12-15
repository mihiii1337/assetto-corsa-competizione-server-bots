//! Run with `cargo run --release --locked --offline -- grid-test`.
//! Repeat the same standing start on a level straight with two slot orders.

use server_bots_sim::{
    dynamics::{State, Vehicle, HZ, WHEEL_RADIUS},
    field::Field,
    formation::{Formation, Start},
    motion::{MotionSink, Sample},
    road::Road,
    scene::start_grid,
};

const CARS: usize = 24;
const TICKS: u32 = 60 * HZ;
const HOLD: u32 = 3 * HZ;
const AT_SPEED: u32 = HOLD + 5 * HZ;
const TOLERANCE_M: f64 = 1e-7;

struct Grid<'a> {
    slots: &'a [u8],
    formation: Formation,
    field: Field,
    initial: Vec<State>,
    motion: MotionSink,
}

impl<'a> Grid<'a> {
    fn new(slots: &'a [u8]) -> Result<Self, String> {
        let order: Vec<_> = slots.iter().copied().map(usize::from).collect();
        let formation = Formation::new(&order)?;
        let cars = formation.cars(Start::Standing)?;
        let road = Road::new(&[[-110., 0.], [1200., 0.]], 3.)?;
        let (field, motion) = start_grid(&road, slots, cars)?;
        let cars = field.cars();
        let initial: Vec<_> = cars.iter().map(Vehicle::state).collect();
        for (&slot, &state) in slots.iter().zip(&initial) {
            let expected = State {
                x_m: -9.0 * f64::from((slot - 1) / 2),
                y_m: if slot % 2 == 1 { 1.75 } else { -1.75 },
                ..Vehicle::default().state()
            };
            if state != expected {
                return Err(format!(
                    "incorrect starting position or state in slot {slot}"
                ));
            }
        }
        Ok(Self {
            slots,
            formation,
            field,
            initial,
            motion,
        })
    }

    fn step(&mut self, tick: u32) -> Result<&[Sample], String> {
        let released = tick > HOLD;
        let commands = self.formation.controls(self.field.cars(), released)?;
        if !self.field.step(commands)?.is_empty() {
            return Err(format!("contact at tick {tick}"));
        }
        let cars = self.field.cars();
        let samples = self.motion.record(u64::from(tick), cars)?;
        if samples.len() != self.slots.len() {
            return Err(format!("incomplete grid at tick {tick}"));
        }
        let travel = cars[0].state().x_m - self.initial[0].x_m;
        let minimum = if tick >= AT_SPEED { 69.8 } else { 0.0 };
        for (i, sample) in samples.iter().enumerate() {
            let slot = self.slots[i];
            let start = self.initial[i];
            let state = cars[i].state();
            if sample.slot != slot
                || sample.tick != u64::from(tick)
                || sample.center != [state.x_m, state.y_m]
                || sample.yaw_rad != state.yaw_rad
                || sample.speed_mps != state.speed_mps
            {
                return Err(format!("invalid sample for slot {slot} at tick {tick}"));
            }
            if !released && (state != start || sample.wheel_rad != [0.0; 4]) {
                return Err(format!("slot {slot} moved before release at tick {tick}"));
            }
            let kmh = sample.speed_mps * 3.6;
            if !(minimum..=70.0).contains(&kmh) || (released && kmh == 0.0) {
                return Err(format!("slot {slot} at {kmh} km/h on tick {tick}"));
            }
            let distance = state.x_m - start.x_m;
            if (released && distance <= 0.0)
                || (distance - travel).abs() > TOLERANCE_M
                || state.y_m != start.y_m
                || state.yaw_rad != 0.0
            {
                return Err(format!("slot {slot} lost position at tick {tick}"));
            }
            if !sample
                .wheel_rad
                .iter()
                .all(|angle| (angle * WHEEL_RADIUS - distance).abs() <= TOLERANCE_M)
            {
                return Err(format!(
                    "invalid wheel travel in slot {slot} at tick {tick}"
                ));
            }
        }
        Ok(samples)
    }
}

fn compare<const N: usize>(first: [u8; N], second: [u8; N]) -> Result<f64, String> {
    let mut a = Grid::new(&first)?;
    let mut b = Grid::new(&second)?;
    let mut peak = 0.0_f64;
    for tick in 1..=TICKS {
        let reference = a.step(tick)?;
        for sample in b.step(tick)? {
            let slot = sample.slot;
            if reference.iter().find(|s| s.slot == slot) != Some(sample) {
                return Err(format!("different motion in slot {slot} at tick {tick}"));
            }
            peak = peak.max(sample.speed_mps * 3.6);
        }
    }
    Ok(peak)
}

pub fn run() -> Result<(), String> {
    let ordered = std::array::from_fn::<_, CARS, _>(|i| (i + 1) as u8);
    let shuffled = std::array::from_fn(|i| (1 + (7 * i + 1) % CARS) as u8);
    let peak = compare(ordered, shuffled)?;
    println!("Synthetic race grid | {CARS} cars, 2 slot orders, {TICKS} ticks each at {HZ} Hz");
    println!(
        "{} wheels on the road at the start | height {} m",
        4 * CARS,
        Road::HEIGHT_M
    );
    println!("3 s hold | 69.8 to 70 km/h after 5 s of driving | peak {peak:.4} km/h");
    println!("{} samples, 0 contacts", 2 * CARS * TICKS as usize);
    Ok(())
}

#[test]
fn sparse_slots_keep_their_rows_in_both_orders() {
    compare([1, 3, 24], [24, 1, 3]).unwrap();
}
