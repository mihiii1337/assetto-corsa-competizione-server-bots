//! Give the start signal when the pole car completes one formation lap.
use crate::test_course::{course, station, LAP_M};
use server_bots_sim::{
    dynamics::{HZ, WHEEL_RADIUS},
    motion::Sample,
    road::Road,
    rolling::{Phase, RollingField},
};

const CARS: usize = 24;
const HOLD: u32 = 3 * HZ;

// The last rows can still be on the previous lap.
fn difference(m: f64) -> f64 {
    (m + 0.5 * LAP_M).rem_euclid(LAP_M) - 0.5 * LAP_M
}

fn wheels_match(last: &Sample, car: &Sample) -> bool {
    let start = last.wheel_centers();
    let end = car.wheel_centers();
    (0..4).all(|i| {
        let distance = (end[i][0] - start[i][0]).hypot(end[i][1] - start[i][1]);
        let rolled = (car.wheel_rad[i] - last.wheel_rad[i]) * WHEEL_RADIUS;
        rolled > 0. && (rolled - distance).abs() < 1e-8
    })
}

fn green(field: &mut RollingField) -> Result<f64, String> {
    let mut previous = field.samples().to_vec();
    let mut minimum = f64::INFINITY;
    for tick in 1..=5 * HZ {
        field.step(Phase::Green)?;
        if field.samples().len() != CARS {
            return Err("incomplete field after green".into());
        }
        for (i, (last, car)) in previous.iter_mut().zip(field.samples()).enumerate() {
            let dx = car.center[0] - last.center[0];
            let dy = car.center[1] - last.center[1];
            let travel = (car.speed_mps + last.speed_mps) * 0.5 / f64::from(HZ);
            let dv = car.speed_mps - last.speed_mps;
            if car.slot != last.slot
                || car.tick != last.tick + 1
                || dx <= 0.0
                || (dx.hypot(dy) - travel).abs() > 1e-4
                || dv.abs() > 0.1
                || (car.yaw_rad - last.yaw_rad).abs() > 0.01
                || !wheels_match(last, car)
                || (tick <= HZ && field.commands()[i].brake != 0.0)
                || (tick == 1 && dv <= 0.0)
                || (tick == HZ && car.speed_mps * 3.6 <= 70.0)
                || (tick == 5 * HZ && car.center[0] <= 0.)
            {
                return Err(format!(
                    "invalid motion in slot {} at green tick {tick}",
                    car.slot
                ));
            }
            if tick == HZ {
                minimum = minimum.min(car.speed_mps * 3.6);
            }
            *last = *car;
        }
    }
    Ok(minimum)
}

fn lap(side: f64, slots: [u8; CARS]) -> Result<(), String> {
    let centre = course(side);
    let road = Road::new(&centre, 5.0)?;
    let mut field = RollingField::new(&slots, &centre, 140.0, &road)?;
    let pole = slots.iter().position(|&s| s == 1).ok_or("no pole car")?;
    let slot22 = slots.iter().position(|&s| s == 22).ok_or("no slot 22")?;
    let slot24 = slots.iter().position(|&s| s == 24).ok_or("no slot 24")?;
    let mut min_gap = f64::INFINITY;
    let mut max_gap = 0_f64;
    let mut last_x = 0.0;
    let mut distance = 0.0;
    let (mut lane, mut row, mut peak) = (0_f64, 0_f64, 0_f64);
    let (mut slow, mut fast, mut gas_min, mut gas_max, mut brake) =
        (70_f64, 0_f64, 1_f64, 0_f64, 0_f64);
    for tick in 0..=120 * HZ {
        if tick != 0 {
            field.step(if tick <= HOLD {
                Phase::Hold
            } else {
                Phase::Formation
            })?;
        }
        let cars = field.samples();
        if cars.len() != CARS || (tick != 0 && field.commands().len() != CARS) {
            return Err(format!("incomplete field at tick {tick}"));
        }
        let [x, y] = cars[pole].center;
        let lead = station(x, y, side).0;
        let advance = difference(lead - distance);
        // Allow for the shorter inside lane when measuring along the centre.
        if !(-1e-6..=21.0 / f64::from(HZ)).contains(&advance) {
            return Err(format!("pole car moved {advance} m at tick {tick}"));
        }
        distance += advance;
        let approach = distance >= LAP_M - 100.0;
        if approach {
            let gap = cars[slot22].center[0] - cars[slot24].center[0];
            if !(8.0..=10.0).contains(&gap) {
                return Err(format!(
                    "incorrect gap from slot 22 to slot 24 at tick {tick}"
                ));
            }
            min_gap = min_gap.min(gap);
            max_gap = max_gap.max(gap);
        }
        for (i, car) in cars.iter().enumerate() {
            let slot = slots[i];
            let back = 9.0 * f64::from((slot - 1) / 2);
            let offset = if slot % 2 == 1 { 1.75 } else { -1.75 };
            let [cx, cy] = car.center;
            let kmh = car.speed_mps * 3.6;
            if car.slot != slot || car.tick != u64::from(tick) || !(0.0..=70.0).contains(&kmh) {
                return Err(format!(
                    "invalid slot, time or speed at tick {tick} in slot {slot}, {car:?}"
                ));
            }
            if tick <= HOLD
                && ((cx + back).hypot(cy - offset) > 1e-6
                    || kmh != 0.0
                    || car.yaw_rad != 0.0
                    || car.wheel_rad != [0.0; 4])
            {
                return Err(format!("incorrect grid pose in slot {slot} at tick {tick}"));
            }
            let (s, lateral) = station(cx, cy, side);
            lane = lane.max((lateral - offset).abs());
            row = row.max(difference(s + back - lead).abs());
            peak = peak.max(kmh);
            if lane > 0.5 || row > 1.0 {
                return Err(format!(
                    "slot {slot} at tick {tick}, lane error {lane} m, row error {row} m"
                ));
            }
            if approach {
                let cmd = field.commands()[i];
                if kmh < 69.8 || cmd.brake != 0.0 {
                    return Err(format!("slot {slot} at tick {tick}, {kmh} km/h, {cmd:?}"));
                }
                if slot >= 23 {
                    slow = slow.min(kmh);
                    fast = fast.max(kmh);
                    gas_min = gas_min.min(cmd.throttle);
                    gas_max = gas_max.max(cmd.throttle);
                    brake = brake.max(cmd.brake);
                }
            }
        }
        if approach && last_x < 0.0 && x >= 0.0 {
            let minimum = green(&mut field)?;
            let direction = if side > 0.0 { "Left" } else { "Right" };
            println!("{direction} turns | green at tick {tick} | peak {peak:.3} km/h | minimum 1 s after green {minimum:.2} km/h");
            println!("Max lane error {lane:.3} m | max row error {row:.3} m | 0 contacts");
            println!("Slot 24 to slot 22 | {min_gap:.3} to {max_gap:.3} m on approach | all cars past the line within 5 s of green");
            println!("Last 100 m, slots 23 and 24 | {slow:.3} to {fast:.3} km/h | throttle {gas_min:.3} to {gas_max:.3} | peak brake {brake:.3}");
            return Ok(());
        }
        last_x = x;
    }
    Err("pole car did not complete the formation lap in time".into())
}

pub fn run() -> Result<(), String> {
    println!("Synthetic formation | {CARS} cars | 3 s hold | {LAP_M:.2} m per lap");
    let mut slots = std::array::from_fn(|i| (i + 1) as u8);
    lap(1.0, slots)?;
    slots.reverse();
    lap(-1.0, slots)
}

#[test]
fn a_forward_jump_in_one_wheel_fails_the_green_check() {
    let last = Sample {
        slot: 24,
        tick: 400,
        center: [0., 0.],
        yaw_rad: 0.,
        speed_mps: 19.,
        wheel_rad: [3500.; 4],
    };
    let travel = last.speed_mps / f64::from(HZ);
    let mut car = Sample {
        tick: 401,
        center: [travel, 0.],
        wheel_rad: [3500. + travel / WHEEL_RADIUS; 4],
        ..last
    };
    assert!(wheels_match(&last, &car));
    car.wheel_rad[3] += 0.1;
    assert!(!wheels_match(&last, &car));
}
