use server_bots_sim::{
    contact::{resolve, Body},
    dynamics::{Vehicle, HZ},
    race::{AssignedField, ClosedCourse},
    rolling::Phase,
};

// Positive lateral speed takes the observed car towards our lane.
// Mirror both the start position and the velocity for the second slot.
fn first_brake(slot: u8, lateral_speed: f64, first_tick: u32) -> Option<u32> {
    let course = ClosedCourse::mixed().unwrap();
    let mut field = AssignedField::new(&course, &[slot]).unwrap();
    field.schedule_formation(0, u64::from(15 * HZ));
    let grid = field.cars()[0].motion;
    for _ in 0..first_tick {
        field.step(Phase::Formation).unwrap();
    }

    // On Mixed, slot 1 starts 1.75 m left of centre. At 4 s, the
    // observed car is at station 64.8 m, 3.75 m right of centre.
    let side = if slot == 1 { 1. } else { -1. };
    let across = side * lateral_speed;
    let (sin, cos) = grid.yaw_rad.sin_cos();
    let observation = |tick: u32| {
        let t = f64::from(tick) / f64::from(HZ) - 4.;
        let x = 64.8 + 16. * t;
        let y = -side * 5.5 + across * t;
        Body {
            center: [
                grid.center[0] + x * cos - y * sin,
                grid.center[1] + x * sin + y * cos,
            ],
            velocity: [16. * cos - across * sin, 16. * sin + across * cos],
            yaw: grid.yaw_rad + across.atan2(16.),
            inv_mass: 0.,
            inv_inertia: 0.,
            ..Vehicle::default().body()
        }
    };

    let mut brake = None;
    let mut overlap = 0_f64;
    for tick in first_tick..8 * HZ {
        let car = field
            .step_with_traffic(Phase::Formation, &[observation(tick)])
            .unwrap()[0];
        if car.controls.brake > 0. {
            brake.get_or_insert(tick);
        }
        // Compare both cars at the end of the step. Use a copy with the
        // vehicle's mass so the contact check can detect an overlap.
        let mut local = Body {
            center: car.motion.center,
            velocity: car.velocity_mps,
            yaw: car.motion.yaw_rad,
            yaw_rate: car.state.yaw_rate_rps,
            ..Vehicle::default().body()
        };
        if let Some(hit) = resolve(&mut local, &mut observation(tick + 1)).unwrap() {
            overlap = overlap.max(hit.penetration);
        }
    }
    assert_eq!(
        overlap, 0.,
        "slot {slot}, traffic from tick {first_tick}, maximum overlap {overlap} m"
    );
    brake
}

fn check_lane_entry(slot: u8) {
    // The other car can be visible from the start or first appear at 4 s.
    // At 5 s the centres of the cars are still 3 m apart laterally.
    for first in [4 * HZ, 0] {
        let tick = first_brake(slot, 2.5, first).expect("no brake for the merging car");
        assert!(tick < 5 * HZ, "slot {slot} first braked at tick {tick}");
    }
}

#[test]
fn brake_before_a_slower_car_enters_from_the_right() {
    check_lane_entry(1);
}

#[test]
fn brake_before_a_slower_car_enters_from_the_left() {
    check_lane_entry(2);
}

#[test]
fn no_brake_for_parallel_or_departing_traffic() {
    for slot in [1, 2] {
        for speed in [0., -2.5] {
            assert_eq!(
                first_brake(slot, speed, 4 * HZ),
                None,
                "slot {slot}, {speed} m/s"
            );
        }
    }
}
