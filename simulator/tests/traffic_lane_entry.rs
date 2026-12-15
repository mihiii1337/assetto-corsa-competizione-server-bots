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

#[test]
fn keep_the_body_clear_of_a_parked_car_on_a_bend() {
    let course = ClosedCourse::mixed().unwrap();
    // At these two bends the car body crosses the 0.5 m margin of
    // the planned lane. The second bend changes direction.
    for (slot, center, yaw) in [
        (2, [391.49601036432193, -130.8048734975679], 0.52),
        (
            24,
            [401.6262431725236, 70.09199072101268],
            1.294487321557622,
        ),
    ] {
        let mut field = AssignedField::new(&course, &[slot]).unwrap();
        field.schedule_formation(0, u64::from(HZ));
        let parked = Body {
            center,
            yaw,
            inv_mass: 0.,
            inv_inertia: 0.,
            ..Vehicle::default().body()
        };
        let mut peak = 0_f64;
        for tick in 0..30 * HZ {
            let phase = if tick < HZ {
                Phase::Formation
            } else {
                Phase::Green
            };
            let car = field.step_with_traffic(phase, &[parked]).unwrap()[0];
            peak = peak.max(car.state.speed_mps);
            let mut local = Body {
                center: car.motion.center,
                velocity: car.velocity_mps,
                yaw: car.motion.yaw_rad,
                yaw_rate: car.state.yaw_rate_rps,
                ..Vehicle::default().body()
            };
            let mut other = parked;
            assert!(
                resolve(&mut local, &mut other).unwrap().is_none(),
                "slot {slot}, tick {tick}"
            );
        }
        let stopped = field.cars()[0];
        assert!(peak > 25.);
        assert_eq!(stopped.state.speed_mps, 0.);
        let [x, y] = stopped.motion.center;
        assert!((x - center[0]).hypot(y - center[1]) < 9.);
        for _ in 0..2 * HZ {
            field.step(Phase::Green).unwrap();
        }
        assert!(field.cars()[0].station_m > stopped.station_m + 8.);
    }
}
