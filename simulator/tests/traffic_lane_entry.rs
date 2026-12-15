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

#[test]
fn brake_for_a_row_partner_that_crosses_our_path_at_a_left_turn() {
    for station in [246., 258.] {
        check_turn_entry(station, 0.);
    }
}

#[test]
fn use_the_turn_rate_before_the_other_car_has_much_lateral_speed() {
    check_turn_entry(254., 0.2);
}

#[test]
fn keep_clear_when_a_car_beside_us_slows_and_moves_into_our_lane() {
    // Start level with the other car. It slows down and moves towards
    // us, then holds that velocity.
    for (station, speed, drift, ramp) in [
        (90., 17.8, 0.4, 1.),
        (200., 15., 1., 1.),
        (246., 13., 0.5, 1.),
        (246., 13., 0.2, 1.5),
    ] {
        check_partner(station, 0., ramp, speed, drift, false);
    }
}

#[test]
fn stay_clear_until_a_slower_partner_finishes_crossing_our_lane() {
    // The other car starts 0.8 m ahead. It slows to 13 m/s in one
    // second and continues towards our lane at 1.5 m/s.
    check_partner(90., 0.8, 1., 13., 1.5, false);
}

#[test]
fn limit_the_overlap_when_a_slower_car_turns_against_the_bend() {
    // These two paths still intersect. Limit the additional overlap
    // caused by a pace correction while the other car leaves its lane.
    for (lead, limit) in [(0., 1.62), (-0.2, 1.48)] {
        if let Some((tick, depth)) = partner_overlap(246., lead, 2., 15., 0.2, false) {
            assert!(
                depth <= limit,
                "lead {lead} m, overlap {depth} m at tick {tick}"
            );
        }
    }
}

#[test]
fn allow_for_a_car_that_starts_ahead_but_loses_its_lead() {
    for (lead, drift, ramp) in [(0.2, 1.5, 0.25), (1.5, 0.4, 0.5), (1.5, 1., 0.25)] {
        check_partner(246., lead, ramp, 13., drift, false);
    }
}

fn check_turn_entry(station: f64, turn_seconds: f64) {
    check_partner(station, 0.8, turn_seconds, 19., 0.5, true);
}

fn check_partner(station: f64, lead: f64, ramp: f64, speed: f64, drift: f64, steady: bool) {
    if let Some((tick, depth)) = partner_overlap(station, lead, ramp, speed, drift, steady) {
        panic!(
            "contact at tick {tick} after {station} m with a lead of {lead} m, overlap {depth} m"
        );
    }
}

fn partner_overlap(
    station: f64,
    lead: f64,
    ramp: f64,
    speed: f64,
    drift: f64,
    steady: bool,
) -> Option<(u32, f64)> {
    let course = ClosedCourse::mixed().unwrap();
    let mut field = AssignedField::new(&course, &[2]).unwrap();
    field.schedule_formation(0, 106_800 * u64::from(HZ) / 1000);
    let grid = field.cars()[0].motion;
    let (sin, cos) = grid.yaw_rad.sin_cos();
    let partner = |x: f64, y: f64, forward: f64, across: f64| Body {
        center: [
            grid.center[0] + x * cos - y * sin,
            grid.center[1] + x * sin + y * cos,
        ],
        velocity: [forward * cos - across * sin, forward * sin + across * cos],
        yaw: grid.yaw_rad + across.atan2(forward),
        inv_mass: 0.,
        inv_inertia: 0.,
        ..Vehicle::default().body()
    };

    // Start in the adjacent slot. Apply the specified lead before the first bend.
    let car = loop {
        assert!(
            field.tick() < u64::from(30 * HZ),
            "car did not reach the bend"
        );
        let car = field.cars()[0];
        if car.station_m >= station {
            break car;
        }
        let gain = 1. + lead / station;
        let other = partner(car.station_m * gain, 3.5, car.motion.speed_mps * gain, 0.);
        field
            .step_with_numbered_traffic(Phase::Formation, &[other], &[100])
            .unwrap();
    };

    // The first bend starts at 260 m. Use the same external motion
    // regardless of how our driver reacts to it.
    let initial = if steady { speed } else { car.motion.speed_mps };
    let at = |tick: u32| {
        let time = f64::from(tick) / f64::from(HZ);
        let fraction = if time < ramp { time / ramp } else { 1. };
        let elapsed = fraction * (time - 0.5 * ramp * fraction);
        let x = car.station_m + lead + initial * time + (speed - initial) * elapsed;
        let forward = initial + (speed - initial) * fraction;
        let across = -drift * fraction;
        let mut body = partner(x, 3.5 - drift * elapsed, forward, across);
        if time < ramp {
            body.yaw_rate = -drift * initial / (ramp * (forward * forward + across * across));
        }
        body
    };
    let mut peak = None;
    for tick in 0..8 * HZ {
        let local = field
            .step_with_numbered_traffic(Phase::Formation, &[at(tick)], &[100])
            .unwrap()[0];
        if tick == 0 && steady {
            assert!(local.controls.brake > 0.);
        }
        let mut body = Body {
            center: local.motion.center,
            velocity: local.velocity_mps,
            yaw: local.motion.yaw_rad,
            yaw_rate: local.state.yaw_rate_rps,
            ..Vehicle::default().body()
        };
        if let Some(contact) = resolve(&mut body, &mut at(tick + 1)).unwrap() {
            if peak.is_none_or(|(_, depth)| contact.penetration > depth) {
                peak = Some((tick, contact.penetration));
            }
        }
    }
    peak
}
