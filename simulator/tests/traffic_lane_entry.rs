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
fn stay_clear_when_a_partner_falls_behind_on_a_straight() {
    // Braking after the centres pass can keep the local car in the
    // path of the other car as it slows and crosses behind us.
    for (lead, ramp, speed) in [
        (-0.8, 1., 13.),
        (0., 1., 13.),
        (0.2, 0.5, 13.),
        (-0.2, 0.5, 14.),
        (-1.2, 1., 14.),
        (1., 1., 11.),
    ] {
        check_partner(90., lead, ramp, speed, 1.5, false);
    }
    check_partner(200., 0.8, 0.5, 13., 1., false);
}

#[test]
fn release_the_brake_as_the_other_car_keeps_slowing() {
    // Our own braking can hide how quickly the other car is slowing.
    // Keep testing until the other car has passed behind us.
    for (lead, ramp, speed, drift) in [
        (1.2, 1.25, 10., 1.5),
        (0.8, 1.25, 11., 1.6),
        (1.4, 1.5, 8., 1.5),
        (1.2, 1.5, 8., 1.75),
        (0.4, 1.25, 13., 1.5),
        (0.41, 1.5, 13.75, 1.4),
    ] {
        check_partner(90., lead, ramp, speed, drift, false);
    }
}

#[test]
fn release_the_brake_when_the_inside_car_slows_at_the_bend_exit() {
    for station in [395., 400.] {
        check_partner(station, 0.4, 1.25, 13., 1.5, false);
    }
}

#[test]
fn stay_clear_until_a_slower_partner_finishes_crossing_our_lane() {
    // The other car starts 0.8 m ahead. It slows for one second
    // and then crosses our lane at a constant velocity.
    for (station, speed, drift) in [(90., 13., 1.5), (200., 13., 1.5), (246., 15., 1.)] {
        check_partner(station, 0.8, 1., speed, drift, false);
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
    let peak = partner_overlap(station, lead, ramp, speed, drift, steady);
    assert_eq!(
        peak, 0.,
        "contact after {station} m with a lead of {lead} m"
    );
}

#[test]
fn keep_the_brake_on_until_the_inside_car_clears_the_bend_entry() {
    let left = ClosedCourse::mixed().unwrap();
    let points = left
        .outline()
        .iter()
        .map(|[x, y]| [*x, -*y])
        .collect::<Vec<_>>();
    let right = ClosedCourse::new(&points, [100., 800., 1415.]).unwrap();
    for (course, outside) in [(&left, 2), (&right, 1)] {
        for slot in [1, 2] {
            // Lead, time to change speed, final speed, inward speed.
            // The first three examples caused contact in issue 38.
            for (change, first, duration) in [
                ((-0.2, 2., 15., 0.2), Some(291), 400..=520),
                ((0., 2., 15., 0.2), Some(287), 400..=520),
                ((0.2, 0.25, 15., 1.5), Some(0), 400..=520),
                ((-0.2, 0.5, 15., 0.2), None, 0..=0),
                ((0., 0.5, 15., 0.2), None, 0..=0),
                ((0.2, 0.25, 13., 1.5), Some(0), 1..=20),
                ((0.2, 0.5, 15., 1.5), Some(0), 400..=520),
                ((0.8, 0.25, 15., 1.5), Some(0), 400..=520),
            ] {
                let result = run_partner(course, slot, 246., change, false);
                assert_eq!(
                    result.peak, 0.,
                    "outside {outside}, slot {slot}, {change:?}"
                );
                if slot == outside {
                    assert_eq!(result.first, first, "slot {slot}, {change:?}");
                    assert!(
                        duration.contains(&result.ticks),
                        "slot {slot}, {change:?}, brake ticks {}",
                        result.ticks
                    );
                }
            }
        }
    }
}

#[test]
fn limit_existing_overlap_when_the_other_car_slows() {
    // These inputs still produce contact on main. Keep the limits from
    // 9490faf, rounded up to the next millimetre. See issue 38.
    for (station, lead, ramp, speed, drift, limit) in [
        (90., -0.8, 1., 15., 1.5, 0.039),
        (90., 0., 1., 15., 1.5, 0.249),
        (90., -0.8, 1., 17.8, 1.5, 1.253),
        (90., 0., 1., 17.8, 1.5, 1.654),
    ] {
        let peak = partner_overlap(station, lead, ramp, speed, drift, false);
        assert!(
            peak <= limit,
            "overlap {peak} m after {station} m, lead {lead} m"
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
) -> f64 {
    let course = ClosedCourse::mixed().unwrap();
    run_partner(&course, 2, station, (lead, ramp, speed, drift), steady).peak
}

#[derive(Default)]
struct CrossingResult {
    peak: f64,
    first: Option<u32>,
    ticks: u32,
}

fn run_partner(
    course: &ClosedCourse,
    slot: u8,
    station: f64,
    change: (f64, f64, f64, f64),
    steady: bool,
) -> CrossingResult {
    let (lead, ramp, speed, drift) = change;
    let side = if slot == 2 { 1. } else { -1. };
    let drift = side * drift;
    let mut field = AssignedField::new(course, &[slot]).unwrap();
    field.schedule_formation(0, 106_800 * u64::from(HZ) / 1000);
    let grid = field.cars()[0].motion;
    let partner =
        |origin: server_bots_sim::motion::Sample, x: f64, y: f64, forward: f64, across: f64| {
            let (sin, cos) = origin.yaw_rad.sin_cos();
            Body {
                center: [
                    origin.center[0] + x * cos - y * sin,
                    origin.center[1] + x * sin + y * cos,
                ],
                velocity: [forward * cos - across * sin, forward * sin + across * cos],
                yaw: origin.yaw_rad + across.atan2(forward),
                inv_mass: 0.,
                inv_inertia: 0.,
                ..Vehicle::default().body()
            }
        };

    // The first bend starts at 260 m. For the exit tests, follow the
    // local car through that bend before starting the lane change.
    let exit = station > 260.;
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
        let forward = car.motion.speed_mps * gain;
        let other = if exit {
            let mut body = partner(
                car.motion,
                car.station_m * (lead / station),
                side * 3.5,
                forward,
                0.,
            );
            body.yaw_rate = car.state.yaw_rate_rps;
            body
        } else {
            partner(grid, car.station_m * gain, side * 3.5, forward, 0.)
        };
        field
            .step_with_numbered_traffic(Phase::Formation, &[other], &[100])
            .unwrap();
    };

    // Keep the external motion independent of the driver's response.
    let (origin, start) = if exit {
        (car.motion, lead)
    } else {
        (grid, car.station_m + lead)
    };
    let initial = if steady { speed } else { car.motion.speed_mps };
    let at = |tick: u32| {
        let time = f64::from(tick) / f64::from(HZ);
        let fraction = if time < ramp { time / ramp } else { 1. };
        let elapsed = fraction * (time - 0.5 * ramp * fraction);
        let x = start + initial * time + (speed - initial) * elapsed;
        let forward = initial + (speed - initial) * fraction;
        let across = -drift * fraction;
        let mut body = partner(origin, x, side * 3.5 - drift * elapsed, forward, across);
        if time < ramp {
            body.yaw_rate = -drift * initial / (ramp * (forward * forward + across * across));
        }
        body
    };
    let mut result = CrossingResult::default();
    for tick in 0..8 * HZ {
        let local = field
            .step_with_numbered_traffic(Phase::Formation, &[at(tick)], &[100])
            .unwrap()[0];
        if tick == 0 && steady {
            assert!(local.controls.brake > 0.);
        }
        if local.controls.brake > 0. {
            result.first.get_or_insert(tick);
            result.ticks += 1;
        }
        let mut body = Body {
            center: local.motion.center,
            velocity: local.velocity_mps,
            yaw: local.motion.yaw_rad,
            yaw_rate: local.state.yaw_rate_rps,
            ..Vehicle::default().body()
        };
        if let Some(hit) = resolve(&mut body, &mut at(tick + 1)).unwrap() {
            result.peak = result.peak.max(hit.penetration);
        }
    }
    result
}
