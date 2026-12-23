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

const GREEN: u64 = (106_800 * HZ / 1000) as u64;

// Lead, time to change speed, final speed, inward speed.
type Change = (f64, f64, f64, f64);
const TRAILING: Change = (-0.2, 0.5, 15., 0.2);
const LEVEL: Change = (0., 0.5, 15., 0.2);
const CROSSING: Change = (0.2, 0.25, 13., 1.5);

fn bend_entries() -> [(ClosedCourse, u8); 2] {
    let left = ClosedCourse::mixed().unwrap();
    let points = left
        .outline()
        .iter()
        .map(|[x, y]| [*x, -*y])
        .collect::<Vec<_>>();
    let right = ClosedCourse::new(&points, [100., 800., 1415.]).unwrap();
    [(left, 2), (right, 1)]
}

#[test]
fn keep_the_brake_on_until_the_inside_car_clears_the_bend_entry() {
    for (course, outside) in bend_entries() {
        for slot in [1, 2] {
            // The first three examples caused contact in issue 38.
            for (change, first, duration) in [
                ((-0.2, 2., 15., 0.2), Some(291), 400..=520),
                ((0., 2., 15., 0.2), Some(287), 400..=520),
                ((0.2, 0.25, 15., 1.5), Some(0), 400..=520),
                (TRAILING, None, 0..=0),
                (LEVEL, None, 0..=0),
                (CROSSING, Some(0), 1..=20),
                ((0.2, 0.5, 15., 1.5), Some(0), 400..=520),
                ((0.8, 0.25, 15., 1.5), Some(0), 400..=520),
            ] {
                let run = |slots: &[u8]| {
                    let mut field = AssignedField::new(&course, slots).unwrap();
                    let result = run_partner(&mut field, slot, 246., change, false);
                    assert_eq!(
                        result.peak, 0.,
                        "outside {outside}, slots {slots:?}, {change:?}"
                    );
                    result.brakes
                };
                let single = run(&[slot]);
                if slot == outside {
                    assert_eq!(single.first().copied(), first, "slot {slot}, {change:?}");
                    assert!(
                        single.windows(2).all(|ticks| ticks[1] == ticks[0] + 1),
                        "interrupted braking in slot {slot}, {change:?}"
                    );
                    assert!(
                        duration.contains(&single.len()),
                        "slot {slot}, {change:?}, brake ticks {}",
                        single.len()
                    );
                }

                // The front driver can brake later to restore the gap.
                // Keep the same first quarter second in both slot orders.
                let pair = run(&[slot, slot + 2]);
                assert!(
                    pair == run(&[slot + 2, slot]),
                    "slot order changed braking in slot {slot}, {change:?}"
                );
                assert!(
                    pair.iter()
                        .take_while(|&&t| t < HZ / 4)
                        .eq(single.iter().take_while(|&&t| t < HZ / 4)),
                    "initial braking in slot {slot}, {change:?}"
                );
            }
        }
    }
}

#[test]
fn keep_the_full_grid_in_position_at_green() {
    let course = ClosedCourse::mixed().unwrap();
    let slots = (1..=24).collect::<Vec<_>>();
    let mut field = AssignedField::new(&course, &slots).unwrap();
    field.schedule_formation(0, GREEN);
    check_green(&course, &mut field, 0.05);
}

// Issue 46. Repeat each lane change on the reflected course.
#[test]
fn keep_the_front_row_clear_when_the_inside_car_falls_behind() {
    for (course, outside) in bend_entries() {
        check_grid(&course, outside, TRAILING, 14.);
    }
}

#[test]
fn keep_the_fifth_row_clear_as_the_road_starts_to_turn() {
    // Here the car behind the observed driver brakes first. The
    // lateral speed then changes as the direction of the road changes.
    for (course, outside) in bend_entries() {
        check_grid(&course, outside + 8, LEVEL, 14.);
    }
}

#[test]
fn keep_the_middle_row_clear_when_the_cars_start_level() {
    for (course, outside) in bend_entries() {
        check_grid(&course, outside + 10, LEVEL, 14.);
    }
}

#[test]
fn keep_braking_when_the_inside_car_can_still_cross_in_front() {
    for (course, outside) in bend_entries() {
        for (station, change) in [
            (246., (-0.2, 0.5, 15., 1.)),
            (243., (-0.2, 0.75, 14.5, 1.)),
            (238., (0., 1., 15., 1.)),
        ] {
            // One local driver follows the observed car and another
            // follows the front driver. Both can set the shared speed.
            for slots in [[outside, 3, 4], [4, 3, outside]] {
                let mut field = AssignedField::new(&course, &slots).unwrap();
                let result = run_partner(&mut field, outside, station, change, false);
                assert_eq!(result.peak, 0., "at {station} m, slots {slots:?}");
            }
        }
    }
}

#[test]
fn keep_the_inside_car_clear_when_the_outside_car_slows() {
    for (course, outside) in bend_entries() {
        check_grid(&course, 3 - outside, CROSSING, 24.);
    }
}

#[test]
fn keep_the_last_row_clear_without_a_driver_behind_it() {
    for (course, outside) in bend_entries() {
        check_grid(&course, outside + 22, CROSSING, 1.);
    }
}

// Issue 48. Check the actual positions at 400 Hz, even when the
// external driver only sends a position every 10 to 100 ms.
#[test]
fn keep_the_grid_clear_between_reports_when_the_other_car_brakes() {
    for (course, outside) in bend_entries() {
        let inside = 3 - outside;
        for (slot, steps) in [
            (outside, 4),
            (inside, 8),
            (inside + 10, 16),
            (outside + 10, 40),
        ] {
            check_grid_reports(&course, slot, CROSSING, 25., steps);
        }
    }
}

#[test]
fn react_to_a_measured_speed_drop_even_if_the_braking_is_gradual() {
    for (course, outside) in bend_entries() {
        for (interval, station, change) in [
            (4, 246., (-0.8, 1., 11., 1.)),
            (4, 254., (0.2, 0.5, 13., 0.2)),
            (40, 246., (0., 2., 15., 1.)),
        ] {
            let mut field = AssignedField::new(&course, &[outside, 3, 4]).unwrap();
            let run = run_reports(&mut field, outside, station, change, false, interval);
            assert_eq!(run.peak, 0., "at {station} m, interval {interval}");
        }
    }
}

#[test]
fn allow_for_the_nose_of_the_inside_car_before_the_bend() {
    let change = (0.4, 1., 13., 1.);
    for (course, outside) in bend_entries() {
        for slot in [1, 2] {
            // Keep the report clock running during the approach. The
            // manoeuvre can start between two reports.
            for (interval, phase) in [(1, 0), (4, 3), (8, 1), (16, 4), (40, 0), (40, 39)] {
                let mut field = AssignedField::new(&course, &[slot]).unwrap();
                let run = timed_reports(
                    &mut field,
                    slot,
                    254.,
                    change,
                    false,
                    (interval, Some(phase)),
                    None,
                );
                assert_eq!(
                    run.peak, 0.,
                    "slot {slot}, interval {interval}, phase {phase}"
                );
                if slot == outside {
                    assert!(run.brakes.first().is_some_and(|&t| t < HZ / 4));
                    assert!(run.brakes.len() >= HZ as usize);
                    assert!(run.brakes.windows(2).all(|t| t[0] + 1 == t[1]));
                }
            }
        }
        // The faster speed change lets the other car cross behind
        // the outside driver. Early braking can cause a collision here.
        let mut pair = AssignedField::new(&course, &[outside, outside + 2]).unwrap();
        let run = run_partner(&mut pair, outside, 254., (0.8, 0.25, 13., 0.5), false);
        assert_eq!(run.peak, 0.);
    }
}

fn check_grid(course: &ClosedCourse, slot: u8, change: Change, max_delay_m: f64) {
    check_grid_reports(course, slot, change, max_delay_m, 1);
}

fn check_grid_reports(
    course: &ClosedCourse,
    slot: u8,
    change: Change,
    max_delay_m: f64,
    interval: u32,
) {
    let partner = if slot.is_multiple_of(2) {
        slot - 1
    } else {
        slot + 1
    };
    let slots = (1..=24).filter(|&s| s != partner).collect::<Vec<_>>();
    let mut field = AssignedField::new(course, &slots).unwrap();
    let result = run_reports(&mut field, slot, 246., change, false, interval);
    assert_eq!(
        result.peak, 0.,
        "slot {slot}, {change:?}, interval {interval}"
    );
    // Stop reporting the other car after eight seconds.
    check_green(course, &mut field, max_delay_m);
}

fn check_green(course: &ClosedCourse, field: &mut AssignedField<'_>, max_delay_m: f64) {
    while field.tick() < GREEN {
        field.step(Phase::Formation).unwrap();
    }
    // At the speed limit the field can still be short of the line at
    // the scheduled green. Check the row spacing separately.
    let front = field.cars()[0].station_m;
    let delay = course.length_m() - front;
    assert!(
        (-0.05..=max_delay_m).contains(&delay),
        "{delay} m to the line"
    );
    let [x, y] = course.outline()[0];
    let [next_x, next_y] = course.outline()[1];
    let (sin, cos) = (next_y - y).atan2(next_x - x).sin_cos();
    for car in field.cars() {
        let slot = car.motion.slot;
        let row_m = 9. * f64::from((slot - 1) / 2);
        let error = car.station_m + row_m - front;
        let lane = if slot.is_multiple_of(2) { -1.75 } else { 1.75 };
        let left = (car.motion.center[1] - y) * cos - (car.motion.center[0] - x) * sin;
        let kmh = car.motion.speed_mps * 3.6;
        assert!(error.abs() < 0.01, "slot {slot}, row error {error} m");
        assert!((left - lane).abs() < 0.01, "slot {slot}, offset {left} m");
        assert!((69.8..=70.).contains(&kmh), "slot {slot}, {kmh} km/h");
    }
}

#[test]
fn avoid_a_row_partner_that_moves_sideways_on_the_straight() {
    // At 15 m/s the other car passes behind us. At 17.8 m/s we must
    // brake to let it pass in front. Test both lanes and a rear row.
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for lead in [-0.8, 0.] {
            for speed in [15., 17.8] {
                let change = (lead, 1., speed, 1.5);
                for interval in [1, 40] {
                    for slots in [&[slot][..], &[slot, 3, 4][..]] {
                        let mut field = AssignedField::new(&course, slots).unwrap();
                        let result = run_reports(&mut field, slot, 90., change, false, interval);
                        assert_eq!(
                            result.peak, 0.,
                            "slots {slots:?}, {change:?}, interval {interval}"
                        );
                        if slots.len() == 1 {
                            assert_eq!(result.brakes.is_empty(), speed == 15.);
                        }
                    }
                }
            }
        }
    }
}

#[test]
fn let_a_car_cross_in_front_if_its_nose_can_reach_the_tail() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for change in [
            (-2., 2., 19., 2.),
            (-1.5, 1., 19., 0.75),
            (-2.5, 1., 19., 1.),
        ] {
            let mut field = AssignedField::new(&course, &[slot]).unwrap();
            let run = run_partner(&mut field, slot, 90., change, false);
            assert!(!run.brakes.is_empty());
            assert_eq!(run.peak, 0., "slot {slot}, {change:?}");
        }
    }
}

#[test]
fn keep_the_tail_clear_when_a_car_passes_close_behind() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for (station, change) in [
            (90., (-4.5, 0.5, 19., 2.5)),
            (90., (-4.5, 1., 19., 2.5)),
            (90., (-4.75, 0.5, 19.3, 2.25)),
            (101.30264, (-1.98636, 0.5943, 12.28816, 2.79563)),
        ] {
            for interval in [1, 8, 40] {
                let mut field = AssignedField::new(&course, &[slot]).unwrap();
                let run = run_reports(&mut field, slot, station, change, false, interval);
                assert!(run.brakes.is_empty(), "slot {slot}, {change:?}, {interval}");
                assert_eq!(run.peak, 0., "slot {slot}, {change:?}, {interval}");
            }
        }
    }
}

#[test]
fn hold_the_lane_when_a_bend_or_an_outside_car_can_interrupt_a_close_pass() {
    let course = ClosedCourse::mixed().unwrap();
    let close = (-1.04, 0.5, 17.55, 0.7);
    for slot in [1, 2] {
        for interval in [1, 8, 40] {
            let check = |slots: &[u8], station, change, outside| {
                let mut field = AssignedField::new(&course, slots).unwrap();
                let run = timed_reports(
                    &mut field,
                    slot,
                    station,
                    change,
                    false,
                    (interval, None),
                    outside,
                );
                assert_eq!(
                    run.peak, 0.,
                    "slots {slots:?}, {change:?}, outside {outside:?}, {interval}"
                );
                run
            };
            // At 179 m the first bend enters the preview. At 90 m
            // a third car approaches from behind on the outside.
            for (station, outside) in [(179., None), (90., Some((67.5, 2.4, 27.)))] {
                for change in [(-1.92, 0.5, 18., 0.7), (-1.91, 0.5, 18., 0.7), close] {
                    let run = check(&[slot], station, change, outside);
                    assert!(run.brakes.is_empty());
                }
                check(&[slot, 3, 4], station, close, outside);
            }
            for slots in [&[slot][..], &[slot, 3, 4]] {
                check(slots, 90., close, Some((8., 2.4, 34.)));
            }
        }
    }
}

#[test]
fn do_not_start_a_late_steering_move_during_a_slow_crossing_or_braking() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        // The slow crossings reach the steering threshold when the
        // other car is already passing the tail. In the other two
        // cases the driver is already braking for the car in front.
        for (change, interval, brakes) in [
            ((0., 5., 16.7, 0.8), 1, false),
            ((0., 5., 16.7, 0.8), 40, false),
            ((0., 4.25, 17.04, 0.7), 1, false),
            ((0., 4.25, 17.04, 0.7), 40, false),
            ((1.24, 1.5, 11.7, 2.8), 1, true),
            ((1.52, 1.5, 12.3, 2.6), 40, true),
        ] {
            let mut field = AssignedField::new(&course, &[slot]).unwrap();
            let run = run_reports(&mut field, slot, 90., change, false, interval);
            assert_eq!(!run.brakes.is_empty(), brakes);
            assert_eq!(run.peak, 0., "slot {slot}, {change:?}, {interval}");
        }
    }
}

#[test]
fn do_not_start_steering_after_the_outside_car_passes_too_late() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for (change, outside) in [
            ((-0.5, 1., 15.57, 1.2), (5., 3., 27.)),
            ((0., 1., 15.9, 1.), (7., 3., 27.)),
        ] {
            for interval in [1, 40] {
                let mut field = AssignedField::new(&course, &[slot]).unwrap();
                let run = timed_reports(
                    &mut field,
                    slot,
                    90.,
                    change,
                    false,
                    (interval, None),
                    Some(outside),
                );
                assert_eq!(run.peak, 0., "slot {slot}, {change:?}, {interval}");
            }
        }
    }
}

#[test]
fn release_the_brake_when_the_other_car_slows_and_falls_behind() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for change in [(2.4, 1.25, 9.4, 1.), (0.95, 1.5, 9., 1.8)] {
            for interval in [1, 8, 40] {
                let mut field = AssignedField::new(&course, &[slot]).unwrap();
                let run = run_reports(&mut field, slot, 90., change, false, interval);
                assert!(!run.brakes.is_empty());
                assert_eq!(run.peak, 0., "slot {slot}, {change:?}, {interval}");
            }
        }
        // Here the other car passes in front. The speed drops below
        // 16.5 m/s after the crossing has already requested the brake.
        let mut field = AssignedField::new(&course, &[slot]).unwrap();
        let run = run_reports(&mut field, slot, 90., (0.7, 0.5, 16., 1.5), false, 40);
        assert!(run.brakes.last().is_some_and(|&step| step > 500));
        assert_eq!(run.peak, 0., "slot {slot}");
    }
}

#[test]
fn keep_clear_as_the_first_bend_enters_the_preview() {
    let course = ClosedCourse::mixed().unwrap();
    let change = (-0.377, 0.25, 17.4, 0.66);
    for slot in [1, 2] {
        // The last schedule starts the crossing between reports.
        for timing in [(1, None), (8, None), (40, None), (40, Some(3))] {
            for slots in [&[slot][..], &[slot, 3, 4]] {
                let mut field = AssignedField::new(&course, slots).unwrap();
                let run = timed_reports(&mut field, slot, 179., change, false, timing, None);
                assert_eq!(run.peak, 0., "slots {slots:?}, timing {timing:?}");
                if slots.len() == 1 {
                    assert!(run.brakes.is_empty());
                } else {
                    // With a rear row, release the brake after the pass.
                    assert!(run.brakes.last().is_some_and(|&tick| tick < 3 * HZ));
                }
            }
        }
    }
}

#[test]
fn let_the_partner_clear_the_lane_between_reports_under_full_braking() {
    let course = ClosedCourse::mixed().unwrap();
    let fast = (0.35, 0.6, 13.5, 1.9);
    let slow = (0.4, 5., 17., 1.2);
    // Move the report clock relative to the start of the crossing.
    // A fast crossing needs room until the tail passes. A slow turn
    // can bring the nose into the lane before the next report.
    for slot in [1, 2] {
        for (slots, change, phase) in [
            (&[slot][..], fast, 6),
            (&[slot, 3, 4], fast, 12),
            (&[slot], slow, 33),
        ] {
            let mut field = AssignedField::new(&course, slots).unwrap();
            let run = timed_reports(
                &mut field,
                slot,
                90.,
                change,
                false,
                (40, Some(phase)),
                None,
            );
            assert_eq!(run.peak, 0., "slots {slots:?}, phase {phase}");
        }
    }
}

#[test]
fn keep_clear_when_the_partner_pulls_ahead_under_full_braking() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for slots in [&[slot][..], &[slot, 3, 4]] {
            for (change, timing) in [
                ((1.24, 1.5, 11.7, 2.8), (8, None)),
                ((1.24, 1.5, 11.7, 2.8), (40, None)),
                ((0.95, 1.5, 9., 1.8), (40, None)),
                // The partner slows below 10 m/s during the steering input.
                ((0.95, 1.5, 9., 1.8), (40, Some(21))),
            ] {
                let mut field = AssignedField::new(&course, slots).unwrap();
                let run = timed_reports(&mut field, slot, 90., change, false, timing, None);
                assert!(!run.brakes.is_empty());
                assert_eq!(run.peak, 0., "slots {slots:?}, {change:?}, {timing:?}");
            }
        }
    }
}

#[test]
fn limit_brake_applications_after_the_row_partner_pulls_away() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
        let change = (0.63965, 3.58191, 11.93575, 2.51809);
        let run = run_reports(&mut field, slot, 70.84167, change, false, 40);
        assert_eq!(run.peak, 0.);
        // One brake application during the crossing and up to two
        // to follow the partner. Do not cycle the brake at 10 Hz.
        assert!(!run.brakes.is_empty());
        let gaps = run.brakes.windows(2).filter(|p| p[1] > p[0] + 1).count();
        assert!(gaps <= 2, "slot {slot}, {} applications", gaps + 1);
    }
}

#[test]
fn let_the_inside_car_cross_behind_a_single_driver_at_the_bend() {
    let course = ClosedCourse::mixed().unwrap();
    for interval in [1, 8, 40] {
        let mut field = AssignedField::new(&course, &[2]).unwrap();
        let run = run_reports(&mut field, 2, 246., (0.2, 0.25, 13., 1.5), false, interval);
        assert_eq!(run.peak, 0., "interval {interval}");
        assert!(run.brakes.last().is_some_and(|&step| step < 40));
    }
}

#[test]
fn keep_clear_when_a_row_partner_slows_and_crosses_on_the_straight() {
    let course = ClosedCourse::mixed().unwrap();
    for change in [
        (0.35, 0.6, 13.5, 1.9),
        (0.4, 5., 17., 1.2),
        (-0.3, 0.9, 12.5, 1.9),
        (-2., 0.5, 13., 3.),
        (-0.2, 3., 15.5, 1.2),
    ] {
        for slot in [1, 2] {
            for slots in [&[slot][..], &[slot, 3, 4]] {
                for interval in [1, 8, 40] {
                    let mut field = AssignedField::new(&course, slots).unwrap();
                    let run = run_reports(&mut field, slot, 90., change, false, interval);
                    assert_eq!(run.peak, 0., "slots {slots:?}, {change:?}, {interval}");
                    assert_eq!(run.contact_ticks, 0);
                }
            }
        }
    }
}

#[test]
fn leave_room_for_an_outside_pass_before_a_bend() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for slots in [&[slot][..], &[slot, 3, 4]] {
            // The last two runs start the crossing between reports.
            for timing in [
                (1, None),
                (8, None),
                (40, None),
                (8, Some(0)),
                (40, Some(0)),
            ] {
                let mut field = AssignedField::new(&course, slots).unwrap();
                let run = timed_reports(
                    &mut field,
                    slot,
                    191.47506,
                    (0.03956, 0.5156, 17.60898, 1.3111),
                    false,
                    timing,
                    Some((70.09099, 2.59452, 29.43004)),
                );
                let case = format!("slots {slots:?}, timing {timing:?}");
                assert!(!run.hit_outside, "{case}");
                assert_eq!(run.contact_ticks, 0, "{case}");
                // Resume at the 6 m stop gap. The measurement includes
                // the last brake step and the first throttle step.
                let gap = run.resume_gap.expect("driver did not accelerate");
                assert!((6.0..6.1).contains(&gap), "{case}, gap {gap} m");
                assert!(run.min_speed > 4., "{case}, speed {} m/s", run.min_speed);
            }
        }
    }
}

#[test]
fn finish_the_yield_when_a_report_omits_cars_before_the_bend() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for slots in [&[slot][..], &[slot, 3, 4]] {
            // Remove the passing car, the partner or both. The test
            // still checks contact with both cars at every step.
            for (partner, outside) in [
                (0..0, 160..u32::MAX),
                (0..0, 400..u32::MAX),
                (0..0, 560..u32::MAX),
                (400..440, 0..0),
                (0..0, 400..440),
                (400..440, 400..440),
                (160..u32::MAX, 160..u32::MAX),
            ] {
                let mut field = AssignedField::new(&course, slots).unwrap();
                let case = format!("slots {slots:?}, partner {partner:?}, outside {outside:?}");
                let lost_partner = partner.end == u32::MAX;
                let run = simulate_reports(
                    &mut field,
                    slot,
                    191.47506,
                    (0.03956, 0.5156, 17.60898, 1.3111),
                    false,
                    Reports {
                        missing_partner: partner,
                        missing_outside: outside,
                        ..Reports::new(40, None)
                    },
                    Some((70.09099, 2.59452, 29.43004)),
                );
                assert!(!run.hit_outside, "{case}");
                assert_eq!(run.contact_ticks, 0, "{case}");
                let gap = run.resume_gap.expect("driver did not accelerate");
                // With no new position, the lower speed estimate
                // delays the return to the throttle.
                let limit = if lost_partner { 7.5 } else { 6.1 };
                assert!((6.0..limit).contains(&gap), "{case}, gap {gap} m");
                assert!(run.min_speed > 3., "{case}");
                assert!(field.cars()[0].motion.speed_mps > 10., "{case}");
            }
        }
    }
}

#[test]
fn keep_the_gap_if_the_partner_report_stops_during_a_lane_change() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for interval in [1, 8, 40] {
            for start in [600, 660, 720, 780] {
                let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
                let run = simulate_reports(
                    &mut field,
                    slot,
                    158.70469,
                    (-0.45196, 0.30846, 9.02128, 0.92542),
                    false,
                    Reports {
                        steps: 14 * HZ,
                        cancel_after_s: Some(1.639498 - 0.30846),
                        missing_partner: start..start + 60,
                        ..Reports::new(interval, Some(interval - 1))
                    },
                    Some((25.80035, 2.29575, 25.83374)),
                );
                assert_eq!(
                    run.contact_ticks, 0,
                    "slot {slot}, interval {interval}, first missing step {start}"
                );
                assert!(run.min_follow_m > 4.8);
            }
        }
    }
}

#[test]
fn keep_the_rear_gap_when_the_partner_report_stops_after_a_pass() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for interval in [1, 8, 40] {
            for missing_partner in [0..0, 1380..1440, 1380..1460] {
                let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
                let run = simulate_reports(
                    &mut field,
                    slot,
                    161.62883,
                    (0.43733, 1.01196, 13.2532, 0.89275),
                    false,
                    Reports {
                        steps: 14 * HZ,
                        cancel_after_s: Some(1.842307 - 1.01196),
                        missing_partner: missing_partner.clone(),
                        ..Reports::new(interval, Some(interval - 1))
                    },
                    Some((27.81998, 2.065, 32.62775)),
                );
                assert_eq!(
                    run.contact_ticks, 0,
                    "slot {slot}, interval {interval}, missing {missing_partner:?}"
                );
                assert!(run.min_follow_m > 4.8);
            }
        }
    }
}

#[test]
fn keep_room_for_the_row_partner_when_the_outside_car_turns_away() {
    let course = ClosedCourse::mixed().unwrap();
    for (station, change, outside, straighten_s, turn, interval, phase) in [
        (
            158.70469,
            (-0.45196, 0.30846, 9.02128, 0.92542),
            (25.80035, 2.29575, 25.83374),
            1.639498,
            (600, 0.12),
            1,
            0,
        ),
        (
            161.41007,
            (-0.6235, 0.65058, 10.22587, 0.63274),
            (26.51162, 2.31176, 28.57674),
            2.400077,
            (660, 0.12),
            1,
            0,
        ),
        // The outside car can pass before the bend even when the
        // next full second of travel includes the bend.
        (
            175.17393,
            (1.08497, 0.53112, 13.12872, 0.64972),
            (35.96915, 2.30823, 26.07686),
            2.466579,
            (1294, 0.125),
            40,
            4,
        ),
        // The other car in the row stays in its own lane.
        (
            161.06603,
            (-0.36386, 1.17291, 15.53772, 0.88631),
            (37.85042, 2.065, 28.37246),
            1.682114,
            (1274, 0.102),
            12,
            5,
        ),
    ] {
        for slot in [1, 2] {
            let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
            let run = simulate_reports(
                &mut field,
                slot,
                station,
                change,
                false,
                Reports {
                    steps: 14 * HZ,
                    cancel_after_s: Some(straighten_s - change.1),
                    outside_turn: Some(turn),
                    ..Reports::new(interval, Some(phase))
                },
                Some(outside),
            );
            assert_eq!(run.contact_ticks, 0, "slot {slot} at {station} m");
            assert!(run.min_follow_m > 4.8);
        }
    }
}

#[test]
fn allow_for_the_tail_when_the_outside_car_starts_to_turn_away() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for rate in [0.01, 0.12, 0.31] {
            for missing_outside in [0..0, 720..780] {
                let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
                let run = simulate_reports(
                    &mut field,
                    slot,
                    158.70469,
                    (-0.45196, 0.30846, 9.02128, 0.92542),
                    false,
                    Reports {
                        steps: 14 * HZ,
                        cancel_after_s: Some(1.639498 - 0.30846),
                        missing_outside: missing_outside.clone(),
                        outside_turn: Some((780, rate)),
                        ..Reports::new(1, Some(0))
                    },
                    Some((25.80035, 2.29575, 25.83374)),
                );
                assert_eq!(
                    run.contact_ticks, 0,
                    "slot {slot}, rate {rate}, missing {missing_outside:?}"
                );
                assert!(run.min_follow_m > 4.8);
            }
        }
    }
}

#[test]
fn keep_braking_if_the_outside_car_turns_away_during_the_crossing() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        let mut field = AssignedField::new(&course, &[slot]).unwrap();
        let run = simulate_reports(
            &mut field,
            slot,
            191.47506,
            (0.03956, 0.5156, 17.60898, 1.3111),
            false,
            Reports {
                outside_turn: Some((160, 0.01)),
                ..Reports::new(1, None)
            },
            Some((70.09099, 2.59452, 29.43004)),
        );
        assert_eq!(run.contact_ticks, 0, "slot {slot}");
        assert!(run.resume_gap.is_some_and(|d| (6.0..6.1).contains(&d)));
        assert!(field.cars()[0].motion.speed_mps > 10.);
    }
}

#[test]
fn a_missing_report_cannot_restart_braking_after_a_cancelled_crossing() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        let drive = |missing_outside| {
            let mut field = AssignedField::new(&course, &[slot]).unwrap();
            simulate_reports(
                &mut field,
                slot,
                191.47506,
                (0.03956, 0.5156, 17.60898, 1.3111),
                false,
                Reports {
                    cancel_after_s: Some(0.),
                    missing_outside,
                    ..Reports::new(1, None)
                },
                Some((80.0, 2.59452, 34.0)),
            )
        };
        let original = drive(0..0);
        // The partner has returned to a parallel heading by step 413.
        // The driver has released the brake. The gap is still below 6 m.
        assert!(original.brakes.first().is_some_and(|&t| t < 413));
        assert!(!original.brakes.iter().any(|t| (413..840).contains(t)));
        assert!(original.resume_gap.is_some_and(|d| d < 6.));
        for step in [430, 600, 800] {
            let absent = drive(step..step + 40);
            assert_eq!(absent.brakes, original.brakes, "slot {slot}, step {step}");
        }
    }
}

#[test]
fn keep_the_gap_until_the_row_partner_has_crossed() {
    let course = ClosedCourse::mixed().unwrap();
    let mut field = AssignedField::new(&course, &[1]).unwrap();
    // Both cars leave the report just after the outside pass no
    // longer needs a new decision. The partner is only 2.26 m ahead.
    let run = simulate_reports(
        &mut field,
        1,
        191.58861,
        (-0.40162, 0.73804, 17.61422, 1.77723),
        false,
        Reports {
            missing_partner: 398..u32::MAX,
            missing_outside: 398..u32::MAX,
            ..Reports::new(1, None)
        },
        Some((43.55778, 2.98799, 32.38887)),
    );
    assert_eq!(run.contact_ticks, 0);
    assert!(run.resume_gap.is_some_and(|d| (6.0..7.).contains(&d)));
    assert!(field.cars()[0].motion.speed_mps > 10.);
}

#[test]
fn hold_the_lane_while_the_other_car_crosses_in_front() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for (change, interval) in [
            ((1., 0.5, 15.5, 1.4), 40),
            ((0.85, 0.5, 15.5, 1.4), 1),
            ((1.2, 0.75, 14., 1.4), 40),
        ] {
            let mut field = AssignedField::new(&course, &[slot]).unwrap();
            let run = run_reports(&mut field, slot, 90., change, false, interval);
            assert_eq!(run.peak, 0., "slot {slot}, {change:?}, {interval}");
        }
    }
}

#[test]
fn keep_braking_while_the_front_driver_is_still_behind_its_partner() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for interval in [1, 8] {
            let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
            let change = (0.8, 1.25, 11., 1.6);
            let run = run_reports(&mut field, slot, 90., change, false, interval);
            assert_eq!(run.peak, 0., "slot {slot}, interval {interval}");
        }
    }
}

#[test]
fn keep_the_tail_clear_when_a_faster_car_passes_on_the_other_side() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for interval in [1, 8, 40] {
            for slots in [&[slot][..], &[slot, 3, 4]] {
                let mut field = AssignedField::new(&course, slots).unwrap();
                let run = timed_reports(
                    &mut field,
                    slot,
                    90.,
                    (0., 1., 13., 1.5),
                    false,
                    (interval, None),
                    Some((8., 2.4, 34.)),
                );
                assert_eq!(run.peak, 0., "slots {slots:?}, interval {interval}");
                if slots.len() == 1 {
                    assert!(run.brakes.is_empty());
                }
            }
        }
    }
}

#[test]
fn brake_if_the_row_partner_can_still_reach_our_tail() {
    let course = ClosedCourse::mixed().unwrap();
    for (change, outside) in [
        ((0., 1., 15., 1.9), (4., 2.4, 41.)),
        ((-0.4, 1., 15., 1.9), (4., 2.4, 34.)),
        ((0., 1.4, 15., 1.5), (8., 2.4, 34.)),
        ((0.5, 1.4, 13., 1.5), (8., 2.4, 34.)),
        ((-0.15, 1.236, 12.061, 1.894), (3.383, 2.485, 39.703)),
    ] {
        for interval in [1, 8, 40] {
            let mut field = AssignedField::new(&course, &[2]).unwrap();
            let run = timed_reports(
                &mut field,
                2,
                90.,
                change,
                false,
                (interval, None),
                Some(outside),
            );
            assert_eq!(run.peak, 0., "{change:?}, interval {interval}");
            assert!(!run.brakes.is_empty());
        }
    }
}

#[test]
fn release_the_brake_when_the_outside_car_clears_the_lane() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for slots in [&[slot][..], &[slot, 3, 4]] {
            // Phase 18 changes the report order at the release point.
            for timing in [(1, None), (8, None), (40, None), (40, Some(18))] {
                let mut field = AssignedField::new(&course, slots).unwrap();
                let run = timed_reports(
                    &mut field,
                    slot,
                    90.,
                    (-0.315, 0.736, 9.189, 2.45),
                    false,
                    timing,
                    Some((3.693, 2.463, 44.782)),
                );
                let case = format!("slots {slots:?}, timing {timing:?}");
                assert_eq!(run.peak, 0., "{case}");
                // While the outside car passes, the driver must brake.
                // A second application would move the tail into the partner.
                assert!(run.brakes.contains(&120), "{case}");
                assert!(
                    !run.brakes.iter().any(|t| (148..=296).contains(t)),
                    "{case}"
                );
            }
        }
    }
}

#[test]
fn finish_steering_when_the_passing_car_leaves_the_report() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        // The car passes the 6 m mark at step 148. Omit it from
        // the next full report after the driver starts to steer.
        for (interval, until) in [(1, 149), (8, 152), (40, 160)] {
            let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
            let run = simulate_reports(
                &mut field,
                slot,
                90.,
                (-0.315, 0.736, 9.189, 2.45),
                false,
                Reports {
                    missing_outside: until..u32::MAX,
                    ..Reports::new(interval, None)
                },
                Some((3.693, 2.463, 44.782)),
            );
            assert_eq!(run.peak, 0., "slot {slot}, interval {interval}");
            assert!(!run.brakes.iter().any(|t| (148..=296).contains(t)));
        }
    }
}

#[test]
fn keep_a_row_gap_during_a_close_pass_from_behind() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for offset in [2.1, 2.2] {
            for interval in [1, 8, 40] {
                let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
                let run = timed_reports(
                    &mut field,
                    slot,
                    90.,
                    (0., 1., 13., 1.5),
                    false,
                    (interval, None),
                    Some((19., offset, 27.)),
                );
                assert_eq!(
                    run.peak, 0.,
                    "slot {slot}, interval {interval}, offset {offset}"
                );
                // The rear row must still change the pace after the pass.
                assert!(run.brakes.first().is_some_and(|t| (600..800).contains(t)));
            }
        }
    }
}

#[test]
fn leave_space_for_a_slow_crossing_until_the_outside_car_is_clear() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for interval in [1, 8, 40] {
            // Supply the rear row first. Slot order must follow the grid.
            let mut field = AssignedField::new(&course, &[4, 3, slot]).unwrap();
            let run = timed_reports(
                &mut field,
                slot,
                149.23862,
                (-0.59706, 0.86563, 12.64241, 0.96504),
                false,
                (interval, None),
                Some((13.08573, 2.12483, 24.04743)),
            );
            assert_eq!(run.peak, 0., "slot {slot}, interval {interval}");
            assert!(!run.brakes.is_empty());
        }
    }
}

#[test]
fn limit_the_whole_rear_row_when_the_leader_brakes() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for slots in [[slot, 3, 4], [4, 3, slot]] {
            // Cancel the crossing before the outside car passes.
            // The leader must brake and both rear cars must respond.
            let mut field = AssignedField::new(&course, &slots).unwrap();
            let run = simulate_reports(
                &mut field,
                slot,
                92.22929,
                (-0.507436, 0.696992, 14.970757, 0.515882),
                false,
                Reports {
                    cancel_after_s: Some(0.),
                    ..Reports::new(1, None)
                },
                Some((16.085931, 2.101508, 22.117068)),
            );
            assert_eq!(run.contact_ticks, 0);
            assert!(
                (4.8..9.).contains(&run.min_follow_m),
                "gap {}",
                run.min_follow_m
            );
            assert!(run.max_split_m < 0.01, "row split {}", run.max_split_m);
        }
    }
}

#[test]
fn keep_clear_of_a_crossing_during_an_outside_pass() {
    let course = ClosedCourse::mixed().unwrap();
    for (station, change, outside) in [
        (
            92.22929,
            (-0.507436, 0.696992, 14.970757, 0.515882),
            (16.085931, 2.101508, 22.117068),
        ),
        (
            114.7019,
            (-0.60596, 1.3639, 13.2013, 1.44013),
            (23.96984, 2.31317, 27.63566),
        ),
        // The bend is near the end of the pass. Braking for the
        // outside car puts the tail in the path of the row partner.
        (
            126.26869,
            (0.545414, 0.997729, 12.708604, 0.653788),
            (20.886287, 2.370136, 22.881409),
        ),
        (
            123.7972,
            (-0.507229, 0.766802, 14.083467, 0.760574),
            (23.599343, 2.123632, 23.256954),
        ),
    ] {
        for slot in [1, 2] {
            for slots in [[slot, 3, 4], [4, 3, slot]] {
                for timing in [(1, None), (8, Some(3)), (40, Some(5))] {
                    let mut field = AssignedField::new(&course, &slots).unwrap();
                    let run = timed_reports(
                        &mut field,
                        slot,
                        station,
                        change,
                        false,
                        timing,
                        Some(outside),
                    );
                    assert_eq!(run.contact_ticks, 0, "{station} {slots:?} {timing:?}");
                    assert!(run.min_follow_m > 4.8, "gap {}", run.min_follow_m);
                    assert!(run.max_split_m < 0.01, "row split {}", run.max_split_m);
                }
            }
        }
    }
}

#[test]
fn keep_the_tail_clear_when_the_outside_car_passes_just_before_a_bend() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for timing in [
            (1, None),
            (8, None),
            (40, None),
            (8, Some(2)),
            (40, Some(37)),
        ] {
            for slots in [[slot, 3, 4], [4, 3, slot]] {
                let mut field = AssignedField::new(&course, &slots).unwrap();
                let run = timed_reports(
                    &mut field,
                    slot,
                    164.950529,
                    (0.890223, 0.765559, 14.244501, 0.572382),
                    false,
                    timing,
                    Some((19.525297, 2.188913, 23.295317)),
                );
                assert_eq!(run.contact_ticks, 0, "{slots:?} {timing:?}");
                // With frequent reports the partner can cross in front.
                // Keep the brake off during the pass. The next bend can
                // require braking and change the spacing of the rear row.
                assert!(!run.brakes.iter().any(|t| (3 * HZ..5 * HZ).contains(t)));
                assert!(run.min_follow_m > 8.8);
                assert!(run.max_split_m < 0.25);
            }
        }
    }
}

#[test]
fn hold_the_gap_at_low_speed_while_the_outside_car_passes() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for (interval, phase) in [
            (1, None),
            (8, None),
            (40, None),
            (8, Some(6)),
            (40, Some(2)),
        ] {
            for slots in [[slot, 3, 4], [4, 3, slot]] {
                let mut field = AssignedField::new(&course, &slots).unwrap();
                let run = simulate_reports(
                    &mut field,
                    slot,
                    160.510562,
                    (0.013146, 0.664988, 15.16266, 0.60947),
                    false,
                    Reports {
                        steps: 14 * HZ,
                        ..Reports::new(interval, phase)
                    },
                    Some((18.723809, 2.367348, 23.000603)),
                );
                assert_eq!(run.contact_ticks, 0, "{slots:?} {interval} {phase:?}");
                // The outside car draws level at 3.34 s. It clears the
                // stop gap before 4.2 s. Check the next bend for contact too.
                assert!(!run.brakes.iter().any(|t| (3 * HZ..5 * HZ).contains(t)));
                assert!(run.min_follow_m > 6.);
            }
        }
    }
}

#[test]
fn leave_room_between_rows_when_the_road_turns_towards_a_partner() {
    let course = ClosedCourse::mixed().unwrap();
    // The partner stays on a straight heading after it crosses behind
    // the leader. Check both local rows through the bend. An eight-second
    // test ends before the local follower catches the leader.
    for (station, change, outside) in [
        (
            121.64401,
            (0.03818, 1.11304, 15.31779, 0.77263),
            (24.92128, 2.46756, 29.7278),
        ),
        (
            126.26869,
            (0.545414, 0.997729, 12.708604, 0.653788),
            (20.886287, 2.370136, 22.881409),
        ),
        (
            123.7972,
            (-0.507229, 0.766802, 14.083467, 0.760574),
            (23.599343, 2.123632, 23.256954),
        ),
    ] {
        for slot in [1, 2] {
            for slots in [[slot, 3, 4], [4, 3, slot]] {
                for (interval, phase) in [(1, None), (8, Some(4)), (40, Some(17))] {
                    let mut field = AssignedField::new(&course, &slots).unwrap();
                    let run = simulate_reports(
                        &mut field,
                        slot,
                        station,
                        change,
                        false,
                        Reports {
                            steps: 14 * HZ,
                            ..Reports::new(interval, phase)
                        },
                        Some(outside),
                    );
                    assert_eq!(run.contact_ticks, 0, "{station} {slots:?} {interval}");
                    assert!(
                        run.min_follow_m > 6.,
                        "{station} {slots:?} {}",
                        run.min_follow_m
                    );
                }
            }
        }
    }
}

#[test]
fn do_not_open_a_gap_after_the_partner_falls_back_too_far() {
    let course = ClosedCourse::mixed().unwrap();
    let mut field = AssignedField::new(&course, &[1, 3, 4]).unwrap();
    let run = simulate_reports(
        &mut field,
        1,
        139.382928,
        (0.215839, 0.663956, 10.665146, 0.648665),
        false,
        Reports {
            steps: 14 * HZ,
            ..Reports::new(8, Some(7))
        },
        Some((10.579962, 2.275179, 30.765468)),
    );
    assert_eq!(run.contact_ticks, 0);
}

#[test]
fn check_the_rear_gap_before_the_partner_enters_the_lane() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for (interval, phase) in [
            (1, None),
            (8, None),
            (40, None),
            (8, Some(5)),
            (40, Some(7)),
        ] {
            for slots in [[slot, 3, 4], [4, 3, slot]] {
                // The outside car draws level after 3.06 s. The partner
                // can continue or start to straighten during the pass.
                for cancel_after_s in [None, Some(3.3 - 0.626546)] {
                    let mut field = AssignedField::new(&course, &slots).unwrap();
                    let run = simulate_reports(
                        &mut field,
                        slot,
                        167.584902,
                        (0.446035, 0.626546, 14.502797, 0.479369),
                        false,
                        Reports {
                            steps: 14 * HZ,
                            cancel_after_s,
                            ..Reports::new(interval, phase)
                        },
                        Some((18.799882, 2.286086, 23.263332)),
                    );
                    assert_eq!(
                        run.contact_ticks, 0,
                        "{slots:?} {interval} {phase:?} {cancel_after_s:?}"
                    );
                    assert!(!run.brakes.iter().any(|t| (3 * HZ..4 * HZ).contains(t)));
                }
            }
        }
    }
}

#[test]
fn keep_the_rear_gap_if_the_partner_can_cross_before_the_bend() {
    let course = ClosedCourse::mixed().unwrap();
    // The partner can cross the whole lane before the bend. A brake
    // request when the outside car draws level would close the rear gap.
    for slot in [1, 2] {
        for (interval, phase) in [(1, None), (8, Some(5)), (40, Some(23))] {
            // The outside car draws level at 2.46 s. The partner can
            // finish its turn before this, during the pass or after it.
            for cancel_after_s in [
                None,
                Some(1.6 - 0.67583),
                Some(1.7 - 0.67583),
                Some(2.1 - 0.67583),
                Some(2.4 - 0.67583),
                Some(2.6 - 0.67583),
            ] {
                let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
                let run = simulate_reports(
                    &mut field,
                    slot,
                    171.67713,
                    (0.86111, 0.67583, 12.08843, 0.74628),
                    false,
                    Reports {
                        steps: 14 * HZ,
                        cancel_after_s,
                        ..Reports::new(interval, phase)
                    },
                    Some((29.19043, 2.42351, 27.69557)),
                );
                assert_eq!(run.contact_ticks, 0, "{slot} {interval} {cancel_after_s:?}");
                // The outside car passes the driver between 2.46 and 2.86 s.
                assert!(!run.brakes.iter().any(|t| (980..1150).contains(t)));
            }
        }
    }
}

#[test]
fn leave_room_when_the_partner_gains_on_us_after_braking() {
    let course = ClosedCourse::mixed().unwrap();
    for (station, change, outside, turn_s, timing) in [
        // The partner turns away as the outside car draws level.
        // Both cars have room to rotate after the outside car passes.
        (
            158.70469,
            (-0.45196, 0.30846, 9.02128, 0.92542),
            (25.80035, 2.29575, 25.83374),
            1.639498,
            (12, 6),
        ),
        // We can open the rear gap after braking. The outside car
        // still has more than one response interval before it is close.
        (
            146.7262,
            (0.27359, 1.143, 13.02372, 0.8865),
            (39.20267, 2.065, 28.90596),
            1.856227,
            (1, 0),
        ),
        // The partner still moves across when the driver first
        // brakes for the rear row. The outside pass requires the
        // brake again while the partner turns away.
        (
            161.62883,
            (0.43733, 1.01196, 13.2532, 0.89275),
            (27.81998, 2.065, 32.62775),
            1.842307,
            (12, 0),
        ),
    ] {
        for slot in [1, 2] {
            for (interval, phase) in [timing, (40, 39)] {
                let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
                let run = simulate_reports(
                    &mut field,
                    slot,
                    station,
                    change,
                    false,
                    Reports {
                        steps: 14 * HZ,
                        cancel_after_s: Some(turn_s - change.1),
                        ..Reports::new(interval, Some(phase))
                    },
                    Some(outside),
                );
                assert_eq!(
                    run.contact_ticks, 0,
                    "slot {slot}, station {station}, interval {interval}"
                );
                assert!(run.min_follow_m > 4.8);
                assert!(run.brakes.iter().any(|t| *t < 2 * HZ));
                if outside.1 < 2.10 {
                    assert!(run.brakes.iter().any(|t| (3 * HZ..4 * HZ).contains(t)));
                    assert!(run
                        .brakes
                        .windows(2)
                        .any(|w| w[0] < 3 * HZ && w[1] < 4 * HZ && w[1] > w[0] + 1));
                }
            }
        }
    }
}

#[test]
fn keep_the_row_gap_when_the_partner_enters_before_the_outside_car_draws_level() {
    let course = ClosedCourse::mixed().unwrap();
    for (station, change, outside, turn_s, timing) in [
        // There is room for the rear gap before the outside car arrives.
        (
            169.98424,
            (-0.61763, 0.5314, 10.39904, 0.81518),
            (31.05826, 2.022063, 28.44422),
            1.857713,
            (1, 0),
        ),
        (
            158.10698,
            (0.23552, 1.00399, 14.31324, 0.73257),
            (32.39575, 2.074127, 30.45179),
            2.144547,
            (8, 0),
        ),
        // A driver can start to straighten before the side gap closes.
        // Reducing the target gap at that instant caused another brake demand.
        (
            165.58691,
            (-0.15531, 0.97772, 13.5873, 0.94542),
            (29.49049, 2.037764, 31.02898),
            1.604403,
            (12, 10),
        ),
        (
            160.55021,
            (-0.41654, 0.9869, 11.36331, 0.79978),
            (28.13504, 2.020724, 31.35621),
            1.891931,
            (12, 8),
        ),
    ] {
        for slot in [1, 2] {
            for (interval, phase) in [timing, (40, 0), (40, 39)] {
                let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
                let run = simulate_reports(
                    &mut field,
                    slot,
                    station,
                    change,
                    false,
                    Reports {
                        steps: 14 * HZ,
                        cancel_after_s: Some(turn_s - change.1),
                        ..Reports::new(interval, Some(phase))
                    },
                    Some(outside),
                );
                assert_eq!(
                    run.contact_ticks, 0,
                    "slot {slot} at {station} m, {interval}/{phase}"
                );
                assert!(run.min_follow_m > 4.8);
                assert!(run.brakes.iter().any(|t| (HZ..4 * HZ).contains(t)));
            }
        }
    }
}

#[test]
fn keep_clear_when_a_close_pass_ends_or_the_partner_report_stops() {
    let course = ClosedCourse::mixed().unwrap();
    for (station, change, outside, turn_s, first_missing) in [
        (
            160.55021,
            (-0.41654, 0.9869, 11.36331, 0.79978),
            (28.13504, 2.020724, 31.35621),
            1.891931,
            1320,
        ),
        (
            161.58361,
            (-0.9996, 1.07855, 12.13535, 0.88076),
            (27.67632, 2.022466, 29.82368),
            1.791656,
            1380,
        ),
    ] {
        for slot in [1, 2] {
            for mut reports in [
                Reports {
                    outside_turn: Some((600, 0.12)),
                    ..Reports::new(1, Some(0))
                },
                Reports {
                    missing_partner: first_missing..first_missing + 60,
                    ..Reports::new(8, Some(7))
                },
                Reports {
                    missing_partner: 1380..1440,
                    ..Reports::new(40, Some(39))
                },
            ] {
                let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
                reports.steps = 14 * HZ;
                reports.cancel_after_s = Some(turn_s - change.1);
                let interval = reports.interval;
                let run = simulate_reports(
                    &mut field,
                    slot,
                    station,
                    change,
                    false,
                    reports,
                    Some(outside),
                );
                assert_eq!(
                    run.contact_ticks, 0,
                    "slot {slot} at {station} m, {interval}"
                );
                assert!(run.min_follow_m > 4.8);
            }
        }
    }
}

#[test]
fn keep_the_normal_pace_for_a_fast_uninterrupted_lane_change() {
    let course = ClosedCourse::mixed().unwrap();
    for (slot, station, change, outside, timing) in [
        (
            2,
            143.800556,
            (-0.068697, 0.633289, 11.828394, 1.23732),
            (24.940381, 2.020226, 35.840413),
            (1, Some(0)),
        ),
        (
            1,
            141.761359,
            (-0.349805, 1.090565, 11.011143, 1.202888),
            (20.613309, 2.079251, 31.713336),
            (1, None),
        ),
        (
            2,
            78.735322,
            (-0.262224, 1.098441, 10.122685, 1.188835),
            (25.568937, 2.022815, 33.226152),
            (40, None),
        ),
    ] {
        let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
        let run = timed_reports(
            &mut field,
            slot,
            station,
            change,
            false,
            timing,
            Some(outside),
        );
        assert_eq!(run.contact_ticks, 0, "station {station}");
        assert!(run.min_follow_m > 4.8);
    }
}

#[test]
fn keep_the_normal_gap_when_the_partner_continues_across_the_lane() {
    let course = ClosedCourse::mixed().unwrap();
    let mut field = AssignedField::new(&course, &[2, 4, 3]).unwrap();
    let run = timed_reports(
        &mut field,
        2,
        147.74995,
        (0.31183, 1.30237, 11.78807, 1.39295),
        false,
        (8, None),
        Some((17.99603, 2.09792, 27.31657)),
    );
    assert_eq!(run.contact_ticks, 0);
    assert!(run.min_follow_m > 4.8);
}

#[test]
fn keep_the_same_pair_clear_as_the_rear_gap_and_distance_to_the_bend_change() {
    let course = ClosedCourse::mixed().unwrap();
    for (slot, station, change, outside, turn_s, interval, phase) in [
        // Only 65 mm separate the cars during the pass. The driver
        // must open a rear gap before braking for the outside car.
        (
            2,
            154.22031,
            (0.573, 0.98499, 15.04082, 0.84775),
            (29.31952, 2.065, 27.47922),
            1.899413,
            8,
            1,
        ),
        // The outside car draws level as the partner turns away from
        // our lane. The rear gap is sufficient for both cars to turn.
        (
            2,
            186.46077,
            (0.01528, 0.27015, 12.71082, 1.09394),
            (15.78333, 2.43222, 27.80628),
            1.384967,
            40,
            32,
        ),
        // The partner still crosses on a steady heading at the start
        // of the outside pass.
        (
            2,
            167.89229,
            (-0.21236, 0.50508, 9.06193, 0.65798),
            (26.04712, 2.3324, 26.51542),
            2.364995,
            1,
            0,
        ),
        // The outside car has more than 0.5 m of side clearance.
        // The bend ahead can still cause a brake command.
        (
            2,
            176.1342,
            (0.74673, 0.56426, 12.93062, 0.83156),
            (31.41437, 2.5116, 28.02791),
            1.696601,
            8,
            7,
        ),
        // The driver is already braking when the outside car draws level.
        (
            2,
            160.73638,
            (-0.30255, 0.96826, 11.74432, 1.05297),
            (34.04977, 2.26197, 32.0156),
            1.334135,
            8,
            0,
        ),
        // The partner still has more than 0.5 m of side clearance
        // when the driver starts to track the two cars.
        (
            2,
            161.41007,
            (-0.6235, 0.65058, 10.22587, 0.63274),
            (26.51162, 2.31176, 28.57674),
            2.400077,
            40,
            21,
        ),
        // The outside car gets clear before the partner can close the
        // rear gap. Braking for the outside car causes rear contact.
        (
            1,
            165.23175,
            (-1.1327, 0.75503, 9.68349, 0.9413),
            (26.8378, 2.32906, 26.96345),
            1.738882,
            40,
            8,
        ),
        (
            2,
            162.7109,
            (0.09874, 1.10457, 12.26784, 0.88959),
            (29.63916, 2.43438, 31.77565),
            1.778901,
            12,
            4,
        ),
        (
            2,
            163.48212,
            (-0.81004, 0.39176, 9.95067, 0.77893),
            (30.73121, 2.23634, 28.81794),
            1.482766,
            1,
            0,
        ),
        (
            1,
            155.87379,
            (-0.09412, 1.04189, 12.21513, 0.92272),
            (33.00739, 2.4206, 29.93661),
            1.721571,
            40,
            9,
        ),
        // The gap to the partner changes during the outside pass.
        // Check both columns with ten position reports per second.
        (
            2,
            171.47467,
            (0.99424, 0.71267, 12.05473, 0.73137),
            (29.86995, 2.453, 28.23138),
            1.372176,
            40,
            15,
        ),
        (
            1,
            163.04762,
            (-0.58833, 0.61645, 10.11323, 0.88717),
            (30.63846, 2.31667, 29.22881),
            1.851169,
            40,
            31,
        ),
    ] {
        let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
        let run = simulate_reports(
            &mut field,
            slot,
            station,
            change,
            false,
            Reports {
                steps: 14 * HZ,
                cancel_after_s: Some(turn_s - change.1),
                ..Reports::new(interval, Some(phase))
            },
            Some(outside),
        );
        assert_eq!(run.contact_ticks, 0, "slot {slot}, station {station}");
        assert!(run.min_follow_m > 4.8, "slot {slot}, station {station}");
        if outside.1 < 2.10 {
            // The outside car draws level after three seconds.
            assert!(run.brakes.iter().any(|t| (3 * HZ..4 * HZ).contains(t)));
        }
    }
}

#[test]
fn recognize_the_outside_car_when_it_returns_beside_the_driver() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for (interval, phase) in [(1, 0), (8, 0), (8, 7), (40, 0), (40, 39)] {
            let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
            let run = simulate_reports(
                &mut field,
                slot,
                158.70469,
                (-0.45196, 0.30846, 9.02128, 0.92542),
                false,
                Reports {
                    steps: 14 * HZ,
                    cancel_after_s: Some(1.639498 - 0.30846),
                    missing_outside: 720..780,
                    ..Reports::new(interval, Some(phase))
                },
                Some((25.80035, 2.29575, 25.83374)),
            );
            assert_eq!(
                run.contact_ticks, 0,
                "slot {slot}, interval {interval}, phase {phase}"
            );
            assert!(run.min_follow_m > 4.8);
        }
    }
}

#[test]
fn leave_room_for_the_tail_before_the_outside_car_turns() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for (station, change, outside, straighten, turn, interval, phase) in [
            // The partner stays just outside the lane. Do not open
            // the row gap on the basis of a small predicted overlap.
            (
                160.157404,
                (0.601566, 0.95401, 15.298261, 0.789607),
                (29.570162, 2.059662, 27.623981),
                1.896043,
                (1207, 0.241),
                8,
                6,
            ),
            (
                151.859418,
                (0.586208, 1.027118, 15.672469, 0.784724),
                (29.096759, 2.072187, 27.391948),
                1.908176,
                (1386, 0.088),
                8,
                3,
            ),
            // The bend enters the normal preview while the partner
            // straightens. The outside car can still pass on the straight.
            (
                154.879595,
                (0.604175, 1.034055, 15.335028, 0.81084),
                (29.259342, 2.078629, 27.278487),
                1.91353,
                (1310, 0.201),
                1,
                0,
            ),
            // The normal preview ends at different steps in the two columns.
            (
                155.274083,
                (0.580694, 0.968147, 15.322592, 0.82249),
                (29.402726, 2.034606, 27.822712),
                1.869979,
                (1310, 0.131),
                8,
                4,
            ),
            (
                155.774478,
                (0.559685, 1.023678, 15.295068, 0.819223),
                (29.894632, 2.050321, 27.187173),
                1.846001,
                (1241, 0.062),
                40,
                34,
            ),
            // The car behind straightens with a small overlap in our lane.
            (
                152.551185,
                (0.616643, 0.968684, 14.777243, 0.829746),
                (29.36991, 2.001184, 27.310191),
                1.905229,
                (1364, 0.338),
                8,
                1,
            ),
            (
                155.34986,
                (0.571096, 0.948809, 14.889863, 0.830547),
                (29.210381, 2.006764, 27.650556),
                1.901487,
                (1353, 0.364),
                8,
                7,
            ),
            (
                147.514471,
                (0.207494, 1.160957, 13.123751, 0.869785),
                (38.697798, 2.004971, 28.572174),
                1.801524,
                (1400, 0.317),
                8,
                3,
            ),
            (
                148.422547,
                (0.224918, 1.160773, 13.250115, 0.871143),
                (39.27857, 2.004472, 28.653892),
                1.7928,
                (1396, 0.304),
                40,
                35,
            ),
            // The rear gap stays close to 6 m. Do not start to steer.
            (
                169.22304,
                (-0.02055, 0.25, 15.57269, 0.84817),
                (25.13243, 2.021403, 26.55815),
                1.865104,
                (934, 0.065),
                1,
                0,
            ),
            // Full braking while the other car passes the second row.
            (
                155.639433,
                (0.523848, 0.950576, 14.738069, 0.830452),
                (29.695412, 2.001615, 27.230225),
                1.83458,
                (874, 0.349),
                8,
                0,
            ),
            (
                155.53903,
                (0.503032, 0.991877, 15.10567, 0.879483),
                (28.685588, 2.005082, 27.50957),
                1.962205,
                (848, 0.36),
                40,
                31,
            ),
            // The partner behind the first row will enter the lane.
            (
                155.618054,
                (0.563613, 0.948465, 14.771975, 0.853768),
                (29.207674, 2.009146, 27.415042),
                1.935421,
                (1281, 0.266),
                8,
                7,
            ),
            // Do not move too early when the partner can stay outside.
            (
                155.574663,
                (0.496757, 0.995395, 15.255826, 0.815624),
                (29.96515, 2.057864, 27.20154),
                1.837469,
                (1353, 0.139),
                8,
                0,
            ),
            // The tail passes the second row before the next report.
            (
                154.054986,
                (0.65741, 0.962354, 15.209745, 0.8514),
                (29.09301, 2.015891, 27.298064),
                1.865369,
                (805, 0.202),
                40,
                13,
            ),
            (
                147.525409,
                (0.259329, 1.099624, 12.955299, 0.870127),
                (38.750927, 2.002081, 28.549382),
                1.890431,
                (985, 0.361),
                8,
                7,
            ),
            // The first row receives every report during the turn.
            (
                145.932301,
                (0.327175, 1.126166, 12.77572, 0.894325),
                (39.831126, 2.003067, 28.556395),
                1.887253,
                (1288, 0.227),
                1,
                0,
            ),
            // A late steering input would move our tail into the other car.
            (
                155.823732,
                (0.620515, 0.979754, 14.805324, 0.855048),
                (29.498971, 2.001073, 27.772795),
                1.917735,
                (1205, 0.295),
                1,
                0,
            ),
        ] {
            let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
            let run = simulate_reports(
                &mut field,
                slot,
                station,
                change,
                false,
                Reports {
                    steps: 14 * HZ,
                    cancel_after_s: Some(straighten - change.1),
                    outside_turn: Some(turn),
                    ..Reports::new(interval, Some(phase))
                },
                Some(outside),
            );
            let case = format!("slot {slot} at {station} m");
            assert_eq!(run.contact_ticks, 0, "{case}");
            assert!(run.min_follow_m > 4.8, "{case}");
        }
    }
}

#[test]
fn keep_the_row_clear_when_the_outside_car_turns_away() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for (station, change, outside, straighten, starts) in [
            (
                154.22031,
                (0.573, 0.98499, 15.04082, 0.84775),
                (29.31952, 2.065, 27.47922),
                1.899413,
                &[1080, 1140, 1200][..],
            ),
            (
                146.7262,
                (0.27359, 1.143, 13.02372, 0.8865),
                (39.20267, 2.065, 28.90596),
                1.856227,
                &[1080, 1140, 1200],
            ),
            (
                158.10698,
                (0.23552, 1.00399, 14.31324, 0.73257),
                (32.39575, 2.074127, 30.45179),
                2.144547,
                &[900],
            ),
        ] {
            for &start in starts {
                let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
                let run = simulate_reports(
                    &mut field,
                    slot,
                    station,
                    change,
                    false,
                    Reports {
                        steps: 14 * HZ,
                        cancel_after_s: Some(straighten - change.1),
                        outside_turn: Some((start, 0.12)),
                        ..Reports::new(1, Some(0))
                    },
                    Some(outside),
                );
                let case = format!("slot {slot} at {station} m, turn at {start}");
                assert_eq!(run.contact_ticks, 0, "{case}");
                assert!(run.min_follow_m > 4.8, "{case}");
            }
        }
    }
}

#[test]
fn check_a_slow_partner_and_a_partner_that_stays_in_its_lane() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for (station, change, outside, straighten, turn, phase) in [
            (
                156.7964,
                (-0.13635, 0.47859, 9.27084, 0.92605),
                (37.18815, 2.029679, 26.05816),
                1.735808,
                (843, 0.233),
                32,
            ),
            (
                152.517808,
                (0.534393, 0.951979, 14.880567, 0.811492),
                (29.514612, 2.077698, 27.440171),
                1.845455,
                (1086, 0.177),
                28,
            ),
        ] {
            let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
            let run = simulate_reports(
                &mut field,
                slot,
                station,
                change,
                false,
                Reports {
                    steps: 14 * HZ,
                    cancel_after_s: Some(straighten - change.1),
                    outside_turn: Some(turn),
                    ..Reports::new(40, Some(phase))
                },
                Some(outside),
            );
            assert_eq!(run.contact_ticks, 0, "slot {slot} at {station} m");
            assert!(run.min_follow_m > 4.8);
        }
    }
}

#[test]
fn keep_the_matched_row_clear_when_one_report_stops() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        // Two reports can omit one car for a total of 80 steps.
        for phase in [35, 39] {
            for (partner, outside) in [(1200..1260, 0..0), (0..0, 1200..1260)] {
                let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
                let run = simulate_reports(
                    &mut field,
                    slot,
                    154.22031,
                    (0.573, 0.98499, 15.04082, 0.84775),
                    false,
                    Reports {
                        steps: 14 * HZ,
                        cancel_after_s: Some(1.899413 - 0.98499),
                        missing_partner: partner.clone(),
                        missing_outside: outside,
                        ..Reports::new(40, Some(phase))
                    },
                    Some((29.31952, 2.065, 27.47922)),
                );
                let case = format!("slot {slot}, phase {phase}, partner gap {partner:?}");
                assert_eq!(run.contact_ticks, 0, "{case}");
                assert!(run.min_follow_m > 4.8, "{case}");
                assert!(!run.brakes.contains(&1205), "{case}");
                // The outside car still needs space when it draws level.
                assert!(run.brakes.contains(&1350), "{case}");
            }
        }
    }
}

#[test]
fn check_the_same_pass_when_the_row_partner_returns() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for interval in [1, 8, 40] {
            let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
            let run = simulate_reports(
                &mut field,
                slot,
                186.46077,
                (0.01528, 0.27015, 12.71082, 1.09394),
                false,
                Reports {
                    steps: 14 * HZ,
                    cancel_after_s: Some(1.384967 - 0.27015),
                    missing_partner: 600..660,
                    ..Reports::new(interval, Some(interval - 1))
                },
                Some((15.78333, 2.43222, 27.80628)),
            );
            // Keep the brake while the partner is missing. Check the
            // pass again as soon as the next report contains both cars.
            if interval == 1 {
                assert!(run.brakes.contains(&600));
                assert!(run.brakes.contains(&659));
                assert!(!run.brakes.contains(&660));
            }
            assert_eq!(run.contact_ticks, 0, "slot {slot}, interval {interval}");
            assert!(run.min_follow_m > 4.8);
        }
    }
}

#[test]
fn check_the_same_pair_after_two_missing_outside_reports() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
        let run = simulate_reports(
            &mut field,
            slot,
            154.22031,
            (0.573, 0.98499, 15.04082, 0.84775),
            false,
            Reports {
                steps: 14 * HZ,
                cancel_after_s: Some(1.899413 - 0.98499),
                // Each missing report removes the car for 40 steps.
                missing_outside: 840..920,
                ..Reports::new(40, Some(39))
            },
            Some((29.31952, 2.065, 27.47922)),
        );
        assert_eq!(run.contact_ticks, 0, "slot {slot}");
        assert!(run.min_follow_m > 4.8);
    }
}

#[test]
fn keep_space_at_the_bend_after_a_break_in_the_outside_pass() {
    let course = ClosedCourse::mixed().unwrap();
    for (station, change, outside, turn_s, reports) in [
        // One position report omits the partner during a close pass.
        (
            154.22031,
            (0.573, 0.98499, 15.04082, 0.84775),
            (29.31952, 2.065, 27.47922),
            1.899413,
            Reports {
                missing_partner: 1140..1200,
                ..Reports::new(40, Some(39))
            },
        ),
        // The partner report stops for 150 ms after the outside pass.
        (
            160.73638,
            (-0.30255, 0.96826, 11.74432, 1.05297),
            (34.04977, 2.26197, 32.0156),
            1.334135,
            Reports {
                missing_partner: 1020..1080,
                ..Reports::new(1, Some(0))
            },
        ),
        // The outside car turns away before it completes the pass.
        (
            167.29323,
            (0.34262, 0.42937, 13.46406, 0.70445),
            (19.98648, 2.44999, 30.48492),
            1.412968,
            Reports {
                outside_turn: Some((660, 0.12)),
                ..Reports::new(1, Some(0))
            },
        ),
        // The outside car disappears and later returns.
        (
            167.29323,
            (0.34262, 0.42937, 13.46406, 0.70445),
            (19.98648, 2.44999, 30.48492),
            1.412968,
            Reports {
                missing_outside: 660..720,
                ..Reports::new(8, Some(7))
            },
        ),
    ] {
        let mut field = AssignedField::new(&course, &[2, 3, 4]).unwrap();
        let run = simulate_reports(
            &mut field,
            2,
            station,
            change,
            false,
            Reports {
                steps: 14 * HZ,
                cancel_after_s: Some(turn_s - change.1),
                ..reports
            },
            Some(outside),
        );
        assert_eq!(run.contact_ticks, 0, "station {station}");
        assert!(run.min_follow_m > 4.8, "station {station}");
    }
}

#[test]
fn keep_the_rear_gap_when_the_inside_partner_stays_on_a_straight_heading() {
    let mut points = server_bots_sim::mixed_course::mixed_loop();
    for slot in [2, 1] {
        // Mirror the bend and the columns for a right turn.
        if slot == 1 {
            for point in &mut points {
                point[1] = -point[1];
            }
        }
        let course = ClosedCourse::new(&points, [100., 800., 1415.]).unwrap();
        for (station, change, outside, turn_s, interval, phase) in [
            // The partner is still beside the driver after the outside pass.
            (
                157.09804,
                (-0.32401, 1.11992, 13.4734, 0.86679),
                (27.11013, 2.32804, 28.63348),
                1.15942,
                12,
                6,
            ),
            // The outside car has passed. The driver must start to open
            // the gap before the speeds match exactly.
            (
                170.50803,
                (0.00016, 0.59041, 15.95605, 0.69573),
                (19.56367, 2.77502, 28.79264),
                0.885042,
                12,
                6,
            ),
            // The rear gap opens before the road starts to turn.
            (
                160.9571,
                (0.24054, 0.99329, 13.09936, 0.88265),
                (30.0311, 2.35715, 30.64335),
                1.100448,
                8,
                4,
            ),
        ] {
            let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
            let run = simulate_reports(
                &mut field,
                slot,
                station,
                change,
                false,
                Reports {
                    steps: 14 * HZ,
                    cancel_after_s: Some(turn_s - change.1),
                    ..Reports::new(interval, Some(phase))
                },
                Some(outside),
            );
            assert_eq!(run.contact_ticks, 0, "slot {slot} at {station} m");
        }
    }
}

#[test]
fn keep_the_front_row_clear_of_a_faster_lane_change_before_the_bend() {
    let course = ClosedCourse::mixed().unwrap();
    for (station, change, outside) in [
        // In the second column the bend first enters the preview
        // at the nose of the car during the outside pass.
        (
            160.723317,
            (0.133185, 1.029777, 12.99426, 0.91532),
            (30.079874, 2.354537, 31.161545),
        ),
        (
            169.674316,
            (0.993203, 0.5015, 13.284048, 0.676398),
            (24.326953, 2.252537, 23.439461),
        ),
        (
            162.832099,
            (-0.079644, 0.517837, 14.635641, 0.747867),
            (21.41917, 2.312014, 23.359567),
        ),
    ] {
        for slot in [1, 2] {
            for (interval, phase) in [(1, None), (8, Some(1)), (40, None), (40, Some(32))] {
                let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
                let run = simulate_reports(
                    &mut field,
                    slot,
                    station,
                    change,
                    false,
                    Reports {
                        steps: 14 * HZ,
                        ..Reports::new(interval, phase)
                    },
                    Some(outside),
                );
                assert_eq!(
                    run.contact_ticks, 0,
                    "{station} {slot} {interval} {phase:?}"
                );
            }
        }
    }
}

#[test]
fn keep_the_normal_pass_check_if_the_partner_reaches_the_lane_centre() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
        let run = simulate_reports(
            &mut field,
            slot,
            115.666317,
            (0.479202, 0.706144, 15.349422, 0.588664),
            false,
            Reports {
                steps: 14 * HZ,
                ..Reports::new(8, Some(6))
            },
            Some((24.054668, 2.467234, 23.221585)),
        );
        assert_eq!(run.contact_ticks, 0);
    }
}

#[test]
fn keep_the_normal_gap_if_the_outside_pass_extends_into_a_bend() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
        let run = timed_reports(
            &mut field,
            slot,
            162.25404,
            (0.153409, 1.027181, 11.864327, 0.949307),
            false,
            (40, Some(5)),
            Some((51.36711, 2.478378, 36.648808)),
        );
        assert_eq!(run.peak, 0.);
    }
}

#[test]
fn keep_the_outside_clear_if_another_car_can_catch_us_during_braking() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for (lead, outside) in [
            (0.8, (16., 2.4, 19.4)),
            (0., (19., 2.1, 27.)),
            (0., (19., 2.2, 27.)),
            // This car passes before our tail clears the other car in the row.
            (0., (8., 2.1, 27.)),
        ] {
            for interval in [1, 40] {
                let mut field = AssignedField::new(&course, &[slot]).unwrap();
                let run = timed_reports(
                    &mut field,
                    slot,
                    90.,
                    (lead, 1., 13., 1.5),
                    false,
                    (interval, None),
                    Some(outside),
                );
                assert_eq!(
                    run.peak, 0.,
                    "slot {slot}, interval {interval}, outside {outside:?}"
                );
            }
        }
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
    let mut field = AssignedField::new(&course, &[2]).unwrap();
    run_partner(&mut field, 2, station, (lead, ramp, speed, drift), steady).peak
}

#[derive(Default)]
struct CrossingResult {
    peak: f64,
    peak_steer: f64,
    min_follow_m: f64,
    max_split_m: f64,
    brakes: Vec<u32>,
    contact_ticks: u32,
    hit_outside: bool,
    min_speed: f64,
    resume_gap: Option<f64>,
}

fn run_partner(
    field: &mut AssignedField<'_>,
    slot: u8,
    station: f64,
    change: Change,
    steady: bool,
) -> CrossingResult {
    run_reports(field, slot, station, change, steady, 1)
}

fn run_reports(
    field: &mut AssignedField<'_>,
    slot: u8,
    station: f64,
    change: Change,
    steady: bool,
    interval: u32,
) -> CrossingResult {
    timed_reports(field, slot, station, change, steady, (interval, None), None)
}

#[test]
fn allow_for_the_outside_tail_with_a_turn_estimate_and_a_rear_row() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for (station, change, outside, cancel, turn, phase) in [
            (
                167.562650,
                (0.518648, 1.025359, 15.206649, 0.810267),
                (29.161278, 2.009992, 28.292222),
                1.906860,
                (1322, 0.144),
                9,
            ),
            (
                168.351671,
                (0.593364, 0.952607, 15.125884, 0.804775),
                (29.763876, 2.021621, 28.582817),
                1.890605,
                (1333, 0.327),
                6,
            ),
        ] {
            let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
            let run = simulate_reports(
                &mut field,
                slot,
                station,
                change,
                false,
                Reports {
                    relay_age_steps: Some(0),
                    cancel_after_s: Some(cancel - change.1),
                    outside_turn: Some(turn),
                    ..Reports::new(12, Some(phase))
                },
                Some(outside),
            );
            assert_eq!(run.contact_ticks, 0, "Slot {slot}, station {station}");
            assert!(run.min_follow_m > 8.);
        }
    }
}

#[test]
fn brake_before_the_centres_draw_level_with_a_delayed_relay_report() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for (station, change, outside, cancel, turn, phase) in [
            (
                166.442107,
                (0.596375, 1.063677, 15.159853, 0.885017),
                (29.902155, 2.021565, 28.034549),
                1.961858,
                (1293, 0.126),
                4,
            ),
            (
                162.980074,
                (0.473708, 0.948034, 15.714752, 0.895188),
                (28.131628, 2.095112, 27.283529),
                1.913184,
                (1167, 0.327),
                10,
            ),
        ] {
            let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
            let run = simulate_reports(
                &mut field,
                slot,
                station,
                change,
                false,
                Reports {
                    relay_age_steps: Some(10),
                    steps: 14 * HZ,
                    cancel_after_s: Some(cancel - change.1),
                    outside_turn: Some(turn),
                    ..Reports::new(12, Some(phase))
                },
                Some(outside),
            );
            assert_eq!(run.contact_ticks, 0, "Slot {slot}, station {station}");
            assert!(run.min_follow_m > 8.);
        }
    }
}

#[test]
fn open_the_row_gap_during_a_fast_pass_without_changing_slower_passes() {
    let course = ClosedCourse::mixed().unwrap();
    for (station, change, outside, cancel, turn, phase) in [
        // The outside car draws level before the lead can reach 9 m.
        (
            152.425525,
            (0.529163, 0.909527, 15.365188, 0.782819),
            (26.377202, 2.031575, 29.978931),
            1.943141,
            (1255, 0.117),
            16,
        ),
        // An earlier correction caused contact with the partner or
        // with the outside car if it also applied to slower passes.
        (
            145.422300,
            (0.498961, 0.971392, 14.454023, 0.805617),
            (27.352718, 2.073193, 26.690717),
            1.933698,
            (1197, 0.084),
            2,
        ),
        (
            158.325933,
            (0.593818, 1.072270, 14.153010, 0.831478),
            (27.877227, 2.010234, 27.686120),
            1.910548,
            (1140, 0.360),
            10,
        ),
    ] {
        // One report interval is 50 ms. The rear row can cause
        // full braking when reports from the same row stop.
        for count in 0..=4 {
            // The bridge needs two consecutive reports from the same
            // car to estimate the turn rate. Also test a supplied rate.
            for require_previous_report in [false, true] {
                let missing = 720..720 + 20 * count;
                for slot in [1, 2] {
                    let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
                    let run = simulate_reports(
                        &mut field,
                        slot,
                        station,
                        change,
                        false,
                        Reports {
                            missing_partner: missing.clone(),
                            require_previous_report,
                            relay_age_steps: Some(12),
                            steps: 14 * HZ,
                            cancel_after_s: Some(cancel - change.1),
                            outside_turn: Some(turn),
                            ..Reports::new(20, Some(phase))
                        },
                        Some(outside),
                    );
                    let case = format!("slot {slot}, station {station}, missing {missing:?}, require previous {require_previous_report}");
                    assert_eq!(run.contact_ticks, 0, "{case}");
                    assert!(run.min_follow_m > 8., "{case}");
                }
            }
        }
    }
}

#[test]
fn keep_the_lead_when_the_outside_car_moves_away_without_a_body_turn_rate() {
    let course = ClosedCourse::mixed().unwrap();
    let change = (
        0.4963324837852269,
        0.988336883764714,
        16.38929644115269,
        0.7827313830703497,
    );
    let outside = (26.322222106857225, 2.009482025188394, 29.452045620651916);
    // A second brake input lets the partner catch up before the bend.
    // With four missing reports the outside car reaches the local
    // tail first. The relay supplies turns separately from the bodies.
    for slot in [1, 2] {
        for count in 0..=4 {
            for require_previous_report in [false, true] {
                let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
                let run = simulate_reports(
                    &mut field,
                    slot,
                    149.9989172462374,
                    change,
                    false,
                    Reports {
                        missing_partner: 825..825 + 20 * count,
                        relay_age_steps: Some(8),
                        require_previous_report,
                        steps: 14 * HZ,
                        cancel_after_s: Some(1.9508090764091461 - change.1),
                        outside_turn: Some((948, 0.359)),
                        ..Reports::new(20, Some(12))
                    },
                    Some(outside),
                );
                let case = format!(
                    "slot {slot}, missing {count}, require previous {require_previous_report}"
                );
                assert_eq!(run.contact_ticks, 0, "{case}");
                assert!(run.min_follow_m > 8., "{case}");
            }
        }
    }
}

#[test]
fn keep_the_lead_until_a_fast_parallel_car_clears_the_row() {
    let course = ClosedCourse::mixed().unwrap();
    let change = (
        0.4515624781325459,
        1.0500090060289948,
        16.46392202200368,
        0.7867974689905531,
    );
    let outside = (25.40705817937851, 2.049420132003259, 30.016182741895317);
    // The passing car stays parallel until step 1232. Before the
    // change, the partner touched the tail at step 1159 with all
    // reports and at step 1007 with four missing reports.
    for count in 0..=4 {
        for slot in [1, 2] {
            for require_previous_report in [false, true] {
                let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
                let run = simulate_reports(
                    &mut field,
                    slot,
                    154.9492809367366,
                    change,
                    false,
                    Reports {
                        missing_partner: 847..847 + 20 * count,
                        relay_age_steps: Some(8),
                        require_previous_report,
                        steps: 14 * HZ,
                        cancel_after_s: Some(1.9509754984097667 - change.1),
                        outside_turn: Some((1232, 0.053)),
                        ..Reports::new(20, Some(8))
                    },
                    Some(outside),
                );
                let case = format!(
                    "slot {slot}, missing {count}, require previous {require_previous_report}"
                );
                assert_eq!(run.contact_ticks, 0, "{case}");
                assert!(run.min_follow_m > 8., "{case}");
            }
        }
    }
}

#[test]
fn keep_the_parallel_partner_clear_when_the_outside_car_starts_to_turn() {
    let course = ClosedCourse::mixed().unwrap();
    let change = (
        0.47069688688963646,
        1.0369635747279973,
        15.680782855609431,
        0.8149468199070543,
    );
    let outside = (27.99334865771234, 2.0951676300275137, 27.831797381583602);
    // The outside car starts to turn just after it draws level.
    // With updates every 12 steps, an age of 16 steps gave contact.
    // The same paths with an age of 17 steps stayed clear.
    for interval in [1, 8, 12, 40] {
        for age in [0, 2, 14, 16, 17, 28] {
            for slot in [1, 2] {
                let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
                let run = simulate_reports(
                    &mut field,
                    slot,
                    164.88963854243048,
                    change,
                    false,
                    Reports {
                        relay_age_steps: Some(age),
                        require_previous_report: true,
                        steps: 14 * HZ,
                        cancel_after_s: Some(1.841930858662177 - change.1),
                        outside_turn: Some((1207, 0.169)),
                        ..Reports::new(interval, Some(0))
                    },
                    Some(outside),
                );
                let case = format!("interval {interval}, age {age}, slot {slot}");
                assert_eq!(run.contact_ticks, 0, "{case}");
                assert!(run.min_follow_m > 8., "{case}");
            }
        }
    }
}

#[test]
fn keep_room_for_the_outside_car_when_a_turn_report_arrives_late() {
    let course = ClosedCourse::mixed().unwrap();
    // The car in the same row starts to straighten. A faster car
    // passes on the other side and then turns away before the bend.
    for (station, change, outside, cancel, turn, phase) in [
        (
            160.186294,
            (0.573029, 1.079489, 14.651117, 0.844190),
            (28.153083, 2.024865, 27.297615),
            1.913242,
            (1159, 0.252),
            6,
        ),
        (
            156.591653,
            (0.455339, 0.910072, 16.054991, 0.810064),
            (30.519945, 2.009693, 27.599764),
            1.854064,
            (1386, 0.016),
            6,
        ),
        (
            160.082575,
            (0.549470, 0.951195, 14.852949, 0.854476),
            (30.873394, 2.097349, 28.024419),
            1.919937,
            (1465, 0.186),
            8,
        ),
        // A lower local speed lets the outside car pass before the bend.
        // These two cases had contact on the straight in both columns.
        (
            163.610912,
            (0.529648, 0.993726, 14.623562, 0.806453),
            (30.575226, 2.019162, 28.248854),
            1.908863,
            (1234, 0.023),
            0,
        ),
        (
            163.901704,
            (0.543447, 0.929055, 14.785011, 0.813993),
            (30.596836, 2.097460, 26.520955),
            1.907432,
            (1185, 0.229),
            1,
        ),
        // The turn starts only 20 ms before contact without the later
        // gap target. A 25 ms report cannot show that turn in time.
        (
            168.417976,
            (0.450875, 1.079494, 15.451396, 0.886924),
            (30.695181, 2.016980, 28.056233),
            1.960857,
            (1337, 0.366),
            3,
        ),
        // The other car can cross the edge of our lane after receipt.
        // It then moves parallel to us while the outside car passes.
        (
            157.727420,
            (0.584545, 0.932666, 15.013910, 0.793785),
            (30.713049, 2.020280, 27.787326),
            1.901486,
            (1305, 0.358),
            11,
        ),
        (
            156.984338,
            (0.590461, 1.082753, 14.687132, 0.799825),
            (30.224299, 2.005761, 27.422658),
            1.876648,
            (1444, 0.219),
            8,
        ),
        (
            152.638090,
            (0.564103, 0.987495, 15.644427, 0.798757),
            (28.336948, 2.009116, 27.233993),
            1.886778,
            (1351, 0.187),
            11,
        ),
        // A lower fixed speed can make the partner catch up too soon.
        (
            156.243081,
            (0.498614, 0.923783, 15.687830, 0.813358),
            (30.332494, 2.098988, 27.380394),
            1.951099,
            (1170, 0.148),
            1,
        ),
    ] {
        for slot in [1, 2] {
            for age in [0, 2, 10, 14, 26] {
                let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
                let run = simulate_reports(
                    &mut field,
                    slot,
                    station,
                    change,
                    false,
                    Reports {
                        relay_age_steps: Some(age),
                        steps: 14 * HZ,
                        cancel_after_s: Some(cancel - change.1),
                        outside_turn: Some(turn),
                        ..Reports::new(12, Some(phase))
                    },
                    Some(outside),
                );
                let case = format!("slot {slot}, station {station}, age {age}");
                assert_eq!(run.contact_ticks, 0, "{case}");
                assert!(run.min_follow_m > 6., "{case}");
            }
        }
    }
}

#[test]
fn avoid_extra_contact_after_a_wider_pass() {
    let course = ClosedCourse::mixed().unwrap();
    let change = (0.552150, 1.010771, 13.507359, 0.814535);
    for slot in [1, 2] {
        let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
        let run = simulate_reports(
            &mut field,
            slot,
            170.411430,
            change,
            false,
            Reports {
                relay_age_steps: Some(20),
                steps: 14 * HZ,
                cancel_after_s: Some(1.838785 - change.1),
                outside_turn: Some((1325, 0.368)),
                ..Reports::new(16, Some(8))
            },
            Some((27.008012, 2.046406, 27.167181)),
        );
        // The first column already has a later contact on the base
        // path. Do not add a contact during the outside pass.
        assert!(!run.hit_outside, "slot {slot}");
        if slot == 1 {
            assert!(run.contact_ticks <= 66);
            assert!(run.peak < 0.0011);
        } else {
            assert_eq!(run.contact_ticks, 0);
        }
        assert!(run.min_follow_m > 8.5);
    }
}

#[test]
fn leave_room_for_the_outside_tail_as_the_partner_closes_the_rear_gap() {
    let course = ClosedCourse::mixed().unwrap();
    // The partner straightens behind us. The outside car turns away
    // just before its tail clears our nose. A hard stop closes the rear gap.
    let change = (0.475917, 0.967579, 15.104410, 0.822678);
    for slot in [1, 2] {
        let late = (1121, 0.212);
        let early = (1080, 0.41);
        let sooner = (1068, 0.41);
        let earliest = (1056, 0.41);
        for (age, clearance, turn) in [
            (12, 0.017161, (1005, 0.41)),
            (12, 0.017161, (920, 0.41)),
            (12, 0.001, (835, 0.08)),
            (0, 0.015, earliest),
            (12, 0.015, earliest),
            (20, 0.015, earliest),
            (28, 0.015, earliest),
            (0, 0.015, sooner),
            (12, 0.015, sooner),
            (20, 0.015, sooner),
            (28, 0.015, sooner),
            (12, 0.001, late),
            (12, 0.017161, late),
            (12, 0.049, late),
            (12, 0.099, late),
            (12, 0.015, early),
            (12, 0.017161, early),
            (20, 0.015, early),
            (28, 0.015, early),
            (20, 0.017161, early),
            (28, 0.017161, early),
        ] {
            let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
            let run = simulate_reports(
                &mut field,
                slot,
                153.389855,
                change,
                false,
                Reports {
                    relay_age_steps: Some(age),
                    steps: 14 * HZ,
                    cancel_after_s: Some(1.851777 - change.1),
                    outside_turn: Some(turn),
                    ..Reports::new(12, Some(4))
                },
                Some((25.186949, 2. + clearance, 28.920116)),
            );
            let case = format!("slot {slot}, age {age}, clearance {clearance}, turn {turn:?}");
            assert_eq!(run.contact_ticks, 0, "{case}, peak {}", run.peak);
            // Check the control input as well as the separation. A large
            // turn can move the rear corner towards the other car in the row.
            assert!(run.peak_steer < 0.25, "{case}, steering {}", run.peak_steer);
            assert!(run.min_follow_m > 8.5, "{case}");
        }
    }
}

#[test]
fn keep_the_tail_clear_if_the_inside_car_enters_before_the_pass() {
    let course = ClosedCourse::mixed().unwrap();
    let change = (0.475917, 0.967579, 14.75, 0.822678);
    // At formation pace we can open a full row when the outside car
    // draws level. At lane entry we have less room. The old driver
    // braked too early, then braked again into the inside car.
    for slot in [1, 2] {
        for (interval, phase, delay, turn) in [
            (40, 4, 0, (955, 0.08)),
            (1, 0, 0, (1075, 0.41)),
            (40, 4, 28, (1075, 0.41)),
        ] {
            let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
            let run = simulate_reports(
                &mut field,
                slot,
                153.389855,
                change,
                false,
                Reports {
                    relay_age_steps: Some(delay),
                    steps: 14 * HZ,
                    cancel_after_s: Some(1.851777 - change.1),
                    outside_turn: Some(turn),
                    ..Reports::new(interval, Some(phase))
                },
                Some((25.186949, 2.017161, 28.920116)),
            );
            let case = format!("slot {slot}, interval {interval}, delay {delay}, turn {turn:?}");
            assert_eq!(run.contact_ticks, 0, "{case}, peak {}", run.peak);
            assert!(run.min_follow_m > 8.5, "{case}, gap {}", run.min_follow_m);
            assert!(run.peak_steer < 0.25, "{case}, steer {}", run.peak_steer);
        }
    }
}

#[test]
fn prepare_for_a_slow_pass_before_the_tail_clears() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        // At 14.4 m/s the inside car falls behind by more than
        // 5 m/s. A crossing check used to cancel the correction on
        // the straight. At 14.35 m/s full braking can start before
        // the next report. Also check a 100 ms gap in the reports.
        for (speed, interval, phase, delay, missing, turn) in [
            (14.4, 40, 4, 12, 0..0, (955, 0.08)),
            (14.22, 40, 21, 28, 0..0, (835, 0.08)),
            (14.25, 40, 21, 28, 0..0, (955, 0.08)),
            (14.35, 40, 4, 0, 0..0, (835, 0.08)),
            (14.3, 40, 4, 28, 0..0, (955, 0.08)),
            (14.4, 4, 1, 28, 645..685, (1075, 0.41)),
            (14.5, 40, 4, 12, 0..0, (955, 0.08)),
            (14.3, 8, 4, 28, 0..0, (835, 0.08)),
            (14.45, 4, 1, 28, 645..685, (1075, 0.41)),
            (14.5, 4, 1, 0, 645..685, (1075, 0.41)),
        ] {
            let change = (0.475917, 0.967579, speed, 0.822678);
            let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
            let run = simulate_reports(
                &mut field,
                slot,
                153.389855,
                change,
                false,
                Reports {
                    relay_age_steps: Some(delay),
                    steps: 14 * HZ,
                    cancel_after_s: Some(1.851777 - change.1),
                    outside_turn: Some(turn),
                    missing_outside: missing,
                    ..Reports::new(interval, Some(phase))
                },
                Some((25.186949, 2.017161, 28.920116)),
            );
            let case = format!("slot {slot}, speed {speed}, delay {delay}, turn {turn:?}");
            assert_eq!(run.contact_ticks, 0, "{case}, peak {}", run.peak);
            assert!(run.min_follow_m > 8.5, "{case}, gap {}", run.min_follow_m);
            assert!(run.peak_steer < 0.25, "{case}, steer {}", run.peak_steer);
        }
    }
}

#[test]
fn keep_space_for_both_cars_when_the_stop_gap_opens_during_the_pass() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        // At 15.2 m/s the calculated lead at the start of the pass
        // is just below 6 m. Check both columns and omit each report
        // in turn while the driver makes space for the outside car.
        for (speed, interval, phase, delay, inside, outside, turn) in [
            (15.2, 40, 4, 28, 0..0, 0..0, (1075, 0.41)),
            (15.25, 40, 21, 12, 0..0, 0..0, (955, 0.08)),
            (15.295, 8, 4, 0, 0..0, 0..0, (835, 0.21)),
            (15.2, 4, 1, 0, 600..640, 0..0, (955, 0.08)),
            (15.25, 4, 1, 28, 600..640, 0..0, (1075, 0.41)),
            (15.295, 4, 1, 0, 0..0, 645..685, (1075, 0.41)),
            // The tail can clear between reports. The inside car
            // starts to straighten at step 741. Check a report loss
            // that includes this step and a loss just before it.
            (15.3, 40, 4, 28, 0..0, 0..0, (1075, 0.41)),
            (15.35, 1, 0, 0, 0..0, 0..0, (835, 0.08)),
            (15.35, 4, 1, 0, 0..0, 675..715, (955, 0.08)),
            (15.35, 4, 1, 0, 0..0, 705..745, (955, 0.08)),
            (15.35, 4, 1, 28, 705..745, 0..0, (955, 0.08)),
            (15.35, 4, 1, 28, 0..0, 737..777, (955, 0.08)),
        ] {
            let change = (0.475917, 0.967579, speed, 0.822678);
            let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
            let case =
                format!("slot {slot}, speed {speed}, inside {inside:?}, outside {outside:?}");
            let run = simulate_reports(
                &mut field,
                slot,
                153.389855,
                change,
                false,
                Reports {
                    relay_age_steps: Some(delay),
                    steps: 14 * HZ,
                    cancel_after_s: Some(1.851777 - change.1),
                    outside_turn: Some(turn),
                    missing_partner: inside,
                    missing_outside: outside,
                    ..Reports::new(interval, Some(phase))
                },
                Some((25.186949, 2.017161, 28.920116)),
            );
            assert_eq!(run.contact_ticks, 0, "{case}, peak {}", run.peak);
            assert!(run.min_follow_m > 8.5, "{case}, gap {}", run.min_follow_m);
            assert!(run.peak_steer < 0.25, "{case}, steer {}", run.peak_steer);
        }
    }
}

#[test]
fn check_both_corners_after_a_loss_of_the_outside_report() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        // The first two cases used to have the same initial contact.
        // Only the longer interruption kept the cars together in the bend.
        for (speed, margin, delay, missing) in [
            (15.45, 0.017161, 28, 600..604),
            (15.45, 0.017161, 28, 600..640),
            (15.45, 0.0295, 0, 0..0),
            // With more room outside, keep the original steering check.
            (15.45, 0.0495, 0, 0..0),
            (15.53, 0.052, 0, 0..0),
        ] {
            let case = format!("slot {slot}, speed {speed}, margin {margin}, missing {missing:?}");
            let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
            let change = (0.475917, 0.967579, speed, 0.822678);
            let run = simulate_reports(
                &mut field,
                slot,
                153.389855,
                change,
                false,
                Reports {
                    relay_age_steps: Some(delay),
                    steps: 14 * HZ,
                    cancel_after_s: Some(1.851777 - change.1),
                    outside_turn: Some((955, 0.08)),
                    missing_outside: missing,
                    ..Reports::new(4, Some(1))
                },
                Some((25.186949, 2. + margin, 28.920116)),
            );
            assert_eq!(run.contact_ticks, 0, "{case}, peak {}", run.peak);
            assert!(run.min_follow_m > 8.5, "{case}, gap {}", run.min_follow_m);
            assert!(run.peak_steer < 0.25, "{case}, steer {}", run.peak_steer);
        }
    }
}

#[test]
fn check_the_outside_gap_when_the_first_turn_report_precedes_rear_clearance() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for (margin, inside, outside, turn) in [
            (0.015, 0..0, 675..715, (955, 0.08)),
            (0.027, 675..715, 0..0, (955, 0.08)),
            // The gap decreases below 0.06 m before the next report.
            // The earlier speed request would cause outside contact.
            (0.014, 0..0, 645..685, (1075, 0.41)),
        ] {
            let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
            let change = (0.475917, 0.967579, 15.4, 0.822678);
            let run = simulate_reports(
                &mut field,
                slot,
                153.389855,
                change,
                false,
                Reports {
                    relay_age_steps: Some(0),
                    steps: 14 * HZ,
                    cancel_after_s: Some(1.851777 - change.1),
                    outside_turn: Some(turn),
                    missing_partner: inside,
                    missing_outside: outside,
                    ..Reports::new(40, Some(1))
                },
                Some((25.186949, 2. + margin, 28.920116)),
            );
            let case = format!("slot {slot}, margin {margin}, turn {turn:?}");
            assert_eq!(run.contact_ticks, 0, "{case}, peak {}", run.peak);
            assert!(run.min_follow_m > 8.5, "{case}, gap {}", run.min_follow_m);
            assert!(run.peak_steer < 0.25, "{case}, steer {}", run.peak_steer);
        }
    }
}

#[test]
fn keep_side_space_when_the_inside_car_cancels_its_move() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        for (speed, cancel, interval, delay) in [(15.30, 1.175, 4, 0), (15.35, 1.21, 40, 28)] {
            let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
            let change = (0.475917, 0.967579, speed, 0.822678);
            let run = simulate_reports(
                &mut field,
                slot,
                153.389855,
                change,
                false,
                Reports {
                    relay_age_steps: Some(delay),
                    steps: 14 * HZ,
                    cancel_after_s: Some(cancel - change.1),
                    outside_turn: Some((1075, 0.41)),
                    ..Reports::new(interval, Some(1))
                },
                Some((25.186949, 2.017161, 28.920116)),
            );
            let case = format!("slot {slot}, speed {speed}, cancel {cancel}");
            assert_eq!(run.contact_ticks, 0, "{case}, peak {}", run.peak);
            assert!(run.min_follow_m > 6., "{case}, gap {}", run.min_follow_m);
            assert!(run.peak_steer < 0.25, "{case}, steer {}", run.peak_steer);
        }
    }
}

#[test]
fn check_both_cars_again_after_a_report_gap_during_an_early_entry() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        // The outside car can return during the first brake input or
        // close to the tail. Check the loss of the inside report too.
        for (speed, delay, inside, outside, turn) in [
            (14.7, 28, 0..0, 600..640, (955, 0.08)),
            (14.75, 0, 0..0, 645..685, (955, 0.08)),
            (14.75, 28, 0..0, 675..687, (1075, 0.41)),
            (15., 28, 0..0, 840..844, (1075, 0.41)),
            (15., 28, 0..0, 840..880, (1075, 0.41)),
            (15., 28, 645..685, 0..0, (1075, 0.41)),
        ] {
            let change = (0.475917, 0.967579, speed, 0.822678);
            let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
            let case = format!("slot {slot}, inside {inside:?}, outside {outside:?}");
            let run = simulate_reports(
                &mut field,
                slot,
                153.389855,
                change,
                false,
                Reports {
                    relay_age_steps: Some(delay),
                    steps: 14 * HZ,
                    cancel_after_s: Some(1.851777 - change.1),
                    outside_turn: Some(turn),
                    missing_partner: inside,
                    missing_outside: outside,
                    ..Reports::new(4, Some(1))
                },
                Some((25.186949, 2.017161, 28.920116)),
            );
            assert_eq!(run.contact_ticks, 0, "{case}, peak {}", run.peak);
            assert!(run.min_follow_m > 8.5, "{case}, gap {}", run.min_follow_m);
            assert!(run.peak_steer < 0.25, "{case}, steer {}", run.peak_steer);
        }
    }
}

#[test]
fn check_the_return_of_the_outside_car_before_the_partner_turns() {
    let course = ClosedCourse::mixed().unwrap();
    for slot in [1, 2] {
        // Reports arrive every 100 ms. Omit one outside report.
        // The next pair arrives before the inside car changes direction.
        for (phase, omit, distance, speed, delay, turn) in [
            (1, 645, 2.014, 15.4, 0, (955, 0.08)),
            (1, 645, 2.014, 15.45, 0, (955, 0.08)),
            (1, 645, 2.014, 15.5, 0, (955, 0.08)),
            (1, 645, 2.014, 15.45, 0, (1075, 0.41)),
            (1, 645, 2.014, 15.5, 0, (1075, 0.41)),
            (1, 645, 2.014, 15.5, 28, (1075, 0.41)),
            (25, 645, 2.014, 15.4, 28, (955, 0.08)),
            (25, 645, 2.014, 15.4, 28, (1075, 0.41)),
            // The outside report is absent at step 613. Check the
            // projection when both reports return at step 653.
            (29, 610, 2.011, 15.5, 28, (955, 0.08)),
            (29, 610, 2.011, 15.5, 28, (1075, 0.41)),
            (29, 610, 2.014, 15.5, 28, (955, 0.08)),
            (29, 610, 2.014, 15.5, 28, (1075, 0.41)),
            // The partner falls behind during the correction. The
            // outside car turns away with its tail beside the nose.
            (3, 630, 2.010, 15.545, 0, (1105, 0.56)),
            (3, 630, 2.010, 15.545, 28, (1105, 0.56)),
            (3, 630, 2.011, 15.545, 0, (1105, 0.56)),
            (3, 630, 2.011, 15.545, 28, (1105, 0.56)),
            // The inside car moves faster. The outside report is
            // missing for one interval during the first input.
            (29, 610, 2.011, 15.55, 28, (955, 0.08)),
            (3, 630, 2.010, 15.55, 28, (1105, 0.56)),
        ] {
            let change = (0.475917, 0.967579, speed, 0.822678);
            let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
            let run = simulate_reports(
                &mut field,
                slot,
                153.389855,
                change,
                false,
                Reports {
                    relay_age_steps: Some(delay),
                    steps: 14 * HZ,
                    cancel_after_s: Some(1.851777 - change.1),
                    outside_turn: Some(turn),
                    missing_outside: omit..omit + 40,
                    ..Reports::new(40, Some(phase))
                },
                Some((25.186949, distance, 28.920116)),
            );
            let case =
                format!("slot {slot}, phase {phase}, side {distance}, speed {speed}, delay {delay}, turn {turn:?}");
            assert_eq!(run.contact_ticks, 0, "{case}, peak {}", run.peak);
            assert!(run.min_follow_m > 8.5, "{case}, gap {}", run.min_follow_m);
            assert!(run.peak_steer < 0.25, "{case}, steer {}", run.peak_steer);
        }
    }
}

#[test]
fn keep_the_lead_when_the_rear_gap_opens_between_relay_reports() {
    let course = ClosedCourse::mixed().unwrap();
    let change = (0.475917, 0.967579, 15.1, 0.822678);
    // Reports arrive every 100 ms with 70 ms of transport delay.
    // The first turn is a control case with room to clear the tail.
    for slot in [1, 2] {
        for start in [835, 955] {
            let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
            let run = simulate_reports(
                &mut field,
                slot,
                153.389855,
                change,
                false,
                Reports {
                    relay_age_steps: Some(28),
                    steps: 14 * HZ,
                    cancel_after_s: Some(1.851777 - change.1),
                    outside_turn: Some((start, 0.08)),
                    ..Reports::new(40, Some(4))
                },
                Some((25.186949, 2.017161, 28.920116)),
            );
            let case = format!("slot {slot}, turn at {start}");
            assert_eq!(run.contact_ticks, 0, "{case}, peak {}", run.peak);
            assert!(run.min_follow_m > 8.5, "{case}, gap {}", run.min_follow_m);
        }
    }
}

#[test]
fn keep_the_rear_gap_after_the_estimate_of_side_overlap_increases() {
    let course = ClosedCourse::mixed().unwrap();
    let change = (0.507317, 1.005499, 15.613936, 0.813899);
    for slot in [1, 2] {
        let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
        let run = simulate_reports(
            &mut field,
            slot,
            153.270703,
            change,
            false,
            Reports {
                relay_age_steps: Some(20),
                steps: 14 * HZ,
                missing_partner: 725..757,
                cancel_after_s: Some(1.882452 - change.1),
                outside_turn: Some((1299, 0.288)),
                ..Reports::new(16, Some(8))
            },
            Some((26.214985, 2.047934, 28.985224)),
        );
        assert_eq!(run.contact_ticks, 0, "slot {slot}");
        assert!(run.min_follow_m > 8.5, "slot {slot}");
    }
}

#[test]
fn keep_the_rear_gap_when_the_partner_enters_before_a_slower_pass() {
    let course = ClosedCourse::mixed().unwrap();
    // The outside car gains less than 10 m/s at the formation limit.
    // The other car in the row enters the lane as it straightens.
    for (station, change, outside, cancel, turn, phase) in [
        (
            144.694825,
            (0.593936, 1.047023, 15.089007, 0.803361),
            (24.233461, 2.059204, 29.179800),
            1.888016,
            (1181, 0.157),
            1,
        ),
        (
            137.718370,
            (0.459543, 0.903259, 15.329744, 0.835897),
            (24.187265, 2.078197, 28.310316),
            1.926362,
            (1356, 0.013),
            1,
        ),
    ] {
        for slot in [1, 2] {
            for age in [4, 28] {
                let mut field = AssignedField::new(&course, &[slot, 3, 4]).unwrap();
                let run = simulate_reports(
                    &mut field,
                    slot,
                    station,
                    change,
                    false,
                    Reports {
                        relay_age_steps: Some(age),
                        steps: 14 * HZ,
                        cancel_after_s: Some(cancel - change.1),
                        outside_turn: Some(turn),
                        ..Reports::new(8, Some(phase))
                    },
                    Some(outside),
                );
                let case = format!("slot {slot}, station {station}, age {age}");
                assert_eq!(run.contact_ticks, 0, "{case}");
                assert!(run.min_follow_m > 6., "{case}");
            }
        }
    }
}

struct Reports {
    relay_age_steps: Option<u32>,
    require_previous_report: bool,
    steps: u32,
    interval: u32,
    phase: Option<u32>,
    missing_partner: std::ops::Range<u32>,
    missing_outside: std::ops::Range<u32>,
    // Last straight step and outward turn rate in rad/s.
    outside_turn: Option<(u32, f64)>,
    // Time at full lateral speed before the partner starts to straighten.
    cancel_after_s: Option<f64>,
}

impl Reports {
    fn new(interval: u32, phase: Option<u32>) -> Self {
        Self {
            relay_age_steps: None,
            require_previous_report: false,
            steps: 8 * HZ,
            interval,
            phase,
            missing_partner: 0..0,
            missing_outside: 0..0,
            outside_turn: None,
            cancel_after_s: None,
        }
    }
}

fn timed_reports(
    field: &mut AssignedField<'_>,
    slot: u8,
    station: f64,
    change: Change,
    steady: bool,
    timing: (u32, Option<u32>),
    outside: Option<(f64, f64, f64)>,
) -> CrossingResult {
    simulate_reports(
        field,
        slot,
        station,
        change,
        steady,
        Reports::new(timing.0, timing.1),
        outside,
    )
}

fn simulate_reports(
    field: &mut AssignedField<'_>,
    slot: u8,
    station: f64,
    change: Change,
    steady: bool,
    reports: Reports,
    outside: Option<(f64, f64, f64)>,
) -> CrossingResult {
    let Reports {
        relay_age_steps,
        require_previous_report,
        steps,
        interval,
        phase,
        missing_partner,
        missing_outside,
        outside_turn,
        cancel_after_s,
    } = reports;
    let (lead, ramp, speed, drift) = change;
    let side = if slot.is_multiple_of(2) { 1. } else { -1. };
    let drift = side * drift;
    field.schedule_formation(0, GREEN);
    let index = field
        .cars()
        .iter()
        .position(|c| c.motion.slot == slot)
        .unwrap();
    let grid = field.cars()[index];
    let find_slot = |n| field.cars().iter().position(|c| c.motion.slot == n);
    let follower = find_slot(slot + 2);
    let beside = find_slot(if slot.is_multiple_of(2) {
        slot + 1
    } else {
        slot + 3
    });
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
    // A rear row starts at a negative station. Build the lead over
    // the full distance from that row to the start of the lane change.
    let relative_lead = lead / (station - grid.station_m);
    let gain = 1. + relative_lead;
    let advance = |report: &mut Body| {
        let dt = 1. / f64::from(HZ);
        report.center[0] += report.velocity[0] * dt;
        report.center[1] += report.velocity[1] * dt;
        report.yaw += report.yaw_rate * dt;
    };
    let mut report = partner(grid.motion, 0., side * 3.5, 0., 0.);
    let car = loop {
        assert!(
            field.tick() < u64::from(30 * HZ),
            "car did not reach the bend"
        );
        let car = field.cars()[index];
        if car.station_m >= station {
            break car;
        }
        let distance = car.station_m - grid.station_m;
        let forward = car.motion.speed_mps * gain;
        let other = if exit {
            let mut body = partner(
                car.motion,
                distance * relative_lead,
                side * 3.5,
                forward,
                0.,
            );
            body.yaw_rate = car.state.yaw_rate_rps;
            body
        } else {
            partner(grid.motion, distance * gain, side * 3.5, forward, 0.)
        };
        if field.tick() == 0 || phase.is_none_or(|p| field.tick() as u32 % interval == p) {
            report = other;
            field.step_with_numbered_traffic(Phase::Formation, &[report], &[100])
        } else {
            advance(&mut report);
            field.step_with_projected_traffic(Phase::Formation, &[report], &[100])
        }
        .unwrap();
    };

    // Keep the external motion independent of the driver's response.
    let (origin, start) = if exit {
        (car.motion, lead)
    } else {
        (grid.motion, car.station_m - grid.station_m + lead)
    };
    let initial = if steady { speed } else { car.motion.speed_mps };
    let at = |tick: u32| {
        let time = f64::from(tick) / f64::from(HZ);
        let fraction = if time < ramp { time / ramp } else { 1. };
        let elapsed = fraction * (time - 0.5 * ramp * fraction);
        let x = start + initial * time + (speed - initial) * elapsed;
        let forward = initial + (speed - initial) * fraction;
        if let Some(delay) = cancel_after_s.filter(|&delay| time >= ramp + delay) {
            // Reduce the lateral speed to zero with the same acceleration
            // as at the start of the move. Keep the forward speed.
            let t = (time - (ramp + delay)).min(ramp);
            let y = side * 3.5 - drift * (0.5 * ramp + delay + t * (1. - 0.5 * t / ramp));
            let across = -drift * (1. - t / ramp);
            let mut body = partner(origin, x, y, forward, across);
            if t < ramp {
                body.yaw_rate = drift * forward / (ramp * (forward * forward + across * across));
            }
            return body;
        }
        let across = -drift * fraction;
        let mut body = partner(origin, x, side * 3.5 - drift * elapsed, forward, across);
        if time < ramp {
            body.yaw_rate = -drift * initial / (ramp * (forward * forward + across * across));
        }
        body
    };
    // A third car can approach on the outside as our row partner
    // moves towards us. Keep its velocity constant between reports.
    let third = |tick: u32| {
        outside.map(|(behind, lateral, speed)| {
            let x = start - lead - behind + speed * f64::from(tick) / f64::from(HZ);
            if let Some((from, rate)) = outside_turn.filter(|&(from, _)| tick > from) {
                // Sample a circular arc at every step.
                assert!(rate > 0.);
                let dt = f64::from(tick - from) / f64::from(HZ);
                let (sin, cos) = (dt * rate).sin_cos();
                let radius = speed / rate;
                let x = x - speed * dt + radius * sin;
                let y = -side * (lateral + radius * (1. - cos));
                let mut car = partner(origin, x, y, speed * cos, -side * speed * sin);
                car.yaw_rate = -side * rate;
                return car;
            }
            partner(origin, x, -side * lateral, speed, 0.)
        })
    };
    let mut result = CrossingResult {
        min_follow_m: f64::INFINITY,
        min_speed: car.motion.speed_mps,
        ..CrossingResult::default()
    };
    let delay = phase.map_or(0, |p| {
        (interval + p - field.tick() as u32 % interval) % interval
    });
    let mut reversed = false;
    let mut show_partner = true;
    let mut show_outside = false;
    let mut outside_report = report;
    for tick in 0..steps {
        // A contact between local cars fails the step. Check each local
        // car against the observed car at the end of the same step.
        let fresh = tick % interval == delay;
        let had_partner = show_partner;
        let had_outside = show_outside;
        let age = relay_age_steps.unwrap_or(0).min(tick);
        if fresh {
            report = at(tick - age);
        } else {
            advance(&mut report);
        }
        // Only a fresh measurement can change the list or its order.
        // Until the first one, only the row partner has been reported.
        if fresh {
            show_partner = !missing_partner.contains(&tick);
            show_outside = outside.is_some() && !missing_outside.contains(&tick);
            if phase.is_some() && show_partner && show_outside {
                reversed = !reversed;
            }
        }
        // Project the last report between samples. Use the actual
        // arc only for a new report and for the contact check below.
        if fresh || outside_turn.is_none() {
            outside_report = third(tick - age).unwrap_or(report);
        } else {
            advance(&mut outside_report);
        }
        if fresh && age > 0 {
            // The relay compensates only for translation. Keep the
            // heading and velocity from the time of the measurement.
            for car in [&mut report, &mut outside_report] {
                let dt = f64::from(age) / f64::from(HZ);
                car.center[0] += dt * car.velocity[0];
                car.center[1] += dt * car.velocity[1];
            }
        }
        let mut cars = [report, outside_report];
        let mut numbers = [100, 200];
        if reversed && show_partner && show_outside {
            cars.reverse();
            numbers.reverse();
        }
        let range = usize::from(!show_partner)..1 + usize::from(show_outside);
        let numbers = &numbers[range.clone()];
        // A relay reports heading and velocity. Supply the known
        // rate only as a separate estimate on each measured step.
        let turns = if relay_age_steps.is_some() && fresh {
            let mut turns = [server_bots_sim::rolling::EntryTurn::default(); 2];
            for (turn, (&id, car)) in turns
                .iter_mut()
                .zip(numbers.iter().zip(&cars[range.clone()]))
            {
                turn.server_id = id;
                let observed_before = if id == 100 { had_partner } else { had_outside };
                if require_previous_report && !observed_before {
                    continue;
                }
                turn.rate_rps = car.yaw_rate;
                turn.age_s = f64::from(age) / f64::from(HZ);
            }
            report.yaw_rate = 0.;
            outside_report.yaw_rate = 0.;
            for car in &mut cars {
                car.yaw_rate = 0.;
            }
            Some(turns)
        } else {
            None
        };
        let reports = &cars[range];
        let cars = if let Some(turns) = turns {
            field.step_with_relay_turns(
                Phase::Formation,
                reports,
                numbers,
                &[],
                &turns[..reports.len()],
            )
        } else if fresh {
            field.step_with_numbered_traffic(Phase::Formation, reports, numbers)
        } else {
            field.step_with_projected_traffic(Phase::Formation, reports, numbers)
        }
        .unwrap();
        let local = cars[index];
        result.peak_steer = result.peak_steer.max(local.controls.steer.abs());
        if let Some(j) = follower {
            let station = cars[j].station_m;
            result.min_follow_m = result.min_follow_m.min(local.station_m - station);
            if let Some(k) = beside {
                result.max_split_m = result.max_split_m.max((cars[k].station_m - station).abs());
            }
        }
        if tick == 0 && steady {
            assert!(local.controls.brake > 0.);
        }
        if local.controls.brake > 0. {
            result.brakes.push(tick);
        }
        let observed = at(tick + 1);
        result.min_speed = result.min_speed.min(local.motion.speed_mps);
        if local.controls.throttle > 0. && !result.brakes.is_empty() && result.resume_gap.is_none()
        {
            let (sin, cos) = origin.yaw_rad.sin_cos();
            let dx = observed.center[0] - local.motion.center[0];
            let dy = observed.center[1] - local.motion.center[1];
            result.resume_gap = Some(dx * cos + dy * sin);
        }
        let mut contact = false;
        for car in cars {
            let body = Body {
                center: car.motion.center,
                velocity: car.velocity_mps,
                yaw: car.motion.yaw_rad,
                yaw_rate: car.state.yaw_rate_rps,
                ..Vehicle::default().body()
            };
            for (index, mut other) in std::iter::once(observed).chain(third(tick + 1)).enumerate() {
                let mut copy = body;
                if let Some(hit) = resolve(&mut copy, &mut other).unwrap() {
                    result.peak = result.peak.max(hit.penetration);
                    contact = true;
                    result.hit_outside |= index == 1;
                }
            }
        }
        result.contact_ticks += u32::from(contact);
    }
    result
}
