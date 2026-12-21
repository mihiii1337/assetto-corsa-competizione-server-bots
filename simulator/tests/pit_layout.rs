//! Synthetic pit lanes on both sides of the Mixed start straight.
use server_bots_sim::{
    contact::{resolve, Body},
    dynamics::{Vehicle, HZ, MAX_STEER_RAD, WHEEL_RADIUS},
    race::{AssignedCar, ClosedCourse, PitLane, PitLayout, PitRoute, PracticeField},
};

fn layout(side: f64) -> PitLayout {
    let boxes = [(7, -46.25), (2, -12.3), (24, -89.)]
        .into_iter()
        .map(|(slot, s)| PitRoute {
            slot,
            points: [
                [s, 16.],
                [s + 2., 15.66],
                [s + 5., 14.5],
                [s + 10., 11.5],
                [s + 13., 10.3],
                [s + 15., 10.],
                [60., 10.],
                [80., 9.],
                [100., 7.5],
                [120., 4.8],
                [150., 1.],
                [170., 0.],
                [185., 0.],
            ]
            .map(|[s, o]| [s, side * o])
            .to_vec(),
        })
        .collect();
    PitLayout {
        limit_end_m: 24.75,
        yield_m: 80.,
        join_m: 185.,
        boxes,
    }
}

fn straight(course: &ClosedCourse, station: f64, offset: f64, speed: f64) -> Body {
    let [x, z] = course.outline()[0];
    let [a, b] = course.outline()[1];
    let yaw = (b - z).atan2(a - x);
    let (sin, cos) = yaw.sin_cos();
    Body {
        center: [
            x + station * cos - offset * sin,
            z + station * sin + offset * cos,
        ],
        velocity: [speed * cos, speed * sin],
        yaw,
        ..Vehicle::default().body()
    }
}

#[test]
fn reject_invalid_routes_even_for_boxes_that_are_not_assigned() {
    let invalid: &[fn(&mut PitLayout)] = &[
        |p| p.boxes.clear(),
        |p| p.boxes[2].slot = 0,
        |p| p.boxes[2].slot = 25,
        |p| p.boxes[2].slot = 7,
        |p| p.boxes[2].points = p.boxes[0].points.clone(),
        |p| p.boxes[2].points.clear(),
        |p| p.boxes[2].points.reverse(),
        |p| p.boxes[2].points.swap(2, 3),
        |p| p.boxes[2].points[2][1] = f64::NAN,
        |p| p.boxes[2].points[3][0] = f64::INFINITY,
        |p| p.boxes[2].points[7][1] = 5.,
        |p| p.boxes[2].points[10][1] = -2.,
        |p| p.boxes[2].points[11][1] = 1.,
        |p| p.limit_end_m = -30.,
        |p| p.yield_m = 24.,
        |p| p.join_m = 135.,
        |p| p.join_m = f64::NAN,
    ];
    for (i, change) in invalid.iter().enumerate() {
        let mut input = layout(1.);
        change(&mut input);
        assert!(
            ClosedCourse::mixed()
                .unwrap()
                .with_pit_layout(input)
                .is_err(),
            "case {i}"
        );
    }
}

#[test]
fn accept_decimal_stations_at_the_slope_limit_on_both_sides() {
    for side in [1., -1.] {
        let mut pits = layout(side);
        pits.boxes[2].points.insert(1, [-88.9, side * 15.9]);
        ClosedCourse::mixed()
            .unwrap()
            .with_pit_layout(pits.clone())
            .unwrap();
        pits.boxes[2].points[1][1] = side * 15.89999;
        assert!(ClosedCourse::mixed()
            .unwrap()
            .with_pit_layout(pits)
            .is_err());
    }
}

#[test]
fn accept_exact_decimal_clearances_and_reject_shorter_ones() {
    fn check(pits: &PitLayout, valid: bool) {
        let result = ClosedCourse::mixed().unwrap().with_pit_layout(pits.clone());
        assert_eq!(
            result.is_ok(),
            valid,
            "layout {pits:?}, error {:?}",
            result.err()
        );
    }

    let mut pits = layout(1.);
    pits.boxes.truncate(1);
    pits.limit_end_m = 24.76;
    pits.yield_m = 54.76;
    check(&pits, true);
    pits.yield_m -= 0.00001;
    check(&pits, false);

    // The handover is 50 m after the yield point. The last 10 m
    // are on the centre line. Test each limit independently.
    for (start, join, penultimate) in [(54.77, 104.77, 94.77), (78.01, 128.01, 118.01)] {
        pits.yield_m = start;
        pits.join_m = join;
        let points = &mut pits.boxes[0].points;
        points.truncate(6);
        points.extend([
            [start, 10.],
            [start + 8., 8.96],
            [start + 16., 6.48],
            [start + 24., 3.52],
            [start + 32., 1.04],
            [penultimate, 0.],
            [join, 0.],
        ]);
        check(&pits, true);
        pits.yield_m += 0.00001;
        check(&pits, false);
        pits.yield_m = start;
        pits.boxes[0].points[11][0] += 0.00001;
        check(&pits, false);
    }

    for side in [1., -1.] {
        let mut pits = layout(side);
        pits.boxes.truncate(1);
        // Interpolation at station 80 gives an exact offset of 8 m.
        pits.boxes[0].points[7] = [70.1, side * 8.99];
        pits.boxes[0].points[8] = [91.1, side * 6.89];
        check(&pits, true);
        pits.boxes[0].points[8][1] -= side * 0.00001;
        check(&pits, false);
    }
}

#[test]
fn reject_a_blocked_queue_and_an_exit_that_the_car_cannot_drive() {
    let mut pits = layout(1.);
    pits.boxes.truncate(2);
    pits.boxes[1].points = pits.boxes[0].points.clone();
    for [s, _] in &mut pits.boxes[1].points[..6] {
        *s -= 5.;
    }
    let error = ClosedCourse::mixed()
        .unwrap()
        .with_pit_layout(pits)
        .err()
        .unwrap();
    assert!(error.contains("no clear departure path"), "{error}");

    let mut pits = layout(1.);
    pits.boxes.truncate(1);
    pits.boxes[0].points = vec![[-40., 8.], [167., 8.], [175., 0.], [185., 0.]];
    let error = ClosedCourse::mixed()
        .unwrap()
        .with_pit_layout(pits)
        .err()
        .unwrap();
    assert!(error.contains("pit box 7"), "{error}");
}

#[test]
fn reject_boxes_that_reserve_each_others_merge() {
    let mut pits = layout(1.);
    pits.boxes.retain(|b| b.slot == 24);
    // Both parked cars have space to turn. Their paths exchange sides
    // before the merge, so neither driver can reserve that space.
    let mut points = pits.boxes[0].points.clone();
    for [_, offset] in &mut points[..6] {
        *offset = 26. - *offset;
    }
    points.splice(6..6, [[-50., 16.], [40., 10.]]);
    pits.boxes.push(PitRoute { slot: 1, points });
    for route in &pits.boxes {
        let single = PitLayout {
            boxes: vec![route.clone()],
            ..pits.clone()
        };
        ClosedCourse::mixed()
            .unwrap()
            .with_pit_layout(single)
            .unwrap();
    }
    let error = ClosedCourse::mixed()
        .unwrap()
        .with_pit_layout(pits)
        .err()
        .unwrap();
    assert!(error.contains("no clear departure path"), "{error}");
}

#[test]
fn reject_a_route_that_runs_through_a_box_further_down_the_lane() {
    let mut pits = layout(1.);
    pits.boxes.truncate(2);
    // The first car can leave its own box. It then stops 6 m behind
    // the second car and blocks the turn out of that box.
    pits.boxes[0].slot = 1;
    pits.boxes[0].points.splice(..6, [[-90., 10.]]);
    pits.boxes[1].points.splice(
        ..6,
        [
            [-50., 10.],
            [-48., 10.7],
            [-45., 11.5],
            [-42., 11.8],
            [-39., 11.25],
            [-36., 10.4],
            [-34., 10.],
        ],
    );
    for _ in 0..2 {
        let error = ClosedCourse::mixed()
            .unwrap()
            .with_pit_layout(pits.clone())
            .err()
            .unwrap();
        assert!(
            error.contains("path from pit box 1 crosses pit box 2"),
            "{error}"
        );
        pits.boxes.reverse();
    }
}

#[test]
fn reject_separate_lanes_that_converge_after_the_box_turn() {
    // Distinct lanes let drivers draw level before the common path.
    // This applies to two lanes on the same side of the circuit too.
    for side in [1., -1.] {
        let mut pits = layout(1.);
        pits.boxes.truncate(2);
        if side > 0. {
            // Only one path has this extra point. Checking the other
            // path's control points alone would miss the second lane.
            pits.boxes[1].points.insert(6, [25., 18.]);
        } else {
            pits.boxes[0].points.splice(..6, [[-198.434, 10.]]);
            pits.boxes[1].points.splice(..6, [[-100., 10.]]);
            for [_, offset] in &mut pits.boxes[1].points {
                *offset = -*offset;
            }
        }
        for _ in 0..2 {
            let error = ClosedCourse::mixed()
                .unwrap()
                .with_pit_layout(pits.clone())
                .err()
                .unwrap();
            assert!(error.contains("one shared pit lane"), "{error}");
            pits.boxes.reverse();
        }
    }
}

#[test]
fn allow_extra_points_on_the_same_shared_lane() {
    let mut pits = layout(1.);
    pits.boxes[0].points.insert(6, [-12., 10.]);
    pits.boxes[1].points.insert(7, [70., 9.5]);
    ClosedCourse::mixed()
        .unwrap()
        .with_pit_layout(pits)
        .unwrap();
}

#[test]
fn count_a_crossing_in_the_handover_tick_only_if_the_line_is_ahead() {
    for join in [99.99, 100., 100.01] {
        let mut pits = layout(1.);
        pits.boxes.truncate(1);
        let points = &mut pits.boxes[0].points;
        points.truncate(6);
        for [s, _] in &mut *points {
            *s += join - 200. + 46.25;
        }
        let yield_m = join - 98.;
        points.push([yield_m, 10.]);
        for i in 1..=10 {
            let t = f64::from(i) / 10.;
            points.push([yield_m + 88. * t, 10. * (1. - t * t * (3. - 2. * t))]);
        }
        points.push([join, 0.]);
        pits.limit_end_m = join - 145.;
        pits.yield_m = yield_m;
        pits.join_m = join;
        let course = ClosedCourse::mixed()
            .unwrap()
            .with_pit_layout(pits)
            .unwrap();
        let mut field = PracticeField::new_at(&course, &[7], 0).unwrap();
        for _ in 0..20 * HZ {
            if field.step(true).unwrap()[0].station_m >= 101. {
                break;
            }
        }
        assert!(field.cars()[0].station_m >= 101.);
        assert_eq!(field.stage(0) == "timed", join < 100., "join {join}");
        assert_eq!(field.cars()[0].completed, 0);
    }
}

#[test]
fn use_slot_and_departure_heading_for_late_and_reordered_assignments() {
    for side in [1., -1.] {
        let course = ClosedCourse::mixed()
            .unwrap()
            .with_pit_layout(layout(side))
            .unwrap();
        assert!(PracticeField::new_at(&course, &[1], 0).is_err());
        for slots in [[24, 2, 7], [7, 2, 24]] {
            let mut field = PracticeField::new_at(&course, &slots[..2], 91).unwrap();
            for _ in 0..HZ {
                field.step(false).unwrap();
            }
            let before = field.cars().to_vec();
            for slot in [1, 2, 25] {
                assert!(field.join(slot).is_err());
            }
            field.join(slots[2]).unwrap();
            assert_eq!(before, field.cars()[..2]);
            for (i, car) in field.cars().iter().enumerate() {
                let slot = slots[i];
                let s = match slot {
                    2 => -12.3,
                    7 => -46.25,
                    _ => -89.,
                };
                let expected = straight(&course, s, side * 16., 0.);
                let [a, b] = car.motion.center;
                let [x, y] = expected.center;
                assert!((x - a).hypot(y - b) < 1e-7);
                let yaw = expected.yaw + (-side * 0.17).atan();
                assert!((yaw - car.motion.yaw_rad).abs() < 1e-7);
                assert_eq!(car.motion.tick, field.tick());
                assert_eq!(car.motion.slot, slot);
                assert_eq!(car.motion.wheel_rad, [0.; 4]);
                assert_eq!(car.station_m, s);
                assert_eq!(field.stage(i), "pit");
            }
        }
    }
}

fn check_continuity(a: &AssignedCar, b: &AssignedCar) {
    for (i, ([x, y], [p, q])) in a
        .motion
        .wheel_centers()
        .into_iter()
        .zip(b.motion.wheel_centers())
        .enumerate()
    {
        let moved = (p - x).hypot(q - y);
        let rolled = (b.motion.wheel_rad[i] - a.motion.wheel_rad[i]) * WHEEL_RADIUS;
        let steer = if i < 2 {
            b.controls.steer * MAX_STEER_RAD
        } else {
            0.
        };
        let start = a.motion.yaw_rad + steer;
        let end = b.motion.yaw_rad + steer;
        let (sin, cos) = (start.sin() + end.sin())
            .atan2(start.cos() + end.cos())
            .sin_cos();
        let projected = (p - x) * cos + (q - y) * sin;
        assert!(moved < 0.31 && (rolled - projected).abs() < 1e-7);
    }
    assert!((a.motion.yaw_rad - b.motion.yaw_rad).cos() > 0.999);
    assert!((a.motion.speed_mps - b.motion.speed_mps).abs() < 0.1);
}

#[test]
fn hold_the_limit_then_transfer_the_moving_car_and_time_one_lap() {
    for side in [1., -1.] {
        let layout = layout(side);
        let (end, join) = (layout.limit_end_m, layout.join_m);
        let course = ClosedCourse::mixed()
            .unwrap()
            .with_pit_layout(layout)
            .unwrap();
        let mut field = PracticeField::new_at(&course, &[24, 2], 0).unwrap();
        let mut transfers = 0;
        let mut laps = 0;
        let mut previous = field.cars().to_vec();
        for tick in 1..=180 * HZ {
            if tick == 7 * HZ {
                field.join(7).unwrap();
                previous.push(field.cars()[2]);
            }
            field.step(true).unwrap();
            for (i, car) in field.cars().iter().enumerate() {
                check_continuity(&previous[i], car);
                let station = car.station_m;
                assert_eq!(field.stage(i) == "pit", station < end);
                if station < end {
                    assert!(car.motion.speed_mps * 3.6 <= 60.);
                }
                if station >= join && previous[i].station_m < join {
                    assert!(car.motion.speed_mps > 15.);
                    transfers += 1;
                }
                if station < course.length_m() + 99. {
                    assert_ne!(field.stage(i), "timed");
                    assert_eq!((car.completed, car.best), (0, None));
                }
                if let Some(lap) = car.lap {
                    assert_eq!(lap.invalid, None);
                    assert_eq!(lap.sectors_ms.iter().sum::<u64>(), lap.elapsed_ms());
                    assert_eq!(car.completed, 1);
                    assert_eq!(car.best, Some(lap));
                    laps += 1;
                }
            }
            previous.copy_from_slice(field.cars());
            if laps == 3 {
                break;
            }
        }
        assert_eq!((transfers, laps), (3, 3));
    }
}

#[test]
fn yield_to_traffic_at_the_supplied_exit_then_continue() {
    let course = ClosedCourse::mixed()
        .unwrap()
        .with_pit_layout(layout(1.))
        .unwrap();
    let mut field = PracticeField::new_at(&course, &[2], 0).unwrap();
    for _ in 0..(12 * HZ) {
        if field.cars()[0].station_m >= 24. {
            break;
        }
        field.step(true).unwrap();
    }
    assert!(field.cars()[0].station_m >= 24.);
    let mut yielded = false;
    for tick in 0..(10 * HZ) {
        let station = -20. + 40. * f64::from(tick) / f64::from(HZ);
        let traffic: [Body; 6] =
            std::array::from_fn(|i| straight(&course, station - i as f64 * 32., 3.5, 40.));
        let car = field.step_with_traffic(true, &traffic).unwrap()[0];
        let mut body = Body {
            center: car.motion.center,
            velocity: car.velocity_mps,
            yaw: car.motion.yaw_rad,
            ..Vehicle::default().body()
        };
        for mut other in traffic {
            for (p, v) in other.center.iter_mut().zip(other.velocity) {
                *p += v / f64::from(HZ);
            }
            assert!(resolve(&mut body, &mut other).unwrap().is_none());
        }
        yielded |= (79.0..80.).contains(&car.station_m) && car.motion.speed_mps == 0.;
    }
    assert!(yielded);
    for _ in 0..10 * HZ {
        field.step(false).unwrap();
    }
    assert!(field.cars()[0].station_m > 185.);
}

#[test]
fn late_join_gives_way_to_the_returning_car() {
    let course = ClosedCourse::mixed()
        .unwrap()
        .with_pit_layout(layout(1.))
        .unwrap();
    // A small change to the release tick reverses the order at the join.
    for (at, returning_first) in [(19_750, false), (20_000, true)] {
        let mut field = PracticeField::new_at(&course, &[2], 0).unwrap();
        for _ in 0..at {
            field.step(true).unwrap();
        }
        field.join(7).unwrap();
        let mut joined = false;
        for _ in 0..20 * HZ {
            let cars = field.step(true).unwrap_or_else(|e| panic!("at {at}: {e}"));
            if cars[1].station_m >= 185. {
                assert_eq!(
                    cars[0].station_m > course.length_m() + 185.,
                    returning_first
                );
                assert!(cars[1].motion.speed_mps > 10.);
                joined = true;
                break;
            }
        }
        assert!(joined, "no handover after release at tick {at}");
    }
}

#[test]
fn keep_a_blocked_exit_clear_until_the_stopped_car_leaves() {
    for side in [-1., 1.] {
        let course = ClosedCourse::mixed()
            .unwrap()
            .with_pit_layout(layout(side))
            .unwrap();
        let mut field = PracticeField::new_at(&course, &[2, 7], 0).unwrap();
        let parked = straight(&course, 185., 0., 0.);
        for _ in 0..24 * HZ {
            let cars = field.step_with_traffic(true, &[parked]).unwrap();
            assert!(cars.iter().all(|c| c.station_m < 80.));
        }
        assert!((79.0..80.0).contains(&field.cars()[0].station_m));
        assert!(field.cars().iter().all(|c| c.motion.speed_mps < 0.01));
        for _ in 0..20 * HZ {
            field.step(true).unwrap();
        }
        assert!(field.cars().iter().all(|c| c.station_m > 185.));
    }
}

#[test]
fn stop_a_wall_check_between_steps_without_a_partial_report() {
    let course = ClosedCourse::mixed()
        .unwrap()
        .with_pit_lane(parallel_lane(5.))
        .unwrap();
    let calls = std::cell::Cell::new(0);
    let result = course.check_pit_walls_until(&[[[0., 0.], [0., 1.]]], || {
        calls.set(calls.get() + 1);
        calls.get() == 10
    });
    assert_eq!(result.unwrap_err(), "Pit wall check stopped.");
    assert_eq!(calls.get(), 10);
}

// The first section runs beside the track. It turns away before the
// final merge. All dimensions are in metres on the Mixed straight.
fn parallel_lane(gap: f64) -> PitLane {
    let pos = |s: f64, offset: f64| {
        let (sn, cs) = 0.37_f64.sin_cos();
        [
            140. + cs * s - sn * offset,
            0.,
            -230. + sn * s + cs * offset,
        ]
    };
    let lane = (-100..=100)
        .map(|i| {
            let s = 2. * f64::from(i);
            let u = ((s - 70.) / 120.).clamp(0., 1.);
            let v = (1. - (s + 20.).abs() / 50.).max(0.);
            pos(
                s,
                12. * (1. - u * u * (3. - 2. * u)) - (12. - gap) * v * v * (3. - 2. * v),
            )
        })
        .collect();
    PitLane {
        lane,
        boxes: vec![(1, pos(-170., 18.))],
        limit_end: 45,
        yield_at: 130,
        speed_limit_kmh: 50.,
    }
}

#[test]
fn follow_a_tight_bend_after_the_pit_speed_limit() {
    let (peak, _) = exit_bend(5., 90., 45);
    assert!(peak < 0.5, "peak offset {peak} m");
}

#[test]
fn reduce_the_offset_in_a_short_double_turn_before_the_yield_point() {
    let (peak, speed) = exit_bend(7., 65., 45);
    assert!(speed > 30., "peak speed {speed} m/s");
    assert!(peak < 0.34, "peak offset {peak} m");
}

#[test]
fn follow_fast_exit_bends_in_both_directions() {
    for amplitude in [-1.8, 1.8] {
        let (peak, speed) = exit_bend(amplitude, 110., 45);
        assert!(speed > 40., "peak speed {speed} m/s");
        assert!(
            peak < 0.10,
            "peak offset {peak} m for amplitude {amplitude}"
        );
    }
}

#[test]
fn follow_the_bend_across_the_pit_speed_marker() {
    // At index 70 the speed limit ends at the peak of the lateral offset.
    let (peak, _) = exit_bend(3., 60., 70);
    assert!(peak < 0.50, "peak offset {peak} m");
}

fn exit_bend(amplitude: f64, length: f64, limit_end: usize) -> (f64, f64) {
    let mut lane = parallel_lane(12.);
    lane.limit_end = limit_end;
    let marker = 2. * limit_end as f64 - 200.;
    let (sn, cs) = 0.37_f64.sin_cos();
    // The first bend starts at -90 m. The usual speed marker is at -110 m.
    let offset = |s: f64| {
        let u = ((s + 90.) / length).clamp(0., 1.);
        amplitude * (1. - (std::f64::consts::TAU * u).cos())
    };
    for (i, p) in lane.lane.iter_mut().enumerate() {
        let d = offset(2. * i as f64 - 200.);
        p[0] -= sn * d;
        p[2] += cs * d;
    }
    let course = ClosedCourse::mixed().unwrap().with_pit_lane(lane).unwrap();
    let mut field = PracticeField::new_at(&course, &[1], 0).unwrap();
    let mut peak = 0_f64;
    let mut speed = 0_f64;
    let mut samples = 0;
    for _ in 0..40 * HZ {
        let car = &field.step(true).unwrap()[0];
        let [x, z] = car.motion.center;
        let s = cs * (x - 140.) + sn * (z + 230.);
        if (-90.0..=20.).contains(&s) {
            if s < marker - 1. {
                assert!(car.motion.speed_mps <= 50. / 3.6);
            }
            let lateral = cs * (z + 230.) - sn * (x - 140.);
            samples += 1;
            speed = speed.max(car.motion.speed_mps);
            peak = peak.max((lateral - 12. - offset(s)).abs());
        }
        if car.station_m > 205. {
            assert!(samples > HZ);
            return (peak, speed);
        }
    }
    panic!("The car did not reach the circuit.");
}

#[test]
fn keep_the_original_turn_if_the_opposite_box_blocks_the_new_merge() {
    let mut lane = parallel_lane(12.);
    let (sn, cs) = 0.37_f64.sin_cos();
    let [x, y, z] = lane.boxes[0].1;
    lane.boxes.push((2, [x - cs * 5.0, y, z - sn * 5.0]));
    lane.boxes
        .push((3, [x - cs * 9.0 + sn * 9.95, y, z - sn * 9.0 - cs * 9.95]));
    let course = ClosedCourse::mixed().unwrap().with_pit_lane(lane).unwrap();
    let mut player = straight(&course, -179., 8.05, 0.);
    player.yaw += 1.059;
    let mut field = PracticeField::new_at(&course, &[2], 0).unwrap();
    let start = field.cars()[0].station_m;
    for _ in 0..10 * HZ {
        field.step_with_traffic(true, &[player]).unwrap();
    }
    assert!(field.cars()[0].station_m > start + 21.);
}

fn five_boxes() -> ClosedCourse {
    let mut lane = parallel_lane(12.);
    let (sn, cs) = 0.37_f64.sin_cos();
    let [x, y, z] = lane.boxes[0].1;
    for slot in 2..=5 {
        let d = 5.0 * f64::from(slot - 1);
        lane.boxes.push((slot, [x - cs * d, y, z - sn * d]));
    }
    ClosedCourse::mixed().unwrap().with_pit_lane(lane).unwrap()
}

#[test]
fn keep_the_next_box_ahead_of_the_rest_of_the_queue() {
    let course = five_boxes();
    for slots in [[1, 2, 3, 4, 5], [4, 2, 5, 3, 1]] {
        let mut field = PracticeField::new_at(&course, &slots, 0).unwrap();
        let initial = field.cars().to_vec();
        let mut launched = Vec::new();
        for tick in 1..=30 * HZ {
            let cars = field.step(true).unwrap();
            for (i, car) in cars.iter().enumerate() {
                let slot = slots[i];
                if car.state.speed_mps > 0. && !launched.contains(&slot) {
                    for (j, other) in cars.iter().enumerate() {
                        if launched.contains(&slots[j]) {
                            assert!(other.station_m - initial[j].station_m >= 21.);
                            assert!(other.station_m - initial[i].station_m >= 27.);
                        }
                    }
                    launched.push(slot);
                    assert!(tick < 18 * HZ, "late release of slot {slot} at tick {tick}");
                }
            }
        }
        assert_eq!(launched, [1, 2, 3, 4, 5]);
    }
}

#[test]
fn bypass_a_waiting_box_when_traffic_will_cross_its_merge() {
    let course = five_boxes();
    let mut field = PracticeField::new_at(&course, &[1, 2, 5], 0).unwrap();
    let start = field.cars()[0].station_m;
    let mut crossing = straight(&course, -159., 2., 0.);
    crossing.yaw += std::f64::consts::FRAC_PI_2;
    crossing.velocity = [5. * crossing.yaw.cos(), 5. * crossing.yaw.sin()];
    for _ in 0..6 * HZ {
        let cars = if field.cars()[0].station_m > start + 20. {
            field.step_with_traffic(true, &[crossing]).unwrap()
        } else {
            field.step(true).unwrap()
        };
        if cars[0].station_m >= start + 21.5 {
            assert_eq!(cars[1].state.speed_mps, 0.);
            assert!(cars[2].state.speed_mps > 0.);
            return;
        }
    }
    panic!("the first car did not clear the turn");
}

#[test]
fn let_a_free_box_start_when_observed_traffic_blocks_the_first_box() {
    let course = five_boxes();
    for speed in [0., 8.] {
        let mut field = PracticeField::new_at(&course, &[1, 5], 0).unwrap();
        let other = straight(&course, -144., 12., speed);
        for _ in 0..HZ {
            let cars = field.step_with_traffic(true, &[other]).unwrap();
            assert_eq!(cars[0].state.speed_mps, 0.);
        }
        assert!(field.cars()[1].state.speed_mps > 0.);
        for _ in 0..10 * HZ {
            field.step(true).unwrap();
        }
        assert!(field.cars()[0].state.speed_mps > 0.);
    }
}

#[test]
fn leave_a_close_box_beside_a_parked_player() {
    let course = five_boxes();
    let mut player = straight(&course, -170., 18., 0.);
    player.yaw -= 0.84;
    player.velocity = [0.001 * player.yaw.cos(), 0.001 * player.yaw.sin()];
    let mut field = PracticeField::new_at(&course, &[2, 3, 4, 5], 0).unwrap();
    let start = field.cars().to_vec();
    for _ in 0..35 * HZ {
        field.step_with_traffic(true, &[player]).unwrap();
        for car in field.cars() {
            let mut body = Vehicle::default().body();
            body.center = car.motion.center;
            body.yaw = car.motion.yaw_rad;
            let mut other = player;
            assert!(resolve(&mut body, &mut other).unwrap().is_none());
        }
    }
    for (car, initial) in field.cars().iter().zip(start) {
        assert!(
            car.station_m > initial.station_m + 21.,
            "slot {}",
            car.motion.slot
        );
    }
}

#[test]
fn identify_the_failed_box_measurement() {
    for (index, width, message) in [
        (15, 3.25, "box offset is 3.250 m"),
        (15, 12.5, "box offset is 12.500 m"),
        (0, 5., "lane starts 0.000 m"),
        (37, 5., "speed limit marker is 16.000 m"),
    ] {
        let mut layout = parallel_lane(12.);
        let (sin, cos) = 0.37_f64.sin_cos();
        let [x, y, z] = layout.lane[index];
        layout.boxes = vec![(7, [x - width * sin, y, z + width * cos])];
        let e = ClosedCourse::mixed()
            .unwrap()
            .with_pit_lane(layout)
            .err()
            .unwrap();
        assert!(e.starts_with("Pit box 7.") && e.contains(message), "{e}");
    }
}

#[test]
fn compare_box_distances_before_rounding() {
    let check = |at: f64, width: f64| {
        let mut layout = parallel_lane(12.);
        let (sin, cos) = 0.37_f64.sin_cos();
        let [x, y, z] = layout.lane[0];
        let pos = [x + at * cos - width * sin, y, z + at * sin + width * cos];
        layout.boxes = vec![(7, pos)];
        ClosedCourse::mixed().unwrap().with_pit_lane(layout)
    };
    // The speed limit marker is 90 m from the start of the lane.
    for (at, width, rounded, reason) in [
        (30., 3.4999, "3.500 m", "below the minimum of 3.5 m"),
        (30., 12.0001, "12.000 m", "above the maximum of 12 m"),
        (0.4999, 5., "0.500 m", "below the minimum of 0.5 m"),
        (72.0001, 5., "18.000 m", "below the minimum of 18 m"),
    ] {
        let e = check(at, width).err().unwrap();
        assert!(
            e.starts_with("Pit box 7.") && e.contains(rounded) && e.contains(reason),
            "{e}"
        );
    }
    check(30., 3.5001).unwrap();
    check(30., 11.9999).unwrap();
    check(0.5001, 5.).unwrap();
    check(71.9999, 5.).unwrap();
}

#[test]
fn compare_departure_grade_before_rounding() {
    // The first step of the turn has the maximum grade. The offset
    // decreases from 6 m to 6 * (23/24)^2 in the first 0.5 m.
    let fraction = 1. - (23_f64 / 24.).powi(2);
    let step = 0.5_f64.hypot(6. * fraction);
    let check = |percent: f64| {
        let mut layout = parallel_lane(12.);
        layout.boxes[0].1[1] = step * percent / (100. * fraction);
        ClosedCourse::mixed().unwrap().with_pit_lane(layout)
    };
    check(19.996).unwrap();
    let e = check(20.004).err().unwrap();
    assert!(
        e.contains("20.00%") && e.contains("above the maximum of 20%"),
        "{e}"
    );
}

#[test]
fn give_the_grade_and_the_distance_from_the_box() {
    let mut lane = parallel_lane(12.);
    lane.boxes[0].1[1] += 3.;
    let e = ClosedCourse::mixed()
        .unwrap()
        .with_pit_lane(lane)
        .err()
        .unwrap();
    assert!(
        e.contains("Pit box 1. The departure grade") && e.contains("at 0.000 m."),
        "{e}"
    );
}

#[test]
fn check_each_approach_and_release_after_traffic_clears() {
    let course = ClosedCourse::mixed()
        .unwrap()
        .with_pit_lane(parallel_lane(5.))
        .unwrap();
    let mut field = PracticeField::new_at(&course, &[1], 0).unwrap();
    // Supply a stream of traffic at the edge of the road beside the
    // first approach. Then leave traffic only near the final handover.
    for (station, offset, range) in [(-20., 4., -70.0..-40.0), (165., 0., 50.0..61.0)] {
        let traffic = straight(&course, station, offset, 8.);
        for _ in 0..20 * HZ {
            let car = field.step_with_traffic(true, &[traffic]).unwrap()[0];
            assert!(car.station_m < range.end, "{station}: {}", car.station_m);
        }
        let car = field.cars()[0];
        assert!(
            range.contains(&car.station_m),
            "{station}: {}",
            car.station_m
        );
        assert!(car.motion.speed_mps < 0.1);
    }
    for _ in 0..20 * HZ {
        field.step(true).unwrap();
    }
    assert!(field.cars()[0].station_m > 200.);
}

#[test]
fn reject_a_crossing_or_a_short_braking_distance() {
    for gap in [-1., 3.4] {
        assert!(ClosedCourse::mixed()
            .unwrap()
            .with_pit_lane(parallel_lane(gap))
            .is_err());
    }
    let mut short = parallel_lane(12.);
    short.limit_end = 30;
    short.yield_at = 31;
    assert!(ClosedCourse::mixed().unwrap().with_pit_lane(short).is_err());
}

#[test]
fn brake_before_the_limit_ends_for_an_early_hold() {
    let mut lane = parallel_lane(12.);
    lane.yield_at = lane.limit_end + 1;
    lane.speed_limit_kmh = 60.;
    let course = ClosedCourse::mixed().unwrap().with_pit_lane(lane).unwrap();
    let mut field = PracticeField::new_at(&course, &[1], 0).unwrap();
    let obstacle = straight(&course, 199., 0., 0.);
    for _ in 0..20 * HZ {
        let car = field.step_with_traffic(true, &[obstacle]).unwrap()[0];
        assert!(car.station_m <= -108., "{}", car.station_m);
    }
    let car = field.cars()[0];
    assert!(car.station_m > -111. && car.motion.speed_mps < 0.1);
    for _ in 0..25 * HZ {
        field.step(true).unwrap();
    }
    assert!(field.cars()[0].station_m > 200.);
}
