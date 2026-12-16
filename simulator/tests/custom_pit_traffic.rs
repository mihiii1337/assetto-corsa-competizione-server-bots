//! Synthetic pit traffic on the Mixed start straight and first bend.
use server_bots_sim::{
    contact::Body,
    dynamics::{Vehicle, HZ},
    race::{ClosedCourse, PitLayout, PitRoute, PracticeField},
};

fn pits(pitch: f64, yield_m: f64, join_m: f64) -> PitLayout {
    let boxes = (1..=24)
        .rev()
        .map(|slot| {
            let s = -12.3 - f64::from(slot - 1) * pitch;
            let taper = join_m - yield_m - 12.;
            PitRoute {
                slot,
                points: vec![
                    [s, 16.],
                    [s + 2., 15.66],
                    [s + 5., 14.5],
                    [s + 10., 11.5],
                    [s + 13., 10.3],
                    [s + 15., 10.],
                    [yield_m, 10.],
                    [yield_m + taper * 0.2, 8.96],
                    [yield_m + taper * 0.4, 6.48],
                    [yield_m + taper * 0.6, 3.52],
                    [yield_m + taper * 0.8, 1.04],
                    [join_m - 12., 0.],
                    [join_m, 0.],
                ],
            }
        })
        .collect();
    PitLayout {
        limit_end_m: 24.75,
        yield_m,
        join_m,
        boxes,
    }
}

#[test]
fn allow_braking_distance_beyond_a_short_merge_for_an_observed_car() {
    let mut layout = pits(8., 145., 195.);
    layout.boxes.truncate(1);
    let course = ClosedCourse::mixed()
        .unwrap()
        .with_pit_layout(layout)
        .unwrap();
    let [x, z] = course.outline()[0];
    let [a, b] = course.outline()[1];
    let yaw = (b - z).atan2(a - x);
    let (sin, cos) = yaw.sin_cos();
    let observed = |s: f64, speed: f64| Body {
        center: [x + s * cos, z + s * sin],
        velocity: [speed * cos, speed * sin],
        yaw,
        ..Vehicle::default().body()
    };
    let mut field = PracticeField::new_at(&course, &[24], 0).unwrap();
    for _ in 0..40 * HZ {
        if field.cars()[0].station_m >= 24. {
            break;
        }
        field.step(true).unwrap();
    }
    // Keep the car at the yield line until the group passes.
    for tick in 0..15 * HZ {
        let at = 40. * f64::from(tick) / f64::from(HZ);
        let traffic: [Body; 12] = std::array::from_fn(|i| observed(at - 32. * i as f64, 40.));
        let car = field.step_with_traffic(true, &traffic).unwrap()[0];
        if (144.0..145.).contains(&car.station_m) && car.motion.speed_mps == 0. {
            // The next car cannot reach the exit during the merge. It
            // still needs more than the 50 m merge length to slow down.
            let fast = observed(-215., 75.);
            let waiting = field.step_with_traffic(true, &[fast]).unwrap()[0];
            assert_eq!(waiting.controls.throttle, 0.);
            assert!(field.step(true).unwrap()[0].controls.throttle > 0.);
            return;
        }
    }
    panic!("the car did not wait at the yield line");
}

#[test]
fn allow_for_the_bend_before_the_handover() {
    let course = ClosedCourse::mixed()
        .unwrap()
        .with_pit_layout(pits(8., 80., 130.))
        .unwrap();
    // The next box is 8 m behind the first one. Its car must give
    // way to the first driver as that driver completes the out lap.
    let mut field = PracticeField::new_at(&course, &[1], 0).unwrap();
    for _ in 0..21_150 {
        field.step(true).unwrap();
    }
    field.join(2).unwrap();
    for _ in 0..20 * HZ {
        let cars = field.step(true).unwrap();
        if cars[1].station_m >= 130. {
            assert!(cars[0].station_m > course.length_m() + 130.);
            return;
        }
    }
    panic!("the second car did not clear the pit exit");
}

#[test]
#[ignore = "run with cargo test --release --test custom_pit_traffic -- --ignored"]
fn clear_the_queue_on_both_sides_of_the_first_bend() {
    // A car that starts from rest on the inside of the turn can reach
    // the common lane before the car that has priority.
    for side in [1., -1.] {
        let mut layout = pits(8., 315., 420.);
        layout.limit_end_m = 270.;
        for route in &mut layout.boxes {
            let first = 220. - f64::from(route.slot - 1) * 8.;
            let origin = route.points[0][0];
            route.points.truncate(7);
            for [s, _] in &mut route.points[..6] {
                *s = first + (*s - origin);
            }
            for i in 1..=10 {
                let t = f64::from(i) / 10.;
                route
                    .points
                    .push([315. + 95. * t, 10. * (1. - t * t * (3. - 2. * t))]);
            }
            route.points.push([420., 0.]);
            for [_, offset] in &mut route.points {
                *offset *= side;
            }
        }
        let course = ClosedCourse::mixed()
            .unwrap()
            .with_pit_layout(layout)
            .unwrap();
        let slots: Vec<_> = (1..=24).collect();
        let mut field = PracticeField::new_at(&course, &slots, 0).unwrap();
        for _ in 0..240 * HZ {
            if field.step(true).unwrap().iter().all(|c| c.best.is_some()) {
                break;
            }
        }
        assert!(field.cars().iter().all(|c| c.best.is_some()), "side {side}");
    }
}

#[test]
#[ignore = "run with cargo test --release --test custom_pit_traffic -- --ignored"]
fn all_boxes_clear_with_late_arrivals_and_returning_traffic() {
    let mut layout = pits(9., 80., 180.);
    // The box order, the slot order and the assignment order differ.
    for route in &mut layout.boxes {
        route.slot = ((route.slot - 1) * 7 + 5) % 24 + 1;
    }
    let course = ClosedCourse::mixed()
        .unwrap()
        .with_pit_layout(layout)
        .unwrap();
    let slots: [u8; 24] = std::array::from_fn(|i| ((7 * i + 5) % 24 + 1) as u8);
    let mut field = PracticeField::new_at(&course, &slots[..20], 0).unwrap();
    let mut overlap = false;
    for tick in 1..=400 * HZ {
        if [2 * HZ, 8 * HZ, 16 * HZ, 48 * HZ].contains(&tick) {
            let before = field.cars().to_vec();
            field.join(slots[before.len()]).unwrap();
            assert_eq!(field.cars()[..before.len()], before);
        }
        field.step(true).unwrap();
        let mut in_pit = false;
        let mut on_lap = false;
        for (i, car) in field.cars().iter().enumerate() {
            assert_eq!(car.motion.slot, slots[i]);
            if field.stage(i) == "pit" {
                in_pit = true;
                assert!(car.motion.speed_mps * 3.6 <= 60.);
                assert_eq!(car.best, None);
            }
            on_lap |= field.stage(i) == "timed";
            if let Some(lap) = car.lap {
                assert_eq!((lap.slot, lap.invalid), (slots[i], None));
                assert_eq!(lap.sectors_ms.iter().sum::<u64>(), lap.elapsed_ms());
            }
        }
        overlap |= in_pit && on_lap;
        if field.cars().len() == slots.len() && field.cars().iter().all(|car| car.best.is_some()) {
            assert!(overlap);
            return;
        }
    }
    panic!("some cars did not finish a valid lap");
}
