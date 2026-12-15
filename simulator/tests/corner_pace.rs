//! A 500 m straight after the pit exit leads into a left or right turn.
use server_bots_sim::{
    driver::{Driver, Route},
    dynamics::{State, HZ},
};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_3, FRAC_PI_4, FRAC_PI_6};

fn drive(radius: f64, side: f64) -> State {
    let mut points = vec![[-620.0, 0.0]];
    for i in 0..=512 {
        let (s, c) = (FRAC_PI_2 * f64::from(i) / 512.0).sin_cos();
        points.push([radius * s, side * radius * (1.0 - c)]);
    }
    points.push([radius, side * (radius + 120.0)]);
    let route = Route::new(&points, 18.0, 120.0).unwrap();
    let mut car = route.vehicle();
    let mut driver = Driver::new(route);
    let mut braking = None;
    let mut apex = None;
    for _ in 0..45 * HZ {
        let before = car.state();
        let controls = driver
            .controls(std::slice::from_ref(&car), 0, true)
            .unwrap();
        if before.x_m < -60.0 && before.speed_mps > 45.0 && controls.brake > 0.1 {
            braking.get_or_insert(before);
        }
        car.step(controls);
        let now = car.state();
        let (x, y) = (now.x_m, side * now.y_m);

        // Measure the distance to the two tangents and the quarter circle.
        let error = if x < 0.0 {
            y
        } else if y < radius {
            x.hypot(radius - y) - radius
        } else {
            x - radius
        };
        assert!(error.abs() < 1.5, "off line by {error} m at {now:?}");
        if before.x_m < 0.0 && x >= 0.0 {
            let start = braking.expect("no braking at speed before the last 60 m");
            let decel = (start.speed_mps.powi(2) - now.speed_mps.powi(2)) / (2.0 * (x - start.x_m));
            assert!((8.5..11.5).contains(&decel), "braking at {decel} m/s²");
            assert!(
                now.speed_mps < (12.0 * radius).sqrt() + 3.0,
                "entry at {now:?}"
            );
        }
        // Check speed over the middle third of the turn. Use the specified
        // radius to convert speed to the equivalent lateral acceleration.
        let angle = x.atan2(radius - y);
        if (FRAC_PI_6..=FRAC_PI_3).contains(&angle) {
            let pace = now.speed_mps.powi(2) / radius;
            assert!(
                (10.5..12.5).contains(&pace),
                "{pace} m/s² on radius {radius} m at {now:?}"
            );
            if angle >= FRAC_PI_4 {
                apex.get_or_insert(now);
            }
        }
        if y >= radius + 60.0 {
            assert!(side * now.yaw_rad.sin() > 0.98, "exit at {now:?}");
            return apex.expect("missed the apex");
        }
    }
    panic!("missed the exit on radius {radius} m at {:?}", car.state());
}

#[test]
fn brakes_on_the_straight_and_holds_corner_speed_in_both_directions() {
    for radius in [36.0, 100.0] {
        let left = drive(radius, 1.0);
        let right = drive(radius, -1.0);
        assert!((left.speed_mps - right.speed_mps).abs() < 0.1);
        assert!((left.x_m - right.x_m).hypot(left.y_m + right.y_m) < 0.2);
    }
}

#[test]
fn follows_four_alternating_bends_after_a_fast_straight() {
    for angle in [FRAC_PI_6, FRAC_PI_4] {
        // Four tangent arcs with a 35 m radius. With equal angles,
        // each exit is one more copy of the same displacement.
        let mut points = vec![[-900., 0.], [0., 0.]];
        let mut gates = Vec::new();
        let mut x = 0.;
        let mut y = 0.;
        for side in [1., -1., 1., -1.] {
            let entry = if side > 0. { 0. } else { angle };
            for i in 1..=200 {
                let h = entry + side * angle * f64::from(i) / 200.;
                points.push([
                    x + 35. * side * (h.sin() - entry.sin()),
                    y + 35. * side * (entry.cos() - h.cos()),
                ]);
            }
            [x, y] = *points.last().unwrap();
            gates.push((x, y, entry + side * angle));
        }
        points.push([x + 200., y]);
        let path = Route::new(&points, 18., 120.).unwrap();
        let mut car = path.vehicle();
        let mut driver = Driver::new(path);
        let mut crossed = 0;
        for _ in 0..60 * HZ {
            let (gx, gy, h) = gates[crossed];
            let before = car.state();
            let controls = driver
                .controls(std::slice::from_ref(&car), 0, true)
                .unwrap();
            car.step(controls);
            let now = car.state();
            let along = |p: State| (p.x_m - gx) * h.cos() + (p.y_m - gy) * h.sin();
            if along(before) < 0. && along(now) >= 0. {
                assert!((now.x_m - gx).hypot(now.y_m - gy) < 1.5);
                assert!((now.yaw_rad - h).cos() > 0.98, "gate {crossed} at {now:?}");
                crossed += 1;
                if crossed == gates.len() {
                    break;
                }
            }
        }
        assert_eq!(crossed, gates.len());
    }
}
