use server_bots_sim::{mixed_course::mixed_loop, race::ClosedCourse};

#[test]
fn formation_holds_speed_and_spacing_on_a_curved_approach() {
    let mut points = mixed_loop();
    let [x0, y0] = points[0];
    let (sin, cos) = (points[1][1] - y0).atan2(points[1][0] - x0).sin_cos();
    let to_signal = |[x, y]: [f64; 2]| (x0 - x) * cos + (y0 - y) * sin;

    // Bend the last 120 m by up to 1 m. Keep the original tangent at both ends.
    for point in points.iter_mut().rev() {
        let distance = to_signal(*point);
        if distance >= 120. {
            break;
        }
        let offset = (std::f64::consts::PI * distance / 120.).sin().powi(2);
        point[0] -= sin * offset;
        point[1] += cos * offset;
    }

    let course = ClosedCourse::new(&points, [100., 800., 1415.]).unwrap();
    let slots = std::array::from_fn(|i| (i + 1) as u8);
    let mut checked = 0;
    let result = course
        .run(&slots, |mut frame| {
            frame.cars.sort_unstable_by_key(|car| car.slot);
            let pole = frame.cars[0].center;
            let left = (pole[1] - y0) * cos - (pole[0] - x0) * sin;
            // Display frames are less than 1 m apart. Start at the first frame within 100 m.
            if checked > 0 || ((99.0..=100.).contains(&to_signal(pole)) && left.abs() < 5.) {
                checked += 1;
                for (i, car) in frame.cars.iter().enumerate() {
                    let kmh = 3.6 * car.speed_mps;
                    assert!(
                        (69.8..=70.).contains(&kmh),
                        "slot {} at tick {}: {kmh} km/h",
                        car.slot,
                        frame.tick
                    );
                    let [x, y] = car.center;
                    if i >= 2 {
                        let [a, b] = frame.cars[i - 2].center;
                        assert!((8.75..=9.25).contains(&(x - a).hypot(y - b)));
                    }
                    if i % 2 == 0 {
                        let [a, b] = frame.cars[i + 1].center;
                        let (s, c) = car.yaw_rad.sin_cos();
                        assert!(((x - a) * c + (y - b) * s).abs() <= 0.25);
                        assert!((3.4..=3.6).contains(&((y - b) * c - (x - a) * s)));
                    }
                }
            }
            if let Some(green) = frame.green_tick {
                assert_eq!(frame.tick, green);
                return false;
            }
            true
        })
        .unwrap();
    assert!(result.is_none());
    assert!(checked >= 128); // At 25 frames/s and 70 km/h, 100 m takes over 128 frames.
}
