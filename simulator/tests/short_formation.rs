use server_bots_sim::{
    dynamics::{Vehicle, HZ, WHEEL_RADIUS},
    race::{AssignedField, ClosedCourse},
    rolling::Phase,
};

#[test]
fn the_full_grid_drives_to_the_signal_and_accelerates_without_a_reset() {
    let course = ClosedCourse::mixed().unwrap();
    let slots: [u8; 24] = std::array::from_fn(|i| i as u8 + 1);
    let mut field = AssignedField::short_at(&course, &slots, 0, 150.).unwrap();
    let second = u64::from(HZ);
    let release = 3 * second;
    let green = release + 3506;
    field.schedule_formation(release, green);

    // The signal divides the 520 m straight on Mixed into two equal parts.
    let [x, y] = course.outline()[0];
    let [a, b] = course.outline()[1];
    let heading = (b - y).atan2(a - x);
    let (sin, cos) = heading.sin_cos();
    let local = |[u, v]: [f64; 2]| [(u - x) * cos + (v - y) * sin, (v - y) * cos - (u - x) * sin];
    let mut replay = vec![Vehicle::default(); slots.len()];
    for tick in 0..=green + 5 * second {
        let cars = if tick == 0 {
            field.cars()
        } else if tick <= release {
            field.step(Phase::Hold).unwrap()
        } else if tick <= green {
            field.step(Phase::Formation).unwrap()
        } else {
            field.step(Phase::Green).unwrap()
        };
        assert_eq!(cars.len(), slots.len());
        let pole = cars[0].station_m;
        assert_eq!(pole >= 0., tick >= green, "tick {tick}, pole {pole} m");
        if tick <= green {
            let (lead, last) = (&cars[21], &cars[23]);
            assert!((8.0..=10.).contains(&(lead.station_m - last.station_m)));
            assert!(3.6 * (lead.motion.speed_mps - last.motion.speed_mps).abs() < 0.2);
        }
        for (i, (car, vehicle)) in cars.iter().zip(&mut replay).enumerate() {
            let m = car.motion;
            assert_eq!((m.slot, m.tick), (slots[i], tick));
            let [along, across] = local(m.center);
            let lane = if i % 2 == 0 { 1.75 } else { -1.75 };
            let row = (i / 2) as f64 * 9.;
            for [s, lateral] in m.wheel_centers().map(local) {
                assert!(s.abs() <= 260. && lateral.abs() <= 5.);
            }
            assert!((across - lane).abs() < 1e-5);
            assert!((along - car.station_m).abs() < 1e-5);
            assert!((m.yaw_rad - heading).abs() < 1e-6);
            if tick == 0 {
                vehicle.place(m.center[0], m.center[1], m.yaw_rad);
            } else {
                // Replay only the driver's inputs, including the first green step.
                if tick == green + 1 {
                    assert!(m.speed_mps > vehicle.state().speed_mps);
                }
                vehicle.step(car.controls);
            }
            assert_eq!(vehicle.state(), car.state);
            assert_eq!(vehicle.body().velocity, car.velocity_mps);
            assert_eq!([car.state.x_m, car.state.y_m], m.center);
            assert_eq!(car.state.yaw_rad, m.yaw_rad);
            assert_eq!(car.state.speed_mps, m.speed_mps);
            for angle in m.wheel_rad {
                assert!((angle * WHEEL_RADIUS - (along + 150. + row)).abs() < 1e-5);
            }
            let kmh = 3.6 * m.speed_mps;
            if tick <= release {
                assert!((along + 150. + row).abs() < 1e-6);
                assert_eq!(kmh, 0.);
            }
            if tick <= green {
                assert_eq!((car.crossing, car.lap, car.completed), (None, None, 0));
                assert!((along + row - pole).abs() < 1.);
                assert!((0.0..=70.).contains(&kmh));
                if pole >= -100. {
                    assert!(kmh >= 69.8);
                    assert_eq!(car.controls.brake, 0.);
                }
            } else if tick <= green + second {
                assert_eq!(car.controls.brake, 0.);
                assert!(tick < green + second || kmh > 70.);
            }
        }
    }
    assert!(field.cars().iter().all(|car| car.station_m > 0.));
}
