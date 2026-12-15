use server_bots_sim::{
    contact::{resolve, Body},
    dynamics::{Vehicle, HZ},
    race::{outline, AssignedField, ClosedCourse},
    rolling::Phase,
};

const RADIUS: f64 = 5000.;

// Stretch the oval and bend its first 1040 m into a circular arc.
// The centre line moves 9 m away from the initial tangent in 300 m.
fn course() -> ClosedCourse {
    let mut points = outline();
    for point in &mut points {
        let [x, y] = *point;
        let (sin, cos) = (4. * x / RADIUS).sin_cos();
        *point = [(RADIUS - y) * sin, -(RADIUS - y) * cos];
    }
    ClosedCourse::new(&points, [100., 1200., 2400.]).unwrap()
}

fn leader(tick: u32, radius: f64) -> Body {
    let yaw = (40. + 22. * f64::from(tick) / f64::from(HZ)) / radius;
    let (sin, cos) = yaw.sin_cos();
    Body {
        center: [radius * sin, -radius * cos],
        velocity: [22. * cos, 22. * sin],
        yaw,
        yaw_rate: 22. / radius,
        ..Vehicle::default().body()
    }
}

#[test]
fn pass_a_numbered_rival_on_a_bend_and_return_to_either_starting_lane() {
    let course = course();
    for (slot, side) in [(1, 1.), (2, -1.)] {
        let mut field = AssignedField::new(&course, &[slot]).unwrap();
        let radius = RADIUS - side * 1.75;
        let mut alongside = false;
        let mut returned = false;
        for tick in 0..40 * HZ {
            let phase = if tick < 4 * HZ {
                Phase::Formation
            } else {
                Phase::Green
            };
            let car = field
                .step_with_numbered_traffic(phase, &[leader(tick, radius)], &[987])
                .unwrap()[0];

            // Compare the rectangles at the same time after the physics step.
            let mut other = leader(tick + 1, radius);
            let mut local = Body {
                center: car.motion.center,
                velocity: car.velocity_mps,
                yaw: car.motion.yaw_rad,
                yaw_rate: car.state.yaw_rate_rps,
                ..Vehicle::default().body()
            };
            assert!(
                resolve(&mut local, &mut other).unwrap().is_none(),
                "slot {slot}, tick {tick}"
            );
            let [x, y] = car.motion.center;
            let ahead = RADIUS * (x.atan2(-y) - other.yaw);
            let shift = side * (x.hypot(y) - radius);
            if ahead.abs() < 4.8 {
                assert!(shift > 3., "slot {slot}, lateral separation {shift} m");
                alongside = true;
            }
            if car.station_m >= 750. {
                assert!(
                    ahead > 12. && shift.abs() < 0.3,
                    "slot {slot} did not return"
                );
            }
            if car.station_m >= 800. {
                returned = true;
                break;
            }
        }
        assert!(alongside && returned, "slot {slot} did not pass and return");
    }
}
