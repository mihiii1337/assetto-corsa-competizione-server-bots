//! Tilt the same synthetic oval about its short axis. The input has
//! no controls, speed targets or lap times.
use server_bots_sim::{dynamics::HZ, race::ClosedCourse, test_course::course_with_laps};

fn tilted(gradient: f64) -> ClosedCourse {
    let mut recording = Vec::new();
    for pair in course_with_laps(1., 1).windows(2) {
        let [x, z] = pair[0];
        for tick in 0..5 {
            let t = f64::from(tick) / 5.;
            let x = x + t * (pair[1][0] - x);
            recording.push([x, 100. + gradient * x, z + t * (pair[1][1] - z)]);
        }
    }
    ClosedCourse::from_recording(&recording, 140.).unwrap()
}

fn slots() -> [u8; 24] {
    std::array::from_fn(|i| (i + 1) as u8)
}

#[test]
fn no_grid_drift_and_each_row_uses_its_own_height() {
    let launch = |tilt: f64| {
        let course = tilted(tilt);
        let green_x = course.outline()[0][0];
        let mut speed = None;
        let mut grid = None;
        let mut grade = 0.;
        let end = 4 * u64::from(HZ);
        let race = course
            .run(&slots(), |frame| {
                let pole = frame.cars.iter().find(|c| c.slot == 1).unwrap();
                if frame.tick == 0 {
                    grid = Some(frame.cars);
                    grade = pole.grade;
                    assert!(pole.elevation_m.abs() < 1e-6);
                    assert!((grade.abs() - tilt.abs()).abs() < 1e-5);
                }
                if frame.tick <= 3 * u64::from(HZ) {
                    for (car, start) in frame.cars.iter().zip(grid.as_ref().unwrap()) {
                        assert_eq!(car.center, start.center);
                        assert_eq!(car.speed_mps, 0.);
                        let expected = tilt * (car.center[0] - green_x);
                        assert!((car.elevation_m - expected).abs() < 0.01);
                    }
                }
                if frame.tick == end {
                    speed = Some(pole.speed_mps);
                }
                frame.tick < end
            })
            .unwrap();
        assert!(race.is_none());
        (speed.unwrap(), grade)
    };
    let (flat, _) = launch(0.);
    let (one, slope) = launch(0.04);
    let (two, counter) = launch(-0.04);
    assert!((slope + counter).abs() < 1e-8);
    let (up, down) = if slope > 0. { (one, two) } else { (two, one) };
    assert!(
        up + 0.2 < flat && flat + 0.2 < down,
        "{up} < {flat} < {down}"
    );
}

#[test]
fn the_formation_limit_and_both_laps_apply_on_a_gradient() {
    let course = tilted(0.04);
    let mut extrema = [0_f64; 2];
    let result = course
        .run(&slots(), |frame| {
            for car in frame.cars {
                extrema[0] = extrema[0].min(car.grade);
                extrema[1] = extrema[1].max(car.grade);
            }
            true
        })
        .unwrap()
        .unwrap();
    assert!(extrema[0] < -0.039 && extrema[1] > 0.039);
    assert_eq!(result.rows.len(), 24);
    assert!(result.approach_kmh[0] >= 69.8 && result.approach_kmh[1] <= 70.);
    assert!(result
        .rows
        .iter()
        .all(|r| r.laps.iter().all(|lap| lap.invalid.is_none())));
}

#[test]
fn steep_descent_needs_braking_before_the_formation_limit() {
    for tilt in [0.20, -0.20] {
        let course = tilted(tilt);
        let mut used_brake = false;
        let mut reached_green = false;
        course
            .run(&slots(), |frame| {
                if frame.green_tick.is_some() {
                    reached_green = true;
                    return false;
                }
                for car in frame.cars {
                    if car.grade < -0.195 && car.speed_mps * 3.6 > 69.8 && car.brake > 0. {
                        used_brake = true;
                    }
                }
                true
            })
            .unwrap();
        assert!(reached_green && used_brake);
    }
}
