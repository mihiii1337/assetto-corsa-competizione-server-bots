//! Tilt the same synthetic oval about its short axis. The input has
//! no controls, speed targets or lap times.
use server_bots_sim::{
    dynamics::HZ,
    race::{AssignedField, ClosedCourse, PitLayout, PitRoute, PracticeField},
    rolling::Phase,
    test_course::course_with_laps,
};

fn tilted(gradient: f64) -> ClosedCourse {
    tilted_at(gradient, 100.)
}

fn tilted_at(gradient: f64, base_y_m: f64) -> ClosedCourse {
    let mut recording = Vec::new();
    for pair in course_with_laps(1., 1).windows(2) {
        let [x, z] = pair[0];
        for tick in 0..5 {
            let t = f64::from(tick) / 5.;
            let x = x + t * (pair[1][0] - x);
            recording.push([x, base_y_m + gradient * x, z + t * (pair[1][1] - z)]);
        }
    }
    ClosedCourse::from_recording(&recording, 140.).unwrap()
}

fn slots() -> [u8; 24] {
    std::array::from_fn(|i| (i + 1) as u8)
}

#[test]
fn stay_below_50_kmh_on_a_steep_pit_lane_then_accelerate() {
    let mut downhill_braking = false;
    for tilt in [0., 0.20, -0.20] {
        let layout = PitLayout {
            limit_end_m: 0.,
            yield_m: 30.,
            join_m: 110.,
            boxes: vec![PitRoute {
                slot: 1,
                points: vec![[-180., 10.], [30., 10.], [100., 0.], [110., 0.]],
            }],
        };
        let course = tilted(tilt).with_pit_layout_and_limit(layout, 50.).unwrap();
        let mut field = PracticeField::new_at(&course, &[1], 0).unwrap();
        let mut peak = 0_f64;
        for _ in 0..30 * HZ {
            let car = field.step(true).unwrap()[0];
            let speed = car.motion.speed_mps * 3.6;
            if car.station_m >= 0. {
                if speed > 60. {
                    break;
                }
                continue;
            }
            peak = peak.max(speed);
            assert!(speed < 50., "grade {}, speed {speed}", car.grade);
            downhill_braking |= car.grade < -0.195 && speed > 49.5 && car.controls.brake > 0.;
        }
        assert!(peak > 49., "peak {peak}");
        assert!(field.cars()[0].motion.speed_mps * 3.6 > 60.);
    }
    assert!(downhill_braking);
}

#[test]
fn a_short_start_uses_the_grade_under_each_row_before_green() {
    let course = tilted(0.04);
    // Put pole 30 m beyond the bend. The last row is still in the bend.
    let x = course.outline()[0][0];
    let exit = if course.outline()[1][0] > x {
        -340.
    } else {
        260.
    };
    let distance = (x - exit).abs() - 30.;
    let mut field = AssignedField::short_at(&course, &[1, 24], 0, distance).unwrap();
    for (car, back) in field.cars().iter().zip([0., 99.]) {
        let station = -distance - back;
        let (height, grade) = course.profile_at(course.length_m() + station);
        assert!((car.station_m - station).abs() < 1e-6);
        assert!((car.elevation_m - height).abs() < 1e-6);
        assert!((car.grade - grade).abs() < 1e-6);
    }
    let first = field.cars()[0].grade;
    let last = field.cars()[1].grade;
    assert!(first.abs() > 0.039 && last.abs() < 0.02);
    for _ in 0..HZ {
        field.step(Phase::Formation).unwrap();
    }
    let (front, rear) = (&field.cars()[0], &field.cars()[1]);
    assert!(front.station_m > -distance && rear.station_m > -distance - 99.);
    let gain = rear.motion.speed_mps - front.motion.speed_mps;
    assert!(gain * (first - last).signum() > 0.1);
    while field.cars()[0].station_m < 0. {
        assert!(field.tick() < u64::from(30 * HZ));
        field.step(Phase::Formation).unwrap();
    }
    assert!((field.cars()[1].station_m + 99.).abs() < 1.);
    for car in field.cars() {
        assert!((69.8..=70.).contains(&(3.6 * car.motion.speed_mps)));
        assert!((car.elevation_m - first * car.station_m).abs() < 0.01);
    }
}

#[test]
fn a_vertical_shift_changes_only_the_absolute_height_across_green() {
    assert_eq!(ClosedCourse::mixed().unwrap().green_y_m(), 0.);
    let course = tilted(0.04);
    let shifted = tilted_at(0.04, -25.);
    let expected = 100. + 0.04 * course.outline()[0][0];
    assert!((course.green_y_m() - expected).abs() < 1e-6);
    assert!((shifted.green_y_m() - course.green_y_m() + 125.).abs() < 1e-9);

    // Slot 3 starts one row behind green. Drive across the lap boundary.
    let mut a = AssignedField::new(&course, &[3]).unwrap();
    let mut b = AssignedField::new(&shifted, &[3]).unwrap();
    assert!(a.cars()[0].station_m < 0.);
    for _ in 0..4 * HZ {
        let car = &a.step(Phase::Formation).unwrap()[0];
        let other = &b.step(Phase::Formation).unwrap()[0];
        assert!((car.grade - other.grade).abs() < 1e-9);
        assert!((car.elevation_m - other.elevation_m).abs() < 1e-9);
        assert!((car.motion.speed_mps - other.motion.speed_mps).abs() < 1e-9);
        for (x, y) in car.motion.center.into_iter().zip(other.motion.center) {
            assert!((x - y).abs() < 1e-9);
        }
    }
    assert!(a.cars()[0].station_m > 0.);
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
                    let road_kmh = car.speed_mps * car.grade.hypot(1.) * 3.6;
                    if car.grade < -0.195 && road_kmh > 69.8 && car.brake > 0. {
                        used_brake = true;
                    }
                }
                true
            })
            .unwrap();
        assert!(reached_green && used_brake);
    }
}
