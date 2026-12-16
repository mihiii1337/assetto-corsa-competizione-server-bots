//! Check motion on a translated oval with a 4 percent slope on the straights.
use misano_bridge::independent::{Entry, Worker};
use server_bots_sim::{dynamics::HZ, race::ClosedCourse, test_course::course_with_laps};

fn tilted_oval() -> ClosedCourse {
    let mut points = Vec::new();
    for pair in course_with_laps(1., 1).windows(2) {
        let [x, z] = pair[0];
        for i in 0..5 {
            let t = f64::from(i) / 5.;
            let x = x + t * (pair[1][0] - x);
            let z = z + t * (pair[1][1] - z);
            // Rotate the long straights onto the Z axis.
            points.push([1200. - z, 122. + 0.04 * x, x - 900.]);
        }
    }
    ClosedCourse::from_recording(&points, 140.).unwrap()
}

#[test]
fn samples_keep_the_recorded_axes_and_height_through_a_timed_lap() {
    let course = tilted_oval();
    let green_y = 122. + 0.04 * (course.outline()[0][1] + 900.);
    assert!((course.green_y_m() - green_y).abs() < 1e-6);
    let start = || {
        let grid = vec![Entry {
            number: 57,
            slot: 3,
        }];
        Worker::new(&course, grid, 8, 0, 1000, 4000).unwrap()
    };
    let mut sampled = start();
    let mut reference = start();
    sampled.sample_motion(73).unwrap();
    let mut turned = false;
    let mut grades = [0_f64; 2];
    for _ in 0..100 {
        sampled.advance(8, HZ).unwrap();
        for frame in sampled.motion() {
            reference.advance(8, 73).unwrap();
            assert_eq!(frame.tick, reference.tick());
            let (_, car) = reference.cars().next().unwrap();
            let sample = &frame.cars[0];
            let pose = sample.observation;
            assert_eq!([pose.x_m, pose.z_m], car.motion.center);
            assert_eq!([pose.vx_mps, pose.vz_mps], car.velocity_mps);
            assert_eq!(pose.yaw_rad, car.motion.yaw_rad);
            assert_eq!(sample.wheel_rad, car.motion.wheel_rad);
            assert_eq!(sample.station_m, car.station_m);
            assert_eq!(sample.height_m, car.elevation_m);
            assert_eq!(sample.grade, car.grade);
            assert!((sample.y_m - green_y - sample.height_m).abs() < 1e-6);
            if frame.tick <= u64::from(HZ) {
                assert_eq!(sample.wheel_rad, [0.; 4]);
                assert!((sample.y_m - (122. + 0.04 * (pose.z_m + 900.))).abs() < 0.001);
            }
            turned |= pose.yaw_rate_rps.abs() > 0.1 && sample.wheel_rad[0] != sample.wheel_rad[1];
            grades = [grades[0].min(sample.grade), grades[1].max(sample.grade)];
        }
        if let Some(lap) = sampled.finishes().first() {
            assert!(lap.valid);
            assert!(turned);
            assert!(grades[0] < -0.039 && grades[1] > 0.039);
            assert!(reference.cars().next().unwrap().1.station_m > course.length_m());
            return;
        }
    }
    panic!("No timed lap in 100 seconds");
}

#[test]
fn assignment_and_interval_changes_keep_the_wrapping_clock() {
    let course = tilted_oval();
    let start = |entry| Worker::new(&course, vec![entry], 7, u32::MAX - 24, 1000, 4000).unwrap();
    let replacement = Entry {
        number: 45,
        slot: 5,
    };
    let mut worker = start(Entry {
        number: 19,
        slot: 2,
    });
    worker.sample_motion(3).unwrap();
    worker.advance(7, 7).unwrap();
    assert_eq!(worker.motion().len(), 2);
    worker.assign(7, vec![replacement]).unwrap();
    assert!(worker.motion().is_empty());
    worker.advance(7, 2).unwrap();
    let before = &worker.motion()[0];
    assert_eq!(
        (before.epoch, before.tick, before.stamp_ms),
        (7, 9, f64::from(u32::MAX) - 1.5)
    );
    assert_eq!(
        (before.cars[0].observation.number, before.cars[0].slot),
        (45, 5)
    );
    worker.sample_motion(3).unwrap();
    assert_eq!(worker.motion().len(), 1);
    assert_eq!(worker.motion()[0].tick, 9);
    for invalid in [0, HZ + 1] {
        assert!(worker.sample_motion(invalid).is_err());
        assert_eq!(worker.motion()[0].tick, 9);
    }
    worker.sample_motion(5).unwrap();
    assert!(worker.motion().is_empty());
    worker.advance(7, 7).unwrap();
    let times: Vec<_> = worker
        .motion()
        .iter()
        .map(|f| (f.tick, f.stamp_ms))
        .collect();
    assert_eq!(times, [(10, 0.), (15, 12.5)]);
    worker.advance(7, 2).unwrap();
    assert!(worker.motion().is_empty());

    // Compare the moving car with a driver that had this slot from tick zero.
    let mut reference = start(replacement);
    reference.advance(7, 18).unwrap();
    reference.advance(7, HZ).unwrap();
    worker.advance(7, HZ).unwrap();
    assert!(worker.cars().eq(reference.cars()));
}
