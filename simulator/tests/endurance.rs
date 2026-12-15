//! Check continuous motion and timing across repeated laps.
use server_bots_sim::{
    dynamics::{Vehicle, HZ},
    motion::MotionSink,
    race::{outline, AssignedField, ClosedCourse},
    rolling::Phase,
    test_course::course_with_laps,
};

#[test]
fn sparse_slots_in_both_lanes_complete_twelve_timed_laps() {
    let course = ClosedCourse::new(&outline(), [100., 600., 1100.]).unwrap();
    let slots = [24, 3];
    let mut field = AssignedField::new(&course, &slots).unwrap();
    let mut previous = field.cars().to_vec();
    let mut starts = [None; 2];

    // Apply every command to the same two vehicles from the initial grid.
    // A reset of a car or its wheels will change the next sample.
    let mut replay = [Vehicle::default(), Vehicle::default()];
    for (vehicle, car) in replay.iter_mut().zip(&previous) {
        let [x, y] = car.motion.center;
        vehicle.place(x, y, car.motion.yaw_rad);
    }
    let mut motion = MotionSink::new(&slots, &replay).unwrap();
    for tick in 1..=12 * 90 * u64::from(HZ) {
        let phase = if tick == 1 {
            Phase::Formation
        } else {
            Phase::Green
        };
        let cars = field.step(phase).unwrap_or_else(|error| {
            let front = previous[1];
            panic!(
                "tick {tick}, slot 3 at {:.2} m after {} laps: {error}",
                front.station_m, front.completed
            );
        });
        for (vehicle, car) in replay.iter_mut().zip(cars) {
            assert!((0.0..=1.0).contains(&car.controls.throttle));
            assert!((0.0..=1.0).contains(&car.controls.brake));
            assert!((-1.0..=1.0).contains(&car.controls.steer));
            vehicle.step(car.controls);
            assert_eq!(vehicle.state(), car.state);
        }
        let samples = motion.record(tick, &replay).unwrap();
        for (i, car) in cars.iter().enumerate() {
            assert_eq!(car.motion, samples[i]);
            let before = previous[i];
            assert!((0.0..0.3).contains(&(car.station_m - before.station_m)));

            // The timing line is on the first straight at x = 100 m.
            let [x, y] = car.motion.center;
            let from = before.motion.center[0];
            let mut best = before.best;
            let mut completed = before.completed;
            if from < 100. && x >= 100. && y.abs() < 5. {
                let fraction = (100. - from) / (x - from);
                let ms = ((tick as f64 - 1. + fraction) * 1000. / f64::from(HZ)).round_ties_even()
                    as u64;
                let start = starts[i].replace(ms);
                assert_eq!(car.lap.map(|lap| lap.start_ms), start);
                if let Some(lap) = car.lap {
                    assert_eq!(lap.slot, slots[i]);
                    assert_eq!(lap.finish_ms, ms);
                    assert_eq!(lap.invalid, None);
                    assert!(lap.sectors_ms.iter().all(|&sector| sector > 0));
                    assert_eq!(lap.sectors_ms.iter().sum::<u64>(), lap.elapsed_ms());
                    completed += 1;
                    if best.is_none_or(|b| lap.elapsed_ms() < b.elapsed_ms()) {
                        best = Some(lap);
                    }
                }
                let expected = completed as f64 * course.length_m() + 100.;
                assert!((car.station_m - expected).abs() < 0.3);
            } else {
                assert_eq!(car.lap, None);
            }
            assert_eq!((car.best, car.completed), (best, completed));
        }
        if cars.iter().all(|car| car.completed >= 12) {
            return;
        }
        previous.copy_from_slice(cars);
    }
    panic!("both cars must finish twelve laps");
}

#[test]
fn six_formation_laps_on_a_gradient_do_not_start_the_clock() {
    // Tilt the synthetic oval by 4% along the X axis.
    let mut points = Vec::new();
    for p in course_with_laps(1., 1).windows(2) {
        for i in 0..5 {
            let t = f64::from(i) / 5.;
            let x = p[0][0] + t * (p[1][0] - p[0][0]);
            let z = p[0][1] + t * (p[1][1] - p[0][1]);
            points.push([x, 100. + 0.04 * x, z]);
        }
    }
    let course = ClosedCourse::from_recording(&points, 140.).unwrap();
    let length = course.length_m();
    let mut field = AssignedField::new_at(&course, &[17], 913).unwrap();
    // Delay green until the car has passed the line at 100 m.
    let mut previous = field.cars()[0];
    while previous.station_m < 6. * length + 120. {
        let car = field.step(Phase::Formation).unwrap()[0];
        assert_eq!(car.motion.tick, previous.motion.tick + 1);
        assert!((0.0..0.3).contains(&(car.station_m - previous.station_m)));
        assert!(car.motion.tick < 6 * 120 * u64::from(HZ));
        assert!(car.motion.speed_mps * 3.6 <= 70.);
        assert_eq!((car.lap, car.best, car.completed), (None, None, 0));
        let s = car.station_m.rem_euclid(length);
        if s < 50. {
            assert!((car.grade.abs() - 0.04).abs() < 1e-5);
            assert!((car.elevation_m - car.grade * s).abs() < 0.01);
        }
        previous = car;
    }
    let release_ms = field.tick() * 1000 / u64::from(HZ);
    loop {
        let car = field.step(Phase::Green).unwrap()[0];
        assert!(car.motion.tick < 8 * 120 * u64::from(HZ));
        if let Some(lap) = car.lap {
            assert!(lap.start_ms > release_ms);
            assert!((car.station_m - (8. * length + 100.)).abs() < 0.3);
            assert_eq!((car.best, car.completed), (Some(lap), 1));
            break;
        }
        assert_eq!((car.best, car.completed), (None, 0));
    }
}
