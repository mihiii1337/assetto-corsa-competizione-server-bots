//! Move the timing lines without moving the circuit or the cars.
use server_bots_sim::{
    dynamics::HZ,
    race::{AssignedField, ClosedCourse, PitLayout, PitRoute, PracticeField},
    test_course::course_with_laps,
};

#[test]
fn reject_unordered_close_and_ambiguous_lines() {
    // The return leg passes within 4 m of the first straight from
    // station 190 to 250. A gate on that section has two crossings.
    let points = [
        [0., 0.],
        [250., 0.],
        [250., 4.],
        [190., 4.],
        [190., 100.],
        [-250., 100.],
        [-250., 0.],
        [0., 0.],
    ];
    let course = || ClosedCourse::new(&points, [100., 400., 600.]).unwrap();
    let limit = course().length_m() - 100.;
    course().with_timing([10., 400., limit - 1.]).unwrap();
    for gates in [
        [9.99, 400., 600.],
        [100., 400., limit],
        [100., 600., 400.],
        [100., 400., 400.],
        [100., 100.1, 600.],
        [f64::NAN, 400., 600.],
        [100., f64::INFINITY, 600.],
        [220., 400., 600.],
    ] {
        let expected = ClosedCourse::new(&points, gates).err().unwrap();
        assert_eq!(
            course().with_timing(gates).err(),
            Some(expected),
            "{gates:?}"
        );
    }
}

#[test]
fn keep_the_grid_and_elevation_and_adjust_the_time_limit() {
    // Sample a tilted oval at intervals of at most 0.2 m.
    let mut recording = Vec::new();
    for pair in course_with_laps(1., 1).windows(2) {
        for i in 0..5 {
            let [x, z] = [0, 1].map(|j| pair[0][j] + (pair[1][j] - pair[0][j]) * f64::from(i) / 5.);
            recording.push([x, 0.03 * x, z]);
        }
    }
    let course = ClosedCourse::from_recording(&recording, 140.).unwrap();
    let grid = |c: &ClosedCourse| AssignedField::new(c, &[1, 24]).unwrap().cars().to_vec();
    let before = grid(&course);
    assert!(before[1].elevation_m.abs() > 2.);
    let outline = course.outline().to_vec();
    let limit = course.limit_ticks();
    let course = course.with_timing([180., 700., 1300.]).unwrap();
    assert_eq!(course.outline(), outline);
    assert_eq!(grid(&course), before);
    assert_eq!(course.limit_ticks(), limit + 8 * u64::from(HZ));
}

#[test]
fn time_a_lap_from_the_pit_handover_with_the_new_lines() {
    let pits = PitLayout {
        limit_end_m: 0.,
        yield_m: 40.,
        join_m: 155.,
        boxes: vec![PitRoute {
            slot: 7,
            points: vec![[-40., 10.], [40., 10.], [145., 0.], [155., 0.]],
        }],
    };
    // The new start line lies just beyond the handover. The car
    // crosses both in one step. The old line was on the exit route.
    let gates = [155.001, 910., 1875.];
    let course = ClosedCourse::mixed()
        .unwrap()
        .with_pit_layout(pits)
        .unwrap()
        .with_timing(gates)
        .unwrap();
    assert!(PracticeField::new_at(&course, &[1], 0).is_err());
    let mut field = PracticeField::new_at(&course, &[7], 0).unwrap();
    let mut previous = field.cars()[0].station_m;
    assert_eq!(previous, -40.);
    let mut stamps = Vec::new();
    let stations = [gates[0], gates[1], gates[2], course.length_m() + gates[0]];
    for _ in 0..100 * HZ {
        let car = field.step(true).unwrap()[0];
        if let Some(crossing) = car.crossing {
            let station = stations[stamps.len()];
            assert!(previous < station && station <= car.station_m);
            assert_eq!(usize::from(crossing.sector), stamps.len());
            if stamps.is_empty() {
                assert!(previous < 155.);
            }
            stamps.push(crossing.time_ms);
        }
        if let Some(lap) = car.lap {
            assert_eq!(stamps.len(), 4);
            assert_eq!((lap.start_ms, lap.finish_ms), (stamps[0], stamps[3]));
            assert_eq!(
                lap.sectors_ms,
                std::array::from_fn(|i| stamps[i + 1] - stamps[i])
            );
            assert_eq!((car.completed, car.best), (1, Some(lap)));
            return;
        }
        previous = car.station_m;
    }
    panic!("no timed lap after the handover");
}
