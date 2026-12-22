//! Check the timing output of offline server races on the built-in circuit.
use misano_bridge::independent::{Entry, LocalCar, Worker};
use server_bots_sim::{dynamics::HZ, race::ClosedCourse, rolling::Phase};

const EPOCH: u64 = 5;
const START: u32 = u32::MAX - 45_055;
const CAR: LocalCar = LocalCar {
    car_id: 260,
    number: 720,
};
const OLD: Entry = Entry {
    slot: 2,
    number: 720,
};
const NEW: Entry = Entry {
    slot: 1,
    number: 720,
};

fn grid(ids: [u16; 2]) -> Vec<u8> {
    let mut bytes = vec![63, 2];
    for id in ids {
        bytes.extend(id.to_le_bytes());
        bytes.extend([0; 6]);
    }
    bytes
}

// The original high readings are exact multiples of 256 ms. A later
// estimate moves all readings by 12 s, including the closing times.
fn clock(count: usize, shift: f32) -> Vec<u8> {
    let mut bytes = vec![40, 17];
    for ms in [-45056., -41984., -40960., -38144., 45_000.25, 95_000.25]
        .into_iter()
        .take(count)
    {
        bytes.push(1);
        let reading = if shift == 0. && ms < 0. {
            ms + 4294967296.
        } else {
            ms + shift
        };
        bytes.extend(reading.to_le_bytes());
    }
    bytes.extend(std::iter::repeat_n(0, 7 - count));
    let mut tail = [0; 23];
    tail[18] = 10;
    bytes.extend(tail);
    bytes
}

fn race(course: &ClosedCourse, count: usize) -> Worker<'_> {
    let mut w = Worker::from_server(
        course,
        vec![CAR],
        EPOCH,
        START,
        &grid([4, 260]),
        &clock(count, 0.),
        None,
    )
    .unwrap();
    assert!(w.collect_timing(8_000, 10_000).is_err());
    assert_eq!(w.timing().is_some(), count == 6);
    w.sample_motion(400).unwrap();
    w.advance(EPOCH, HZ).unwrap();
    assert_eq!(w.motion()[0].cars[0].slot, OLD.slot);
    w.regrid(EPOCH, &grid([260, 4])).unwrap();
    assert!(w.motion().is_empty());
    assert_eq!(w.tick(), 400);
    if let Some(timing) = w.timing() {
        assert!(timing.stats(OLD).is_none());
        assert_eq!(timing.stats(NEW).unwrap().laps, 0);
    }
    w
}

#[test]
fn a_race_without_finish_times_has_no_timing_collector() {
    let course = ClosedCourse::mixed().unwrap();
    for count in [2, 3, 4] {
        let mut worker = race(&course, count);
        worker.signal(EPOCH, &clock(4, 12_000.)).unwrap();
        assert!(worker.timing().is_none());
    }
}

#[test]
fn compare_sector_one_with_green_inside_the_last_formation_step() {
    fn at_signal(course: &ClosedCourse, late: bool) -> (Worker<'_>, f64, f64) {
        let mut schedule = vec![40, 17];
        for time in [0f32, 1000., 2000., 10001., 180000., 200000.] {
            schedule.push(1);
            schedule.extend(time.to_le_bytes());
        }
        schedule.push(0);
        let mut tail = [0; 23];
        tail[18] = 10;
        schedule.extend(tail);
        let mut release = schedule[..2 + 3 * 5].to_vec();
        release.extend([0; 4]);
        release.extend(tail);
        let mut w = Worker::from_server(
            course,
            vec![CAR],
            EPOCH,
            0,
            &grid([260, 4]),
            if late { &release } else { &schedule },
            Some(40.),
        )
        .unwrap();
        for _ in 0..10 {
            w.advance(EPOCH, HZ).unwrap();
        }
        let a = w.cars().next().unwrap().1.station_m;
        w.advance(EPOCH, 1).unwrap();
        let b = w.cars().next().unwrap().1.station_m;
        assert_eq!(w.phase(), Phase::Formation);
        if late {
            assert!(w.crossings().is_empty() && w.timing().is_none());
            w.signal(EPOCH, &schedule).unwrap();
        }
        assert!(w.crossings().is_empty() && w.timing().unwrap().frames().is_empty());
        (w, a, b)
    }
    // Measure the two ends of the step from 10000 to 10002.5 ms.
    // Move only the timing gate. Keep the same trajectory and schedule.
    let road = ClosedCourse::new(&server_bots_sim::race::outline(), [50., 300., 750.])
        .unwrap()
        .with_short_green(0.)
        .unwrap();
    for late in [false, true] {
        let (_, a, b) = at_signal(&road, late);
        for (fraction, at_line) in [(0.1, None), (0.4, Some(10001)), (0.8, Some(10002))] {
            // A late signal applies to the next step. Do not replay an earlier sector.
            let stamp = if late { None } else { at_line };
            let course = ClosedCourse::new(
                &server_bots_sim::race::outline(),
                [50., a + (b - a) * fraction, 750.],
            )
            .unwrap()
            .with_short_green(0.)
            .unwrap();
            let (mut w, _, _) = at_signal(&course, late);
            w.advance(EPOCH, 1).unwrap();
            assert_eq!(w.phase(), Phase::Green);
            assert_eq!(w.crossings().first().map(|c| c.time_ms), stamp);
            assert_eq!(
                w.timing().unwrap().frames().len(),
                usize::from(stamp.is_some())
            );
            w.advance(EPOCH, 1).unwrap();
            assert!(w.crossings().is_empty() && w.timing().unwrap().frames().is_empty());
        }
    }
}

#[test]
fn keep_the_real_start_when_the_signal_arrives_after_the_line() {
    let road = ClosedCourse::mixed().unwrap();
    let course = road.with_short_green(0.).unwrap();
    // Place the first slot 40 m before the timing line. Use a late
    // signal and a wrapped session clock. Change slots during the hold.
    for count in [2, 6] {
        let mut w = Worker::from_server(
            &course,
            vec![CAR],
            EPOCH,
            START,
            &grid([4, 260]),
            &clock(count, 0.),
            Some(40.),
        )
        .unwrap();
        w.advance(EPOCH, HZ).unwrap();
        w.regrid(EPOCH, &grid([260, 4])).unwrap();
        let mut frames = vec![];
        let mut line = None;
        while w.tick() < 120 * u64::from(HZ) {
            let before = w.cars().next().unwrap().1.station_m - course.finish_m();
            let now = w.tick();
            w.advance(EPOCH, 1).unwrap();
            let car = w.cars().next().unwrap().1;
            let after = car.station_m - course.finish_m();
            if w.phase() != Phase::Green {
                assert!(w.crossings().is_empty() && w.finishes().is_empty());
                assert_eq!(car.completed, 0);
                if before < 0. && after >= 0. {
                    line = Some(
                        ((now as f64 - before / (after - before)) * 2.5).round_ties_even() as u64,
                    );
                    if count == 2 {
                        w.signal(EPOCH, &clock(6, 12_000.)).unwrap();
                    }
                }
            }
            if let Some(timing) = w.timing() {
                for f in timing.frames() {
                    frames.push(f.sector);
                }
            }
            if let Some(lap) = w.finishes().first() {
                assert!(line.unwrap() < 6912);
                assert_eq!(lap.finish_ms - lap.elapsed_ms, line.unwrap());
                assert_eq!(lap.sectors_ms.iter().sum::<u64>(), lap.elapsed_ms);
                assert_eq!(frames, [1, 2, 3]);
                assert_eq!(w.timing().unwrap().stats(NEW).unwrap().laps, 1);
                break;
            }
        }
        assert_eq!(frames, [1, 2, 3]);
    }
}

#[test]
fn the_first_message_and_a_later_message_use_the_same_timing_window() {
    let course = ClosedCourse::mixed().unwrap();
    let mut initial = race(&course, 6);
    let mut pending = race(&course, 2);
    pending.signal(EPOCH, &clock(3, 12_000.)).unwrap();
    assert!(pending.timing().is_none());
    pending.signal(EPOCH, &clock(6, 12_000.)).unwrap();
    let mut sectors = 0;
    let mut laps = 0;
    for _ in 1..142 {
        initial.advance(EPOCH, HZ).unwrap();
        pending.advance(EPOCH, HZ).unwrap();
        assert_eq!(pending.tick(), initial.tick());
        assert_eq!(pending.crossings(), initial.crossings());
        assert_eq!(pending.finishes(), initial.finishes());
        let a = initial.timing().unwrap();
        let b = pending.timing().unwrap();
        assert_eq!(a.frames(), b.frames());
        assert_eq!(
            a.frames().len(),
            initial
                .crossings()
                .iter()
                .filter(|line| line.sector != 0)
                .count()
        );
        for frame in a.frames() {
            assert_eq!(frame.entry, NEW);
            sectors += 1;
        }
        laps += pending.finishes().len() as u32;
        for output in [a, b] {
            let stats = output.stats(NEW).unwrap();
            assert_eq!(
                (stats.sectors, stats.laps, stats.eligible),
                (sectors, laps, laps)
            );
        }
        if initial.tick() < 56_000 {
            assert_eq!(initial.motion()[0].cars[0].slot, NEW.slot);
            assert_eq!(initial.motion()[0].stamp_ms, pending.motion()[0].stamp_ms);
        }
        if initial.tick() > 56_000 {
            break;
        }
    }
    assert!(laps > 0);
    assert!(initial.advance(EPOCH, 1).is_err());
    assert!(pending.advance(EPOCH, 1).is_err());
}

#[test]
fn a_late_green_starts_collection_once_and_repeats_keep_the_last_split() {
    let course = ClosedCourse::mixed().unwrap();
    let mut worker = race(&course, 2);
    for _ in 1..8 {
        worker.advance(EPOCH, HZ).unwrap();
    }
    let before = *worker.cars().next().unwrap().1;
    assert_eq!(worker.phase(), Phase::Formation);
    worker.signal(EPOCH, &clock(6, 12_000.)).unwrap();
    assert_eq!(worker.tick(), 3200);
    assert_eq!(worker.cars().next().unwrap().1, &before);
    assert!(worker.motion().is_empty());
    assert!(worker.timing().unwrap().frames().is_empty());
    let mut count = 0;
    let mut laps = 0;
    for _ in 8..140 {
        worker.advance(EPOCH, HZ).unwrap();
        let records = worker.timing().unwrap().frames().to_vec();
        if records.is_empty() {
            continue;
        }
        count += records.len() as u32;
        laps += worker.finishes().len() as u32;
        let tick = worker.tick();
        let motion = serde_json::to_vec(worker.motion()).unwrap();
        let lines = worker.crossings().to_vec();
        let finishes = worker.finishes().to_vec();
        let mut wrong = clock(6, 0.);
        wrong[1] += 1;
        assert!(worker.signal(EPOCH, &wrong).is_err());
        assert!(worker.regrid(EPOCH, &grid([4, 260])).is_err());
        assert_eq!(worker.timing().unwrap().frames(), records);
        assert_eq!(worker.crossings(), lines);
        assert_eq!(worker.finishes(), finishes);
        assert_eq!(serde_json::to_vec(worker.motion()).unwrap(), motion);
        worker.signal(EPOCH, &clock(6, 0.)).unwrap();
        assert_eq!(worker.tick(), tick);
        assert!(worker.motion().is_empty());
        assert!(worker.crossings().is_empty());
        assert!(worker.finishes().is_empty());
        let timing = worker.timing().unwrap();
        assert!(timing.frames().is_empty());
        let stats = timing.stats(NEW).unwrap();
        assert_eq!(
            (stats.sectors, stats.laps, stats.measured),
            (count, laps, laps)
        );
    }
    assert!(laps > 0);
    assert_eq!(count, 3 * laps);
}
