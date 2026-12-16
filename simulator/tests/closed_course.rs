//! Check the timing from the input geometry and the displayed car positions.
use server_bots_sim::{
    driver::{CircuitLine, Route},
    dynamics::HZ,
    mixed_course::mixed_loop,
    race::{Car, ClosedCourse, Frame, RaceResult, Row, FRAME_TICKS},
};

const GATES_M: [f64; 3] = [100., 800., 1415.];
const MS_PER_TICK: f64 = 1000. / HZ as f64;

#[test]
fn reject_incomplete_or_repeated_laps_and_invalid_timing_lines() {
    let mut points = mixed_loop();
    let lap = points.as_slice();
    for gates in [
        [100., 100., 800.],
        [100., 90., 800.],
        [100., 100.1, 800.],
        [100., 800., 2010.],
        [f64::NAN, 800., 1400.],
    ] {
        assert!(ClosedCourse::new(lap, gates).is_err());
    }
    assert!(ClosedCourse::new(&lap[..lap.len() - 1], GATES_M).is_err());
    let small: Vec<_> = lap.iter().map(|p| [p[0] * 0.1, p[1] * 0.1]).collect();
    assert!(ClosedCourse::new(&small, [10., 40., 75.]).is_err());
    points.extend_from_within(1..);
    assert!(
        matches!(ClosedCourse::new(&points,GATES_M),Err(e) if e.contains("one forward crossing"))
    );
}

#[test]
fn long_circuit_fits_four_laps_and_the_grid_in_both_lanes() {
    let scaled = |scale: f64| {
        mixed_loop()
            .into_iter()
            .map(|[x, y]| [x * scale, y * scale])
            .collect::<Vec<_>>()
    };
    let gates = [100., 10_000., 20_000.];
    let course = ClosedCourse::new(&scaled(14.8), gates).unwrap();
    assert!((29_990.0..=30_000.).contains(&course.length_m()));
    let slots = std::array::from_fn(|i| (i + 1) as u8);
    let grid = course.run(&slots, |frame| {
        assert_eq!(frame.tick, 0);
        assert_eq!(frame.cars.len(), 24);
        false
    });
    assert!(grid.unwrap().is_none());
    assert!(matches!(ClosedCourse::new(&scaled(14.81), gates), Err(e) if e.contains("30 km")));
    assert!(Route::new(&[[0., 0.], [100_001., 0.]], 18., 100.).is_err());
    assert!(CircuitLine::new(&[[0., 0.], [125_001., 0.]]).is_err());
}

#[test]
fn reject_an_invalid_grid_before_the_first_frame() {
    let course = ClosedCourse::new(&mixed_loop(), GATES_M).unwrap();
    for invalid in [0, 1, 25] {
        let mut slots = std::array::from_fn(|i| (i + 1) as u8);
        slots[23] = invalid;
        assert!(course.run(&slots, |_| panic!("invalid grid")).is_err());
    }
}

#[test]
fn leaders_have_room_to_continue_after_a_late_finish_line() {
    let points = mixed_loop();
    let length = ClosedCourse::new(&points, GATES_M).unwrap().length_m();
    let course = ClosedCourse::new(&points, [length - 120., length - 110., length - 101.]).unwrap();
    let slots = std::array::from_fn(|i| (i + 1) as u8);
    let race = course.run(&slots, |_| true).unwrap().unwrap();
    assert_eq!(race.rows.len(), 24);
    assert!(race.last < course.limit_ticks());
}

#[test]
fn circuit_recording_requires_continuous_motion_and_a_return() {
    let mut points: Vec<_> = (0..=4000).map(|i| [0.1 * f64::from(i), 0., 0.]).collect();
    assert!(
        matches!(ClosedCourse::from_recording(&points,60.),Err(e) if e.contains("second forward crossing"))
    );
    points[3][2] = 1.;
    assert!(matches!(ClosedCourse::from_recording(&points,60.),Err(e) if e.contains("jump")));
}

struct Line {
    center: [f64; 2],
    direction: [f64; 2],
}

impl Line {
    // Each test line is on a straight. Use the segment at the requested
    // distance without calling the simulator's route or timing functions.
    fn at(points: &[[f64; 2]], mut distance: f64) -> Self {
        for pair in points.windows(2) {
            let [x, y] = pair[0];
            let dx = pair[1][0] - x;
            let dy = pair[1][1] - y;
            let length = dx.hypot(dy);
            if distance <= length {
                let [u, v] = [dx / length, dy / length];
                return Self {
                    center: [x + u * distance, y + v * distance],
                    direction: [u, v],
                };
            }
            distance -= length;
        }
        panic!("line outside the circuit");
    }

    fn local(&self, [x, y]: [f64; 2]) -> (f64, f64) {
        let [u, v] = self.direction;
        let (dx, dy) = (x - self.center[0], y - self.center[1]);
        (dx * u + dy * v, dy * u - dx * v)
    }

    fn crossing(&self, from: [f64; 2], to: [f64; 2]) -> Option<f64> {
        let (a, left) = self.local(from);
        let (b, right) = self.local(to);
        if a >= 0. || b < 0. {
            return None;
        }
        let fraction = -a / (b - a);
        ((left + fraction * (right - left)).abs() <= 5.).then_some(fraction)
    }
}

fn check_time(measured: u64, estimate: f64) {
    // Allow 2 ms for interpolation between display frames and rounding.
    assert!(
        (measured as f64 - estimate).abs() < 2.,
        "{measured} ms, expected {estimate} ms"
    );
}

fn check_clock(car: &Car, stamps: &[f64], green_tick: Option<u64>) {
    // Crossing 3 starts the first race lap. Crossings 6 and 9 end the laps.
    assert_eq!(car.timing_started, stamps.len() > 3);
    for (lap, end) in car.laps_ms.into_iter().zip([6, 9]) {
        assert_eq!(lap.is_some(), stamps.len() > end);
        if let Some(ms) = lap {
            check_time(ms, stamps[end] - stamps[end - 3]);
        }
    }
    assert_eq!(car.finish_ms.is_some(), car.laps_ms[1].is_some());
    if let Some(ms) = car.finish_ms {
        check_time(ms, stamps[9] - green_tick.unwrap() as f64 * MS_PER_TICK);
    }
}

fn check_row(row: &Row, crossings: &[f64], green_ms: u64, winner_ms: u64) {
    assert!(row.laps[0].start_ms > green_ms);
    assert_eq!(row.laps[0].finish_ms, row.laps[1].start_ms);
    for (i, lap) in row.laps.iter().enumerate() {
        assert_eq!(lap.slot, row.slot);
        assert_eq!(lap.invalid, None);
        // The first three crossings belong to the formation lap.
        let start = (i + 1) * 3;
        let stamps = &crossings[start..=start + 3];
        check_time(lap.start_ms, stamps[0]);
        check_time(lap.finish_ms, stamps[3]);
        for (sector, pair) in lap.sectors_ms.iter().zip(stamps.windows(2)) {
            check_time(*sector, pair[1] - pair[0]);
        }
        assert_eq!(lap.sectors_ms.iter().sum::<u64>(), lap.elapsed_ms());
    }
    assert_eq!(row.elapsed_ms, row.laps[1].finish_ms - green_ms);
    assert_eq!(row.gap_ms, row.elapsed_ms - winner_ms);
}

fn checked_run(course: &ClosedCourse, points: &[[f64; 2]], slots: &[u8; 24]) -> RaceResult {
    let start = Line::at(points, 0.);
    let lines = GATES_M.map(|distance| Line::at(points, distance));
    let mut previous: Option<Frame> = None;
    let mut centers = [[0.; 2]; 24];
    let mut crossings: [Vec<f64>; 24] = std::array::from_fn(|_| Vec::new());
    let mut partial_start = false;
    let mut partial_finish = false;
    let result = course
        .run(slots, |frame| {
            let green = frame.green_tick == Some(frame.tick);
            if let Some(last) = &previous {
                assert!(!last.finished);
                assert!(frame.tick > last.tick);
                assert!(frame.tick <= (last.tick / FRAME_TICKS + 1) * FRAME_TICKS);
                assert!(frame.tick.is_multiple_of(FRAME_TICKS) || green || frame.finished);
                if green {
                    assert_eq!(last.green_tick, None);
                } else {
                    assert_eq!(frame.green_tick, last.green_tick);
                }
            } else {
                assert_eq!(frame.tick, 0);
                assert_eq!(frame.green_tick, None);
            }

            let mut seen = [false; 24];
            let mut started = 0;
            let mut done = 0;
            let mut last_finish = None;
            for (position, car) in frame.cars.iter().enumerate() {
                let i = usize::from(car.slot - 1);
                assert!(!std::mem::replace(&mut seen[i], true));
                let stamps = &mut crossings[i];
                let from = std::mem::replace(&mut centers[i], car.center);
                if let Some(last) = &previous {
                    let dt = (frame.tick - last.tick) as f64;
                    for (gate, line) in lines.iter().enumerate() {
                        if let Some(fraction) = line.crossing(from, car.center) {
                            assert_eq!(gate, stamps.len() % 3);
                            stamps.push((last.tick as f64 + dt * fraction) * MS_PER_TICK);
                        }
                    }
                    if car.slot == 1 && stamps.len() == 3 {
                        assert_eq!(green, start.crossing(from, car.center).is_some());
                    }
                } else {
                    let (along, left) = start.local(car.center);
                    let lane = if i.is_multiple_of(2) { 1.75 } else { -1.75 };
                    assert!((along + 9. * (i / 2) as f64).abs() < 1e-6);
                    assert!((left - lane).abs() < 1e-6);
                }
                if frame.tick <= 3 * u64::from(HZ) {
                    assert_eq!(car.speed_mps, 0.);
                }
                if green {
                    assert_eq!(stamps.len(), 3);
                    assert!((69.8..=70.).contains(&(3.6 * car.speed_mps)));
                    if car.slot == 1 {
                        assert!((0.0..=0.05).contains(&start.local(car.center).0));
                    }
                }
                check_clock(car, stamps, frame.green_tick);
                started += usize::from(car.timing_started);
                if let Some(ms) = car.finish_ms {
                    assert_eq!(position, done);
                    assert!(last_finish.is_none_or(|last| last < (ms, car.slot)));
                    last_finish = Some((ms, car.slot));
                    done += 1;
                }
            }
            partial_start |= (1..24).contains(&started);
            partial_finish |= (1..24).contains(&done);
            assert_eq!(frame.finished, done == 24);
            previous = Some(frame);
            true
        })
        .unwrap()
        .unwrap();

    let last = previous.unwrap();
    assert!(partial_start && partial_finish && last.finished);
    assert_eq!(last.green_tick, Some(result.green));
    assert_eq!(last.tick, result.last);
    assert!(result.last <= course.limit_ticks());
    assert_eq!(result.rows.len(), 24);
    let green_ms = (result.green as f64 * MS_PER_TICK).round_ties_even() as u64;
    let winner_ms = result.rows[0].elapsed_ms;
    for (row, car) in result.rows.iter().zip(last.cars) {
        assert_eq!(row.slot, car.slot);
        assert_eq!(car.finish_ms, Some(row.elapsed_ms));
        assert_eq!(car.laps_ms, row.laps.map(|lap| Some(lap.elapsed_ms())));
        check_row(
            row,
            &crossings[usize::from(row.slot - 1)],
            green_ms,
            winner_ms,
        );
    }
    let last_ms = result.rows[23].laps[1].finish_ms;
    assert!((result.last as f64 * MS_PER_TICK - last_ms as f64).abs() <= 3.);
    result
}

#[test]
fn every_slot_completes_two_timed_laps_in_either_input_order() {
    let points = mixed_loop();
    let course = ClosedCourse::mixed().unwrap();
    assert_eq!(course.outline(), points);
    let length: f64 = points
        .windows(2)
        .map(|p| (p[1][0] - p[0][0]).hypot(p[1][1] - p[0][1]))
        .sum();
    assert!((course.length_m() - length).abs() < 1e-6);
    let mut slots = std::array::from_fn(|i| (i + 1) as u8);
    let result = checked_run(&course, &points, &slots);
    slots.reverse();
    assert_eq!(checked_run(&course, &points, &slots), result);
}

#[test]
fn cancellation_during_formation_and_restart_with_shuffled_slots() {
    let course = ClosedCourse::new(&mixed_loop(), GATES_M).unwrap();
    let prefix = |slots: [u8; 24]| {
        let mut frames = Vec::new();
        let stop = 4 * u64::from(HZ);
        let result = course
            .run(&slots, |frame| {
                assert_eq!(frame.tick, frames.len() as u64 * FRAME_TICKS);
                assert!(frame.tick <= stop);
                let keep = frame.tick < stop;
                frames.push(frame);
                keep
            })
            .unwrap();
        assert!(result.is_none());
        let last = frames.last().unwrap();
        assert_eq!(last.tick, stop);
        assert!(last.cars.iter().all(|car| car.speed_mps > 0.));
        frames
    };
    let normal = prefix(std::array::from_fn(|i| (i + 1) as u8));
    let shuffled = prefix(std::array::from_fn(|i| ((i * 5 + 7) % 24 + 1) as u8));
    assert_eq!(normal, shuffled);
}
