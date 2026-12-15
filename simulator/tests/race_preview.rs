//! Public frames must describe one field from the grid through the last finish.
use server_bots_sim::{
    dynamics::HZ,
    race::{outline, run_preview, Frame, FRAME_TICKS, LIMIT},
    test_course::{station, LAP_M},
};

#[test]
fn the_outline_follows_one_closed_lap_from_green() {
    let points = outline();
    assert_eq!(points.len(), LAP_M.ceil() as usize + 1);
    assert_eq!(points[0], [0., 0.]);
    assert_eq!(points.first(), points.last());
    for (i, pair) in points.windows(2).enumerate() {
        let [x, y] = pair[0];
        let (s, offset) = station(x, y, 1.);
        assert!((s - i as f64 * LAP_M / (points.len() - 1) as f64).abs() < 1e-8);
        assert!(offset.abs() < 1e-8);
        assert!((x - pair[1][0]).hypot(y - pair[1][1]) <= 1.);
    }
}

#[test]
fn cancellation_stops_frame_delivery_and_a_restart_uses_the_original_grid() {
    let mut grid = None;
    run_preview(|frame| {
        assert!(grid.is_none());
        assert_eq!(frame.tick, 0);
        for (i, car) in frame.cars.iter().enumerate() {
            assert_eq!(car.slot as usize, i + 1);
            assert_eq!(car.speed_mps, 0.);
        }
        grid = Some(frame);
        false
    })
    .unwrap();
    let mut ticks = Vec::new();
    run_preview(|frame| {
        if frame.tick == 0 {
            assert_eq!(Some(&frame), grid.as_ref());
        }
        ticks.push(frame.tick);
        frame.tick < 48
    })
    .unwrap();
    assert_eq!(ticks, [0, 16, 32, 48]);
}

#[test]
fn one_frame_per_interval_and_one_final_frame_with_all_results() {
    assert_eq!(FRAME_TICKS * 25, u64::from(HZ));
    let mut previous: Option<Frame> = None;
    let mut metres: [f64; 24] = std::array::from_fn(|i| -9. * (i / 2) as f64);
    let mut crossings = [[None; 3]; 24];
    let mut saw_partial_finish = false;
    let mut saw_partial_start = false;
    let mut saw_green = false;
    let mut saw_pass = false;
    run_preview(|frame| {
        if let Some(last) = &previous {
            assert!(!last.finished);
            let delta = frame.tick - last.tick;
            assert!((1..=FRAME_TICKS).contains(&delta));
            assert!(frame.tick <= (last.tick / FRAME_TICKS + 1) * FRAME_TICKS);
            assert!(
                frame.finished
                    || frame.tick.is_multiple_of(FRAME_TICKS)
                    || frame.green_tick == Some(frame.tick)
                    || frame.pass_tick == Some(frame.tick)
            );
            if last.green_tick.is_none() && frame.green_tick.is_some() {
                assert_eq!(frame.green_tick, Some(frame.tick));
                for car in &frame.cars {
                    assert!((69.8..=70.).contains(&(3.6 * car.speed_mps)));
                    assert!(!car.timing_started);
                }
                saw_green = true;
            }
            if last.pass_tick.is_none() && frame.pass_tick.is_some() {
                assert_eq!(frame.pass_tick, Some(frame.tick));
            }
            for (i, old) in last.cars.iter().enumerate() {
                if old.finish_ms.is_some() {
                    let now = frame.cars[i];
                    assert_eq!(old.slot, now.slot);
                    assert_eq!(old.finish_ms, now.finish_ms);
                    assert_eq!(old.laps_ms, now.laps_ms);
                }
            }
        } else {
            assert_eq!(frame.tick, 0);
        }
        let mut slots = [false; 24];
        let mut last_distance = f64::INFINITY;
        let mut last_finish = None;
        let mut done = 0;
        for (position, car) in frame.cars.iter().enumerate() {
            let index = usize::from(car.slot - 1);
            assert!(!std::mem::replace(&mut slots[index], true));
            assert!((1..=6).contains(&car.gear) && car.rpm > 0.);
            assert!((0.0..=1.).contains(&car.throttle));
            assert!((0.0..=1.).contains(&car.brake));
            assert!(car.steer.abs() <= 1. && car.yaw_rad.is_finite());
            if frame.tick <= 3 * u64::from(HZ) {
                assert_eq!(car.speed_mps, 0.);
            }

            // Unwrap each car's distance from the initial grid. Check
            // order across both the green signal and the timing line.
            let [x, y] = car.center;
            let s = station(x, y, 1.).0;
            let step = (s - metres[index] + LAP_M * 0.5).rem_euclid(LAP_M) - LAP_M * 0.5;
            assert!((-1e-6..=5.).contains(&step));
            metres[index] += step;
            // Estimate each crossing independently at the lower display
            // rate. Allow 2 ms for interpolation and rounding.
            for (i, stamp) in crossings[index].iter_mut().enumerate() {
                let line = 100. + (i + 1) as f64 * LAP_M;
                if stamp.is_none() && metres[index] >= line {
                    let dt = frame.tick - previous.as_ref().unwrap().tick;
                    let tick = frame.tick as f64 - dt as f64 * (metres[index] - line) / step;
                    *stamp = Some(tick * 1000. / f64::from(HZ));
                }
            }
            assert_eq!(car.timing_started, crossings[index][0].is_some());
            for (i, lap) in car.laps_ms.iter().enumerate() {
                let end = crossings[index][i + 1];
                assert_eq!(lap.is_some(), end.is_some());
                if let Some(ms) = lap {
                    let elapsed = end.unwrap() - crossings[index][i].unwrap();
                    assert!((elapsed - *ms as f64).abs() < 2.);
                }
            }
            assert_eq!(car.finish_ms.is_some(), car.laps_ms[1].is_some());
            if let Some(ms) = car.finish_ms {
                assert_eq!(done, position);
                let green = frame.green_tick.unwrap() as f64 * 1000. / f64::from(HZ);
                assert!((crossings[index][2].unwrap() - green - ms as f64).abs() < 2.);
                assert!(last_finish.is_none_or(|last| last < (ms, car.slot)));
                assert!(ms > car.laps_ms.iter().flatten().sum());
                last_finish = Some((ms, car.slot));
                done += 1;
            } else {
                assert!(metres[index] <= last_distance + 1e-6);
                last_distance = metres[index];
            }
        }
        assert_eq!(frame.finished, done == 24);
        saw_partial_start |= frame.cars[0].timing_started && !frame.cars[23].timing_started;
        saw_partial_finish |= (1..24).contains(&done);
        if let Some(pass) = frame.pass_tick {
            assert!(frame.green_tick.unwrap() < pass && pass <= frame.tick);
            let before = frame
                .cars
                .iter()
                .find(|c| matches!(c.slot, 21 | 23))
                .unwrap();
            assert_eq!(before.slot, 23);
            saw_pass = true;
        }
        previous = Some(frame);
        true
    })
    .unwrap();
    let last = previous.unwrap();
    assert!(saw_green && saw_partial_start);
    assert!(saw_partial_finish && saw_pass && last.finished && last.tick <= LIMIT);
    assert!(last.pass_tick.unwrap() < last.return_tick.unwrap());
    let duration = (last.tick - last.green_tick.unwrap()) * 1000 / u64::from(HZ);
    assert!(duration.abs_diff(last.cars[23].finish_ms.unwrap()) <= 3);
}
