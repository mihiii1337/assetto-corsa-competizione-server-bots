//! Compare the driver with the full race. The viewer chooses green by
//! position. The worker sees only a clock and a list of numbered entries.
use super::*;
use std::{
    env, fs,
    time::{Duration, Instant},
};

fn compare(course: &ClosedCourse) {
    let slots = std::array::from_fn(|i| i as u8 + 1);
    let reference = course.run(&slots, |_| true).unwrap().unwrap();
    // The worker samples the phase at the beginning of a tick. If the
    // signal is at a half millisecond, the preceding whole millisecond
    // selects the same 400 Hz step.
    let green_ms = (reference.green * 1000 / u64::from(HZ)).try_into().unwrap();
    let roster: Vec<_> = slots
        .iter()
        .rev()
        .map(|&slot| Entry {
            number: 700 + u16::from(slot),
            slot,
        })
        .collect();
    let mut worker = Worker::new(course, roster, 2, u32::MAX - 45000, 3000, green_ms).unwrap();
    let mut events = vec![];
    let mut peak = Duration::ZERO;
    let mut speeds = [f64::INFINITY, 0_f64];
    let start = Instant::now();
    for tick in 1..=reference.last {
        let step = Instant::now();
        worker.advance(2, 1).unwrap();
        peak = peak.max(step.elapsed());
        assert_eq!(worker.tick(), tick);
        let phase = if tick <= 3 * u64::from(HZ) {
            Phase::Hold
        } else if tick <= reference.green {
            Phase::Formation
        } else {
            Phase::Green
        };
        assert_eq!(worker.phase(), phase);
        let approach = phase == Phase::Formation
            && worker.cars().last().unwrap().1.station_m >= course.length_m() - 100.;
        assert_eq!(worker.cars().len(), 24);
        for (number, car) in worker.cars() {
            assert_eq!(car.motion.tick, tick);
            assert_eq!(number, 700 + u16::from(car.motion.slot));
            if approach {
                let kmh = car.road_speed_mps() * 3.6;
                speeds[0] = speeds[0].min(kmh);
                speeds[1] = speeds[1].max(kmh);
            }
            if phase != Phase::Green {
                assert_eq!((car.completed, car.best, car.lap), (0, None, None));
            }
        }
        events.extend_from_slice(worker.finishes());
    }
    let elapsed = start.elapsed();
    assert_eq!(speeds, reference.approach_kmh);
    assert_eq!(events.len(), 48);
    for row in &reference.rows {
        let actual: Vec<_> = events.iter().filter(|f| f.slot == row.slot).collect();
        assert_eq!(actual.len(), 2);
        for (report, lap) in actual.into_iter().zip(row.laps) {
            assert_eq!(report.number, 700 + u16::from(row.slot));
            assert_eq!(report.finish_ms, lap.finish_ms);
            assert_eq!(report.sectors_ms, lap.sectors_ms);
            assert_eq!(report.elapsed_ms, lap.elapsed_ms());
            assert!(report.valid);
        }
        let (_, car) = worker
            .cars()
            .find(|(_, c)| c.motion.slot == row.slot)
            .unwrap();
        assert_eq!(car.completed, 2);
        assert_eq!(
            car.best.unwrap().elapsed_ms(),
            row.laps.map(|l| l.elapsed_ms()).into_iter().min().unwrap()
        );
    }
    eprintln!("24 cars, 48 timed laps, {} ticks in {:.3} s, {:.0} ticks/s, slowest step {peak:?}, approach {:.5} to {:.5} km/h",worker.tick(),elapsed.as_secs_f64(),worker.tick() as f64 /elapsed.as_secs_f64(), speeds[0], speeds[1]);
}

#[test]
fn keep_clear_of_a_braking_car_with_reports_every_10_ms() {
    check_crossing(4);
}

#[test]
fn keep_clear_of_a_braking_car_with_reports_every_100_ms() {
    check_crossing(40);
}

fn check_crossing(steps: u32) {
    use server_bots_sim::{contact::resolve, dynamics::Vehicle};

    // Issue 48. Slot 1 belongs to the other controller. Slot 2 is outside.
    let course = ClosedCourse::mixed().unwrap();
    let entries = (2..=24)
        .map(|slot| Entry {
            slot,
            number: u16::from(slot),
        })
        .collect();
    let mut worker = Worker::new(&course, entries, 1, 0, 0, 106_800).unwrap();
    let grid = worker.field.cars()[0];
    let (sin, cos) = grid.motion.yaw_rad.sin_cos();
    let report = |tick, x, y, forward: f64, across: f64, rate| Traffic {
        tick,
        cars: vec![Observation {
            number: 1,
            x_m: grid.motion.center[0] + x * cos - y * sin,
            z_m: grid.motion.center[1] + x * sin + y * cos,
            yaw_rad: grid.motion.yaw_rad + across.atan2(forward),
            vx_mps: forward * cos - across * sin,
            vz_mps: forward * sin + across * cos,
            yaw_rate_rps: rate,
        }],
    };

    // Report every step until the inside car has a lead of 0.2 m.
    let gain = 1. + 0.2 / 246.;
    let front = loop {
        assert!(worker.tick() < u64::from(30 * HZ));
        let front = worker.field.cars()[0];
        if front.station_m >= 246. {
            break front;
        }
        let x = (front.station_m - grid.station_m) * gain;
        let traffic = report(worker.tick(), x, 3.5, front.motion.speed_mps * gain, 0., 0.);
        worker.advance_with_traffic(1, 1, Some(&traffic)).unwrap();
    };

    // The inside car slows to 13 m/s in 0.25 s and crosses behind slot 2.
    // Check the actual path at report boundaries, separate from the estimate.
    let start = worker.tick();
    let speed = front.motion.speed_mps;
    let at = |tick| {
        let t = (tick - start) as f64 / f64::from(HZ);
        let fraction = (t / 0.25).min(1.);
        let elapsed = fraction * (t - 0.125 * fraction);
        let x = front.station_m - grid.station_m + 0.2 + speed * t + (13. - speed) * elapsed;
        let forward = speed + (13. - speed) * fraction;
        let across = -1.5 * fraction;
        let rate = if t < 0.25 {
            -6. * speed / (forward * forward + across * across)
        } else {
            0.
        };
        report(tick, x, 3.5 - 1.5 * elapsed, forward, across, rate)
    };
    let mut traffic = at(start);
    for _ in 0..3 * HZ / steps {
        worker
            .advance_with_traffic(1, steps, Some(&traffic))
            .unwrap();
        traffic = at(worker.tick());
        let mut other = traffic
            .prepare(worker.tick(), steps, &worker.session.entries)
            .unwrap()[0];
        let car = worker.field.cars()[0];
        let mut local = Body {
            center: car.motion.center,
            velocity: car.velocity_mps,
            yaw: car.motion.yaw_rad,
            yaw_rate: car.state.yaw_rate_rps,
            ..Vehicle::default().body()
        };
        assert!(
            resolve(&mut local, &mut other).unwrap().is_none(),
            "contact after {} steps",
            worker.tick() - start
        );
    }
}

#[test]
fn a_roster_change_after_a_finish_keeps_the_result_once() {
    let course = ClosedCourse::mixed().unwrap();
    let car = Entry { number: 6, slot: 3 };
    let mut w = Pits::new(&course, vec![car], 1, 0, 0).unwrap();
    w.session.timing = Some(TimingCollector::new(0, 0, 0, 160_000, 170_000, &[car]).unwrap());
    for _ in 0..155 {
        w.advance_with_traffic(1, HZ, None).unwrap();
        if !w.session.finishes.is_empty() {
            break;
        }
    }
    let result = w.session.finishes.clone();
    let lines = w.session.crossings.clone();
    assert_eq!(lines.len(), 1);
    assert_eq!(lines[0].sector, 3);
    assert_eq!(result.len(), 1);
    assert_eq!(result[0].number, 6);
    assert!(w.join(1, car).is_err());
    let timing = w.session.timing.as_ref().unwrap();
    assert_eq!(timing.frames().len(), 1);
    assert_eq!(timing.stats(car).unwrap().laps, 1);
    assert_eq!(w.session.finishes, result);
    assert_eq!(w.session.crossings, lines);
    let before = w.field.cars()[0];
    w.join(
        1,
        Entry {
            number: 76,
            slot: 2,
        },
    )
    .unwrap();
    assert!(w.session.finishes.is_empty());
    assert!(w.session.crossings.is_empty());
    assert_eq!(w.field.cars()[0], before);
    let timing = w.session.timing.as_ref().unwrap();
    assert!(timing.frames().is_empty());
    assert_eq!(timing.stats(car).unwrap().laps, 1);
    w.leave(1, 6).unwrap();
    assert!(w.session.timing.as_ref().unwrap().stats(car).is_none());
    w.join(1, car).unwrap();
    assert_eq!(
        w.session.timing.as_ref().unwrap().stats(car).unwrap().laps,
        0
    );
    w.advance_with_traffic(1, HZ, None).unwrap();
    assert!(w.session.finishes.is_empty());
    assert_eq!(w.field.cars()[1].completed, 0);
    assert!(w.field.cars()[1].best.is_none());
}

#[test]
fn failed_batch_keeps_the_last_published_laps() {
    let course = ClosedCourse::mixed().unwrap();
    let entries = vec![Entry { number: 6, slot: 3 }];
    let mut worker = Worker::new(&course, entries, 1, 0, 3000, 7000).unwrap();
    worker.sample_motion(1).unwrap();
    worker.collect_timing(100_000, 110_000).unwrap();
    for _ in 0..95 {
        worker.advance(1, HZ).unwrap();
        if !worker.finishes().is_empty() {
            break;
        }
    }
    let published = worker.finishes().to_vec();
    assert_eq!(worker.motion().len(), HZ as usize);
    let motion = serde_json::to_vec(worker.motion()).unwrap();
    let lines = worker.crossings().to_vec();
    let frames = worker.timing().unwrap().frames().to_vec();
    assert_eq!(frames.len(), 1);
    assert_eq!(lines.len(), 1);
    assert_eq!(published.len(), 1);
    // Force the second step of the next batch past the lap clock limit.
    let before = u64::MAX / 1000 - 1;
    worker.field = AssignedField::new_at(&course, &[3], before - 1).unwrap();
    worker.field.step(Phase::Formation).unwrap();
    assert!(worker.advance(1, 2).is_err());
    assert_eq!(worker.tick(), before + 1);
    assert_eq!(worker.finishes(), published);
    assert_eq!(serde_json::to_vec(worker.motion()).unwrap(), motion);
    assert_eq!(worker.crossings(), lines);
    let timing = worker.timing().unwrap();
    assert_eq!(timing.frames(), frames);
    assert_eq!(timing.stats(frames[0].entry).unwrap().measured, 1);
    assert!(worker.advance(1, 1).is_err());
}

#[test]
fn a_large_tick_keeps_the_fractional_millisecond() {
    let cycles = (u64::from(HZ) << 32) * 10_000;
    assert_eq!(stamp_ms(u32::MAX, cycles + 1), 1.5);
    assert_eq!(stamp_ms(0, cycles - 1), 4294967293.5);
}

#[test]
fn green_survives_the_half_range_and_a_complete_clock_wrap() {
    let course = ClosedCourse::mixed().unwrap();
    let entry = Entry { number: 6, slot: 3 };
    for milliseconds in [1_u64 << 31, 1_u64 << 32] {
        let mut w = Worker::new(&course, vec![entry], 1, 0, 3000, 7000).unwrap();
        // Seed the motion clock just before the boundary. Use the same
        // car and controls as a normal transfer out of formation.
        let tick = milliseconds * u64::from(HZ) / 1000;
        w.field = AssignedField::new_at(&course, &[3], tick - 3).unwrap();
        w.field.step(Phase::Formation).unwrap();
        w.field.step(Phase::Green).unwrap();
        w.phase = Phase::Green;
        w.advance(1, 1).unwrap();
        assert_eq!(w.phase(), Phase::Green);
        w.advance(1, 1).unwrap();
        assert_eq!(w.tick(), tick + 1);
        assert!(w.assign(1, vec![entry]).is_err());
        w.advance(1, HZ).unwrap();
        assert_eq!(w.phase(), Phase::Green);
        assert_eq!(w.tick(), tick + 1 + u64::from(HZ));
        assert!(w.cars().next().unwrap().1.motion.speed_mps > 0.);
    }
}
#[test]
#[ignore = "full comparison of two 24-car races"]
fn mixed_field() {
    compare(&ClosedCourse::mixed().unwrap());
}

#[test]
#[ignore = "requires local position recordings"]
fn recorded_fields() {
    for key in ["ACC_BOT_LONG_TRACE", "ACC_BOT_TRACE_26", "ACC_BOT_TRACE_93"] {
        let path = env::var_os(key).expect("Set all three position file paths.");
        let text = fs::read_to_string(path).unwrap();
        let positions = server_bots_sim::trajectory::positions(&text).unwrap();
        compare(&ClosedCourse::from_recording(&positions, 640.).unwrap());
    }
}

#[cfg(not(debug_assertions))]
mod continuous {
    use super::*;

    const LAPS: u64 = 10;
    const WRAP_SECOND: u32 = 45;
    const START_MS: u32 = 0_u32.wrapping_sub(WRAP_SECOND * 1000);

    fn formation(course: &ClosedCourse) -> Worker<'_> {
        // Stop the viewer at the signal. The worker gets only the time.
        let slots = std::array::from_fn(|i| i as u8 + 1);
        let mut green = None;
        course
            .run(&slots, |frame| {
                green = frame.green_tick;
                green.is_none()
            })
            .unwrap();
        let green = green.unwrap();
        let green_ms = (green * 1000 / u64::from(HZ)).try_into().unwrap();
        let roster = slots
            .into_iter()
            .map(|slot| Entry {
                number: 700 + u16::from(slot),
                slot,
            })
            .collect();
        let mut worker = Worker::new(course, roster, 1, START_MS, 3000, green_ms).unwrap();
        let mut speeds = [f64::INFINITY, 0_f64];
        let mut approach_ticks = 0;
        for tick in 1..=green {
            worker.advance(1, 1).unwrap();
            let hold = tick <= 3 * u64::from(HZ);
            assert_eq!(
                worker.phase(),
                if hold { Phase::Hold } else { Phase::Formation }
            );
            assert_eq!(worker.tick(), tick);
            if tick == u64::from(WRAP_SECOND * HZ) {
                assert_eq!(worker.stamp_ms(), 0.);
            }
            assert!(worker.finishes().is_empty());
            let approach = worker.cars().next().unwrap().1.station_m >= course.length_m() - 100.;
            approach_ticks += u64::from(approach);
            for (_, car) in worker.cars() {
                assert_eq!((car.completed, car.best, car.lap), (0, None, None));
                let kmh = car.road_speed_mps() * 3.6;
                assert!((0.0..=70.).contains(&kmh));
                if approach {
                    assert!(
                        kmh >= 69.8,
                        "slot {}, tick {tick}, {kmh} km/h",
                        car.motion.slot
                    );
                    speeds = [speeds[0].min(kmh), speeds[1].max(kmh)];
                }
            }
        }
        assert!(approach_ticks >= 5 * u64::from(HZ));
        eprintln!(
            "Green at tick {green}, approach {:.5} to {:.5} km/h",
            speeds[0], speeds[1]
        );
        worker
    }

    #[derive(Clone, Copy, Default)]
    struct Score {
        count: u64,
        finish_ms: Option<u64>,
        best: Option<Lap>,
    }

    impl Score {
        fn record(&mut self, event: Finish, green_ms: u64) {
            assert_eq!(event.number, 700 + u16::from(event.slot));
            assert!(event.valid && !event.sectors_ms.contains(&0));
            assert_eq!(event.sectors_ms.iter().sum::<u64>(), event.elapsed_ms);
            let start_ms = event.finish_ms.checked_sub(event.elapsed_ms).unwrap();
            assert!(start_ms > green_ms);
            if let Some(previous) = self.finish_ms {
                assert_eq!(start_ms, previous, "slot {}", event.slot);
            }
            self.count += 1;
            self.finish_ms = Some(event.finish_ms);
            if self
                .best
                .is_none_or(|best| event.elapsed_ms < best.elapsed_ms())
            {
                self.best = Some(Lap {
                    slot: event.slot,
                    start_ms,
                    finish_ms: event.finish_ms,
                    sectors_ms: event.sectors_ms,
                    invalid: None,
                });
            }
        }
    }

    fn drive(course: &ClosedCourse) {
        assert_eq!(HZ, 400);
        let start = Instant::now();
        let mut worker = formation(course);
        let green = worker.tick();
        let hz = u64::from(HZ);
        let mut previous: Vec<_> = worker.cars().map(|(_, car)| *car).collect();
        let mut scores = [Score::default(); 24];
        let mut completed = 0;
        // Allow 10 m/s on average and one extra circuit for the initial crossing.
        let limit = ((LAPS + 1) as f64 * course.length_m() / 10.).ceil() as u64;
        for second in 1..=limit {
            let tick = green + second * hz;
            worker
                .advance(1, HZ)
                .unwrap_or_else(|error| panic!("After tick {}: {error}", worker.tick()));
            assert_eq!(worker.tick(), tick);
            assert_eq!(worker.phase(), Phase::Green);
            let stamp = (f64::from(START_MS) + tick as f64 * 2.5) % 4294967296.;
            assert_eq!(worker.stamp_ms(), stamp);
            // A crossing can round to either edge of this one-second batch.
            // The last sample only contains a lap if it ended on the last tick.
            let batch = (tick - hz) * 1000 / hz..=(tick * 1000).div_ceil(hz);
            for &event in worker.finishes() {
                assert!(batch.contains(&event.finish_ms));
                let i = usize::from(event.slot - 1);
                scores[i].record(event, green * 1000 / hz);
                // The timing line is 100 m after the signal on each course.
                // Allow one metre for projection and one second of travel.
                let line = (scores[i].count + 1) as f64 * course.length_m() + 100.;
                let distance = worker.cars().nth(i).unwrap().1.station_m - line;
                assert!(
                    (-1.0..=121.).contains(&distance),
                    "slot {}, tick {tick}, {distance} m past the expected finish",
                    event.slot
                );
            }
            assert_eq!(worker.cars().len(), 24);
            for (i, (number, car)) in worker.cars().enumerate() {
                let slot = i as u8 + 1;
                assert_eq!(
                    (number, car.motion.slot, car.motion.tick),
                    (700 + u16::from(slot), slot, tick)
                );
                assert_eq!(
                    (car.completed, car.best),
                    (scores[i].count, scores[i].best),
                    "slot {slot}, tick {tick}"
                );
                let advance = car.station_m - previous[i].station_m;
                assert!(
                    advance > 0. && advance <= 120.,
                    "slot {slot}, tick {tick}, advance {advance} m"
                );
                for (angle, old) in car
                    .motion
                    .wheel_rad
                    .into_iter()
                    .zip(previous[i].motion.wheel_rad)
                {
                    assert!(angle > old, "wheel reset in slot {slot} at tick {tick}");
                }
                previous[i] = *car;
            }
            let slowest = scores.iter().map(|s| s.count).min().unwrap();
            if slowest > completed {
                completed = slowest;
                let total: u64 = scores.iter().map(|s| s.count).sum();
                eprintln!(
                    "Tick {tick}, all 24 cars completed at least {completed} laps, {total} valid laps in {:.3} s",
                    start.elapsed().as_secs_f64()
                );
                if completed >= LAPS {
                    return;
                }
            }
        }
        panic!("Only {completed} laps for the last car after {limit} s of racing");
    }

    #[test]
    #[ignore = "ten timed laps with 24 cars"]
    fn mixed() {
        drive(&ClosedCourse::mixed().unwrap());
    }

    fn recorded(key: &str) {
        let path = env::var_os(key).unwrap_or_else(|| panic!("Set {key}."));
        let text = fs::read_to_string(path).unwrap();
        let positions = server_bots_sim::trajectory::positions(&text).unwrap();
        drive(&ClosedCourse::from_recording(&positions, 640.).unwrap());
    }

    #[test]
    #[ignore = "requires ACC_BOT_LONG_TRACE"]
    fn trace_76() {
        recorded("ACC_BOT_LONG_TRACE");
    }

    #[test]
    #[ignore = "requires ACC_BOT_TRACE_26"]
    fn trace_26() {
        recorded("ACC_BOT_TRACE_26");
    }

    #[test]
    #[ignore = "requires ACC_BOT_TRACE_93"]
    fn trace_93() {
        recorded("ACC_BOT_TRACE_93");
    }
}
