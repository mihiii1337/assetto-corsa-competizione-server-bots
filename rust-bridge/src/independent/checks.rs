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
                speeds[0] = speeds[0].min(car.motion.speed_mps * 3.6);
                speeds[1] = speeds[1].max(car.motion.speed_mps * 3.6);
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
fn failed_batch_keeps_the_last_published_laps() {
    let course = ClosedCourse::mixed().unwrap();
    let entries = vec![Entry { number: 6, slot: 3 }];
    let mut worker = Worker::new(&course, entries, 1, 0, 3000, 7000).unwrap();
    for _ in 0..95 {
        worker.advance(1, HZ).unwrap();
        if !worker.finishes().is_empty() {
            break;
        }
    }
    let published = worker.finishes().to_vec();
    assert_eq!(published.len(), 1);
    // Force a failure after the first step of the next batch. A field
    // cannot return from green to hold without a new grid.
    let before = worker.tick();
    // The signed clock comparison wraps after two more milliseconds.
    let half_clock = f64::from(1_u32 << 31);
    worker.schedule.bounds[0] = worker.stamp_ms() - (half_clock - 2.);
    assert!(worker.advance(1, 2).is_err());
    assert_eq!(worker.tick(), before + 1);
    assert_eq!(worker.finishes(), published);
    assert!(worker.advance(1, 1).is_err());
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
