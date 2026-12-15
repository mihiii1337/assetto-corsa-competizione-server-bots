use server_bots_sim::pacer::{Batch, Pacer, MAX_BATCH};
use std::ops::ControlFlow::{Break, Continue};
use std::time::Duration;

const TICK: Duration = Duration::from_micros(2_500);

#[test]
fn a_late_batch_ends_at_the_last_complete_race_step() {
    let now = TICK * 200;
    for stop in [1, 3, MAX_BATCH] {
        let mut pacer = Pacer::new(400);
        let first = pacer.advance_to(now, |_, _| Ok(())).unwrap();
        assert_eq!((first.steps, first.pending), (MAX_BATCH, 200 - MAX_BATCH));
        let mut count = 0;
        let last = pacer
            .advance_until(now, |tick, deadline| {
                count += 1;
                assert_eq!(tick, MAX_BATCH + count);
                assert_eq!(deadline, TICK * tick as u32);
                Ok(if count == stop {
                    Break(())
                } else {
                    Continue(())
                })
            })
            .unwrap();
        assert_eq!(count, stop);
        assert_eq!(last.steps, stop);
        assert_eq!(last.pending, 0);
        assert_eq!(last.oldest_delay, now - TICK * (MAX_BATCH as u32 + 1));
        assert_eq!(pacer.completed(), MAX_BATCH + stop);
        assert_eq!(pacer.next_deadline(), None);

        let idle = Batch {
            steps: 0,
            pending: 0,
            oldest_delay: Duration::ZERO,
        };
        assert_eq!(
            pacer.advance_until(now, |_, _| panic!("race ended")),
            Ok(idle)
        );
        assert_eq!(
            pacer.advance_to(Duration::MAX, |_, _| panic!("race ended")),
            Ok(idle)
        );
        assert_eq!(pacer.completed(), MAX_BATCH + stop);
    }
}

#[test]
fn a_failed_race_step_does_not_count_as_a_finish() {
    let mut pacer = Pacer::new(400);
    let result = pacer.advance_until(TICK * 20, |tick, _| {
        if tick == 3 {
            return Err("timing failed".into());
        }
        Ok(Continue(()))
    });
    assert_eq!(result, Err("timing failed".into()));
    assert_eq!(pacer.completed(), 2);
    assert_eq!(pacer.next_deadline(), None);
    assert!(pacer
        .advance_until(TICK * 21, |_, _| panic!("failed step"))
        .is_err());
    assert!(pacer
        .advance_to(TICK * 21, |_, _| panic!("failed step"))
        .is_err());
    assert_eq!(pacer.completed(), 2);
}
