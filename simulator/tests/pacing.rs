//! Supply elapsed time directly. These tests do not read the system clock.
use server_bots_sim::pacer::{Pacer, MAX_BATCH};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::time::Duration;

const TICK: Duration = Duration::from_micros(2_500);
const NS: Duration = Duration::from_nanos(1);

fn assert_idle(pacer: &mut Pacer, elapsed: Duration) {
    let batch = pacer
        .advance_to(elapsed, |_, _| panic!("unexpected step"))
        .unwrap();
    assert_eq!(
        (batch.steps, batch.pending, batch.oldest_delay),
        (0, 0, Duration::ZERO)
    );
}

#[test]
fn each_deadline_includes_the_tick_at_that_time() {
    let mut pacer = Pacer::new(400);
    assert_idle(&mut pacer, Duration::ZERO);
    for n in 1..=400 {
        let due = TICK * n;
        assert_eq!(pacer.next_deadline(), Some(due));
        assert_idle(&mut pacer, due - NS);
        let mut calls = Vec::new();
        let batch = pacer
            .advance_to(due, |tick, deadline| {
                calls.push((tick, deadline));
                Ok(())
            })
            .unwrap();
        assert_eq!(calls, [(u64::from(n), due)]);
        assert_eq!(
            (batch.steps, batch.pending, batch.oldest_delay),
            (1, 0, Duration::ZERO)
        );
        assert_eq!(pacer.completed(), u64::from(n));
        assert_idle(&mut pacer, due);
    }
    assert_eq!(pacer.next_deadline(), None);
    assert_idle(&mut pacer, Duration::MAX);

    let mut empty = Pacer::new(0);
    assert_eq!(empty.next_deadline(), None);
    assert_idle(&mut empty, Duration::MAX);
}

#[test]
fn repeated_calls_at_one_time_run_all_due_ticks_in_order() {
    assert_eq!(MAX_BATCH, 64);
    let mut pacer = Pacer::new(130);
    let now = TICK * 129 + NS;
    let mut count = 0;
    for (steps, pending) in [(64, 65), (64, 1), (1, 0)] {
        let first_due = TICK * (count + 1);
        let batch = pacer
            .advance_to(now, |tick, deadline| {
                count += 1;
                assert_eq!((tick, deadline), (u64::from(count), TICK * count));
                Ok(())
            })
            .unwrap();
        assert_eq!((batch.steps, batch.pending), (steps, pending));
        assert_eq!(batch.oldest_delay, now - first_due);
        assert_eq!(pacer.completed(), u64::from(count));
        assert_eq!(pacer.next_deadline(), Some(TICK * (count + 1)));
    }
    assert_idle(&mut pacer, now);
    let last = pacer.advance_to(Duration::MAX, |_, _| Ok(())).unwrap();
    assert_eq!((last.steps, last.pending), (1, 0));
    assert_eq!(last.oldest_delay, Duration::MAX - TICK * 130);
    assert_eq!(pacer.next_deadline(), None);
}

#[test]
fn maximum_elapsed_time_does_not_wrap_the_tick_count() {
    let mut pacer = Pacer::new(u64::MAX);
    let batch = pacer.advance_to(Duration::MAX, |_, _| Ok(())).unwrap();
    assert_eq!(batch.steps, MAX_BATCH);
    assert_eq!(batch.pending, u64::MAX - MAX_BATCH);
    assert_eq!(batch.oldest_delay, Duration::MAX - TICK);
    assert_eq!(pacer.next_deadline(), Some(TICK * 65));
}

#[test]
fn an_idle_call_also_sets_the_lower_bound_for_elapsed_time() {
    let mut pacer = Pacer::new(2);
    pacer.advance_to(TICK, |_, _| Ok(())).unwrap();
    assert_idle(&mut pacer, TICK * 2 - NS);
    for earlier in [TICK, TICK + NS] {
        assert!(pacer
            .advance_to(earlier, |_, _| panic!("unexpected step"))
            .is_err());
        assert_eq!(pacer.completed(), 1);
        assert_eq!(pacer.next_deadline(), Some(TICK * 2));
    }
    pacer.advance_to(TICK * 2, |_, _| Ok(())).unwrap();
    assert_eq!(pacer.completed(), 2);
}

#[test]
fn a_failed_step_stops_the_pacer_and_preserves_completed_ticks() {
    for unwind in [false, true] {
        let mut pacer = Pacer::new(4);
        let mut calls = Vec::new();
        let result = catch_unwind(AssertUnwindSafe(|| {
            pacer.advance_to(TICK * 4, |tick, _| {
                calls.push(tick);
                if tick == 3 {
                    assert!(!unwind, "step panicked");
                    return Err("step failed".into());
                }
                Ok(())
            })
        }));
        if unwind {
            assert!(result.is_err());
        } else {
            assert!(result.unwrap().is_err());
        }
        assert_eq!(calls, [1, 2, 3]);
        assert_eq!(pacer.completed(), 2);
        assert_eq!(pacer.next_deadline(), None);
        assert!(pacer
            .advance_to(TICK * 5, |tick, _| {
                calls.push(tick);
                Ok(())
            })
            .is_err());
        assert_eq!(calls, [1, 2, 3]);
        assert_eq!(pacer.completed(), 2);
    }
}
