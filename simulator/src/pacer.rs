//! Fixed 400 Hz deadlines for an offline worker. The caller supplies
//! monotonic elapsed time and performs one complete field step per tick.

use crate::dynamics::HZ;
use std::ops::ControlFlow;
use std::time::Duration;

/// Limit the work in a single call. A delay never changes the length
/// of a simulation step or discards a pending tick.
pub const MAX_BATCH: u64 = 64;
const HERTZ: u64 = HZ as u64;
const NS_PER_SECOND: u64 = 1_000_000_000;
const NS_PER_STEP: u64 = NS_PER_SECOND / HERTZ;
const _: () = assert!(NS_PER_STEP * HERTZ == NS_PER_SECOND);

fn deadline(tick: u64) -> Duration {
    Duration::new(tick / HERTZ, (tick % HERTZ * NS_PER_STEP) as u32)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Batch {
    /// Number of complete field steps in this call.
    pub steps: u64,
    /// Number of steps still due at the supplied time.
    pub pending: u64,
    /// Delay of the first due step at the start of this call.
    pub oldest_delay: Duration,
}

pub struct Pacer {
    tick: u64,
    end: u64,
    elapsed: Duration,
    failed: bool,
}

impl Pacer {
    /// The initial pose is at tick zero. The first step is due at 2.5 ms.
    pub fn new(total_ticks: u64) -> Self {
        Self {
            tick: 0,
            end: total_ticks,
            elapsed: Duration::ZERO,
            failed: false,
        }
    }

    pub fn completed(&self) -> u64 {
        self.tick
    }

    pub fn next_deadline(&self) -> Option<Duration> {
        (!self.failed && self.tick < self.end).then(|| deadline(self.tick + 1))
    }

    /// Use the same time origin for every call. The callback receives
    /// the tick number and its planned time. It must process the entire
    /// field, including timing, before it returns success. A callback
    /// error can leave a partial step. Do not use the worker again.
    pub fn advance_to(
        &mut self,
        elapsed: Duration,
        mut step: impl FnMut(u64, Duration) -> Result<(), String>,
    ) -> Result<Batch, String> {
        self.advance_until(elapsed, |tick, time| {
            step(tick, time)?;
            Ok(ControlFlow::Continue(()))
        })
    }

    /// Follow the same rules as [`Self::advance_to`]. Return `Break(())`
    /// after the last complete step to stop the clock permanently.
    /// The batch includes that step and has no pending steps.
    pub fn advance_until(
        &mut self,
        elapsed: Duration,
        mut step: impl FnMut(u64, Duration) -> Result<ControlFlow<()>, String>,
    ) -> Result<Batch, String> {
        if self.failed {
            return Err("worker stopped after a failed step".into());
        }
        if elapsed < self.elapsed {
            return Err("worker time moved backwards".into());
        }
        self.elapsed = elapsed;
        let start = self.tick;
        let due = (elapsed.as_nanos() / u128::from(NS_PER_STEP)).min(u128::from(self.end)) as u64;
        let steps = (due - self.tick).min(MAX_BATCH);
        let oldest_delay = if steps == 0 {
            Duration::ZERO
        } else {
            elapsed - deadline(self.tick + 1)
        };
        for _ in 0..steps {
            let next = self.tick + 1;
            self.failed = true;
            let action = step(next, deadline(next))?;
            self.tick = next;
            self.failed = false;
            if action.is_break() {
                self.end = next;
                break;
            }
        }
        Ok(Batch {
            steps: self.tick - start,
            pending: due.min(self.end) - self.tick,
            oldest_delay,
        })
    }
}
