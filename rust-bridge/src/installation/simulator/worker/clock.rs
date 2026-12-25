//! Measure the worker thread across a whole interval. OS accounting is
//! too coarse to assign CPU time to an individual 2.5 ms step.
use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::time::Duration;

#[cfg(windows)]
pub(super) fn cpu() -> Option<u64> {
    use windows_sys::Win32::{
        Foundation::FILETIME,
        System::Threading::{GetCurrentThread, GetThreadTimes},
    };
    let zero = FILETIME {
        dwLowDateTime: 0,
        dwHighDateTime: 0,
    };
    let [mut creation, mut exit, mut kernel, mut user] = [zero; 4];
    // SAFETY: Use the current thread and four distinct writable times.
    let ok = unsafe {
        GetThreadTimes(
            GetCurrentThread(),
            &mut creation,
            &mut exit,
            &mut kernel,
            &mut user,
        )
    };
    let ticks = |v: FILETIME| (u64::from(v.dwHighDateTime) << 32) | u64::from(v.dwLowDateTime);
    (ok != 0).then(|| ticks(kernel) + ticks(user))
}

#[cfg(not(windows))]
pub(super) fn cpu() -> Option<u64> {
    None
}

pub(super) fn cpu_ms(start: Option<u64>, end: Option<u64>) -> Option<f64> {
    Some(end?.checked_sub(start?)? as f64 / 10_000.)
}

#[derive(Default)]
pub(super) struct Interval {
    start: Option<u64>,
    totals: BTreeMap<&'static str, f64>,
}

impl Interval {
    pub(super) fn reset(&mut self) {
        self.start = cpu();
        self.totals.clear();
    }

    pub(super) fn add(&mut self, stage: &'static str, ms: f64) {
        *self.totals.entry(stage).or_default() += ms;
    }

    pub(super) fn finish(&mut self, elapsed: Duration, steps: u64, lag_ms: f64) -> Value {
        let end = cpu();
        let sample = json!({
            "intervalMs": elapsed.as_secs_f64() * 1000.,
            "workerCpuMs": cpu_ms(self.start, end),
            "steps": steps,
            "lagMs": lag_ms.max(0.),
            "stageElapsedMs": self.totals,
        });
        self.start = end;
        self.totals.clear();
        sample
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn distinguish_missing_time_from_zero_cpu_time() {
        assert_eq!(cpu_ms(Some(90_000), Some(190_000)), Some(10.));
        assert_eq!(cpu_ms(Some(5), Some(5)), Some(0.));
        assert_eq!(cpu_ms(Some(5), Some(4)), None);
        assert_eq!(cpu_ms(None, Some(4)), None);
        assert_eq!(cpu_ms(Some(5), None), None);
    }

    #[test]
    fn reset_stage_totals_at_the_boundary_and_on_an_empty_grid() {
        let mut interval = Interval::default();
        interval.add("physics", 2.);
        interval.add("physics", 4.);
        interval.add("idle", 1.);
        let sample = interval.finish(Duration::from_millis(8), 2, -1.);
        assert_eq!(sample["intervalMs"], 8.);
        assert_eq!(sample["workerCpuMs"], Value::Null);
        assert_eq!(sample["steps"], 2);
        assert_eq!(sample["lagMs"], 0.);
        assert_eq!(sample["stageElapsedMs"], json!({"physics": 6., "idle": 1.}));
        let next = interval.finish(Duration::from_millis(1), 0, 2001.);
        assert_eq!(next["lagMs"], 2001.);
        assert_eq!(next["stageElapsedMs"], json!({}));
        interval.add("physics", 42.);
        interval.reset();
        assert_eq!(
            interval.finish(Duration::ZERO, 0, 0.)["stageElapsedMs"],
            json!({})
        );
    }
}
