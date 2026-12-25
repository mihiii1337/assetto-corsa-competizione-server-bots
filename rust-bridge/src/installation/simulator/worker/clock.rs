//! Compare wall time with the worker CPU counter. The counter can be
//! too coarse for a single short call. Keep the interval totals too.
use serde::Serialize;
use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::time::{Duration, Instant};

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

#[derive(Clone, Copy)]
pub(super) struct Stamp {
    pub(super) wall: Instant,
    pub(super) cpu: Option<u64>,
}

impl Stamp {
    pub(super) fn now() -> Self {
        Self {
            wall: Instant::now(),
            cpu: cpu(),
        }
    }
}

#[derive(Default, Serialize)]
#[serde(rename_all = "camelCase")]
struct Part {
    calls: u64,
    elapsed_ms: f64,
    worker_cpu_ms: Option<f64>,
    longest: Option<Call>,
}

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct Call {
    tick: u64,
    elapsed_ms: f64,
    worker_cpu_ms: Option<f64>,
}

fn accumulate(total: &mut Option<f64>, sample: Option<f64>) {
    *total = total.zip(sample).map(|(a, b)| a + b);
}

#[derive(Default)]
pub(super) struct Interval {
    start: Option<u64>,
    totals: BTreeMap<&'static str, f64>,
    stage_cpu: BTreeMap<&'static str, Option<f64>>,
    network: BTreeMap<&'static str, Part>,
}

impl Interval {
    pub(super) fn reset(&mut self, start: Option<u64>) {
        self.start = start;
        self.totals.clear();
        self.stage_cpu.clear();
        self.network.clear();
    }

    pub(super) fn add(&mut self, stage: &'static str, ms: f64, cpu: Option<f64>) {
        *self.totals.entry(stage).or_default() += ms;
        accumulate(self.stage_cpu.entry(stage).or_insert(Some(0.)), cpu);
    }

    // Use the same boundary for adjacent operations. Do not add the
    // nested times to the main stage totals or write per-car records.
    pub(super) fn part(&mut self, name: &'static str, tick: u64, start: Stamp, end: Stamp) {
        let elapsed_ms = (end.wall - start.wall).as_secs_f64() * 1000.;
        let worker_cpu_ms = cpu_ms(start.cpu, end.cpu);
        let p = self.network.entry(name).or_insert_with(|| Part {
            worker_cpu_ms: Some(0.),
            ..Part::default()
        });
        p.calls += 1;
        p.elapsed_ms += elapsed_ms;
        accumulate(&mut p.worker_cpu_ms, worker_cpu_ms);
        if p.longest
            .as_ref()
            .is_none_or(|previous| previous.elapsed_ms < elapsed_ms)
        {
            p.longest = Some(Call {
                tick,
                elapsed_ms,
                worker_cpu_ms,
            });
        }
    }

    pub(super) fn finish(
        &mut self,
        elapsed: Duration,
        steps: u64,
        lag_ms: f64,
        end: Option<u64>,
    ) -> Value {
        let sample = json!({
            "intervalMs": elapsed.as_secs_f64() * 1000.,
            "workerCpuMs": cpu_ms(self.start, end),
            "steps": steps,
            "lagMs": lag_ms.max(0.),
            "stageElapsedMs": self.totals,
            "stageWorkerCpuMs": self.stage_cpu,
            "networkParts": self.network,
        });
        self.reset(end);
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
    fn pair_the_longest_call_with_its_own_cpu_counter_at_a_stop() {
        let t = Instant::now();
        let at = |ms, ticks| Stamp {
            wall: t + Duration::from_millis(ms),
            cpu: Some(ticks),
        };
        let mut interval = Interval::default();
        interval.reset(Some(0));
        interval.part("peerPoll", 40, at(0, 0), at(20, 200_000));
        interval.part("peerPoll", 44, at(20, 200_000), at(2478, 200_000));
        interval.part(
            "sessionTransition",
            44,
            at(2478, 200_000),
            at(2480, 220_000),
        );
        interval.add("networkAndGrid", 2480., Some(22.));
        let stop = interval.finish(Duration::from_millis(2480), 4, 2470., Some(220_000));
        assert_eq!(
            stop["networkParts"]["peerPoll"],
            json!({
                "calls":2,"elapsedMs":2478.,"workerCpuMs":20.,
                "longest":{"tick":44,"elapsedMs":2458.,"workerCpuMs":0.}
            })
        );
        assert_eq!(stop["networkParts"]["sessionTransition"]["workerCpuMs"], 2.);
        assert_eq!(stop["stageElapsedMs"], json!({"networkAndGrid":2480.}));
        assert_eq!(stop["stageWorkerCpuMs"], json!({"networkAndGrid":22.}));
        assert_eq!(stop["workerCpuMs"], 22.);
        assert_eq!(
            interval.finish(Duration::ZERO, 0, 0., None)["networkParts"],
            json!({})
        );
    }

    #[test]
    fn a_missing_counter_invalidates_only_the_affected_totals() {
        let mut interval = Interval::default();
        let stamp = Stamp {
            wall: Instant::now(),
            cpu: None,
        };
        interval.part(
            "externalCars",
            1,
            stamp,
            Stamp {
                wall: stamp.wall + Duration::from_millis(2),
                cpu: Some(10_000),
            },
        );
        let valid = Stamp {
            cpu: Some(20_000),
            ..stamp
        };
        interval.part("externalCars", 2, valid, valid);
        interval.add("networkAndGrid", 2., None);
        interval.add("networkAndGrid", 1., Some(1.));
        interval.add("control", 1., Some(0.));
        let last = interval.finish(Duration::from_millis(4), 0, 0., None);
        assert_eq!(
            last["stageWorkerCpuMs"],
            json!({"networkAndGrid":null,"control":0.})
        );
        assert_eq!(
            last["networkParts"]["externalCars"],
            json!({
                "calls":2,"elapsedMs":2.,"workerCpuMs":null,
                "longest":{"tick":1,"elapsedMs":2.,"workerCpuMs":null}
            })
        );
        interval.part("externalCars", 3, valid, valid);
        interval.reset(None);
        assert_eq!(
            interval.finish(Duration::ZERO, 0, 0., None)["networkParts"],
            json!({})
        );
    }

    #[test]
    fn reset_stage_totals_at_the_boundary_and_on_an_empty_grid() {
        let mut interval = Interval::default();
        interval.add("physics", 2., Some(1.));
        interval.add("physics", 4., Some(2.));
        interval.add("idle", 1., Some(0.));
        let sample = interval.finish(Duration::from_millis(8), 2, -1., Some(40_000));
        assert_eq!(sample["intervalMs"], 8.);
        assert_eq!(sample["workerCpuMs"], Value::Null);
        assert_eq!(sample["steps"], 2);
        assert_eq!(sample["lagMs"], 0.);
        assert_eq!(sample["stageElapsedMs"], json!({"physics": 6., "idle": 1.}));
        assert_eq!(
            sample["stageWorkerCpuMs"],
            json!({"physics": 3., "idle": 0.})
        );
        let next = interval.finish(Duration::from_millis(1), 0, 2001., Some(40_000));
        assert_eq!(next["workerCpuMs"], 0.);
        assert_eq!(next["stageWorkerCpuMs"], json!({}));
        assert_eq!(next["lagMs"], 2001.);
        assert_eq!(next["stageElapsedMs"], json!({}));
        interval.add("physics", 42., None);
        interval.reset(None);
        assert_eq!(
            interval.finish(Duration::ZERO, 0, 0., None)["stageElapsedMs"],
            json!({})
        );
    }
}
