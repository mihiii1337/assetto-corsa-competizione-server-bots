//! Select a schedule for the shared controls. Keep the timing records
//! and the schedule on each connection unchanged.
use crate::schedule::{relative, Schedule, Session};

// Record the schedule at the last control update. The clock can pass a
// boundary while the worker is busy. Do not infer a new phase at the stop.
#[derive(serde::Serialize)]
#[serde(rename_all = "camelCase")]
pub(super) struct ControlSample {
    tick: u64,
    clock_ms: f64,
    session_index: u8,
    session_kind: u8,
    phase: Option<u32>,
    green_ms: Option<f64>,
}

impl ControlSample {
    pub(super) fn new(schedule: &Schedule, tick: u64, clock_ms: f64) -> Self {
        let race = schedule.kind == 10;
        Self {
            tick,
            clock_ms,
            session_index: schedule.index,
            session_kind: schedule.kind,
            phase: race.then(|| schedule.phase(clock_ms)),
            green_ms: (race && schedule.present & 8 != 0).then_some(schedule.bounds[3]),
        }
    }
}

pub(super) fn control_schedule<'a>(
    sessions: impl Iterator<Item = &'a Session> + Clone,
    now: f64,
    green_seen: bool,
) -> Option<Schedule> {
    let current = sessions
        .clone()
        .filter(|s| s.initialized != 0 && s.schedule.present != 0)
        .max_by_key(|s| (s.epoch, s.schedule.kind == 10))?;
    let selected = current.schedule;
    // Only delay the transition from the closing formation to racing.
    // A large correction from another connection must not send a
    // running group back into formation later in the race.
    if green_seen
        || current.valid == 0
        || selected.phase(now) != 4
        || relative(now, selected.bounds[3]) >= 1000.
    {
        return Some(selected);
    }
    let mut result = selected;
    for other in sessions {
        let s = &other.schedule;
        if other.initialized == 0
            || other.valid == 0
            || other.epoch != current.epoch
            || s.kind != selected.kind
            || s.index != selected.index
            || s.phase(now) != 3
        {
            continue;
        }
        // Compare times on the wrapping server clock. Use only a later
        // signal in the same one-second release window.
        if relative(s.bounds[3], selected.bounds[3]) <= 1000.
            && relative(s.bounds[3], result.bounds[3]) > 0.
        {
            result = *s;
        }
    }
    Some(result)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn race(green: f64) -> Session {
        let mut s = Session::default();
        s.update(Schedule {
            index: 2,
            kind: 10,
            present: 0x3f,
            bounds: [
                green - 76000.,
                green - 66000.,
                green - 66000.,
                green,
                green + 240000.,
                green + 240000.,
                0.,
            ],
        });
        s
    }

    #[test]
    fn record_the_control_decision_before_the_signal_changes() {
        let field = [race(994119.), race(995069.)];
        let selected = control_schedule(field.iter(), 994500., false).unwrap();
        let sample = ControlSample::new(&selected, 120, 994500.);
        assert_eq!(
            serde_json::to_value(sample).unwrap(),
            serde_json::json!({
                "tick":120, "clockMs":994500., "sessionIndex":2, "sessionKind":10,
                "phase":3, "greenMs":995069.
            })
        );
        assert_eq!(ControlSample::new(&selected, 121, 995069.).phase, Some(4));
        let mut a = race(994119.);
        a.schedule.present = 7;
        assert!(ControlSample::new(&a.schedule, 120, 994500.)
            .green_ms
            .is_none());
        for kind in [0, 4, 255] {
            a.schedule.kind = kind;
            a.schedule.present = 63;
            let sample = ControlSample::new(&a.schedule, 120, 994500.);
            assert!(sample.phase.is_none() && sample.green_ms.is_none());
        }
    }

    #[test]
    fn wait_for_the_later_signal_in_both_orders() {
        for reversed in [false, true] {
            let mut field: Vec<_> = (0..23).map(|_| race(994119.)).collect();
            let mut modes = vec![];
            for (now, count) in [
                (993235., 2),
                (994105., 15),
                (994505., 17),
                (994910., 21),
                (995128., 21),
            ] {
                for (i, s) in field.iter_mut().enumerate() {
                    *s = if (if reversed { 22 - i } else { i }) < count {
                        race(995069.)
                    } else {
                        race(994119.)
                    };
                }
                modes.push(
                    control_schedule(field.iter(), now, false)
                        .unwrap()
                        .phase(now),
                );
            }
            assert_eq!(modes, [3, 3, 3, 3, 4]);
        }
    }

    #[test]
    fn ignore_an_unrelated_or_incomplete_correction() {
        let mut old = race(950.);
        old.epoch = 0;
        let mut different = race(950.);
        different.schedule.index = 3;
        let mut incomplete = race(950.);
        incomplete.schedule.present = 7;
        incomplete.valid = 0;
        let mut finished = race(950.);
        finished.finished = 1;
        finished.valid = 0;
        for peer in [old, different, incomplete, finished, race(1101.)] {
            let group = [peer, race(100.)];
            assert_eq!(
                control_schedule(group.iter(), 500., false)
                    .unwrap()
                    .phase(500.),
                4
            );
        }
    }

    #[test]
    fn keep_the_original_schedule_after_the_first_release() {
        let group = [race(950.), race(100.)];
        let now = 500.;
        assert_eq!(
            control_schedule(group.iter(), now, false)
                .unwrap()
                .phase(now),
            3
        );
        assert_eq!(
            control_schedule(group.iter(), now, true)
                .unwrap()
                .phase(now),
            4
        );
    }

    #[test]
    fn compare_release_times_across_clock_rollover() {
        let group = [race(150.), race(4294967096.)];
        for (now, expected) in [(4294967196., 3), (0., 3), (150., 4)] {
            assert_eq!(
                control_schedule(group.iter(), now, false)
                    .unwrap()
                    .phase(now),
                expected
            );
        }
    }
}
