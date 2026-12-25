//! Keep the first observation for the final lap verdict.
use crate::clock::{Clock, Crossing, LapIssue, LimitInterval, LimitSample, MissingSurface};
use crate::course::Course;

#[derive(Clone, Copy)]
pub(super) enum Detail {
    Limit(&'static str, Option<LimitSample>),
    Missing(MissingSurface),
    LowLoad(LimitSample),
}

impl Detail {
    pub(super) fn read(course: &Course) -> Option<Self> {
        if let Some(check) = course.limit_reason() {
            return Some(Self::Limit(check, course.limit_sample()));
        }
        course
            .missing_surface()
            .map(Self::Missing)
            .or_else(|| course.low_load().map(Self::LowLoad))
    }
}

#[derive(Clone, Copy)]
struct Reading {
    tick: u64,
    detail: Detail,
    interval: Option<LimitInterval>,
}

impl Reading {
    fn new(tick: u64, detail: Detail) -> Self {
        let interval = match detail {
            Detail::Limit(_, Some(s)) | Detail::LowLoad(s) => Some(LimitInterval {
                samples: 1,
                min_margin_m: s.left_margin_m.min(s.right_margin_m),
                min_loaded_tyres: s.loaded_tyres,
                min_road_tyres: s.road_tyres,
                all_off_road_samples: u32::from(s.loaded_tyres == 4 && s.road_tyres == 0),
            }),
            _ => None,
        };
        Self {
            tick,
            detail,
            interval,
        }
    }

    fn extend(&mut self, next: &Self) {
        // Only count complete readings. The tyre that has no surface data can change.
        // Keep the first tyre states. Do not count unknown surfaces as off the road.
        if let (Detail::Missing(first), Detail::Missing(_)) = (&mut self.detail, next.detail) {
            if next.tick.checked_sub(self.tick) == Some(u64::from(first.consecutive_samples) * 4) {
                first.consecutive_samples = first.consecutive_samples.saturating_add(1);
            }
            return;
        }
        let (Some(span), Some(sample)) = (&mut self.interval, next.interval) else {
            return;
        };
        // The race clock samples every fourth physics step. A gap, another
        // check or an incomplete reading ends the interval permanently.
        if next.tick.checked_sub(self.tick) != Some(u64::from(span.samples) * 4) {
            return;
        }
        match (self.detail, next.detail) {
            (Detail::Limit(a, _), Detail::Limit(b, _)) if a == b => {}
            (Detail::LowLoad(_), Detail::LowLoad(_)) => {}
            _ => return,
        }
        span.samples += 1;
        span.min_margin_m = span.min_margin_m.min(sample.min_margin_m);
        span.min_loaded_tyres = span.min_loaded_tyres.min(sample.min_loaded_tyres);
        span.min_road_tyres = span.min_road_tyres.min(sample.min_road_tyres);
        span.all_off_road_samples += sample.all_off_road_samples;
    }
}

#[derive(Default)]
pub(super) struct History {
    previous: Option<Reading>,
    deferred: Option<Reading>,
    active: Option<Reading>,
    finished: Option<Reading>,
}

impl History {
    pub(super) fn record(
        &mut self,
        clock: &Clock,
        tick: u64,
        detail: Option<Detail>,
        pending_load_tick: Option<u64>,
        events: &[Crossing],
    ) {
        let current = detail.map(|d| Reading::new(tick, d));
        if let Some(next) = &current {
            for reading in [&mut self.active, &mut self.deferred, &mut self.previous]
                .into_iter()
                .flatten()
            {
                reading.extend(next);
            }
        }
        // A crossing can use the same sample for both laps. Match the clock's
        // exact tick before we replace either of the old readings.
        let readings = [self.active, self.deferred, self.previous, current];
        let find = |tick| readings.into_iter().flatten().find(|r| r.tick == tick);
        for &event in events.iter().filter(|event| event.sector == 2) {
            self.finished = clock.lap_issue(event).and_then(|issue| find(issue.tick));
        }
        self.active = clock.pending_detail_tick().and_then(find);
        // The clock can defer the first low load for several samples.
        self.deferred = pending_load_tick.and_then(find);
        self.previous = current;
    }

    pub(super) fn describe(&self, mut issue: LapIssue) -> LapIssue {
        if let Some(record) = self.finished.filter(|r| r.tick == issue.tick) {
            match (issue.reason, record.detail) {
                ("Track limits", Detail::Limit(reason, sample)) => {
                    issue.limit_check = Some(reason);
                    issue.limit_sample = sample;
                    issue.limit_interval = record.interval;
                }
                ("Missing evidence", Detail::Missing(surface)) => {
                    issue.missing_surface = Some(surface)
                }
                ("Fewer than two loaded tyres", Detail::LowLoad(sample)) => {
                    issue.low_load = Some(sample);
                    issue.limit_interval = record.interval;
                }
                _ => {}
            }
        }
        issue
    }
}

#[test]
fn match_the_first_limit_on_both_sides_of_the_finish() {
    use crate::clock::{bridge_clock_observe, Sample};
    let mut clock = Clock::new([0.3, 0.6, 1.], 1000.).unwrap();
    let mut log = History::default();
    let mut reports = Vec::new();
    for serial in 0..=3002 {
        let limit = match serial {
            1004 | 2000 | 3000 => Some("width"),
            1020 | 1999 => Some("contact"),
            _ => None,
        };
        let sample = Sample {
            time: serial as f64 * 10.,
            position: (serial % 1000) as f64 / 1000.,
            serial,
            reason: if limit.is_some() { 4 } else { 1 },
            ..Sample::default()
        };
        let mut out = [Crossing::default(); 3];
        let n = unsafe { bridge_clock_observe(&mut clock, &sample, &mut out) };
        let events = &out[..n as usize];
        let contact = limit.map(|_| LimitSample {
            left_margin_m: serial as f64 / 1000.,
            right_margin_m: 0.,
            loaded_tyres: 4,
            road_tyres: 1,
            tyre_states: [
                crate::clock::TyreState::Road,
                crate::clock::TyreState::OffRoad,
                crate::clock::TyreState::OffRoad,
                crate::clock::TyreState::OffRoad,
            ],
        });
        log.record(
            &clock,
            serial,
            limit.map(|name| Detail::Limit(name, contact)),
            None,
            events,
        );
        for &event in events {
            if let Some(issue) = clock.lap_issue(event) {
                assert_eq!(event.reason, 4);
                assert_eq!(issue.reason, "Track limits");
                let detail = log.describe(issue);
                let record = serde_json::to_value(detail).unwrap();
                assert_eq!(record["reason"], "Track limits");
                assert_eq!(record["limitCheck"], detail.limit_check.unwrap());
                assert_eq!(
                    record["limitSample"]["leftMarginM"],
                    issue.tick as f64 / 1000.
                );
                assert_eq!(record["limitSample"]["loadedTyres"], 4);
                assert_eq!(record["limitSample"]["roadTyres"], 1);
                assert_eq!(record["tick"], issue.tick);
                reports.push((issue.tick, detail.limit_check.unwrap()));
            }
        }
    }
    assert_eq!(reports, [(1004, "width"), (1999, "contact")]);
}

#[test]
fn keep_only_the_missing_surface_that_determined_the_lap_result() {
    use crate::clock::{bridge_clock_observe, Sample};
    let mut clock = Clock::new([0.3, 0.6, 1.], 1000.).unwrap();
    let mut log = History::default();
    let mut reports = Vec::new();
    for serial in 0..=6000 {
        let reason = match serial {
            1080 | 1081 | 1083 | 2050 | 3000 | 5100 | 5200 => 2,
            2090 => 4,
            _ => 1,
        };
        let data = match (reason, serial) {
            (2, 5100) => None,
            (2, _) => Some(Detail::Missing(MissingSurface {
                sample: LimitSample {
                    loaded_tyres: 4,
                    road_tyres: 3,
                    tyre_states: [
                        crate::clock::TyreState::Road,
                        crate::clock::TyreState::Road,
                        crate::clock::TyreState::Road,
                        crate::clock::TyreState::MissingSurface,
                    ],
                    left_margin_m: serial as f64 / 1000.,
                    right_margin_m: 5.,
                },
                missing_tyres: 1,
                consecutive_samples: 1,
            })),
            (4, _) => Some(Detail::Limit("width", None)),
            _ => None,
        };
        let sample = Sample {
            time: serial as f64 * 10.,
            position: (serial % 1000) as f64 / 1000.,
            serial: serial * 4,
            reason,
            ..Sample::default()
        };
        let mut out = [Crossing::default(); 3];
        let n = unsafe { bridge_clock_observe(&mut clock, &sample, &mut out) };
        let events = &out[..n as usize];
        log.record(&clock, sample.serial, data, None, events);
        for &event in events {
            if let Some(issue) = clock.lap_issue(event) {
                let detail = log.describe(issue);
                if let Some(surface) = detail.missing_surface {
                    assert_eq!(surface.sample.left_margin_m, issue.tick as f64 / 4000.);
                    assert!(detail.limit_interval.is_none());
                    let json = serde_json::to_value(detail).unwrap();
                    let count = if issue.tick == 1080 * 4 { 2 } else { 1 };
                    assert_eq!(json["missingSurface"]["consecutiveSamples"], count);
                }
                reports.push((
                    issue.tick / 4,
                    detail.missing_surface.is_some(),
                    detail.limit_check,
                ));
            }
        }
    }
    assert_eq!(
        reports,
        [
            (1080, true, None),
            (2090, false, Some("width")),
            (3000, true, None),
            (5100, false, None)
        ]
    );
}

#[test]
fn count_missing_surfaces_only_until_the_first_interruption() {
    let first = Course::test_surface(true).missing_surface().unwrap();
    let mut other = first;
    other.sample.tyre_states.swap(0, 3);
    let mut reading = Reading::new(12, Detail::Missing(first));
    reading.extend(&Reading::new(16, Detail::Missing(other)));
    for end in [
        Reading::new(20, Detail::Limit("width", None)),
        Reading::new(24, Detail::Missing(first)),
    ] {
        let mut result = reading;
        result.extend(&end);
        result.extend(&Reading::new(28, Detail::Missing(other)));
        let Detail::Missing(surface) = result.detail else {
            panic!("The first check changed");
        };
        assert_eq!(surface.consecutive_samples, 2);
        assert_eq!(surface.missing_tyres, 1);
        assert!(matches!(
            surface.sample.tyre_states[0],
            crate::clock::TyreState::MissingSurface
        ));
        assert!(result.interval.is_none());
    }
}

#[test]
fn match_deferred_contacts_across_a_reset_and_two_finishes() {
    use crate::clock::{support::Support, Sample};
    let mut clock = Clock::new([0.25, 0.5, 0.75], 80.).unwrap();
    let mut support = Support::default();
    let mut log = History::default();
    let mut finishes = Vec::new();
    for i in 0..=600 {
        // Reset the clock during the first delay. Restore contact after
        // the second delay. Keep the last interruption for two samples.
        let road = Course::test_surface(matches!(i, 170 | 330 | 490 | 491));
        let sample = Sample {
            serial: i * 4,
            time: i as f64 * 10. + if i > 170 { 700. } else { 0. },
            position: (i % 160) as f64 / 160.,
            reason: road.reason,
            ..Sample::default()
        };
        let mut out = [Crossing::default(); 3];
        let n = support.observe(&mut clock, sample, &road, || None, &mut out);
        log.record(
            &clock,
            sample.serial,
            Detail::read(&road),
            support.pending_load_tick(),
            &out[..n],
        );
        if matches!(i, 170 | 171 | 330 | 331 | 490) {
            assert!(log.active.is_none());
        }
        if i == 171 {
            assert!(support.first_reset.is_some() && clock.lap_start().is_none());
        }
        if i == 491 {
            assert_eq!(log.active.unwrap().tick, 490 * 4);
        }
        for &event in out[..n].iter().filter(|event| event.sector == 2) {
            let tick = clock.lap_issue(event).map(|issue| {
                let surface = log.describe(issue).missing_surface.unwrap();
                assert_eq!(surface.missing_tyres, 1);
                assert_eq!(surface.consecutive_samples, 2);
                issue.tick
            });
            finishes.push((i, event.reason, tick));
        }
    }
    assert_eq!(finishes, [(440, 1, None), (600, 2, Some(490 * 4))]);
}

#[test]
fn keep_the_first_low_load_only_if_it_determines_the_result() {
    use crate::clock::{support::Support, Sample};
    let mut clock = Clock::new([0.25, 0.5, 0.75], 80.).unwrap();
    let mut support = Support::default();
    let mut log = History::default();
    let mut reports = Vec::new();
    for i in 0..=600 {
        // The first interruption ends in time. The next one is too long.
        // The last one starts with no load and continues across a gate.
        let road = Course::test_loads(match i {
            170 | 330 | 359 | 479 => 1,
            171 | 331..=336 | 478 => 0,
            _ => 4,
        });
        let sample = Sample {
            serial: i * 4,
            time: i as f64 * 10.,
            position: (i % 160) as f64 / 160.,
            reason: road.reason,
            ..Sample::default()
        };
        let mut out = [Crossing::default(); 3];
        let n = support.observe(&mut clock, sample, &road, || None, &mut out);
        log.record(
            &clock,
            sample.serial,
            Detail::read(&road),
            support.pending_load_tick(),
            &out[..n],
        );
        for &event in out[..n].iter().filter(|event| event.sector == 2) {
            let result = clock.lap_issue(event).map(|issue| {
                let record = serde_json::to_value(log.describe(issue)).unwrap();
                assert_eq!(record["reason"], "Fewer than two loaded tyres");
                let span = &record["limitInterval"];
                assert_eq!(span["samples"], if issue.tick == 330 * 4 { 7 } else { 2 });
                assert_eq!(span["minLoadedTyres"], 0);
                assert_eq!(span["allOffRoadSamples"], 0);
                assert!(record.get("limitSample").is_none());
                assert!(record.get("missingSurface").is_none());
                (issue.tick, record["lowLoad"]["tyreStates"].clone())
            });
            reports.push(result);
        }
    }
    assert_eq!(
        reports,
        [
            None,
            Some((
                330 * 4,
                serde_json::json!(["road", "noLoad", "noLoad", "noLoad"])
            )),
            Some((
                478 * 4,
                serde_json::json!(["noLoad", "noLoad", "noLoad", "noLoad"])
            )),
        ]
    );
}

#[test]
fn end_the_interval_at_a_change_of_check_or_a_gap() {
    use crate::clock::TyreState::{OffRoad, Road};
    let sample = LimitSample {
        left_margin_m: -0.05,
        right_margin_m: 6.,
        loaded_tyres: 4,
        road_tyres: 4,
        tyre_states: [Road; 4],
    };
    let width = Detail::Limit("width", Some(sample));
    let mut log = Reading::new(100, width);
    let next = LimitSample {
        left_margin_m: -0.25,
        road_tyres: 0,
        tyre_states: [OffRoad; 4],
        ..sample
    };
    log.extend(&Reading::new(104, Detail::Limit("width", Some(next))));
    let span = log.interval.unwrap();
    assert_eq!(span.samples, 2);
    assert_eq!(span.min_margin_m, -0.25);
    assert_eq!(span.min_road_tyres, 0);
    assert_eq!(span.all_off_road_samples, 1);
    for end in [
        Reading::new(108, Detail::Limit("width", None)),
        Reading::new(108, Detail::Limit("road", Some(next))),
        Reading::new(112, width),
    ] {
        let mut copy = log;
        copy.extend(&end);
        copy.extend(&Reading::new(116, width));
        assert_eq!(copy.interval.unwrap().samples, 2);
    }
}

#[test]
fn keep_the_first_interval_when_the_car_goes_wide_again() {
    use crate::clock::{bridge_clock_observe, Sample, TyreState::Road};
    let mut clock = Clock::new([0.25, 0.5, 0.75], 80.).unwrap();
    let mut log = History::default();
    let mut reports = Vec::new();
    for i in 0..=440 {
        let outside = matches!(i, 178..=193 | 201..=230 | 280..=282);
        let sample = Sample {
            serial: i * 4,
            time: i as f64 * 10.,
            position: (i % 160) as f64 / 160.,
            reason: if outside { 4 } else { 1 },
            ..Sample::default()
        };
        let detail = outside.then_some(Detail::Limit(
            "width",
            Some(LimitSample {
                left_margin_m: -0.01,
                right_margin_m: 6.,
                loaded_tyres: 4,
                road_tyres: 4,
                tyre_states: [Road; 4],
            }),
        ));
        let mut out = [Crossing::default(); 3];
        let n = unsafe { bridge_clock_observe(&mut clock, &sample, &mut out) };
        log.record(&clock, sample.serial, detail, None, &out[..n as usize]);
        for &event in &out[..n as usize] {
            if let Some(issue) = clock.lap_issue(event) {
                reports.push((
                    issue.tick,
                    log.describe(issue).limit_interval.unwrap().samples,
                ));
            }
        }
    }
    assert_eq!(reports, [(178 * 4, 16), (280 * 4, 3)]);
}

#[test]
fn omit_the_detail_when_the_step_or_reason_does_not_match() {
    let log = History {
        finished: Some(Reading::new(
            400,
            Detail::Limit(
                "width",
                Some(LimitSample {
                    left_margin_m: 1.,
                    right_margin_m: -0.5,
                    loaded_tyres: 4,
                    road_tyres: 4,
                    tyre_states: [crate::clock::TyreState::Road; 4],
                }),
            ),
        )),
        ..History::default()
    };
    for (reason, tick) in [("Track limits", 401), ("Pit surface", 400)] {
        let issue = LapIssue {
            tick,
            reason,
            limit_check: None,
            limit_sample: None,
            missing_surface: None,
            low_load: None,
            limit_interval: None,
            track_fraction: 0.25,
            gap_ms: None,
        };
        let record = serde_json::to_value(log.describe(issue)).unwrap();
        assert_eq!(record["reason"], reason);
        assert!(record.get("limitCheck").is_none());
        assert!(record.get("limitSample").is_none());
        assert!(record.get("limitInterval").is_none());
    }
}
