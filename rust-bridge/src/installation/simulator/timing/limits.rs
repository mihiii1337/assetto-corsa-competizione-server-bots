//! Keep the first observation for the final lap verdict.
use crate::clock::{Clock, Crossing, LapIssue, LimitSample, MissingSurface};
use crate::course::Course;

#[derive(Clone, Copy)]
pub(super) enum Detail {
    Limit(&'static str, Option<LimitSample>),
    Missing(MissingSurface),
}

impl Detail {
    pub(super) fn read(course: &Course) -> Option<Self> {
        if let Some(check) = course.limit_reason() {
            return Some(Self::Limit(check, course.limit_sample()));
        }
        course.missing_surface().map(Self::Missing)
    }
}

type Reading = (u64, Detail);

#[derive(Default)]
pub(super) struct History {
    previous: Option<Reading>,
    active: Option<Reading>,
    finished: Option<Reading>,
}

impl History {
    pub(super) fn record(
        &mut self,
        clock: &Clock,
        tick: u64,
        detail: Option<Detail>,
        events: &[Crossing],
    ) {
        let current = detail.map(|d| (tick, d));
        // A crossing can use the same sample for both laps. Match the clock's
        // exact tick before we replace either of the old readings.
        let readings = [self.active, self.previous, current];
        let find = |tick| readings.into_iter().flatten().find(|r| r.0 == tick);
        for &event in events.iter().filter(|event| event.sector == 2) {
            self.finished = clock.lap_issue(event).and_then(|issue| find(issue.tick));
        }
        self.active = clock.pending_detail_tick().and_then(find);
        self.previous = current;
    }

    pub(super) fn describe(&self, mut issue: LapIssue) -> LapIssue {
        if let Some((_, detail)) = self.finished.filter(|(tick, _)| *tick == issue.tick) {
            match (issue.reason, detail) {
                ("Track limits", Detail::Limit(reason, sample)) => {
                    issue.limit_check = Some(reason);
                    issue.limit_sample = sample;
                }
                ("Missing evidence", Detail::Missing(surface)) => {
                    issue.missing_surface = Some(surface)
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
        });
        log.record(
            &clock,
            serial,
            limit.map(|name| Detail::Limit(name, contact)),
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
            1080 | 1081 | 2050 | 3000 | 5100 | 5200 => 2,
            2090 => 4,
            _ => 1,
        };
        let data = match (reason, serial) {
            (2, 5100) => None,
            (2, _) => Some(Detail::Missing(MissingSurface {
                sample: LimitSample {
                    loaded_tyres: 4,
                    road_tyres: 3,
                    left_margin_m: serial as f64 / 1000.,
                    right_margin_m: 5.,
                },
                missing_tyres: 1,
            })),
            (4, _) => Some(Detail::Limit("width", None)),
            _ => None,
        };
        let sample = Sample {
            time: serial as f64 * 10.,
            position: (serial % 1000) as f64 / 1000.,
            serial,
            reason,
            ..Sample::default()
        };
        let mut out = [Crossing::default(); 3];
        let n = unsafe { bridge_clock_observe(&mut clock, &sample, &mut out) };
        let events = &out[..n as usize];
        log.record(&clock, serial, data, events);
        for &event in events {
            if let Some(issue) = clock.lap_issue(event) {
                let detail = log.describe(issue);
                if let Some(surface) = detail.missing_surface {
                    assert_eq!(surface.sample.left_margin_m, issue.tick as f64 / 1000.);
                }
                reports.push((
                    issue.tick,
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
        log.record(&clock, sample.serial, Detail::read(&road), &out[..n]);
        if matches!(i, 170 | 171 | 330 | 331 | 490) {
            assert!(log.active.is_none());
        }
        if i == 171 {
            assert!(support.first_reset.is_some() && clock.lap_start().is_none());
        }
        if i == 491 {
            assert_eq!(log.active.unwrap().0, 490 * 4);
        }
        for &event in out[..n].iter().filter(|event| event.sector == 2) {
            let tick = clock.lap_issue(event).map(|issue| {
                assert_eq!(
                    log.describe(issue).missing_surface.unwrap().missing_tyres,
                    1
                );
                issue.tick
            });
            finishes.push((i, event.reason, tick));
        }
    }
    assert_eq!(finishes, [(440, 1, None), (600, 2, Some(490 * 4))]);
}

#[test]
fn omit_the_detail_when_the_step_or_reason_does_not_match() {
    let log = History {
        finished: Some((
            400,
            Detail::Limit(
                "width",
                Some(LimitSample {
                    left_margin_m: 1.,
                    right_margin_m: -0.5,
                    loaded_tyres: 4,
                    road_tyres: 4,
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
            track_fraction: 0.25,
            gap_ms: None,
        };
        let record = serde_json::to_value(log.describe(issue)).unwrap();
        assert_eq!(record["reason"], reason);
        assert!(record.get("limitCheck").is_none());
        assert!(record.get("limitSample").is_none());
    }
}
