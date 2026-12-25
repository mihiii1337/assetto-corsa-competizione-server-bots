//! Timing all completed laps, with a separate track-limit verdict.
use super::INVALID;

#[cfg(feature = "game")]
pub(crate) mod opening;
#[cfg(feature = "game")]
pub(crate) mod support;

const ELIGIBLE: u32 = 1;
const MISSING: u32 = 2;
const OUTSIDE: u32 = 4;
const PIT: u32 = 5;
const GAP: u32 = 6;

fn invalid(reason: u32) -> bool {
    matches!(reason, OUTSIDE | PIT)
}

#[cfg(feature = "game")]
#[derive(Clone, Copy, Debug, serde::Serialize)]
#[serde(rename_all = "camelCase")]
pub(crate) enum TyreState {
    NoLoad,
    Road,
    OffRoad,
    MissingSurface,
}

/// Distances from the car centre to the two measured limits at one tick.
/// A negative distance indicates an excess. Only loaded tyres count.
#[derive(Clone, Copy, Debug, serde::Serialize)]
#[serde(rename_all = "camelCase")]
pub(crate) struct LimitSample {
    pub(crate) left_margin_m: f64,
    pub(crate) right_margin_m: f64,
    pub(crate) loaded_tyres: u8,
    pub(crate) road_tyres: u8,
    /// Front left, front right, rear left, rear right.
    #[cfg(feature = "game")]
    pub(crate) tyre_states: [TyreState; 4],
}

/// The read was complete, but at least one loaded tyre had no surface.
#[derive(Clone, Copy, Debug, serde::Serialize)]
#[serde(rename_all = "camelCase")]
pub(crate) struct MissingSurface {
    #[serde(flatten)]
    pub(crate) sample: LimitSample,
    pub(crate) missing_tyres: u8,
    /// The first sample and the consecutive samples with missing surface data.
    pub(crate) consecutive_samples: u32,
}

/// Consecutive timing samples with the same failed check, from the first issue.
#[derive(Clone, Copy, Debug, serde::Serialize)]
#[serde(rename_all = "camelCase")]
pub(crate) struct LimitInterval {
    pub(crate) samples: u32,
    pub(crate) min_margin_m: f64,
    pub(crate) min_loaded_tyres: u8,
    pub(crate) min_road_tyres: u8,
    pub(crate) all_off_road_samples: u32,
}

/// First observation that determined the final lap result. No game identifiers.
#[derive(Clone, Copy, Debug, serde::Serialize)]
#[serde(rename_all = "camelCase")]
pub(crate) struct LapIssue {
    pub(crate) reason: &'static str,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(crate) limit_check: Option<&'static str>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(crate) limit_sample: Option<LimitSample>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(crate) missing_surface: Option<MissingSurface>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(crate) low_load: Option<LimitSample>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(crate) limit_interval: Option<LimitInterval>,
    pub(crate) tick: u64,
    pub(crate) track_fraction: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(crate) gap_ms: Option<f64>,
}

#[repr(C)]
#[derive(Default, Copy, Clone)]
pub struct Sample {
    pub time: f64,
    pub position: f64,
    pub serial: u64,
    pub reason: u32,
    pub gap_ms: f64,
}

#[repr(C)]
#[derive(Default, Copy, Clone)]
pub struct Crossing {
    pub sector: u32, // 0 and 1 are splits; 2 finishes a full lap
    pub reason: u32,
    pub stamp: i64,
    pub splits: [i64; 3],
}

#[repr(C)]
#[derive(Default)]
pub struct Clock {
    gates: [f64; 3],
    length: f64,
    previous: Sample,
    has_previous: u32,
    reason: u32,
    count: u32,
    stamps: [i64; 3],
    completed: u64,
    last: Crossing,
    first_issue: Sample,
    first_invalid: Sample,
    last_issue: Sample,
    last_invalid: Sample,
}

impl Clock {
    #[cfg(feature = "game")]
    pub(crate) fn pending_detail_tick(&self) -> Option<u64> {
        if self.count == 0 {
            return None;
        }
        match self.first_invalid.reason {
            OUTSIDE => Some(self.first_invalid.serial),
            0 if matches!(self.first_issue.reason, MISSING | 3) => Some(self.first_issue.serial),
            _ => None,
        }
    }

    pub(crate) fn lap_start(&self) -> Option<i64> {
        (self.count != 0).then_some(self.stamps[0])
    }

    pub(crate) fn eligible_at(&self, serial: u64) -> bool {
        self.has_previous != 0 && self.previous.serial == serial && self.previous.reason == ELIGIBLE
    }

    pub(crate) fn lap_issue(&self, finish: Crossing) -> Option<LapIssue> {
        if finish.sector != 2
            || self.completed == 0
            || finish.stamp != self.last.stamp
            || finish.reason != self.last.reason
            || finish.splits != self.last.splits
        {
            return None;
        }
        // An outside or pit sample supersedes an earlier uncertain observation.
        let first = if invalid(finish.reason) {
            self.last_invalid
        } else {
            self.last_issue
        };
        if first.reason != finish.reason {
            return None;
        }
        let reason = match first.reason {
            MISSING => "Missing evidence",
            3 => "Fewer than two loaded tyres",
            OUTSIDE => "Track limits",
            PIT => "Pit surface",
            GAP => "Timing gap",
            #[cfg(feature = "game")]
            opening::PARTIAL => "Partial opening lap",
            _ => return None,
        };
        Some(LapIssue {
            reason,
            limit_check: None,
            limit_sample: None,
            missing_surface: None,
            low_load: None,
            limit_interval: None,
            tick: first.serial,
            track_fraction: first.position,
            gap_ms: (first.reason == GAP).then_some(first.gap_ms),
        })
    }

    pub(crate) fn new(gates: [f64; 3], length: f64) -> Option<Self> {
        (length.is_finite()
            && length > 0.
            && 0. < gates[0]
            && gates[0] < gates[1]
            && gates[1] < gates[2]
            && gates[2] <= 1.)
            .then(|| Self {
                gates,
                length,
                reason: MISSING,
                ..Self::default()
            })
    }
    fn include(&mut self, s: Sample) {
        if s.reason != ELIGIBLE && self.first_issue.reason == 0 {
            self.first_issue = s;
        }
        if invalid(s.reason) && self.first_invalid.reason == 0 {
            self.first_invalid = s;
        }
        if self.reason == ELIGIBLE || (invalid(s.reason) && !invalid(self.reason)) {
            self.reason = s.reason;
        }
    }
    fn observe(&mut self, s: Sample, events: &mut [Crossing; 3]) -> usize {
        self.observe_inner(s, events, false, false, |_, _, _| {})
    }
    fn observe_inner(
        &mut self,
        s: Sample,
        events: &mut [Crossing; 3],
        defer: bool,
        measured_reverse: bool,
        mut report: impl FnMut(&Self, Sample, &'static str),
    ) -> usize {
        let prev = self.previous;
        let had_previous = self.has_previous != 0;
        self.previous = s;
        let mut reset = |clock: &mut Self, cause| {
            if clock.count != 0 {
                report(clock, prev, cause);
            }
            clock.count = 0;
        };
        if !s.time.is_finite() || !(0.0..=1.0).contains(&s.position) {
            self.has_previous = 0;
            reset(self, "Invalid sample");
            return 0;
        }
        self.has_previous = 1;
        if !had_previous {
            return 0;
        }
        let elapsed = s.time - prev.time;
        let mut advance = s.position - prev.position;
        let wrapped = advance < -0.5;
        if wrapped {
            advance += 1.;
        }
        let allowance = if s.position == 1. || prev.position == 0. {
            3.1
        } else {
            1.
        };
        let interruption = if elapsed <= 0. || elapsed > 600. {
            Some("Time interval")
        } else if advance.abs() * self.length > allowance + 130. * elapsed / 1000.
            && !(advance < 0. && measured_reverse)
        {
            Some("Position change")
        } else if advance < 0.
            && self
                .gates
                .iter()
                .any(|&g| s.position < g && g <= prev.position)
        {
            Some("Backward crossing")
        } else {
            None
        };
        if let Some(cause) = interruption {
            reset(self, cause);
            return 0;
        }
        let gap = Sample {
            reason: GAP,
            gap_ms: elapsed,
            ..s
        };
        if !defer {
            self.include(s);
        }
        if elapsed > 20. {
            self.include(gap);
        }
        if advance <= 0. && !wrapped {
            return 0;
        }
        let mut emitted = 0;
        // A lap can finish before the position returns to zero. In a step
        // across zero, process the high positions first, then the low ones.
        let first = if wrapped {
            self.gates
                .partition_point(|&g| g < 1. && g <= prev.position)
        } else {
            0
        };
        for index in (first..3).chain(0..first) {
            let gate = self.gates[index];
            let fraction = if gate == 1. {
                // Keep the original convention for a sample exactly at 1.
                if !wrapped {
                    continue;
                }
                if advance == 0. {
                    0.5
                } else {
                    (1. - prev.position) / advance
                }
            } else if prev.position < gate && (wrapped || gate <= s.position) {
                (gate - prev.position) / advance
            } else if wrapped && gate <= s.position {
                (1. - prev.position + gate) / advance
            } else {
                continue;
            };
            let at = (prev.time + elapsed * fraction).round_ties_even() as i64;
            if self.count == index as u32 + 1 {
                let mut event = Crossing {
                    sector: index as u32,
                    reason: self.reason,
                    stamp: at,
                    ..Crossing::default()
                };
                for j in 0..index {
                    event.splits[j] = self.stamps[j + 1] - self.stamps[j];
                }
                event.splits[index] = at - self.stamps[index];
                events[emitted] = event;
                emitted += 1;
                if index == 2 {
                    self.completed += 1;
                    self.last = event;
                    self.last_issue = self.first_issue;
                    self.last_invalid = self.first_invalid;
                } else {
                    self.stamps[index + 1] = at;
                    self.count += 1;
                }
            } else {
                reset(self, "Unexpected timing line");
            }
            if index == 2 {
                self.count = 1;
                self.stamps[0] = at;
                self.first_issue = Sample::default();
                self.first_invalid = Sample::default();
                self.reason = ELIGIBLE;
                self.include(prev);
                self.include(s);
                if elapsed > 20. {
                    self.include(gap);
                }
            }
        }
        emitted
    }
}

#[no_mangle]
pub unsafe extern "C" fn bridge_clock_init(
    clock: *mut Clock,
    gates: *const [f64; 3],
    length: f64,
    size: usize,
) -> i32 {
    if size != std::mem::size_of::<Clock>() || clock.is_null() || gates.is_null() {
        return INVALID;
    }
    match Clock::new(*gates, length) {
        Some(c) => {
            clock.write(c);
            0
        }
        None => INVALID,
    }
}
#[no_mangle]
pub unsafe extern "C" fn bridge_clock_observe(
    clock: *mut Clock,
    sample: *const Sample,
    output: *mut [Crossing; 3],
) -> i32 {
    let (Some(c), Some(s), Some(out)) = (clock.as_mut(), sample.as_ref(), output.as_mut()) else {
        return INVALID;
    };
    if !(1..=6).contains(&s.reason) {
        return INVALID;
    }
    c.observe(*s, out) as i32
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn road_check_requires_current_contact_evidence() {
        let mut clock = Clock::new([0.33, 0.71, 0.99], 100.).unwrap();
        let mut out = [Crossing::default(); 3];
        assert!(!clock.eligible_at(0));
        for (serial, reason) in [(1, PIT), (2, OUTSIDE), (3, ELIGIBLE), (4, MISSING), (5, 3)] {
            clock.observe(
                Sample {
                    serial,
                    time: serial as f64 * 10.,
                    position: 0.2,
                    reason,
                    ..Default::default()
                },
                &mut out,
            );
            assert_eq!(clock.eligible_at(serial), reason == ELIGIBLE);
            assert!(!clock.eligible_at(serial - 1));
        }
        clock.observe(
            Sample {
                serial: 6,
                position: f64::NAN,
                reason: ELIGIBLE,
                ..Default::default()
            },
            &mut out,
        );
        assert!(!clock.eligible_at(6));
    }

    #[test]
    fn finish_before_the_position_wrap_counts_once_per_lap() {
        let mut clock = Clock::new([0.33, 0.71, 0.99], 100.).unwrap();
        let mut out = [Crossing::default(); 3];
        let mut finishes = Vec::new();
        for i in 0..=203 {
            let sample = Sample {
                time: i as f64 * 10.,
                position: ((98 + i) % 100) as f64 / 100.,
                reason: ELIGIBLE,
                ..Default::default()
            };
            let n = clock.observe(sample, &mut out);
            for event in &out[..n] {
                if event.sector == 2 {
                    assert_eq!(event.splits, [340, 380, 280]);
                    assert_eq!(event.reason, ELIGIBLE);
                    assert_eq!(clock.lap_start(), Some(event.stamp));
                    finishes.push(event.stamp);
                }
            }
        }
        assert_eq!(finishes, [1010, 2010]);
        for end in [0.71, 1.01, f64::NAN] {
            assert!(Clock::new([0.33, 0.71, end], 100.).is_none());
        }
    }

    #[test]
    fn wrap_interpolates_finish_before_the_first_split() {
        let mut clock = Clock::new([0.002, 0.71, 0.998], 100.).unwrap();
        let mut out = [Crossing::default(); 3];
        for (time, position) in [(0., 0.995), (10., 0.005)] {
            clock.observe(
                Sample {
                    time,
                    position,
                    reason: ELIGIBLE,
                    ..Default::default()
                },
                &mut out,
            );
        }
        assert_eq!(clock.count, 2);
        assert_eq!(&clock.stamps[..2], &[3, 7]);
    }

    #[test]
    fn a_finish_keeps_the_first_decisive_sample_and_the_next_lap_clears_it() {
        for (early, later, label, tick) in [
            (MISSING, 3, "Missing evidence", 12),
            (3, MISSING, "Fewer than two loaded tyres", 12),
            (MISSING, OUTSIDE, "Track limits", 31),
            (3, PIT, "Pit surface", 31),
            (PIT, OUTSIDE, "Pit surface", 12),
            (OUTSIDE, PIT, "Track limits", 12),
            (GAP, 3, "Timing gap", 12),
        ] {
            let mut clock = Clock::new([0.25, 0.75, 1.], 100.).unwrap();
            let mut out = [Crossing::default(); 3];
            let mut finishes = 0;
            for i in 0..=201 {
                let s = Sample {
                    serial: i,
                    time: i as f64 * 10. + if early == GAP && i >= 12 { 20. } else { 0. },
                    position: ((i + 99) % 100) as f64 / 100.,
                    reason: match i {
                        12 if early != GAP => early,
                        31 => later,
                        _ => ELIGIBLE,
                    },
                    gap_ms: 0.,
                };
                let count = clock.observe(s, &mut out);
                for &event in &out[..count] {
                    if event.sector != 2 {
                        assert!(clock.lap_issue(event).is_none());
                        continue;
                    }
                    finishes += 1;
                    if finishes == 1 {
                        let issue = clock.lap_issue(event).unwrap();
                        assert_eq!((issue.reason, issue.tick), (label, tick));
                        assert_eq!(issue.track_fraction, (tick - 1) as f64 / 100.);
                        assert_eq!(issue.gap_ms, (early == GAP).then_some(30.));
                        assert!(clock
                            .lap_issue(Crossing {
                                stamp: event.stamp + 1,
                                ..event
                            })
                            .is_none());
                    } else {
                        assert_eq!(event.reason, ELIGIBLE);
                        assert!(clock.lap_issue(event).is_none());
                    }
                }
            }
            assert_eq!(finishes, 2);
        }
    }

    #[test]
    fn reverse_between_gates_preserves_time_and_invalidation() {
        for value in [ELIGIBLE, OUTSIDE] {
            let mut clock = Clock::new([0.22, 0.62, 1.], 4160.).unwrap();
            let mut out = [Crossing::default(); 3];
            let mut last = None;
            for i in 0..10003 {
                let s = Sample {
                    time: (10 * i) as f64,
                    position: if i == 952 {
                        0.0948
                    } else {
                        ((i + 9999) % 10000) as f64 / 10000.
                    },
                    reason: if i == 952 { value } else { ELIGIBLE },
                    serial: i,
                    ..Default::default()
                };
                let n = clock.observe(s, &mut out);
                for &e in &out[..n] {
                    if e.sector == 2 {
                        last = Some(e)
                    }
                }
            }
            let result = last.unwrap();
            assert_eq!(result.splits.iter().sum::<i64>(), 100000);
            assert_eq!(result.reason, value);
        }
    }
}
