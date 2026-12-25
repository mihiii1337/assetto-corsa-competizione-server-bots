//! Check wheel contact and body movement between timing samples.
//! Only the installed simulator supplies the required wheel observations.
use super::{Clock, Crossing, Sample, ELIGIBLE, MISSING};
use crate::course::Course;
use crate::track::Circuit;

mod austin;
mod crest;
mod reverse;
mod ricard;

const LOW_LOAD: u32 = 3;

#[derive(Default)]
pub(crate) struct Support {
    pub(crate) first_reset: Option<Reset>,
    on_road: bool,
    check_crest: bool,
    left_edge: Option<austin::Edge>,
    kerb: Option<ricard::Kerb>,
    rear: Option<crest::Descent>,
    reverse: Option<reverse::Motion>,
    pending: Option<Interval>,
    last_road: Option<[u64; 4]>,
    pending_surface: Option<[u64; 4]>,
}

/// Keep one interruption per car. Do not change the C layout of Clock.
#[derive(serde::Serialize)]
#[serde(rename_all = "camelCase")]
pub(crate) struct Reset {
    cause: &'static str,
    start_ms: i64,
    sectors: u32,
    previous_ms: f64,
    previous_fraction: f64,
    current_ms: f64,
    current_fraction: f64,
}

struct Interval {
    start: Sample,
    first_low: Sample,
    one_loaded: bool,
    descent: Option<crest::Descent>,
}

impl Support {
    pub(crate) fn for_circuit(circuit: Circuit) -> Self {
        Self {
            check_crest: circuit == Circuit::MountPanorama,
            left_edge: (circuit == Circuit::Cota).then(austin::Edge::default),
            kerb: (circuit == Circuit::PaulRicard).then(ricard::Kerb::default),
            ..Self::default()
        }
    }

    pub(crate) fn pending_load_tick(&self) -> Option<u64> {
        self.pending
            .as_ref()
            .map(|span| span.first_low.serial)
            .or_else(|| self.left_edge.as_ref()?.pending_tick())
            .or_else(|| self.kerb.as_ref()?.pending_tick())
    }

    pub(crate) fn observe(
        &mut self,
        clock: &mut Clock,
        s: Sample,
        course: &Course,
        mut body: impl FnMut() -> Option<[f64; 3]>,
        out: &mut [Crossing; 3],
    ) -> usize {
        let report = |clock: &Clock, prev: Sample, cause| {
            self.first_reset.get_or_insert_with(|| Reset {
                cause,
                start_ms: clock.stamps[0],
                sectors: clock.count - 1,
                previous_ms: prev.time,
                previous_fraction: prev.position,
                current_ms: s.time,
                current_fraction: s.position,
            });
        };
        let previous = clock.previous;
        let before = self.on_road;
        let inside = course.inside_road();
        self.on_road = inside && s.reason == ELIGIBLE;
        let rear = self.rear.take();
        if self.check_crest && self.on_road {
            self.rear = crest::Descent::start(course, &mut body);
        }
        let last_road = self.last_road.take();
        if self.on_road {
            self.last_road = course.loaded_materials();
        }

        let reverse = reverse::check(
            &mut self.reverse,
            clock,
            s,
            last_road.is_some() && self.last_road.is_some(),
            &mut body,
        );

        if let Some(edge) = &mut self.left_edge {
            if edge.defer(clock, s, course) {
                return clock.observe_inner(s, out, true, false, report);
            }
        }

        // The kerb requires two tyres off the road. It cannot overlap the
        // intervals below, which require four road surfaces at the start.
        if let Some(kerb) = &mut self.kerb {
            if kerb.defer(clock, s, course) {
                return clock.observe_inner(s, out, true, false, report);
            }
        }

        // Delay only the lap decision. The controls see the original sample.
        // The next observation must confirm all four original materials.
        if let Some(expected) = self.pending_surface.take() {
            if self.last_road != Some(expected) || !adjacent(clock, s) {
                clock.include(previous);
            }
        } else if s.reason == MISSING && previous.reason == ELIGIBLE && adjacent(clock, s) {
            if let Some(ids) = last_road.filter(|&ids| course.one_absent_contact(ids)) {
                self.pending_surface = Some(ids);
                return clock.observe_inner(s, out, true, false, report);
            }
        }

        let mut interval = self.pending.take();
        if interval.is_none() && s.reason == LOW_LOAD && before && previous.reason == ELIGIBLE {
            interval = Some(Interval {
                start: previous,
                first_low: s,
                one_loaded: false,
                descent: rear,
            });
        }
        if let Some(mut span) = interval {
            // Keep the original sample for the control system. Only delay
            // the lap verdict. No split or finish can occur during the delay.
            if inside && adjacent(clock, s) && span.in_range(clock, s, course, body) {
                if s.reason == LOW_LOAD {
                    span.one_loaded |= course.has_load();
                    self.pending = Some(span);
                    return clock.observe_inner(s, out, true, false, report);
                }
                if self.on_road && span.one_loaded {
                    return clock.observe_inner(s, out, false, false, report);
                }
            }
            clock.include(span.first_low);
        }
        clock.observe_inner(s, out, false, reverse, report)
    }
}

impl Interval {
    fn in_range(
        &mut self,
        clock: &Clock,
        s: Sample,
        course: &Course,
        body: impl FnOnce() -> Option<[f64; 3]>,
    ) -> bool {
        // Check the entire descent, including the samples inside the normal limits.
        self.descent = self.descent.take().and_then(|d| d.next(course, body));
        let elapsed = s.time - self.start.time;
        let distance = (s.position - self.start.position) * clock.length;
        if elapsed <= 60.001 && distance <= 4. {
            return true;
        }
        elapsed <= 110.001
            && distance <= 7.
            && self
                .descent
                .as_ref()
                .is_some_and(|d| s.reason == LOW_LOAD || d.confirmed(course))
    }
}

fn adjacent(clock: &Clock, s: Sample) -> bool {
    let p = clock.previous;
    // Require every 10 ms sample. Include both supported endpoints
    // in the time and distance limits. Never infer contact across a gate.
    clock.has_previous != 0
        && clock.count > 0
        && s.serial.checked_sub(p.serial) == Some(4)
        && (s.time - p.time - 10.).abs() < 0.001
        && s.position > p.position
        && (s.position - p.position) * clock.length <= 1.
        && !clock
            .gates
            .iter()
            .any(|&g| p.position < g && g <= s.position)
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn observe(clock: &mut Clock, support: &mut Support, ms: u64, position: f64) -> Vec<u32> {
        let mut events = [Crossing::default(); 3];
        let s = Sample {
            serial: ms * 4 / 10,
            time: ms as f64,
            position,
            reason: ELIGIBLE,
            ..Sample::default()
        };
        let n = support.observe(clock, s, &Course::default(), || None, &mut events);
        events[..n].iter().map(|e| e.sector).collect()
    }

    #[test]
    fn record_reset_after_one_sector_and_keep_it_across_the_next_lap() {
        for (ms, position, cause) in [
            (240, 0.24, "Backward crossing"),
            (240, 0.40, "Position change"),
            (230, 0.27, "Time interval"),
            (831, 0.27, "Time interval"),
            (240, f64::NAN, "Invalid sample"),
        ] {
            let mut c = Clock::new([0.25, 0.5, 1.], 100.).unwrap();
            let mut s = Support::default();
            for (t, u) in [(0, 0.1), (10, 0.99), (20, 0.), (30, 0.01)] {
                assert!(observe(&mut c, &mut s, t, u).is_empty());
            }
            assert_eq!(c.lap_start(), Some(20));
            assert_eq!(observe(&mut c, &mut s, 230, 0.25), [0]);
            assert!(s.first_reset.is_none());
            assert!(observe(&mut c, &mut s, ms, position).is_empty());
            assert!(c.lap_start().is_none());
            assert!(observe(&mut c, &mut s, 1000, 0.99).is_empty());
            assert!(observe(&mut c, &mut s, 1010, 0.).is_empty());
            assert!(observe(&mut c, &mut s, 1020, 0.2).is_empty());
            for (t, u) in [(1100, 0.99), (1110, 0.)] {
                assert!(observe(&mut c, &mut s, t, u).is_empty());
            }
            assert_eq!(observe(&mut c, &mut s, 1310, 0.25), [0]);
            assert_eq!(observe(&mut c, &mut s, 1510, 0.50), [1]);
            assert!(observe(&mut c, &mut s, 1710, 0.75).is_empty());
            assert_eq!(observe(&mut c, &mut s, 1910, 0.), [2]);
            assert_eq!(c.completed, 1);
            assert_eq!(
                json!(s.first_reset),
                json!({
                    "cause":cause,"startMs":20,"sectors":1,
                    "previousMs":230.0,"previousFraction":0.25,
                    "currentMs":(ms) as f64,"currentFraction":position
                })
            );
        }
    }

    #[test]
    fn report_an_unexpected_finish_even_if_the_clock_starts_again_in_the_same_step() {
        let mut c = Clock::new([0.25, 0.5, 1.], 100.).unwrap();
        let mut s = Support::default();
        observe(&mut c, &mut s, 0, 0.99);
        observe(&mut c, &mut s, 10, 0.);
        // Reproduce a missed sector in the clock state.
        c.previous.position = 0.99;
        assert!(observe(&mut c, &mut s, 20, 0.).is_empty());
        assert_eq!(c.lap_start(), Some(20));
        let reset = s.first_reset.unwrap();
        assert_eq!(reset.cause, "Unexpected timing line");
        assert_eq!(reset.start_ms, 10);
        assert_eq!(reset.sectors, 0);
    }
}
