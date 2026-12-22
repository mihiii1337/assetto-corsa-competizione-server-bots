//! Check a brief loss of load or one absent tyre surface between road samples.
//! Only the installed simulator supplies the required wheel observations.
use super::{Clock, Crossing, Sample, ELIGIBLE, MISSING};
use crate::course::Course;

const LOW_LOAD: u32 = 3;

#[derive(Default)]
pub(crate) struct Support {
    on_road: bool,
    pending: Option<Interval>,
    last_road: Option<[u64; 4]>,
    pending_surface: Option<[u64; 4]>,
}

struct Interval {
    start: Sample,
    first_low: Sample,
    one_loaded: bool,
}

impl Support {
    pub(crate) fn observe(
        &mut self,
        clock: &mut Clock,
        s: Sample,
        course: &Course,
        out: &mut [Crossing; 3],
    ) -> usize {
        let previous = clock.previous;
        let before = self.on_road;
        let inside = course.inside_road();
        self.on_road = inside && s.reason == ELIGIBLE;
        let last_road = self.last_road.take();
        if self.on_road {
            self.last_road = course.loaded_materials();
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
                return clock.observe_inner(s, out, true);
            }
        }

        let mut interval = self.pending.take();
        if interval.is_none() && s.reason == LOW_LOAD && before && previous.reason == ELIGIBLE {
            interval = Some(Interval {
                start: previous,
                first_low: s,
                one_loaded: false,
            });
        }
        if let Some(mut span) = interval {
            // Keep the original sample for the control system. Only delay
            // the lap verdict. No split or finish can occur during the delay.
            if inside && span.continuous(clock, s) {
                if s.reason == LOW_LOAD {
                    span.one_loaded |= course.has_load();
                    self.pending = Some(span);
                    return clock.observe_inner(s, out, true);
                }
                if self.on_road && span.one_loaded {
                    return clock.observe(s, out);
                }
            }
            clock.include(span.first_low);
        }
        clock.observe(s, out)
    }
}

impl Interval {
    fn continuous(&self, clock: &Clock, s: Sample) -> bool {
        adjacent(clock, s)
            && s.time - self.start.time <= 60.001
            && (s.position - self.start.position) * clock.length <= 4.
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
