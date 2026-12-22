//! Check a brief loss of tyre load between two supported road samples.
//! Only the installed simulator supplies the required wheel observations.
use super::{Clock, Crossing, Sample, ELIGIBLE};
use crate::course::Course;

const LOW_LOAD: u32 = 3;

#[derive(Default)]
pub(crate) struct Support {
    on_road: bool,
    pending: Option<Interval>,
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
        let p = clock.previous;
        // Require every 10 ms sample. Include both supported endpoints
        // in the time and distance limits. Never infer contact across a gate.
        clock.has_previous != 0
            && clock.count > 0
            && s.serial.checked_sub(p.serial) == Some(4)
            && (s.time - p.time - 10.).abs() < 0.001
            && s.time - self.start.time <= 60.001
            && s.position > p.position
            && (s.position - p.position) * clock.length <= 1.
            && (s.position - self.start.position) * clock.length <= 4.
            && !clock
                .gates
                .iter()
                .any(|&g| p.position < g && g <= s.position)
    }
}
