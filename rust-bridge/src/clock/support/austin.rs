//! Check a short change of the measured left boundary at Austin.
use super::super::OUTSIDE;
use super::{adjacent, Clock, Course, Sample, ELIGIBLE};

#[derive(Default)]
pub(super) struct Edge {
    start: Option<Sample>,
    first_outside: Option<Sample>,
}

impl Edge {
    pub(super) fn pending_tick(&self) -> Option<u64> {
        self.first_outside.map(|s| s.serial)
    }

    pub(super) fn defer(&mut self, clock: &mut Clock, s: Sample, course: &Course) -> bool {
        // Include both on-road endpoints. The car must move forward and
        // all four loaded tyres must stay on the road at every observation.
        let supported = (0.6893..=0.6902).contains(&s.position)
            && s.reason == course.reason
            && course.austin_left_edge();
        let inside = supported && s.reason == ELIGIBLE;
        let continuous = supported
            && self.start.is_some_and(|start| {
                adjacent(clock, s)
                    && s.time - start.time <= 140.001
                    && (s.position - start.position) * clock.length <= 3.5
            });
        if continuous && s.reason == OUTSIDE {
            self.first_outside.get_or_insert(s);
            return true;
        }
        if let Some(first) = self.first_outside.take() {
            if !inside || !continuous {
                clock.include(first);
            }
        }
        self.start = inside.then_some(s);
        false
    }
}
