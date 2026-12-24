//! Check the short loss of front right load at Paul Ricard.
use super::super::OUTSIDE;
use super::{adjacent, Clock, Course, Sample, ELIGIBLE};

#[derive(Default)]
pub(super) struct Kerb {
    start: Option<Sample>,
    first_outside: Option<Sample>,
    in_section: bool,
}

impl Kerb {
    pub(super) fn pending_tick(&self) -> Option<u64> {
        self.first_outside.map(|s| s.serial)
    }

    pub(super) fn defer(&mut self, clock: &mut Clock, s: Sample, course: &Course) -> bool {
        let matches = (0.6962..=0.6972).contains(&s.position)
            && s.reason == course.reason
            && course.right_pair_on_road();
        let loaded = matches && s.reason == ELIGIBLE && course.location == 1;
        let continuous = matches
            && self.start.is_some_and(|start| {
                adjacent(clock, s)
                    && s.time - start.time <= 80.001
                    && (s.position - start.position) * clock.length <= 5.
            });
        if continuous && s.reason == OUTSIDE {
            self.first_outside.get_or_insert(s);
            self.in_section |= (0.6964..0.697).contains(&s.position);
            return true;
        }

        // On failure use the first original observation, before the clock
        // processes the new sample or a crossing.
        if let Some(first) = self.first_outside.take() {
            if !(continuous && loaded && self.in_section) {
                clock.include(first);
            }
        }
        self.start = loaded.then_some(s);
        self.in_section = false;
        false
    }
}
