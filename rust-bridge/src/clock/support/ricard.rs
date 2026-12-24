//! Check a short loss of front tyre load in two sections at Paul Ricard.
use super::super::OUTSIDE;
use super::{adjacent, Clock, Course, Sample, ELIGIBLE};
use crate::course::RoadSide;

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
        let section = if (0.339..0.341).contains(&s.position) {
            Some(RoadSide::Left)
        } else if (0.6962..=0.6972).contains(&s.position) {
            Some(RoadSide::Right)
        } else {
            None
        };
        let side = section.filter(|&side| s.reason == course.reason && course.pair_on_road(side));
        let loaded = side.is_some() && s.reason == ELIGIBLE && course.location == 1;
        let continuous = side.zip(self.start).is_some_and(|(side, start)| {
            let (time, distance) = match side {
                RoadSide::Left => (50.001, 3.),
                RoadSide::Right => (80.001, 5.),
            };
            adjacent(clock, s)
                && s.time - start.time <= time
                && (s.position - start.position) * clock.length <= distance
        });
        if continuous && s.reason == OUTSIDE {
            self.first_outside.get_or_insert(s);
            self.in_section |=
                matches!(side, Some(RoadSide::Left)) || (0.6964..0.697).contains(&s.position);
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
