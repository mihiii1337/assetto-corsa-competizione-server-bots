//! Check tyre load and surface reports at Paul Ricard.
use super::super::{MISSING, OUTSIDE};
use super::{adjacent, Clock, Course, Sample, ELIGIBLE};
use crate::course::RoadSide;

#[derive(Clone, Copy, PartialEq)]
enum Section {
    Left,
    FirstRight,
    SecondRight,
}

impl Section {
    fn at(position: f64) -> Option<Self> {
        if (0.339..0.341).contains(&position) {
            Some(Self::Left)
        } else if (0.6942..=0.6959).contains(&position) {
            Some(Self::FirstRight)
        } else if (0.6962..=0.6972).contains(&position) {
            Some(Self::SecondRight)
        } else {
            None
        }
    }

    fn permits(self, course: &Course) -> bool {
        match self {
            Self::Left => course.pair_on_road(RoadSide::Left, 2.),
            Self::FirstRight => course.pair_on_road(RoadSide::Right, 3.5),
            Self::SecondRight => course.pair_on_road(RoadSide::Right, 3.),
        }
    }

    fn accepts_loss_at(self, position: f64) -> bool {
        match self {
            Self::Left => true,
            Self::FirstRight => (0.6945..0.6957).contains(&position),
            Self::SecondRight => (0.6964..0.697).contains(&position),
        }
    }

    fn in_range(self, clock: &Clock, start: Sample, s: Sample) -> bool {
        let (ms, metres) = match self {
            Self::Left => (50., 3.),
            Self::FirstRight => (50., 3.5),
            Self::SecondRight => (80., 5.),
        };
        Self::at(start.position) == Some(self)
            && adjacent(clock, s)
            && s.time - start.time <= ms + 0.001
            && (s.position - start.position) * clock.length <= metres
    }
}

enum Pair {
    Loaded([u64; 4]),
    Confirm([u64; 4]),
}

#[derive(Default)]
pub(super) struct Kerb {
    start: Option<Sample>,
    first_outside: Option<Sample>,
    in_section: bool,
    right_pair: Option<Pair>,
}

impl Kerb {
    pub(super) fn pending_tick(&self) -> Option<u64> {
        self.first_outside.map(|s| s.serial)
    }

    pub(super) fn defer(&mut self, clock: &mut Clock, s: Sample, course: &Course) -> bool {
        let section = Section::at(s.position)
            .filter(|area| s.reason == course.reason && area.permits(course));
        let loaded = section.is_some() && s.reason == ELIGIBLE && course.location == 1;
        let continuous = section
            .zip(self.start)
            .filter(|(area, start)| area.in_range(clock, *start, s));
        if let Some((area, _)) = continuous {
            if s.reason == OUTSIDE {
                self.first_outside.get_or_insert(s);
                self.in_section |= area.accepts_loss_at(s.position);
                return true;
            }
        }

        // On failure use the first original observation, before the clock
        // processes the new sample or a crossing.
        if let Some(first) = self.first_outside.take() {
            if !(continuous.is_some() && loaded && self.in_section) {
                clock.include(first);
            }
        }
        self.start = loaded.then_some(s);
        self.in_section = false;
        self.check_surface(clock, s, course)
    }

    // This section is separate from all three sections for front tyre load.
    // Wait for one sample. Keep the original issue if any material changes.
    fn check_surface(&mut self, clock: &mut Clock, s: Sample, course: &Course) -> bool {
        let in_section = (0.700..0.702).contains(&s.position) && s.reason == course.reason;
        let current = if in_section
            && s.reason == ELIGIBLE
            && course.location == 1
            && course.pair_on_road(RoadSide::Right, 3.)
        {
            course.loaded_materials()
        } else {
            None
        };
        match self.right_pair.take() {
            Some(Pair::Confirm(ids)) if current != Some(ids) || !adjacent(clock, s) => {
                clock.include(clock.previous);
            }
            Some(Pair::Loaded(ids))
                if in_section
                    && s.reason == MISSING
                    && clock.previous.reason == ELIGIBLE
                    && adjacent(clock, s)
                    && course.one_absent_left(ids) =>
            {
                self.right_pair = Some(Pair::Confirm(ids));
                return true;
            }
            _ => {}
        }
        self.right_pair = current.map(Pair::Loaded);
        false
    }
}
