//! Check the short loss of tyre load at the Mount Panorama crest.
//! These limits come from local tests. They do not apply to other circuits.
use super::Course;

pub(super) struct Descent {
    last: [f64; 3],
    unloaded: u8,
    landed: bool,
}

fn in_section(course: &Course) -> bool {
    (0.526..0.528).contains(&course.position) && course.three_metre_clearance()
}

impl Descent {
    pub(super) fn start(course: &Course, body: impl FnOnce() -> Option<[f64; 3]>) -> Option<Self> {
        if !in_section(course) || course.loaded_wheels() != [false, false, true, true] {
            return None;
        }
        Some(Self {
            last: body().filter(|xyz| xyz.iter().all(|v| v.is_finite()))?,
            unloaded: 0,
            landed: false,
        })
    }

    pub(super) fn next(
        mut self,
        course: &Course,
        body: impl FnOnce() -> Option<[f64; 3]>,
    ) -> Option<Self> {
        if !in_section(course) {
            return None;
        }
        let now = body()?;
        let drop = self.last[1] - now[1];
        let distance2 = (self.last[0] - now[0]).powi(2) + (self.last[2] - now[2]).powi(2);
        // Require forward progress on the track and a descent of 1 to 6 cm
        // between consecutive body positions at 10 ms intervals.
        if !(0.01..=0.06).contains(&drop)
            || !(0.3_f64.powi(2)..=0.9_f64.powi(2)).contains(&distance2)
        {
            return None;
        }
        self.last = now;
        if !course.has_load() {
            if self.landed || self.unloaded == 8 {
                return None;
            }
            self.unloaded += 1;
        } else if self.unloaded > 0 {
            self.landed = true;
        }
        Some(self)
    }

    pub(super) fn confirmed(&self, course: &Course) -> bool {
        let [left, right, ..] = course.loaded_wheels();
        self.unloaded >= 3 && self.landed && (left || right)
    }
}
