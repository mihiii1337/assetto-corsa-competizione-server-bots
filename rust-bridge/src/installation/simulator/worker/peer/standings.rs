//! Local observations only. Never use a table to change a grid or a lap count.
use crate::schedule::{relative, Session};
use serde::Serialize;

#[cfg(test)]
mod tests;

#[derive(Clone, Copy, Serialize)]
#[serde(rename_all = "camelCase")]
struct Standing {
    poll_ms: u32,
    position: u16,
    laps: u16,
    leader_laps: u16,
}

#[derive(Default)]
struct GridSamples {
    index: Option<u8>,
    latest: Option<Standing>,
    first_deficit: Option<Standing>,
}

#[derive(Default, Serialize)]
#[serde(rename_all = "camelCase")]
pub(super) struct History {
    #[serde(skip)]
    active: bool,
    #[serde(skip)]
    pending: Option<GridSamples>,
    latest: Option<Standing>,
    before_green: Option<Standing>,
    // The schedule can arrive after the first table or change later.
    #[serde(skip)]
    first_deficit: Option<Standing>,
    #[serde(skip_serializing_if = "Option::is_none")]
    first_one_lap_gap_before_green: Option<Standing>,
}

impl History {
    pub(super) fn grid(&mut self, assigned: bool) {
        self.pending = (assigned && !self.active).then(GridSamples::default);
    }

    pub(super) fn observe(&mut self, session: &Session, data: &[u8], car: u16, poll_ms: u32) {
        if !self.active && self.pending.is_none() {
            return;
        }
        let Some((row, leader_laps)) = crate::roster::race_standing(data, car) else {
            return;
        };
        let sample = Standing {
            poll_ms,
            position: row.position,
            laps: row.laps,
            leader_laps,
        };
        let (latest, first_deficit) = match &mut self.pending {
            Some(early) => (&mut early.latest, &mut early.first_deficit),
            None => (&mut self.latest, &mut self.first_deficit),
        };
        *latest = Some(sample);
        if leader_laps.checked_sub(row.laps) == Some(1) {
            first_deficit.get_or_insert(sample);
        }
        self.update_green(session);
    }

    // The first table can arrive before the server supplies a green time.
    // Drop an old sample if a revised schedule puts it at or after green.
    pub(super) fn schedule(&mut self, session: &Session, new_epoch: bool) {
        let clock = session.schedule;
        let pending = self.pending.take().filter(|early| {
            clock.kind == 10 && early.index.is_none_or(|index| index == clock.index)
        });
        if new_epoch {
            *self = Self::default();
        }
        self.active =
            session.finished == 0 && session.schedule.kind == 10 && session.schedule.present != 0;
        if let Some(mut early) = pending {
            if self.active {
                self.latest = early.latest;
                self.first_deficit = early.first_deficit;
            } else if clock.present == 0 {
                early.index = Some(clock.index);
                self.pending = Some(early);
            }
        }
        self.update_green(session);
    }

    fn update_green(&mut self, session: &Session) {
        if session.valid == 0 || session.schedule.kind != 10 {
            self.before_green = None;
            self.first_one_lap_gap_before_green = None;
            return;
        }
        let before = |s: &Standing| relative(f64::from(s.poll_ms), session.schedule.bounds[3]) < 0.;
        self.first_one_lap_gap_before_green = self.first_deficit.filter(before);
        self.before_green = self
            .latest
            .filter(before)
            .or_else(|| self.before_green.filter(before));
    }
}
