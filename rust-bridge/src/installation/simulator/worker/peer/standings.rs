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
struct Observations {
    // Keep one row per poll time, newest first. The green time can arrive
    // after the first post-start table. Do not retain complete tables.
    recent: [Option<Standing>; 8],
    first_deficit: Option<Standing>,
}

impl Observations {
    fn record(&mut self, sample: Standing) {
        if self.recent[0].is_none_or(|last| last.poll_ms != sample.poll_ms) {
            self.recent.rotate_right(1);
        }
        self.recent[0] = Some(sample);
        if sample.leader_laps.checked_sub(sample.laps) == Some(1) {
            self.first_deficit.get_or_insert(sample);
        }
    }
}

#[derive(Default)]
struct GridSamples {
    index: Option<u8>,
    observations: Observations,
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
    #[serde(skip)]
    observations: Observations,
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
        if let Some(early) = &mut self.pending {
            early.observations.record(sample);
        } else {
            self.observations.record(sample);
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
                self.observations = early.observations;
            } else if clock.present == 0 {
                early.index = Some(clock.index);
                self.pending = Some(early);
            }
        }
        self.update_green(session);
    }

    fn update_green(&mut self, session: &Session) {
        self.latest = self.observations.recent[0];
        if session.valid == 0 || session.schedule.kind != 10 {
            self.before_green = None;
            self.first_one_lap_gap_before_green = None;
            return;
        }
        let before = |s: &Standing| relative(f64::from(s.poll_ms), session.schedule.bounds[3]) < 0.;
        self.first_one_lap_gap_before_green = self.observations.first_deficit.filter(before);
        self.before_green = self
            .observations
            .recent
            .iter()
            .flatten()
            .copied()
            .find(before)
            .or_else(|| self.before_green.filter(before));
    }
}
