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

#[derive(Default, Serialize)]
#[serde(rename_all = "camelCase")]
pub(super) struct History {
    #[serde(skip)]
    active: bool,
    latest: Option<Standing>,
    before_green: Option<Standing>,
}

impl History {
    pub(super) fn observe(&mut self, session: &Session, data: &[u8], car: u16, poll_ms: u32) {
        if !self.active {
            return;
        }
        let Some((row, leader_laps)) = crate::roster::race_standing(data, car) else {
            return;
        };
        self.latest = Some(Standing {
            poll_ms,
            position: row.position,
            laps: row.laps,
            leader_laps,
        });
        self.update_green(session);
    }

    // The first table can arrive before the server supplies a green time.
    // Drop an old sample if a revised schedule puts it at or after green.
    pub(super) fn schedule(&mut self, session: &Session) {
        self.active =
            session.finished == 0 && session.schedule.kind == 10 && session.schedule.present != 0;
        self.update_green(session);
    }

    fn update_green(&mut self, session: &Session) {
        if session.valid == 0 || session.schedule.kind != 10 {
            self.before_green = None;
            return;
        }
        let before = |s: &Standing| relative(f64::from(s.poll_ms), session.schedule.bounds[3]) < 0.;
        self.before_green = self
            .latest
            .filter(before)
            .or_else(|| self.before_green.filter(before));
    }
}
