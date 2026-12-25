//! Optional limits for the local field. Keep the timing results separate
//! from the cars. A car can continue to drive after its last scored lap.
use super::{Crossing, Entry, Finish, Serialize, HZ};
use std::cmp::Reverse;

#[derive(Clone, Copy, Default, Serialize)]
#[serde(rename_all = "camelCase")]
pub(super) struct Score {
    pub(super) completed: u64,
    pub(super) best_ms: Option<u64>,
    pub(super) finish_ms: Option<u64>,
}

#[derive(Serialize)]
pub(super) struct Row {
    number: u16,
    slot: u8,
    #[serde(flatten)]
    score: Score,
}

pub(super) struct Closing {
    flag_tick: u64,
    end_tick: u64,
    flag_ms: u64,
    end_ms: u64,
    race: bool,
    leading_laps: u64,
    winner_ms: Option<u64>,
    // The slot remains fixed if a preceding car leaves the pit session.
    slots: [Score; 24],
}

// Compare offsets from session entry. The caller's clock can wrap.
fn tick(ms: f64) -> u64 {
    (ms * f64::from(HZ) / 1000.).ceil() as u64
}

impl Closing {
    pub(super) fn new(
        open_ms: u32,
        flag_ms: Option<u32>,
        end_ms: Option<u32>,
        race: bool,
    ) -> Result<Option<Self>, String> {
        match (flag_ms, end_ms) {
            (None, None) => Ok(None),
            (Some(flag), Some(end)) => {
                Self::with_times(open_ms.into(), flag.into(), end.into(), race).map(Some)
            }
            _ => Err("Set flagMs after green or pit release. Set endMs after flagMs.".into()),
        }
    }

    pub(super) fn with_times(open: f64, flag: f64, end: f64, race: bool) -> Result<Self, String> {
        if !(open < flag && flag < end) {
            return Err("Set flagMs after green or pit release. Set endMs after flagMs.".into());
        }
        Ok(Self::at(flag, end, race))
    }

    // Server schedules can specify zero overtime. The two manual
    // commands still require a positive interval after the flag.
    pub(super) fn race_deadlines(green: f64, flag: f64, end: f64) -> Result<Self, String> {
        if !(green < flag && flag <= end) {
            return Err("Check the flag time and the end of the race.".into());
        }
        Ok(Self::at(flag, end, true))
    }

    pub(super) fn pit_deadlines(flag: f64, end: f64) -> Result<Self, String> {
        if !(0. < flag && flag <= end) {
            return Err("Enter before the flag. Check the end of the pit session.".into());
        }
        Ok(Self::at(flag, end, false))
    }

    fn at(flag: f64, end: f64, race: bool) -> Self {
        // Compute the first applicable tick from each original reading.
        // Only the comparisons with whole-millisecond line times need
        // the first integer millisecond at or after the boundary.
        Self {
            flag_tick: tick(flag),
            end_tick: tick(end),
            flag_ms: flag.ceil() as u64,
            end_ms: end.ceil() as u64,
            race,
            leading_laps: 0,
            winner_ms: None,
            slots: [Score::default(); 24],
        }
    }

    pub(super) fn phase(&self, now: u64) -> Option<&'static str> {
        if now >= self.end_tick {
            Some("ended")
        } else if now >= self.flag_tick {
            Some("flag")
        } else {
            None
        }
    }

    pub(super) fn deadline_ms(&self) -> u64 {
        self.end_ms
    }

    pub(super) fn extend_end(&mut self, end: f64) {
        self.end_tick = tick(end);
        self.end_ms = end.ceil() as u64;
    }

    pub(super) fn batch(&self, now: u64, requested: u32) -> Result<u32, String> {
        let left = self.end_tick.saturating_sub(now);
        if left == 0 {
            return Err("The session ended. Start a new session with a higher epoch.".into());
        }
        Ok(left.min(u64::from(requested)) as u32)
    }

    pub(super) fn check_roster(&self, now: u64) -> Result<(), String> {
        if self.phase(now).is_some() {
            return Err("The roster is fixed from the flag.".into());
        }
        Ok(())
    }

    pub(super) fn remove(&mut self, slot: u8) {
        self.slots[usize::from(slot - 1)] = Score::default();
        if self.race {
            // A retired leader cannot set the distance required for
            // the first remaining car to finish after the flag.
            self.leading_laps = self.slots.iter().map(|s| s.completed).max().unwrap();
        }
    }

    pub(super) fn score(&self, slot: u8) -> Score {
        self.slots[usize::from(slot - 1)]
    }

    pub(super) fn accepts(&self, crossing: Crossing) -> bool {
        crossing.time_ms < self.end_ms
            && (self.race || crossing.start_ms < self.flag_ms)
            && self.score(crossing.slot).finish_ms.is_none()
    }

    /// Process all lap crossings for one step together. Assignment order
    /// can differ from crossing order. Each car can cross at most once.
    pub(super) fn record(&mut self, laps: &[Finish]) {
        let previous = self.leading_laps;
        for lap in laps {
            let score = &mut self.slots[usize::from(lap.slot - 1)];
            score.completed += 1;
            self.leading_laps = self.leading_laps.max(score.completed);
            if lap.valid {
                score.best_ms = Some(
                    score
                        .best_ms
                        .map_or(lap.elapsed_ms, |t| t.min(lap.elapsed_ms)),
                );
            }
        }
        // Only a new distance record can start the race finish. A car
        // that catches up to the lead lap has not passed the leader.
        if self.race && self.winner_ms.is_none() && self.leading_laps > previous {
            self.winner_ms = laps
                .iter()
                .filter(|lap| self.score(lap.slot).completed == self.leading_laps)
                .map(|lap| lap.finish_ms)
                .min()
                .filter(|&time| time >= self.flag_ms);
        }
        let threshold = if self.race {
            self.winner_ms
        } else {
            Some(self.flag_ms)
        };
        if let Some(time) = threshold {
            for lap in laps.iter().filter(|lap| lap.finish_ms >= time) {
                self.slots[usize::from(lap.slot - 1)].finish_ms = Some(lap.finish_ms);
            }
        }
    }

    pub(super) fn results(&self, now: u64, entries: &[Entry]) -> Vec<Row> {
        if now < self.end_tick {
            return Vec::new();
        }
        let mut rows: Vec<_> = entries
            .iter()
            .map(|e| Row {
                number: e.number,
                slot: e.slot,
                score: self.score(e.slot),
            })
            .collect();
        if self.race {
            rows.sort_unstable_by_key(|r| {
                (
                    r.score.finish_ms.is_none(),
                    Reverse(r.score.completed),
                    r.score.finish_ms,
                    r.slot,
                )
            });
        } else {
            rows.sort_unstable_by_key(|r| (r.score.best_ms.is_none(), r.score.best_ms, r.slot));
        }
        rows
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lap(slot: u8, finish_ms: u64) -> Finish {
        Finish {
            slot,
            number: 100 + u16::from(slot),
            finish_ms,
            elapsed_ms: 30_000,
            sectors_ms: [10_000; 3],
            valid: true,
        }
    }

    fn order(field: &Closing) -> Vec<u8> {
        let entries = [24, 4, 8, 3, 1].map(|slot| Entry {
            slot,
            number: 100 + u16::from(slot),
        });
        field
            .results(field.end_tick, &entries)
            .iter()
            .map(|row| row.slot)
            .collect()
    }

    #[test]
    fn use_the_distance_of_the_remaining_leader_after_retirement() {
        let mut race = Closing::new(1_000, Some(65_000), Some(100_000), true)
            .unwrap()
            .unwrap();
        race.record(&[lap(4, 30_000), lap(8, 34_000)]);
        race.record(&[lap(4, 60_000)]);
        race.remove(4);
        race.record(&[lap(8, 68_000)]);
        assert_eq!(race.score(8).finish_ms, Some(68_000));
    }

    #[test]
    fn a_lapped_car_can_cross_on_either_side_of_the_winner_in_one_step() {
        let mut race = Closing::new(1_000, Some(65_000), Some(100_000), true)
            .unwrap()
            .unwrap();
        race.record(&[lap(8, 35_001), lap(4, 35_001)]);
        // Slot 3 crosses before the winner. It must drive one more lap.
        race.record(&[
            lap(24, 65_002),
            lap(8, 65_001),
            lap(3, 65_000),
            lap(4, 65_001),
        ]);
        assert_eq!(race.score(3).finish_ms, None);
        assert_eq!(race.score(24).finish_ms, Some(65_002));
        race.record(&[lap(3, 95_000)]);
        assert_eq!(order(&race), [4, 8, 3, 24, 1]);
    }

    #[test]
    fn the_leader_crosses_before_the_flag_in_the_same_step_as_another_car() {
        let mut race = Closing::new(1_000, Some(35_001), Some(90_000), true)
            .unwrap()
            .unwrap();
        race.record(&[lap(4, 35_002), lap(8, 35_000)]);
        assert_eq!(race.winner_ms, None);
        assert_eq!(race.score(4).finish_ms, None);
        race.record(&[Finish {
            valid: false,
            ..lap(4, 65_002)
        }]);
        assert_eq!(race.winner_ms, Some(65_002));
        assert_eq!(race.score(4).completed, 2);
    }

    #[test]
    fn a_new_occupant_does_not_keep_the_best_time_and_a_cut_cannot_set_one() {
        let mut pits = Closing::new(0, Some(50_000), Some(90_000), false)
            .unwrap()
            .unwrap();
        pits.record(&[lap(4, 40_000), lap(3, 40_000), lap(8, 40_000)]);
        pits.remove(3);
        assert_eq!(pits.score(3).completed, 0);
        pits.record(&[Finish {
            valid: false,
            ..lap(24, 50_000)
        }]);
        assert_eq!(pits.score(24).finish_ms, Some(50_000));
        assert_eq!(pits.score(24).best_ms, None);
        assert_eq!(order(&pits), [4, 8, 1, 3, 24]);
    }
}
