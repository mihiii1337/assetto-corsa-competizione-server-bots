//! Count two complete laps per car after the green signal.

use crate::timing::Lap;

#[derive(Debug, Clone, Eq, PartialEq)]
pub struct Row {
    pub slot: u8,
    pub laps: [Lap; 2],
    pub elapsed_ms: u64,
    pub gap_ms: u64,
}

pub(super) struct Classification {
    green_ms: u64,
    laps: [[Option<Lap>; 2]; 24],
}

impl Classification {
    pub(super) fn new(green_ms: u64) -> Self {
        Self {
            green_ms,
            laps: [[None; 2]; 24],
        }
    }

    pub(super) fn record(&mut self, lap: Lap) -> Result<(), String> {
        let slot = usize::from(lap.slot);
        if !(1..=self.laps.len()).contains(&slot) {
            return Err(format!("invalid race slot {slot}"));
        }
        let [first, second] = &mut self.laps[slot - 1];
        if lap.start_ms <= self.green_ms || second.is_some() {
            return Ok(());
        }
        let total = lap.sectors_ms.into_iter().try_fold(0_u64, u64::checked_add);
        if lap.invalid.is_some()
            || lap.finish_ms <= lap.start_ms
            || lap.sectors_ms.contains(&0)
            || total != Some(lap.elapsed_ms())
        {
            return Err(format!("invalid race lap for slot {slot}"));
        }
        if let Some(previous) = first {
            if previous.finish_ms != lap.start_ms {
                return Err(format!("race laps are not consecutive for slot {slot}"));
            }
            *second = Some(lap);
        } else {
            *first = Some(lap);
        }
        Ok(())
    }

    pub(super) fn complete(&self) -> bool {
        self.laps.iter().all(|laps| laps[1].is_some())
    }

    pub(super) fn laps(&self, slot: u8) -> [Option<Lap>; 2] {
        self.laps[usize::from(slot - 1)]
    }

    pub(super) fn standings(&self) -> Result<Vec<Row>, String> {
        let mut rows = Vec::with_capacity(self.laps.len());
        for (index, &laps) in self.laps.iter().enumerate() {
            let [Some(first), Some(second)] = laps else {
                return Err(format!("slot {} did not finish two laps", index + 1));
            };
            rows.push(Row {
                slot: first.slot,
                laps: [first, second],
                elapsed_ms: second.finish_ms - self.green_ms,
                gap_ms: 0,
            });
        }
        rows.sort_by_key(|row| (row.laps[1].finish_ms, row.slot));
        let winner_ms = rows[0].elapsed_ms;
        for row in &mut rows {
            row.gap_ms = row.elapsed_ms - winner_ms;
        }
        Ok(rows)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::timing::Invalidation;

    fn lap(slot: u8, start_ms: u64) -> Lap {
        Lap {
            slot,
            start_ms,
            finish_ms: start_ms + 300,
            sectors_ms: [100; 3],
            invalid: None,
        }
    }

    #[test]
    fn exclude_formation_and_keep_the_first_two_race_laps() {
        let mut race = Classification::new(500);
        for slot in 1..=24 {
            let start = if slot == 1 { 500 } else { 450 };
            race.record(lap(slot, start)).unwrap();
            race.record(lap(slot, start + 300)).unwrap();
        }
        assert!(!race.complete());
        assert!(race.standings().is_err());
        for slot in (1..=24).rev() {
            let start = if slot == 1 { 1100 } else { 1050 };
            race.record(lap(slot, start)).unwrap();
        }
        assert!(race.complete());
        let rows = race.standings().unwrap();
        assert_eq!(rows.len(), 24);
        assert_eq!(rows[0].laps, [lap(2, 750), lap(2, 1050)]);
        assert_eq!((rows[0].elapsed_ms, rows[0].gap_ms), (850, 0));
        assert_eq!((rows[1].slot, rows[1].gap_ms), (3, 0));
        assert_eq!((rows[23].slot, rows[23].gap_ms), (1, 50));
        race.record(lap(2, 1350)).unwrap();
        assert_eq!(race.standings().unwrap(), rows);
    }

    #[test]
    fn reject_bad_slots_invalid_laps_and_breaks_in_timing() {
        let mut race = Classification::new(10);
        for slot in [0, 25] {
            assert!(race.record(lap(slot, 20)).is_err());
        }
        let first = lap(1, 20);
        let cut = Lap {
            invalid: Some(Invalidation::Cut),
            ..first
        };
        let bad_split = Lap {
            sectors_ms: [100, 100, 99],
            ..first
        };
        assert!(race.record(cut).is_err());
        assert!(race.record(bad_split).is_err());
        race.record(first).unwrap();
        assert!(race.record(first).is_err());
        assert!(race.record(lap(1, 321)).is_err());
        race.record(lap(1, 320)).unwrap();
    }
}
