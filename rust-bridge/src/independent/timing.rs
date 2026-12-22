//! Collect completed sectors from a successful local batch in memory.
use super::{Entry, LineReport, TimingStats, Worker};
use crate::schedule::{relative, Schedule, Session};

/// One accepted sector, with a lap record after sector 3.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TimingFrame {
    pub entry: Entry,
    /// The sector number in the line report, from 1 to 3.
    pub sector: u8,
    bytes: [u8; 29],
    len: usize,
}

impl TimingFrame {
    /// The same 14 or 29 bytes that the preview timing writer produces.
    pub fn bytes(&self) -> &[u8] {
        &self.bytes[..self.len]
    }
}

/// Separate submission state for each assigned car. The collector belongs
/// to one field session and has no connection to a server.
pub struct TimingCollector {
    origin: u32,
    end_ms: u32,
    session: Session,
    occupants: Vec<(Entry, TimingStats)>,
    frames: Vec<TimingFrame>,
}

impl TimingCollector {
    pub(super) fn new(
        origin: u32,
        kind: u8,
        open_ms: u32,
        flag_ms: u32,
        end_ms: u32,
        entries: &[Entry],
    ) -> Result<Self, String> {
        // The preview clock uses a signed difference from the green signal.
        if !(open_ms < flag_ms && flag_ms < end_ms && end_ms - open_ms <= 1 << 31) {
            return Err("Set the flag after release or green. Set the end after the flag and within 2147483648 ms of release or green.".into());
        }
        let time = |ms| f64::from(origin) + f64::from(ms);
        let clock = Schedule {
            kind,
            present: 0x38,
            bounds: [0., 0., 0., time(open_ms), time(flag_ms), time(end_ms), 0.],
            ..Schedule::default()
        };
        Ok(Self::with_clock(origin, clock, entries))
    }

    // Use the approved clock, including the original release reference and
    // race index. The writer compares the three deadlines in one time frame.
    pub(super) fn from_server(origin: u32, mut clock: Schedule, entries: &[Entry]) -> Self {
        let start = f64::from(origin);
        for bound in &mut clock.bounds[3..=5] {
            *bound = start + relative(*bound, start);
        }
        Self::with_clock(origin, clock, entries)
    }

    // Keep the sector data, counters and current lap for each car.
    pub(super) fn extend_end(&mut self, end: f64) {
        self.end_ms = end.ceil() as u32;
        self.session.schedule.bounds[5] = f64::from(self.origin) + end;
    }

    fn with_clock(origin: u32, clock: Schedule, entries: &[Entry]) -> Self {
        let mut session = Session::default();
        session.update(clock);
        // Only the reports contain integer milliseconds. Keep the exact
        // boundaries in the schedule for the preview acceptance checks.
        let end_ms = (clock.bounds[5] - f64::from(origin)).ceil() as u32;
        let mut collector = Self {
            origin,
            end_ms,
            session,
            occupants: Vec::with_capacity(entries.len()),
            frames: Vec::new(),
        };
        collector.assign(entries);
        collector
    }

    /// All accepted records in the last successful batch, in crossing order.
    /// An assignment change clears these records.
    pub fn frames(&self) -> &[TimingFrame] {
        &self.frames
    }

    /// Cumulative measurements and accepted records for this occupant.
    pub fn stats(&self, entry: Entry) -> Option<&TimingStats> {
        self.occupants
            .iter()
            .find(|(e, _)| *e == entry)
            .map(|(_, t)| t)
    }

    pub(super) fn assign(&mut self, entries: &[Entry]) {
        self.frames.clear();
        self.occupants.retain(|(e, _)| entries.contains(e));
        for &entry in entries {
            if self.stats(entry).is_none() {
                self.occupants.push((entry, TimingStats::default()));
            }
        }
    }

    pub(super) fn formation_starts(&mut self, starts: impl Iterator<Item = (u8, u64)>) {
        for (slot, ms) in starts {
            if let Some((_, times)) = self.occupants.iter_mut().find(|(e, _)| e.slot == slot) {
                times.remember_start(&self.session, i64::from(self.origin) + ms as i64);
            }
        }
    }

    pub(super) fn publish(&mut self, reports: &[LineReport]) {
        self.frames.clear();
        let closed = Session::default();
        for report in reports {
            let Some(c) = report.completed_sector(self.origin, self.session.schedule.kind == 10)
            else {
                continue;
            };
            let entry = Entry {
                number: report.number,
                slot: report.slot,
            };
            let Some((_, times)) = self.occupants.iter_mut().find(|(e, _)| *e == entry) else {
                continue;
            };
            let mut bytes = [0; 29];
            // Keep measuring after the end. Do not reopen the window
            // when the clock wraps on an unrestricted run.
            let session = if report.time_ms < u64::from(self.end_ms) {
                &self.session
            } else {
                &closed
            };
            let len = times.record(session, &c, &mut bytes);
            if len > 0 {
                self.frames.push(TimingFrame {
                    entry,
                    sector: report.sector,
                    bytes,
                    len,
                });
            }
        }
    }
}

impl Worker<'_> {
    /// Enable timing for a local grid before the first step. Specify
    /// offsets from grid entry in milliseconds. This window applies
    /// only to accepted records. The field and measurements can continue.
    pub fn collect_timing(&mut self, flag_ms: u32, end_ms: u32) -> Result<(), String> {
        if self.server.is_some() {
            return Err("Use the server schedule for this race.".into());
        }
        if self.tick() != 0 {
            return Err("Enable timing before the first step.".into());
        }
        let start = self.session.start_ms;
        let green = (self.schedule.bounds[3] as u32).wrapping_sub(start);
        self.session.timing = Some(TimingCollector::new(
            start,
            10,
            green,
            flag_ms,
            end_ms,
            &self.session.entries,
        )?);
        Ok(())
    }

    /// Read the last accepted records and current totals. Server races
    /// enable the collector when a schedule supplies both finish times.
    pub fn timing(&self) -> Option<&TimingCollector> {
        self.session.timing.as_ref()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        clock,
        independent::{Crossing, Invalidation},
    };

    const CAR: Entry = Entry {
        number: 720,
        slot: 24,
    };
    const ORIGIN: u32 = u32::MAX - 399;

    fn report(car: Entry, sector: u8, start: u64, invalid: Option<Invalidation>) -> LineReport {
        let mut splits_ms = [0; 3];
        splits_ms[..usize::from(sector)].fill(100);
        LineReport::new(
            car.number,
            ORIGIN,
            Crossing {
                slot: car.slot,
                sector,
                start_ms: start,
                time_ms: start + u64::from(sector) * 100,
                splits_ms,
                invalid,
            },
        )
    }

    #[test]
    fn keep_a_partial_lap_across_the_original_race_deadline_and_wrap() {
        let mut timing = TimingCollector::new(ORIGIN, 10, 100, 300, 450, &[CAR]).unwrap();
        timing.publish(&[report(CAR, 1, 200, None), report(CAR, 2, 200, None)]);
        assert_eq!(timing.frames().len(), 2);
        timing.extend_end(550.);
        timing.publish(&[report(CAR, 3, 200, None)]);
        assert_eq!(timing.frames().len(), 1);
        assert_eq!(timing.stats(CAR).unwrap().laps, 1);
        timing.publish(&[report(CAR, 1, 500, None)]);
        assert!(timing.frames().is_empty());
    }

    #[test]
    fn both_sources_produce_identical_bytes_counts_and_verdicts() {
        for (reason, invalid) in [
            (1, None),
            (4, Some(Invalidation::Cut)),
            (5, Some(Invalidation::Pit)),
        ] {
            let mut timing = TimingCollector::new(ORIGIN, 4, 100, 500, 1_000, &[CAR]).unwrap();
            let mut preview = TimingStats::default();
            // The first lap crosses clock wrap. The second starts at the flag.
            for start in [200, 500] {
                for sector in 1..=3 {
                    let line = report(CAR, sector, start, invalid);
                    let mut bytes = Vec::new();
                    preview.crossing(
                        &timing.session,
                        clock::Crossing {
                            sector: u32::from(sector - 1),
                            reason,
                            stamp: i64::from(ORIGIN) + line.time_ms as i64,
                            splits: line.splits_ms.map(|v| v as i64),
                        },
                        &mut bytes,
                    );
                    timing.publish(&[line]);
                    if start == 200 {
                        assert_eq!(timing.frames().len(), 1);
                        assert_eq!(timing.frames()[0].bytes(), bytes);
                        assert_eq!(bytes[8..12], line.stamp_ms.to_le_bytes());
                    } else {
                        assert!(bytes.is_empty() && timing.frames().is_empty());
                    }
                }
            }
            let local = timing.stats(CAR).unwrap();
            for t in [local, &preview] {
                assert_eq!((t.sectors, t.laps, t.measured), (3, 1, 2));
                assert_eq!((t.eligible, t.last), (u32::from(reason == 1), Some(300)));
            }
            assert_eq!(local.verdict, preview.verdict);
        }
    }

    #[test]
    fn no_split_or_measurement_transfers_to_a_new_occupant() {
        let other = Entry { number: 6, slot: 2 };
        let replacement = Entry {
            number: 28,
            slot: CAR.slot,
        };
        let mut timing = TimingCollector::new(ORIGIN, 10, 100, 500, 1_000, &[CAR, other]).unwrap();
        let split = |car, sector| report(car, sector, 200, None);
        timing.publish(&[split(other, 1), split(CAR, 1)]);
        assert_eq!(timing.frames().len(), 2);
        timing.assign(&[other, replacement]);
        assert!(timing.frames().is_empty());
        assert!(timing.stats(CAR).is_none());
        timing.publish(&[
            split(CAR, 2),
            split(replacement, 2),
            split(other, 2),
            split(other, 3),
        ]);
        assert_eq!(timing.frames().len(), 2);
        assert!(timing.frames().iter().all(|f| f.entry == other));
        assert_eq!(timing.stats(other).unwrap().laps, 1);
        assert_eq!(timing.stats(replacement).unwrap().sectors, 0);
    }

    #[test]
    fn keep_fractional_deadlines_across_wrap_for_integer_sector_times() {
        let origin = u32::MAX - 2_999;
        let mut timing = TimingCollector::from_server(
            origin,
            Schedule {
                bounds: [-3000., -2500., -2000., -1500.75, 1.25, 2.25, 0.],
                present: 63,
                index: 19,
                kind: 10,
            },
            &[CAR],
        );
        assert_eq!(timing.session.schedule.index, 19);
        let t = f64::from(origin);
        assert_eq!(
            timing.session.schedule.bounds[3..=5],
            [t + 1499.25, t + 3001.25, t + 3002.25]
        );
        assert_eq!(timing.end_ms, 3003);
        let sector = |end: u64| {
            let mut line = report(CAR, 1, end - 100, None);
            line.stamp_ms = origin.wrapping_add(end as u32);
            line
        };
        timing.publish(&[sector(1599), sector(1600), sector(3002), sector(3003)]);
        let stamps: Vec<_> = timing
            .frames()
            .iter()
            .map(|f| u32::from_le_bytes(f.bytes()[8..12].try_into().unwrap()))
            .collect();
        assert_eq!(stamps, [origin.wrapping_add(1600), 2]);
    }

    #[test]
    fn the_end_is_exclusive_even_after_a_full_clock_wrap() {
        let mut timing = TimingCollector::new(ORIGIN, 10, 100, 400, 500, &[CAR]).unwrap();
        for start in [200, (1_u64 << 32) + 200] {
            timing.publish(&[1, 2, 3].map(|s| report(CAR, s, start, None)));
            assert_eq!(timing.frames().len(), if start == 200 { 2 } else { 0 });
        }
        let stats = timing.stats(CAR).unwrap();
        assert_eq!((stats.measured, stats.laps), (2, 0));
    }
}
