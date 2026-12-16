//! One timing state for one car. Both drivers use the same submission checks.
use crate::schedule::{self, Session, Submission};

/// The latest measurement includes laps that failed the submission checks.
/// The sector, lap and eligible counts include accepted records only.
#[derive(Default)]
pub struct Times {
    proposed: Submission,
    pub sectors: u32,
    pub laps: u32,
    pub eligible: u32,
    pub measured: u32,
    pub last: Option<i32>,
    pub verdict: Option<&'static str>,
    #[cfg(feature = "game")]
    pub(crate) issue: Option<crate::clock::LapIssue>,
}
impl Times {
    #[cfg(any(feature = "game", test))]
    pub(crate) fn crossing(
        &mut self,
        session: &Session,
        c: crate::clock::Crossing,
        tx: &mut Vec<u8>,
    ) {
        let splits = c.splits.map(|n| i32::try_from(n).unwrap_or(-1));
        let flags = match c.reason {
            1 => 0,
            4 => 1,
            _ => 2,
        };
        let millis = if c.sector == 2 {
            let Ok(ms) = i32::try_from(c.splits.iter().sum::<i64>()) else {
                return;
            };
            ms
        } else {
            splits[c.sector as usize]
        };
        let cross = schedule::Crossing {
            stamp: c.stamp,
            millis,
            splits,
            index: c.sector as u8,
            flags,
            race: (session.schedule.kind == 10).into(),
        };
        let mut frame = [0; 29];
        let n = self.record(session, &cross, &mut frame);
        tx.extend_from_slice(&frame[..n]);
    }

    pub(crate) fn record(
        &mut self,
        session: &Session,
        c: &schedule::Crossing,
        frame: &mut [u8; 29],
    ) -> usize {
        // A completed lap is a measurement even if the session has ended.
        if c.index == 2 {
            self.last = Some(c.millis);
            self.measured += 1;
            self.verdict = Some(match c.flags {
                0 => "Eligible",
                1 => "Invalid",
                _ => "Non-best",
            });
        }
        let mut next = Submission::default();
        let n = schedule::bridge_submission(session, &self.proposed, c, &mut next, frame);
        if n != 0 {
            self.proposed = next;
            self.sectors += 1;
            if c.index == 2 {
                self.laps += 1;
                self.eligible += u32::from(c.flags == 0);
            }
        }
        n as usize
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::schedule::Schedule;
    #[test]
    fn sector_and_lap_packets_are_ordered_and_non_best_laps_are_marked() {
        let mut s = Session::default();
        s.update(Schedule {
            kind: 4,
            index: 1,
            present: 127,
            bounds: [0., 0., 0., 100., 300000., 350000., 400000.],
        });
        for reason in [1, 4, 5] {
            let mut t = Times::default();
            let mut output = vec![];
            for sector in [0, 0, 1, 2] {
                let mut splits = [0; 3];
                splits[..=sector as usize].fill(35000);
                t.crossing(
                    &s,
                    crate::clock::Crossing {
                        stamp: 200 + (sector as i64 + 1) * 35000,
                        reason,
                        sector,
                        splits,
                    },
                    &mut output,
                );
            }
            assert_eq!(
                (output.len(), t.laps, t.eligible),
                (57, 1, u32::from(reason == 1))
            );
            assert_eq!(t.last, Some(105000));
            assert_eq!((t.sectors, t.measured), (3, 1));
            let verdict = match reason {
                1 => "Eligible",
                4 => "Invalid",
                _ => "Non-best",
            };
            assert_eq!(t.verdict, Some(verdict));
        }
    }

    #[test]
    fn a_rejected_lap_still_updates_the_measurement() {
        let mut t = Times::default();
        let mut out = vec![9];
        let mut lap = crate::clock::Crossing {
            sector: 2,
            stamp: 300,
            splits: [100; 3],
            reason: 4,
        };
        t.crossing(&Session::default(), lap, &mut out);
        assert_eq!(out, [9]);
        assert_eq!(
            (t.measured, t.last, t.verdict),
            (1, Some(300), Some("Invalid"))
        );
        assert_eq!((t.sectors, t.laps, t.eligible), (0, 0, 0));
        lap.splits[0] = i64::from(i32::MAX);
        t.crossing(&Session::default(), lap, &mut out);
        assert_eq!((t.measured, t.last), (1, Some(300)));
        assert_eq!(out, [9]);
    }
}
