//! Exercise the same timing checks as the preview with an in-memory buffer.
use super::{Finish, Invalidation, LineReport};
use crate::schedule::{self, Schedule, Session, Submission};
use serde::{Serialize, Serializer};
use std::io;

pub(super) fn write_reason<S: Serializer>(
    reason: &Option<Invalidation>,
    serializer: S,
) -> Result<S::Ok, S::Error> {
    reason
        .map(|v| match v {
            Invalidation::Cut => "cut",
            Invalidation::Pit => "pit",
        })
        .serialize(serializer)
}

impl LineReport {
    // A first pass over the start line has no sector to submit. Keep
    // the monotonic time until the shared writer wraps it to 32 bits.
    fn completed_sector(&self, origin: u32, race: bool) -> Option<schedule::Crossing> {
        let index = self.sector.checked_sub(1)?;
        let millis = match index {
            0 | 1 => self.splits_ms[usize::from(index)],
            2 => self.time_ms.checked_sub(self.start_ms)?,
            _ => return None,
        };
        Some(schedule::Crossing {
            stamp: i64::from(origin).checked_add(i64::try_from(self.time_ms).ok()?)?,
            millis: i32::try_from(millis).ok()?,
            splits: self.splits_ms.map(|v| i32::try_from(v).unwrap_or(-1)),
            index,
            flags: match self.invalid {
                None => 0,
                Some(Invalidation::Cut) => 1,
                Some(Invalidation::Pit) => 2,
            },
            race: race.into(),
        })
    }
}

/// Check the first lap of the standalone self-test. Give the timing
/// consumer a complete test schedule. This test has no fixed end time.
pub(super) fn check_lap(origin: u32, reports: &[LineReport], lap: &Finish) -> io::Result<()> {
    let error = || io::Error::other("The field timing self-test failed.");
    let [start, first, second, finish] = reports else {
        return Err(error());
    };
    if [start.sector, first.sector, second.sector, finish.sector] != [0, 1, 2, 3]
        || start.stamp_ms <= finish.stamp_ms
        || !lap.valid
        || finish.time_ms != lap.finish_ms
        || finish.splits_ms != lap.sectors_ms
        || reports.iter().any(|r| {
            (r.number, r.slot) != (lap.number, lap.slot) || !r.valid || r.start_ms != start.time_ms
        })
    {
        return Err(error());
    }
    let mut session = Session::default();
    let t = f64::from(origin);
    session.update(Schedule {
        kind: 10,
        present: 0x38,
        bounds: [0., 0., 0., t + 15_000., t + 150_000., t + 160_000., 0.],
        ..Schedule::default()
    });
    let mut previous = Submission::default();
    for report in &reports[1..] {
        let c = report.completed_sector(origin, true).ok_or_else(error)?;
        let mut next = Submission::default();
        let mut frame = [0; 29];
        let len = schedule::bridge_submission(&session, &previous, &c, &mut next, &mut frame);
        let expected = if report.sector == 3 { 29 } else { 14 };
        if len != expected
            || frame[8..12] != report.stamp_ms.to_le_bytes()
            || (report.sector == 3 && u64::try_from(c.millis) != Ok(lap.elapsed_ms))
        {
            return Err(error());
        }
        previous = next;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::independent::Crossing;

    #[test]
    fn preserve_the_reason_and_skip_start_events() {
        for (invalid, flags) in [
            (None, 0),
            (Some(Invalidation::Cut), 1),
            (Some(Invalidation::Pit), 2),
        ] {
            let mut event = Crossing {
                slot: 2,
                time_ms: 1_000,
                start_ms: 1_000,
                sector: 0,
                splits_ms: [0; 3],
                invalid,
            };
            let report = |c| LineReport::new(6, u32::MAX, c);
            assert!(report(event).completed_sector(u32::MAX, false).is_none());
            event.sector = 1;
            event.time_ms += 100;
            event.splits_ms[0] = 100;
            let c = report(event).completed_sector(u32::MAX, false).unwrap();
            assert_eq!((c.index, c.millis, c.flags, c.race), (0, 100, flags, 0));
            assert_eq!(c.stamp, i64::from(u32::MAX) + 1_100);
            assert_eq!(report(event).valid, invalid.is_none());
            let value = serde_json::to_value(report(event)).unwrap();
            assert_eq!(
                value["invalid"].as_str(),
                [None, Some("cut"), Some("pit")][usize::from(flags)]
            );
        }
    }
}
