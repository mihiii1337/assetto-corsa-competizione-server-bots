//! Pace a bounded command against one monotonic clock. Each reply contains
//! exactly the reports that a manual advance of the same length would give.
use super::{write_line, Active, Reports, HZ};
use serde_json::json;
use std::{
    io::{self, Write},
    thread,
    time::{Duration, Instant},
};

const INTERVAL: u32 = 12;
const MAX_TICKS: u32 = HZ * 60;

pub(super) fn validate(active: &Active<'_>, epoch: u64, ticks: u32) -> Result<u32, String> {
    let session = active.session();
    session.check(epoch)?;
    if !(1..=MAX_TICKS).contains(&ticks) {
        return Err(format!("Request 1 to {MAX_TICKS} ticks for drive."));
    }
    // Clip the command before setting any deadlines. The last reply can
    // end right on the session limit, including a partial interval.
    match &session.closing {
        Some(limit) => {
            let tick = match active {
                Active::Race(w) => w.tick(),
                Active::Pits(_, w) => w.field.tick(),
            };
            limit.batch(tick, ticks)
        }
        None => Ok(ticks),
    }
}

pub(super) fn run(
    active: &mut Active<'_>,
    ticks: u32,
    reports: Reports,
    output: &mut impl Write,
) -> io::Result<()> {
    let start = Instant::now();
    stream(active, ticks, reports, output, |deadline| {
        if let Some(delay) = deadline.checked_sub(start.elapsed()) {
            thread::sleep(delay);
        }
    })
}

fn stream(
    active: &mut Active<'_>,
    ticks: u32,
    reports: Reports,
    output: &mut impl Write,
    mut wait_until: impl FnMut(Duration),
) -> io::Result<()> {
    let epoch = active.session().epoch;
    let mut done = 0;
    while done < ticks {
        let steps = INTERVAL.min(ticks - done);
        // Use the manual path, including its check for pending traffic.
        // Report a rejected batch immediately, before any wait.
        if let Err(error) = active.advance(epoch, steps, None) {
            return write_line(output, &json!({"ok":false,"error":error,"driveEnd":true}));
        }
        done += steps;
        let mut reply = active.reply(reports);
        reply.fields["driveEnd"] = (done == ticks).into();
        let deadline = Duration::from_secs(u64::from(done)) / HZ;
        wait_until(deadline);
        write_line(output, &reply)?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::independent::{Entry, Worker};
    use serde_json::Value;
    use server_bots_sim::race::ClosedCourse;
    use std::io::BufRead;

    fn grid(course: &ClosedCourse) -> Active<'_> {
        let cars = vec![
            Entry {
                number: 720,
                slot: 24,
            },
            Entry { number: 6, slot: 3 },
        ];
        let mut worker = Worker::new(course, cars, 1, u32::MAX - 44_999, 3000, 7000).unwrap();
        worker.sample_motion(17).unwrap();
        worker.collect_timing(100_000, 110_000).unwrap();
        // Drive across clock wrap, both lap finishes and unaligned samples.
        for _ in 0..35 {
            worker.advance(1, 400).unwrap();
        }
        Active::Race(Box::new(worker))
    }

    #[test]
    fn a_minute_has_two_thousand_deadlines_and_preserves_every_report() {
        let course = ClosedCourse::mixed().unwrap();
        let mut active = grid(&course);
        let ticks = validate(&active, 1, 24_000).unwrap();
        let mut deadlines = Vec::new();
        let mut output = Vec::new();
        let reports = Reports {
            lines: true,
            timing_frames: true,
            ..Reports::default()
        };
        stream(&mut active, ticks, reports, &mut output, |t| {
            deadlines.push(t)
        })
        .unwrap();
        assert_eq!(deadlines.len(), 2000);
        let mut reference = grid(&course);
        let mut laps = 0;
        let mut lap_frames = 0;
        let mut crossings = 0;
        let mut replies = output.lines();
        for (index, deadline) in deadlines.into_iter().enumerate() {
            assert_eq!(deadline, Duration::from_millis(30 * (index + 1) as u64));
            let mut reply: Value = serde_json::from_str(&replies.next().unwrap().unwrap()).unwrap();
            assert_eq!(
                reply.as_object_mut().unwrap().remove("driveEnd"),
                Some(json!(index == 1999))
            );
            reference.advance(1, 12, None).unwrap();
            assert_eq!(
                reply,
                serde_json::to_value(reference.reply(reports)).unwrap()
            );
            laps += reply["laps"].as_array().unwrap().len();
            lap_frames += reply["timingFrames"]
                .as_array()
                .unwrap()
                .iter()
                .filter(|frame| frame["sector"] == 3)
                .count();
            crossings += reply["crossings"].as_array().unwrap().len();
        }
        assert!(replies.next().is_none());
        assert_eq!(laps, 2);
        assert_eq!(lap_frames, laps);
        assert!(crossings > laps);
    }

    #[test]
    fn a_closed_output_stops_the_next_batch() {
        struct Closed;
        impl Write for Closed {
            fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
                Ok(bytes.len())
            }

            fn flush(&mut self) -> io::Result<()> {
                Err(io::ErrorKind::BrokenPipe.into())
            }
        }
        let course = ClosedCourse::mixed().unwrap();
        let mut active = grid(&course);
        let mut deadlines = Vec::new();
        let error = stream(&mut active, 25, Reports::default(), &mut Closed, |t| {
            deadlines.push(t)
        })
        .unwrap_err();
        assert_eq!(error.kind(), io::ErrorKind::BrokenPipe);
        assert_eq!(deadlines, [Duration::from_millis(30)]);
        assert_eq!(active.reply(Reports::default()).fields["tick"], 14_012);
    }
}
