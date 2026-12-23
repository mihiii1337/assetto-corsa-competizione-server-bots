//! Keep a fixed amount of timing data per connection. No packet data or addresses.
pub(super) const NATIVE_BATCH: u16 = 256;
use std::{
    fmt, io,
    time::{Duration, Instant},
};

#[derive(Default)]
pub(super) struct Reads {
    last_motion: Option<Instant>,
    last_poll: Option<Instant>,
    longest: Duration,
    largest: u16,
    prior: Option<(Instant, u32)>,
    interval: Option<(Duration, u32)>,
}

impl Reads {
    pub(super) fn beat(&mut self, now: Instant, stamp: u32) {
        self.interval = self.prior.replace((now, stamp)).and_then(|(time, old)| {
            let delta = stamp.wrapping_sub(old);
            // An older packet must not look like a delay of 49 days.
            (delta <= i32::MAX as u32).then_some((now.duration_since(time), delta))
        });
        self.longest = Duration::ZERO;
        self.largest = 0;
        self.last_poll = Some(now);
    }

    pub(super) fn poll(&mut self, now: Instant, count: u16, motion: bool) {
        if motion {
            self.last_motion = Some(now);
        }
        if let Some(previous) = self.last_poll.replace(now) {
            self.longest = self.longest.max(now.duration_since(previous));
        }
        self.largest = self.largest.max(count);
    }

    pub(super) fn timeout(&self, number: u16, now: Instant, last: Instant) -> io::Error {
        let age = now.duration_since(last).as_millis();
        let details = self.details(now, NATIVE_BATCH);
        let message = format!("Car #{number} received no UDP heartbeat for {age} ms. {details}");
        io::Error::new(io::ErrorKind::TimedOut, Report(message))
    }

    pub(super) fn details(&self, now: Instant, limit: u16) -> String {
        let gap = self.longest.as_millis();
        let batch = self.largest;
        let mut message = String::new();
        match self.last_motion {
            Some(t) => message.push_str(&format!(
                "Last motion packet {} ms ago. ",
                now.duration_since(t).as_millis()
            )),
            None => message.push_str("No motion packets. "),
        }
        message.push_str(&format!(
            "Maximum poll gap {gap} ms. Largest batch {batch}/{limit}."
        ));
        if let Some((local, server)) = self.interval {
            message.push_str(&format!(
                " Previous heartbeat interval {} ms locally and {server} ms on the server.",
                local.as_millis()
            ));
        }
        message
    }
}

// An OS write timeout is a different error. Do not show its text in the roster.
#[derive(Debug)]
struct Report(String);

impl fmt::Display for Report {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for Report {}

pub(crate) fn timeout_report(err: &io::Error) -> Option<&str> {
    Some(&err.get_ref()?.downcast_ref::<Report>()?.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn measure_the_last_pair_and_only_the_current_loss_window() {
        let start = Instant::now();
        let mut reads = Reads::default();
        reads.beat(start, u32::MAX - 499);
        reads.poll(start + Duration::from_millis(900), NATIVE_BATCH, true);
        let last = start + Duration::from_millis(1100);
        reads.beat(last, 500);
        for i in 1..=20 {
            reads.poll(last + Duration::from_millis(i * 500), 4, false);
        }
        let error = reads.timeout(42, last + Duration::from_secs(10), last);
        let report = timeout_report(&error).unwrap();
        assert_eq!(error.kind(), io::ErrorKind::TimedOut);
        assert!(report.contains("#42 received no UDP heartbeat for 10000 ms"));
        assert!(report.contains("Last motion packet 10200 ms ago"));
        assert!(report.contains("poll gap 500 ms"));
        assert!(report.contains("4/256"));
        assert!(report.contains("1100 ms locally and 1000 ms on the server"));
    }

    #[test]
    fn omit_missing_or_reordered_intervals_and_other_socket_errors() {
        let mut reads = Reads::default();
        for (i, stamp) in [800, 400].into_iter().enumerate() {
            let t = Instant::now() + Duration::from_secs(i as u64);
            reads.beat(t, stamp);
            let error = reads.timeout(17, t + Duration::from_secs(10), t);
            let report = timeout_report(&error).unwrap();
            assert!(!report.contains("interval"));
            assert!(report.contains("No motion packets"));
        }
        assert_eq!(
            timeout_report(&io::Error::new(io::ErrorKind::TimedOut, "other")),
            None
        );
    }
}
