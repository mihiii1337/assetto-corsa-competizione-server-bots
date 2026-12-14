//! Single-threaded scheduler for one shared 400 Hz game world.
//! Every due tick is executed in order, including while catching up.
use std::{
    thread,
    time::{Duration, Instant},
};

const HZ: f64 = 400.0;
const PERIOD: f64 = 1.0 / HZ;
const MAX_DEBT: i64 = 800;

#[repr(C)]
#[derive(Default)]
pub struct Turn {
    tick: u64,
    now: f64,
    owed: i64,
    longest: i64,
    peaks: u64,
    publish: u8,
    report: u8,
    expired: u8,
}

struct Clock {
    start: f64,
    first: u64,
    last_publish: f64,
    last_report: f64,
    longest: i64,
    peaks: u64,
    behind: bool,
}
impl Clock {
    fn turn(&mut self, tick: u64, now: f64) -> Turn {
        let due = ((now - self.start) / PERIOD) as i64;
        let owed = due - (tick - self.first) as i64;
        self.longest = self.longest.max(owed);
        if owed > 100 && !self.behind {
            self.peaks += 1;
            self.behind = true;
        } else if owed <= 40 {
            self.behind = false;
        }
        let publish = now - self.last_publish >= 0.03;
        let report = now - self.last_report >= 2.0;
        if publish {
            self.last_publish = now;
        }
        if report {
            self.last_report = now;
        }
        Turn {
            tick,
            now,
            owed,
            longest: self.longest,
            peaks: self.peaks,
            publish: publish.into(),
            report: report.into(),
            expired: (owed > MAX_DEBT).into(),
        }
    }
}

type Poll = unsafe extern "C" fn() -> i32;
type Service = unsafe extern "C" fn(*const Turn) -> i32;

/// Callbacks borrow the single simulation thread for the duration of this call.
/// Negative callback results indicate a saved host exception, positive means orderly stop.
#[no_mangle]
pub extern "C" fn bridge_run_clock(
    first: u64,
    count: u64,
    start: f64,
    at_entry: f64,
    poll: Option<Poll>,
    service: Option<Service>,
) -> i32 {
    let (Some(poll), Some(service), Some(end)) = (poll, service, first.checked_add(count)) else {
        return -1;
    };
    if !start.is_finite() || !at_entry.is_finite() || at_entry < start || end > i64::MAX as u64 {
        return -1;
    }
    let origin = Instant::now();
    let mut clock = Clock {
        start,
        first,
        last_publish: 0.0,
        last_report: 0.0,
        longest: 0,
        peaks: 0,
        behind: false,
    };
    let mut tick = first;
    while tick < end {
        let result = unsafe { poll() };
        if result != 0 {
            return result;
        }
        let turn = clock.turn(tick, at_entry + origin.elapsed().as_secs_f64());
        let result = unsafe { service(&turn) };
        if result != 0 {
            return result;
        }
        if turn.expired != 0 {
            return -2;
        }
        if turn.owed > 0 {
            tick += 1;
        } else {
            thread::sleep(Duration::from_millis(1));
        }
    }
    0
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn due_ticks_timers_and_recoverable_debt() {
        let mut clock = Clock {
            start: 20.,
            first: 960,
            last_publish: 0.,
            last_report: 0.,
            longest: 0,
            peaks: 0,
            behind: false,
        };
        let first = clock.turn(960, 20.);
        assert_eq!((first.owed, first.publish, first.report), (0, 1, 1));
        let busy = clock.turn(960, 20.5);
        assert_eq!((busy.owed, busy.peaks, busy.expired), (200, 1, 0));
        assert_eq!(clock.turn(961, 20.5).publish, 0);
        assert_eq!(clock.turn(1120, 20.5).owed, 40);
        let limit = clock.turn(1160, 22.5);
        assert_eq!(
            (limit.owed, limit.expired, limit.report, limit.peaks),
            (800, 0, 1, 2)
        );
        let late = clock.turn(1160, 22.51);
        assert!(late.owed > 800 && late.expired == 1);
        assert_eq!(late.longest, late.owed);
    }
}
