//! Server-authoritative session boundaries and formation phases in the 32-bit game clock.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Schedule {
    pub(crate) bounds: [f64; 7],
    pub(crate) present: u8,
    pub(crate) index: u8,
    pub(crate) kind: u8,
}

impl Schedule {
    pub(crate) fn decode(raw: &[u8]) -> Option<Self> {
        if raw.first() != Some(&0x28) {
            return None;
        }
        let mut out = Self {
            index: *raw.get(1)?,
            ..Default::default()
        };
        let mut pos = 2;
        for i in 0..7 {
            let marker = *raw.get(pos)?;
            pos += 1;
            match marker {
                0 => (),
                1 => {
                    let v = f32::from_le_bytes(raw.get(pos..pos + 4)?.try_into().ok()?);
                    if !v.is_finite() {
                        return None;
                    }
                    out.bounds[i] = f64::from(v);
                    out.present |= 1 << i;
                    pos += 4;
                }
                _ => return None,
            }
        }
        if raw.len() != pos + 23 {
            return None;
        }
        out.kind = raw[pos + 18];
        Some(out)
    }

    pub(crate) fn phase(&self, now: f64) -> u32 {
        if self.kind != 10 {
            return 8;
        }
        for (i, &bound) in self.bounds.iter().enumerate() {
            if self.present & (1 << i) == 0 || relative(now, bound) < 0. {
                return i as u32;
            }
        }
        7
    }
}

pub(crate) fn relative(now: f64, start: f64) -> f64 {
    const HALF: f64 = 2147483648.;
    (now - start + HALF).rem_euclid(2. * HALF) - HALF
}

/// State is local to one formation. Late grid arrivals reuse the last
/// committed command, while a new race starts with a fresh release clock.
#[derive(Clone, Copy, Default)]
#[repr(C)]
pub struct Formation {
    release: f64,
    released: u8,
    pub mode: u8,
    pub command: u8,
}
impl Formation {
    pub(crate) fn next(
        &self,
        phase: u32,
        now: f64,
        delay: f64,
        close: f64,
        pole: f64,
    ) -> Option<Self> {
        if !now.is_finite() || !delay.is_finite() || delay < 0. || !(0.0..=1.).contains(&close) {
            return None;
        }
        let mut next = *self;
        if matches!(phase, 2 | 3) && self.released == 0 {
            next.release = now;
            next.released = 1;
        }
        (next.mode, next.command) = match phase {
            0 | 1 => (1, 0),
            2 => (2, 3),
            3 => {
                // A short formation can cross the lap boundary before close order.
                // Use the forward half of the lap from the close point.
                let reached = (0.0..=1.0).contains(&pole) && (pole - close).rem_euclid(1.0) < 0.5;
                let mode = if self.mode == 6 || reached { 6 } else { 5 };
                let command = if relative(now, next.release) < delay {
                    3
                } else {
                    2
                };
                (mode, command)
            }
            4..=7 => (1, 2),
            _ => return None,
        };
        Some(next)
    }
}
#[no_mangle]
pub extern "C" fn bridge_formation_targets(
    previous: &Formation,
    phase: u32,
    now: f64,
    delay: f64,
    close: f64,
    pole: f64,
    out: &mut Formation,
) -> i32 {
    match previous.next(phase, now, delay, close, pole) {
        Some(next) => {
            *out = next;
            0
        }
        None => crate::INVALID,
    }
}

#[repr(C)]
#[derive(Default)]
pub struct Session {
    pub(crate) schedule: Schedule,
    pub(crate) epoch: u64,
    pub(crate) initialized: u8,
    pub(crate) finished: u8,
    pub(crate) valid: u8,
}
impl Session {
    pub(crate) fn reset(&mut self, finished: bool) {
        self.epoch = self.epoch.wrapping_add(1);
        self.valid = 0;
        self.finished = u8::from(finished);
    }
    pub(crate) fn update(&mut self, s: Schedule) {
        if self.initialized == 0 || self.schedule.index != s.index || self.schedule.kind != s.kind {
            self.reset(false);
        }
        self.initialized = 1;
        self.schedule = s;
        if s.present == 0 {
            self.reset(false);
            return;
        }
        let [green, flag, end] = [s.bounds[3], s.bounds[4], s.bounds[5]];
        self.valid =
            u8::from(s.present & 0x38 == 0x38 && self.finished == 0 && green < flag && flag <= end);
    }
    pub(crate) fn accepts(&self, stamp: f64, start: Option<f64>, race: bool) -> bool {
        let s = &self.schedule;
        if self.valid == 0
            || if race {
                s.kind != 10
            } else {
                !matches!(s.kind, 0 | 4)
            }
        {
            return false;
        }
        let green = s.bounds[3];
        let end = s.bounds[5] - green;
        let last_start = if race { end } else { s.bounds[4] - green };
        (0. ..end).contains(&relative(stamp, green))
            && start.is_none_or(|v| (0. ..last_start).contains(&relative(v, green)))
    }
}

/// # Safety
/// `packet` and `output` must point to disjoint, valid buffers of the declared sizes.
#[no_mangle]
pub unsafe extern "C" fn bridge_schedule(
    packet: *const u8,
    len: usize,
    output: *mut Schedule,
) -> i32 {
    if packet.is_null() || len > 60 || output.is_null() {
        return -1;
    }
    match Schedule::decode(std::slice::from_raw_parts(packet, len)) {
        Some(schedule) => {
            output.write(schedule);
            0
        }
        None => -1,
    }
}
#[no_mangle]
pub extern "C" fn bridge_phase(s: &Schedule, now: f64) -> u32 {
    s.phase(now)
}
#[no_mangle]
pub extern "C" fn bridge_session_update(s: &mut Session, schedule: &Schedule) {
    s.update(*schedule);
}
#[no_mangle]
pub extern "C" fn bridge_session_reset(s: &mut Session, finished: u8) {
    s.reset(finished != 0);
}
#[no_mangle]
pub extern "C" fn bridge_session_accepts(
    s: &Session,
    stamp: f64,
    start: f64,
    has_start: u8,
    race: u8,
) -> u8 {
    u8::from(s.accepts(stamp, (has_start != 0).then_some(start), race != 0))
}

/// Timing already delivered to the server in the current session generation.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Submission {
    epoch: u64,
    stamp: i64,
    first: i32,
    second: i32,
    count: u8,
    started: u8,
}
#[repr(C)]
pub struct Crossing {
    pub(crate) stamp: i64,
    pub(crate) millis: i32,
    pub(crate) splits: [i32; 3],
    pub(crate) index: u8,
    pub(crate) flags: u8,
    pub(crate) race: u8,
}

fn sector(frame: &mut [u8; 29], i: u8, ms: i32, stamp: i64, flags: u8) {
    frame[..2].copy_from_slice(&12u16.to_le_bytes());
    frame[2] = 0x20;
    frame[3..7].copy_from_slice(&ms.to_le_bytes());
    frame[7] = i;
    frame[8..12].copy_from_slice(&(stamp as u32).to_le_bytes());
    frame[12..14].copy_from_slice(&u16::from(flags).to_le_bytes());
}

/// Build complete framed TCP records. The caller commits the proposed state after a successful send.
#[no_mangle]
pub extern "C" fn bridge_submission(
    session: &Session,
    prev: &Submission,
    c: &Crossing,
    next: &mut Submission,
    bytes: &mut [u8; 29],
) -> u32 {
    measured_submission(session, prev, c, next, bytes, None)
}

pub(crate) fn measured_submission(
    session: &Session,
    prev: &Submission,
    c: &Crossing,
    next: &mut Submission,
    bytes: &mut [u8; 29],
    formation_start: Option<i64>,
) -> u32 {
    *next = *prev;
    if next.epoch != session.epoch || next.started == 0 {
        *next = Submission {
            epoch: session.epoch,
            stamp: i64::MIN,
            started: 1,
            ..Default::default()
        };
    }
    let race = c.race != 0;
    if c.millis <= 0
        || c.millis == i32::MAX
        || c.flags > 2
        || c.stamp <= next.stamp
        || !session.accepts(c.stamp as f64, None, race)
    {
        return 0;
    }
    let Some(start) = c.stamp.checked_sub(i64::from(c.millis)) else {
        return 0;
    };
    // A car can cross the line between release and green. The first
    // sector must still end at or after green. Require an exact match
    // with the car's own measured crossing for both sector one and finish.
    let accepts_start = || {
        let s = &session.schedule;
        session.accepts(c.stamp as f64, Some(start as f64), race)
            || (race
                && formation_start == Some(start)
                && s.present & 2 != 0
                && relative(start as f64, s.bounds[1]) >= 0.
                && relative(start as f64, s.bounds[3]) < 0.)
    };
    let size = match c.index {
        0 => {
            next.count = 0;
            if !accepts_start() {
                return 0;
            }
            next.first = c.millis;
            next.count = 1;
            sector(bytes, 0, c.millis, c.stamp, c.flags);
            14
        }
        1 => {
            if next.count != 1 || next.stamp != start {
                return 0;
            }
            next.second = c.millis;
            next.count = 2;
            sector(bytes, 1, c.millis, c.stamp, c.flags);
            14
        }
        2 => {
            let [a, b, d] = c.splits;
            if next.count != 2
                || [a, b, d].iter().any(|v| *v <= 0)
                || next.first != a
                || next.second != b
                || Some(next.stamp) != c.stamp.checked_sub(i64::from(d))
                || i64::from(a) + i64::from(b) + i64::from(d) != i64::from(c.millis)
                || !accepts_start()
            {
                return 0;
            }
            sector(bytes, 2, d, c.stamp, c.flags);
            bytes[14..16].copy_from_slice(&13u16.to_le_bytes());
            bytes[16] = 0x21;
            bytes[17..21].copy_from_slice(&c.millis.to_le_bytes());
            bytes[21..25].copy_from_slice(&(c.stamp as u32).to_le_bytes());
            bytes[25] = 0;
            bytes[26..28].copy_from_slice(&u16::from(c.flags).to_le_bytes());
            bytes[28] = 0;
            next.count = 0;
            29
        }
        _ => return 0,
    };
    next.stamp = c.stamp;
    size
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn close_order_after_the_lap_boundary() {
        let advance =
            |s: Formation, phase, now, pole| s.next(phase, now, 1250., 0.03, pole).unwrap();
        let mut s = advance(Formation::default(), 2, 0., 0.91);
        s = advance(s, 3, 1000., 0.91);
        assert_eq!((s.mode, s.command), (5, 3));
        for pole in [1., 0., f64::NAN, -0.001, 1.001, 0.02999] {
            s = advance(s, 3, 2000., pole);
            assert_eq!((s.mode, s.command), (5, 2));
        }
        s = advance(s, 3, 3000., 0.03);
        assert_eq!((s.mode, s.command), (6, 2));
        assert_eq!(advance(s, 3, 3500., f64::NAN).mode, 6);
        assert_eq!(advance(s, 4, 4000., 0.04).mode, 1);
    }

    #[test]
    fn close_order_when_a_sample_crosses_the_boundary() {
        let mode = |close, pole| {
            Formation::default()
                .next(3, 0., 0., close, pole)
                .unwrap()
                .mode
        };
        assert_eq!(mode(0.99, 0.01), 6);
        assert_eq!(mode(0.25, 0.75), 5);
        assert_eq!(mode(0.75, 0.25), 5);
        assert_eq!(mode(0.01, 0.02), 6);
        assert_eq!(mode(0.01, 1.02), 5);
    }

    #[test]
    fn grid_hold_release_close_order_and_green_follow_server_timing() {
        let advance =
            |s: Formation, phase, now, pole| s.next(phase, now, 1250., 0.97, pole).unwrap();
        let mut s = advance(Formation::default(), 1, 4294967100., 0.2);
        assert_eq!((s.mode, s.command, s.released), (1, 0, 0));
        s = advance(s, 2, 4294967200., 0.87);
        assert_eq!((s.mode, s.command), (2, 3));
        s = advance(s, 3, 500., f64::NAN);
        assert_eq!((s.mode, s.command), (5, 3));
        s = advance(s, 3, 1154., 0.97);
        assert_eq!((s.mode, s.command), (6, 2));
        s = advance(s, 3, 2000., 0.02);
        assert_eq!((s.mode, s.command), (6, 2));
        s = advance(s, 4, 2500., 0.04);
        assert_eq!((s.mode, s.command), (1, 2));
        assert!(s.next(8, 2500., 0., 0.9, 0.).is_none());
    }
    #[test]
    fn fresh_epoch_rollover_and_final_lap() {
        let origin = 4294967040.;
        let schedule = Schedule {
            index: 2,
            kind: 10,
            present: 127,
            bounds: [
                origin - 300.,
                origin - 200.,
                origin - 100.,
                origin,
                origin + 1000.,
                origin + 2000.,
                origin + 3000.,
            ],
        };
        let mut s = Session::default();
        s.update(schedule);
        assert_eq!(s.epoch, 1);
        assert_eq!(schedule.phase(44.), 4);
        assert!(s.accepts(1000., Some(900.), true));
        assert!(!s.accepts(1000., Some(900.), false));
        s.reset(true);
        s.update(schedule);
        assert!(!s.accepts(1000., None, true));
        s.update(Schedule {
            kind: 4,
            ..schedule
        });
        assert!(!s.accepts(1000., Some(900.), false));
        assert!(s.accepts(1000., Some(0.), false));
    }
}
