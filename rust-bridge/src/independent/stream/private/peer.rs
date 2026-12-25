//! Transport for one car. Dropping the connection stops its reader.
use super::{relay, PrivateSession};
use crate::{
    independent::{
        assignment::SessionPlan,
        traffic::{RelaySample, MAX_OBSERVED},
        Assignment, LocalCar, Observation,
    },
    join::Join,
    schedule::Schedule,
};
use std::{
    collections::BTreeMap,
    io::{self, Read, Write},
    net::{Shutdown, TcpStream, UdpSocket},
    sync::mpsc::{self, Receiver},
    sync::{Arc, OnceLock},
    thread,
    time::{Duration, Instant},
};

use crate::udp_timing as diagnostics;
pub(super) use crate::udp_timing::timeout_report;

struct Heartbeat {
    start: Option<Instant>,
    last: Option<Instant>,
}

impl Heartbeat {
    fn register(&mut self, now: Instant) {
        // Later TCP joins do not count against this car's UDP deadline.
        // A retry must not extend the deadline.
        self.start.get_or_insert(now);
    }
    fn ready(&self, now: Instant) -> io::Result<bool> {
        match self.last {
            None if self
                .start
                .is_some_and(|first| now.duration_since(first) >= Duration::from_secs(12)) =>
            {
                Err(io::Error::other("No UDP heartbeat. Check the server port."))
            }
            Some(last) if now.duration_since(last) >= Duration::from_secs(10) => Err(
                io::Error::new(io::ErrorKind::TimedOut, "Lost the server UDP heartbeat."),
            ),
            _ => Ok(self.last.is_some()),
        }
    }
    fn acknowledge(
        &mut self,
        frame: &[u8],
        connection: u16,
        stamp: u32,
        now: Instant,
    ) -> Option<[u8; 11]> {
        if frame.first() != Some(&0x14) || frame.len() < 5 {
            return None;
        }
        let mut reply = [0; 11];
        reply[0] = 0x16;
        reply[1..3].copy_from_slice(&connection.to_le_bytes());
        reply[3..7].copy_from_slice(&frame[1..5]);
        reply[7..].copy_from_slice(&stamp.to_le_bytes());
        self.last = Some(now);
        Some(reply)
    }
}

pub(super) struct Peer {
    pub(super) start_tables: Arc<StartTables>,
    heartbeat: Heartbeat,
    reads: diagnostics::Reads,
    send_error: Option<io::Error>,
    pub requested: u16,
    pub car: Assignment,
    pub plan: SessionPlan,
    pub grid: Option<Vec<u8>>,
    pub schedule: Option<(Schedule, Vec<u8>)>,
    pub received_clock: bool,
    pub pit_ended: bool,
    pub sequence: u8,
    pub results: Option<(u8, Vec<crate::roster::RaceRow>)>,
    incoming: Receiver<Vec<u8>>,
    tcp: TcpStream,
    udp: UdpSocket,
}
// A server can issue the final order just after the last local tick.
// Do not send another update or enter a new session during this wait.
fn wait_for_results(
    input: &Receiver<Vec<u8>>,
    index: u8,
    stop: &std::sync::atomic::AtomicBool,
    deadline: Instant,
) -> Option<Vec<crate::roster::RaceRow>> {
    while !stop.load(std::sync::atomic::Ordering::Relaxed) {
        let remaining = deadline.checked_duration_since(Instant::now())?;
        match input.recv_timeout(remaining.min(Duration::from_millis(20))) {
            Ok(frame) if frame.first() == Some(&0x40) => break,
            Ok(frame) if frame.first() == Some(&0x3e) => {
                if let Ok(rows) = crate::roster::race_results(&frame, index) {
                    return Some(rows);
                }
            }
            Ok(frame) => {
                if !Schedule::decode(&frame)
                    .is_some_and(|c| c.kind == 10 && c.index == index && c.present != 0)
                {
                    break;
                }
            }
            Err(mpsc::RecvTimeoutError::Timeout) => continue,
            Err(mpsc::RecvTimeoutError::Disconnected) => break,
        }
    }
    None
}

impl Drop for Peer {
    fn drop(&mut self) {
        let _ = self.tcp.shutdown(Shutdown::Both);
    }
}

// Assignment::read checks the number and slot ranges. The server can
// give this car a different number if the requested number is in use.
fn check_assignment(
    join: &Join,
    car: Assignment,
    mut previous: impl Iterator<Item = Assignment>,
) -> io::Result<()> {
    if (car.model, car.udp_port) != (join.model, join.udp) {
        return Err(io::Error::other(
            "Check the car model and UDP port on the server.",
        ));
    }
    if previous.any(|p| {
        p.number == car.number
            || p.car_id == car.car_id
            || p.connection_id == car.connection_id
            || p.slot == car.slot
    }) {
        return Err(io::Error::other(
            "The server repeated a race number, car ID, connection ID or pit box.",
        ));
    }
    Ok(())
}

// A group can enter only one race. Keep two receipt times per connection.
// Do not send live tables through the queue for the clock and the grid.
#[derive(Default)]
pub(super) struct StartTables {
    pub(super) first: OnceLock<(u8, Instant)>,
    pub(super) gap: OnceLock<(u8, Instant)>,
}

impl StartTables {
    fn observe(&self, index: u8, frame: &[u8], id: u16, now: Instant) {
        if self.gap.get().is_some() {
            return;
        }
        if let Some((row, leader)) = crate::roster::race_standing(frame, id) {
            self.first.get_or_init(|| (index, now));
            if leader.checked_sub(row.laps) == Some(1) {
                self.gap.get_or_init(|| (index, now));
            }
        }
    }
}

// The grid and a forced race table can precede the first race clock.
// Hold only the two receipt times until the clock supplies the race index.
#[derive(Default)]
struct GridReceipts {
    index: Option<u8>,
    first: Option<Instant>,
    gap: Option<Instant>,
}

impl GridReceipts {
    fn observe(&mut self, frame: &[u8], id: u16, now: Instant) {
        if let Some((row, leader)) = crate::roster::race_standing(frame, id) {
            self.first.get_or_insert(now);
            if leader.checked_sub(row.laps) == Some(1) {
                self.gap.get_or_insert(now);
            }
        }
    }

    fn confirm(self, index: u8, tables: &StartTables) {
        if let Some(first) = self.first {
            tables.first.get_or_init(|| (index, first));
        }
        if let Some(gap) = self.gap {
            tables.gap.get_or_init(|| (index, gap));
        }
    }
}

fn read_frames(
    tcp: &TcpStream,
    number: u16,
    id: u16,
    tables: Arc<StartTables>,
) -> io::Result<Receiver<Vec<u8>>> {
    let mut input = tcp.try_clone()?;
    let (tx, incoming) = mpsc::sync_channel(64);
    thread::Builder::new()
        .name(format!("field-{number}"))
        .spawn(move || {
            let mut length = [0; 2];
            let mut race = None;
            let mut pending: Option<GridReceipts> = None;
            while input.read_exact(&mut length).is_ok() {
                let mut packet = vec![0; usize::from(u16::from_le_bytes(length))];
                if packet.is_empty() {
                    // Keep a protocol error distinct from a closed socket.
                    let _ = tx.send(packet);
                    break;
                }
                if input.read_exact(&mut packet).is_err() {
                    break;
                }
                match packet[0] {
                    0x28 => {
                        let clock = Schedule::decode(&packet).filter(|s| s.kind == 10);
                        race = clock.filter(|s| s.present != 0).map(|s| s.index);
                        if let (Some(s), Some(mut early)) = (clock, pending.take()) {
                            // A clock with no times announces the next session index.
                            if early.index.is_none_or(|index| index == s.index) {
                                if s.present == 0 {
                                    early.index = Some(s.index);
                                    pending = Some(early);
                                } else {
                                    early.confirm(s.index, &tables);
                                }
                            }
                        }
                    }
                    0x36 => {
                        if let Some(index) = race {
                            tables.observe(index, &packet, id, Instant::now());
                        } else if let Some(early) = &mut pending {
                            early.observe(&packet, id, Instant::now());
                        }
                    }
                    0x3f if race.is_none() => {
                        pending = crate::grid::grid(&packet[1..])
                            .is_ok_and(|rows| rows.iter().any(|row| row.car_id == id))
                            .then(GridReceipts::default);
                    }
                    0x3e | 0x40 => {
                        pending = None;
                        if packet[0] == 0x40 {
                            race = None;
                        }
                    }
                    _ => {}
                }
                if matches!(packet[0], 40 | 62..=64) && tx.send(packet).is_err() {
                    break;
                }
            }
        })?;
    Ok(incoming)
}

impl Peer {
    pub fn open(
        s: &PrivateSession,
        number: u16,
        lap_m: f64,
        group: u64,
        previous: impl Iterator<Item = Assignment>,
        stop: &std::sync::atomic::AtomicBool,
    ) -> io::Result<Self> {
        let join = Join {
            host: s.host,
            tcp: s.tcp,
            udp: s.udp,
            password: s.password.clone(),
            first: "Bot".into(),
            last: format!("Car {number}"),
            short: format!("{number:03}"),
            team: "Server Bots".into(),
            identity: format!("S9{group:013}{number:03}"),
            number,
            model: 35,
        };
        let (tcp, udp, welcome) = join.connect_until_stopped(stop)?;
        let (car, plan) =
            Assignment::read_session(&welcome, &s.track, lap_m).map_err(io::Error::other)?;
        check_assignment(&join, car, previous)?;
        tcp.set_nodelay(true)?;
        tcp.set_write_timeout(Some(Duration::from_secs(1)))?;
        udp.set_nonblocking(true)?;
        let start_tables = Arc::new(StartTables::default());
        let incoming = read_frames(&tcp, car.number, car.car_id, start_tables.clone())?;
        Ok(Self {
            start_tables,
            reads: diagnostics::Reads::default(),
            heartbeat: Heartbeat {
                start: None,
                last: None,
            },
            send_error: None,
            requested: number,
            car,
            plan,
            grid: None,
            schedule: None,
            received_clock: false,
            pit_ended: false,
            sequence: 0,
            results: None,
            tcp,
            udp,
            incoming,
        })
    }
    pub fn final_order(
        &self,
        index: u8,
        stop: &std::sync::atomic::AtomicBool,
    ) -> Option<Vec<crate::roster::RaceRow>> {
        wait_for_results(
            &self.incoming,
            index,
            stop,
            Instant::now() + Duration::from_secs(2),
        )
    }

    pub fn poll(
        &mut self,
        ping: bool,
        origin: Instant,
        mut outside: Option<&mut Outside>,
    ) -> io::Result<bool> {
        // Only this poll can authorize a change to the overtime deadline.
        // The cached schedule also serves other purposes between polls.
        self.received_clock = false;
        // Registration resets the server clock estimator. Stop retries
        // after the first heartbeat. Reply to each later heartbeat below.
        if ping && self.heartbeat.last.is_none() {
            let [lo, hi] = self.car.connection_id.to_le_bytes();
            self.udp.send(&[0x13, lo, hi])?;
            self.heartbeat.register(Instant::now());
        }
        for _ in 0..64 {
            match self.incoming.try_recv() {
                Ok(frame) if frame.is_empty() => {
                    return Err(io::Error::new(
                        io::ErrorKind::InvalidData,
                        "Empty server frame.",
                    ));
                }
                Ok(frame) if frame[0] == 0x40 => {
                    // A weekend reset can change the circuit.
                    return Err(io::Error::other(
                        "The server reset the weekend. Check the circuit and start a new group.",
                    ));
                }
                Ok(frame) if frame[0] == 63 => self.grid = Some(frame),
                Ok(frame) if frame[0] == 0x3e => {
                    // The first connection supplies the group clock and final order.
                    let Some((clock, _)) = &self.schedule else {
                        continue;
                    };
                    // The result count includes all sessions through the
                    // current index. An empty table only clears the display.
                    if matches!(clock.kind, 0 | 4)
                        && frame
                            .get(1)
                            .is_some_and(|&count| count.checked_sub(1) == Some(clock.index))
                    {
                        self.pit_ended = true;
                    }
                    if outside.is_none() || clock.kind != 10 || clock.present & 8 == 0 {
                        continue;
                    }
                    if let Ok(rows) = crate::roster::race_results(&frame, clock.index) {
                        self.results = Some((clock.index, rows));
                        // A new clock or a disconnect can follow in the same batch.
                        return Ok(true);
                    }
                }
                Ok(frame) => {
                    let clock = Schedule::decode(&frame)
                        .ok_or_else(|| io::Error::other("Invalid session clock."))?;
                    // A clock without markers resets the schedule. Do not use
                    // the previous pit session to authorize a roster change.
                    if clock.present == 0
                        && self
                            .schedule
                            .as_ref()
                            .is_some_and(|(s, _)| s.index == clock.index)
                    {
                        return Err(io::Error::other(
                            "The server restarted the session. Start a new group.",
                        ));
                    }
                    if self
                        .schedule
                        .as_ref()
                        .is_none_or(|(s, _)| s.index != clock.index)
                    {
                        self.pit_ended = false;
                    }
                    self.schedule = (clock.present != 0).then_some((clock, frame));
                    self.received_clock = self.schedule.is_some();
                }
                Err(mpsc::TryRecvError::Empty) => break,
                Err(_) => {
                    return Err(io::Error::new(
                        io::ErrorKind::ConnectionAborted,
                        format!("Car #{} lost the connection.", self.car.number),
                    ))
                }
            }
        }
        if let Some(error) = self.send_error.take() {
            return Err(error);
        }
        let mut bytes = [0; 2048];
        let mut motion = false;
        let mut count = 0;
        for _ in 0..diagnostics::NATIVE_BATCH {
            match self.udp.recv(&mut bytes) {
                Ok(n) if n > 0 && matches!(bytes[0], 0x1e | 0x39) => {
                    count += 1;
                    let rows = relay::rows(&bytes[..n]);
                    motion |= rows.is_ok();
                    if let Some(cache) = outside.as_deref_mut() {
                        for row in rows.map_err(io::Error::other)? {
                            cache.store(row, Instant::now())?;
                        }
                    }
                }
                Ok(n) => {
                    count += 1;
                    let now = Instant::now();
                    let stamp = now.duration_since(origin).as_millis() as u32;
                    if let Some(reply) =
                        self.heartbeat
                            .acknowledge(&bytes[..n], self.car.connection_id, stamp, now)
                    {
                        self.udp.send(&reply)?;
                        self.reads
                            .beat(now, u32::from_le_bytes(reply[3..7].try_into().unwrap()));
                    }
                }
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                Err(e) => return Err(e),
            }
        }
        let now = Instant::now();
        self.reads.poll(now, count, motion);
        self.heartbeat.ready(now).map_err(|e| {
            if let Some(last) = self.heartbeat.last {
                self.reads.timeout(self.car.number, now, last)
            } else {
                io::Error::new(e.kind(), format!("Car #{}: {e}", self.car.number))
            }
        })
    }
    pub fn send(&mut self, motion: bool, bytes: &[u8], phase: &str) -> io::Result<()> {
        // A reply borrows the field. Finish the batch for the other cars
        // and process a lost connection at the next poll boundary.
        if self.send_error.is_some() {
            return Ok(());
        }
        let sent = if motion {
            self.udp
                .send(bytes)
                .map(|_| self.sequence = self.sequence.wrapping_add(1))
        } else {
            self.tcp.write_all(bytes)
        };
        match sent {
            Err(e)
                if connection_lost(&e)
                    && self.schedule.as_ref().is_some_and(|(s, _)| match s.kind {
                        0 | 4 => phase == "open" && self.grid.is_none(),
                        10 => phase == "green" && self.grid.is_some() && s.present == 63,
                        _ => false,
                    }) =>
            {
                self.send_error = Some(e);
                Ok(())
            }
            result => result,
        }
    }
}

pub(super) struct Poll {
    pub ready: bool,
    pub lost: Vec<(usize, io::Error)>,
    pub order: Option<(u8, Vec<crate::roster::RaceRow>)>,
}

impl super::Run {
    // Some servers stop all heartbeats while they save the session. Allow
    // one bounded wait after the last local result. A new session resets it.
    pub(super) fn wait_for_server(
        &mut self,
        peers: &[Peer],
        lost: &[(usize, io::Error)],
        now: Instant,
    ) -> bool {
        if !self.finished
            || !matches!(self.kind, 0 | 4)
            || lost.is_empty()
            || lost
                .iter()
                .any(|(_, error)| timeout_report(error).is_none())
        {
            return false;
        }
        if let Some(limit) = self.resume_by {
            return now < limit;
        }
        // Heartbeats normally arrive once per second. Allow two intervals
        // of skew. Keep the original deadline if any car still has service.
        let mut oldest = now;
        for peer in peers {
            let Some(last) = peer.heartbeat.last else {
                return false;
            };
            if now.saturating_duration_since(last) < Duration::from_secs(8)
                || peer.grid.is_some()
                || !peer
                    .schedule
                    .as_ref()
                    .is_some_and(|(clock, _)| clock.kind == self.kind && clock.index == self.index)
            {
                return false;
            }
            oldest = oldest.min(last);
        }
        // Keep this deadline when the server resumes one car at a time.
        self.resume_by = oldest.checked_add(Duration::from_secs(15));
        self.resume_by.is_some_and(|limit| now < limit)
    }
}

pub(super) fn poll_group(
    peers: &mut [Peer],
    heartbeat: bool,
    origin: Instant,
    outside: &mut Outside,
) -> io::Result<Poll> {
    let mut group = Poll {
        ready: true,
        lost: Vec::new(),
        order: None,
    };
    for (i, peer) in peers.iter_mut().enumerate() {
        if group.order.is_none() {
            // The first survivor supplies traffic and the final order.
            // Keep the old local ID filter until the end of the batch.
            let traffic = (i == group.lost.len()).then_some(&mut *outside);
            match peer.poll(heartbeat, origin, traffic) {
                Err(e) if connection_lost(&e) => group.lost.push((i, e)),
                result => group.ready &= result?,
            }
            group.order = peer.results.take();
        }
        // A result ends input for the entire group. It can arrive before
        // this peer or a later peer reports a failed write from green.
        if group.order.is_some() {
            if let Some(error) = peer.send_error.take() {
                group.lost.push((i, error));
            }
        }
    }
    Ok(group)
}

// Preserve the first failure if the group must stop. A TCP failure on
// an earlier connection must not hide a heartbeat timeout in the same poll.
pub(super) fn stop_error(lost: Vec<(usize, io::Error)>) -> io::Error {
    let mut errors = lost.into_iter().map(|(_, e)| e);
    let first = errors.next().expect("at least one lost connection");
    if timeout_report(&first).is_none() {
        for other in errors {
            if let Some(report) = timeout_report(&other) {
                return io::Error::new(first.kind(), format!("{first} {report}"));
            }
        }
    }
    first
}

pub(super) fn connection_lost(error: &io::Error) -> bool {
    use io::ErrorKind::*;
    matches!(
        error.kind(),
        ConnectionAborted
            | ConnectionReset
            | BrokenPipe
            | NotConnected
            | TimedOut
            | ConnectionRefused
    )
}

// Use the relay on the first socket. Do not feed the local field back
// into itself. Keep a stable observation number for each other car.
#[derive(Default)]
pub(super) struct Outside {
    pub local: Vec<LocalCar>,
    cars: BTreeMap<u16, (Instant, RelaySample)>,
    pub samples: Vec<RelaySample>,
}
impl Outside {
    pub fn set_local(&mut self, local: Vec<LocalCar>) {
        // A new local car can already have a relay report. The server
        // can also assign a number that we used for an observed car.
        self.cars.retain(|id, (_, observed)| {
            !local
                .iter()
                .any(|car| car.car_id == *id || car.number == observed.pose.number)
        });
        self.local = local;
    }
    pub fn len(&self) -> usize {
        self.cars.len()
    }
    pub fn reset(&mut self) {
        self.cars.clear();
        self.samples.clear();
    }
    fn store(&mut self, row: &[u8; 63], now: Instant) -> io::Result<()> {
        let id = u16::from_le_bytes([row[0], row[1]]);
        if self.local.iter().any(|car| car.car_id == id) {
            return Ok(());
        }
        let number = match self.cars.get(&id) {
            Some((_, car)) => car.pose.number,
            // Keep the same capacity if the server gives one or more
            // numbers in this range to local cars.
            None => (901..=999)
                .filter(|&n| self.local.iter().all(|car| car.number != n))
                .take(MAX_OBSERVED)
                .find(|&n| self.cars.values().all(|(_, car)| car.pose.number != n))
                .ok_or_else(|| io::Error::other("More than 24 other cars."))?,
        };
        // The other car uses a separate clock. Start the local age at receipt.
        let stamp = u32::from_le_bytes(row[3..7].try_into().unwrap());
        let car = relay::observe(row, number, f64::from(stamp), 0).map_err(io::Error::other)?;
        if let Some((received, old)) = self.cars.get(&id) {
            if now.duration_since(*received) <= Duration::from_millis(70) && !car.newer_than(old) {
                return Ok(());
            }
        }
        self.cars.insert(id, (now, car));
        Ok(())
    }
    pub fn snapshot(&mut self, now: Instant) -> Vec<Observation> {
        self.cars
            .retain(|_, (time, _)| now.duration_since(*time) <= Duration::from_millis(70));
        self.samples.clear();
        for &(time, mut sample) in self.cars.values() {
            sample.age_s = now.duration_since(time).as_secs_f64();
            self.samples.push(sample);
        }
        self.samples.iter().map(|s| s.projected()).collect()
    }
}
#[cfg(test)]
mod entry;
#[cfg(test)]
mod loss;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn collect_a_late_result_only_until_stop_deadline_or_the_next_clock() {
        use std::sync::atomic::AtomicBool;
        let (tx, rx) = mpsc::channel();
        let mut result = vec![0x3e, 1];
        let mut header = [0; 23];
        header[18] = 10;
        result.extend(header);
        result.extend([0, 0, 0, 0, 0, 1, 1, 0]); // One car. No best sectors.
        result.extend([9, 0, 45, 0]);
        result.extend([0; 30]); // Rest of record, including empty arrays.
        result.extend([1, 0]);
        let mut next = vec![0; 32];
        next[0] = 0x28;
        next[1] = 1;
        next[27] = 4;
        let mut restart = vec![0; 32];
        restart[0] = 0x28;
        restart[27] = 10;
        let until = Instant::now() + Duration::from_secs(2);
        let stop = AtomicBool::new(false);
        for boundary in [next, restart, vec![0x40]] {
            let (sender, receiver) = mpsc::channel();
            sender.send(boundary).unwrap();
            sender.send(result.clone()).unwrap();
            assert!(wait_for_results(&receiver, 0, &stop, until).is_none());
            assert_eq!(receiver.try_recv().unwrap(), result);
        }
        tx.send(vec![0x3e, 0]).unwrap();
        tx.send(result).unwrap();
        assert!(wait_for_results(&rx, 0, &AtomicBool::new(true), until).is_none());
        assert!(
            wait_for_results(&rx, 0, &stop, Instant::now() - Duration::from_millis(1)).is_none()
        );
        drop(tx);
        let rows = wait_for_results(&rx, 0, &stop, until).unwrap();
        assert_eq!((rows[0].id, rows[0].number), (9, 45));
        assert!(wait_for_results(&rx, 0, &stop, until).is_none());
    }

    #[test]
    fn accept_a_new_number_and_reject_conflicting_assignments() {
        let join = Join {
            host: std::net::Ipv4Addr::LOCALHOST,
            tcp: 49632,
            udp: 49631,
            password: String::new(),
            identity: "Test".into(),
            team: "Test".into(),
            first: "Test".into(),
            last: "Car".into(),
            short: "TST".into(),
            number: 101,
            model: 35,
        };
        let first = Assignment {
            udp_port: join.udp,
            connection_id: 1,
            car_id: 1001,
            number: 1,
            slot: 1,
            model: join.model,
        };
        check_assignment(&join, first, std::iter::empty()).unwrap();
        let next = Assignment {
            connection_id: 2,
            car_id: 1002,
            number: 901,
            slot: 2,
            ..first
        };
        let check = |car| check_assignment(&join, car, std::iter::once(first));
        check(next).unwrap();
        for conflict in [
            Assignment { number: 1, ..next },
            Assignment {
                car_id: 1001,
                ..next
            },
            Assignment {
                connection_id: 1,
                ..next
            },
            Assignment { slot: 1, ..next },
            Assignment { model: 36, ..next },
            Assignment {
                udp_port: 49630,
                ..next
            },
        ] {
            assert!(check(conflict).is_err());
        }
    }

    #[test]
    fn reserve_assigned_numbers_for_local_cars_across_sessions() {
        let mut cache = Outside::default();
        for id in 1..=24 {
            cache.local.push(LocalCar {
                car_id: id,
                number: 900 + id,
            });
        }
        let now = Instant::now();
        let mut row = [0; 63];
        for _ in 0..2 {
            for id in 1001u16..=1024 {
                row[..2].copy_from_slice(&id.to_le_bytes());
                cache.store(&row, now).unwrap();
            }
            let other = cache.snapshot(now);
            assert_eq!(other.len(), MAX_OBSERVED);
            for (car, number) in other.iter().zip(925..=948) {
                assert_eq!(car.number, number);
            }
            row[..2].copy_from_slice(&1025u16.to_le_bytes());
            assert!(cache.store(&row, now).is_err());
            cache.reset();
        }
    }
    #[test]
    fn count_the_initial_timeout_from_the_first_registration() {
        let mut h = Heartbeat {
            start: None,
            last: None,
        };
        let now = Instant::now();
        let delayed = now + Duration::from_secs(20);
        assert!(!h.ready(delayed).unwrap());
        h.register(delayed);
        h.register(delayed + Duration::from_secs(10));
        assert!(!h.ready(delayed + Duration::from_secs(11)).unwrap());
        assert!(h.ready(delayed + Duration::from_secs(12)).is_err());
    }

    #[test]
    fn require_a_live_heartbeat_on_each_connection() {
        let start = Instant::now();
        let mut a = Heartbeat {
            start: Some(start),
            last: None,
        };
        let b = Heartbeat {
            start: Some(start),
            last: None,
        };
        assert_eq!(a.acknowledge(&[0x14, 0], 3, 42, start), None);
        assert!(!a.ready(start).unwrap());
        assert_eq!(
            a.acknowledge(&[0x14, 7, 6, 5, 4, 0, 0], 0x203, 42, start),
            Some([0x16, 3, 2, 7, 6, 5, 4, 42, 0, 0, 0])
        );
        assert!(a.ready(start + Duration::from_secs(9)).unwrap());
        assert!(!b.ready(start + Duration::from_secs(9)).unwrap());
        assert!(a.ready(start + Duration::from_secs(10)).is_err());
        assert!(b.ready(start + Duration::from_secs(12)).is_err());
    }

    #[test]
    fn advance_moving_traffic_once_in_twelve_steps() {
        use crate::independent::{traffic, Traffic};
        let now = Instant::now();
        let mut cache = Outside::default();
        let mut row = [0; 63];
        row[..2].copy_from_slice(&1002u16.to_le_bytes());
        row[33..37].copy_from_slice(&60.0f32.to_le_bytes());
        cache.store(&row, now).unwrap();
        let request = super::super::Run {
            origin: Some(now),
            epoch: 1,
            ..Default::default()
        };
        let snapshot = request.batch_traffic(&mut cache, now + Duration::from_millis(30));
        let t = Traffic {
            tick: 0,
            cars: snapshot,
        };
        let mut bodies = t.prepare(0, 12, &[]).unwrap();
        assert_eq!(bodies[0].center[0], 0.);
        for _ in 0..12 {
            traffic::project(&mut bodies);
        }
        assert!((bodies[0].center[0] - 1.8).abs() < 1e-8);
    }

    #[test]
    fn discard_a_relay_echo_and_keep_the_other_drivers_when_a_car_joins() {
        let mut cache = Outside::default();
        let now = Instant::now();
        let mut row = [0; 63];
        for id in 1001u16..=1003 {
            row[..2].copy_from_slice(&id.to_le_bytes());
            cache.store(&row, now).unwrap();
        }
        // Remove the echo of car 1001. Release the temporary number
        // of car 1002 because the server gave that number to 1001.
        cache.set_local(vec![LocalCar {
            car_id: 1001,
            number: 902,
        }]);
        assert_eq!(cache.len(), 1);
        assert_eq!(cache.snapshot(now)[0].number, 903);
        for id in 1001u16..=1003 {
            row[..2].copy_from_slice(&id.to_le_bytes());
            cache.store(&row, now).unwrap();
        }
        assert_eq!(cache.len(), 2);
        assert!(cache.snapshot(now).iter().all(|c| c.number != 902));
        cache.set_local(Vec::new());
        row[..2].copy_from_slice(&1001u16.to_le_bytes());
        cache.store(&row, now).unwrap();
        assert_eq!(cache.len(), 3);
    }

    #[test]
    fn use_the_forward_sequence_when_the_server_repeats_a_time() {
        let mut cache = Outside::default();
        let start = Instant::now();
        let mut store = |seq: u8, stamp: u32, ms: u64, x: f32| {
            let mut row = [0; 63];
            row[..2].copy_from_slice(&14u16.to_le_bytes());
            row[2] = seq;
            row[3..7].copy_from_slice(&stamp.to_le_bytes());
            row[9..13].copy_from_slice(&x.to_le_bytes());
            row[33..37].copy_from_slice(&40f32.to_le_bytes());
            cache
                .store(&row, start + Duration::from_millis(ms))
                .unwrap();
        };
        store(254, 900, 0, 1.);
        store(255, 900, 15, 1.6);
        store(0, 900, 25, 2.);
        store(0, 900, 30, 5.); // Duplicate.
        store(255, 900, 40, 6.); // Previous sequence.
        store(128, 900, 45, 7.); // Ambiguous half range.
        store(1, 899, 50, 8.); // Earlier time.
        let snapshot = cache.snapshot(start + Duration::from_millis(55));
        assert_eq!(snapshot.len(), 1);
        assert_eq!(snapshot[0].x_m, 3.2);
        assert_eq!(cache.samples[0].stamp_ms, 900);
        assert_eq!(cache.samples[0].pose.x_m, 2.);
        assert_eq!(cache.samples[0].age_s, 0.03);
        assert_eq!(cache.snapshot(start + Duration::from_millis(95)).len(), 1);
        assert!(cache.snapshot(start + Duration::from_millis(96)).is_empty());
    }

    #[test]
    fn keep_the_original_receipt_time_when_a_packet_repeats_or_arrives_late() {
        let mut cache = Outside::default();
        let start = Instant::now();
        let mut store = |stamp: u32, ms: u64, x: f32| {
            let mut row = [0; 63];
            row[..2].copy_from_slice(&12u16.to_le_bytes());
            row[3..7].copy_from_slice(&stamp.to_le_bytes());
            row[9..13].copy_from_slice(&x.to_le_bytes());
            row[33..37].copy_from_slice(&10f32.to_le_bytes());
            cache
                .store(&row, start + Duration::from_millis(ms))
                .unwrap();
        };
        store(u32::MAX - 19, 0, 5.);
        store(10, 30, 6.);
        store(10, 40, 8.);
        store(u32::MAX, 50, 7.);
        let snap = cache.snapshot(start + Duration::from_millis(60));
        assert_eq!(snap[0].x_m, 6.3);
        assert_eq!(cache.samples[0].pose.x_m, 6.);
        assert_eq!(cache.samples[0].stamp_ms, 10);
        assert_eq!(cache.samples[0].age_s, 0.03);
        assert!(cache
            .snapshot(start + Duration::from_millis(101))
            .is_empty());
        assert!(cache.samples.is_empty());
    }

    #[test]
    fn skip_local_cars_and_expire_other_cars() {
        let mut cache = Outside::default();
        cache.local.push(LocalCar {
            car_id: 1001,
            number: 1,
        });
        let now = Instant::now();
        let mut row = [0; 63];
        row[..2].copy_from_slice(&1001u16.to_le_bytes());
        cache.store(&row, now).unwrap();
        assert!(cache.snapshot(now).is_empty());
        row[..2].copy_from_slice(&1002u16.to_le_bytes());
        row[33..37].copy_from_slice(&25f32.to_le_bytes());
        cache.store(&row, now).unwrap();
        let other = cache.snapshot(now + Duration::from_millis(40));
        assert_eq!(other.len(), 1);
        assert_eq!(other[0].x_m, 1.);
        assert!(cache.snapshot(now + Duration::from_millis(71)).is_empty());
    }
}
