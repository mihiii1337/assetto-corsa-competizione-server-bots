//! A bot owns exactly one connection and its own timing generation.
use super::*;
use crate::{
    join::Join,
    roster::{grid, Welcome},
    schedule::{Schedule, Session},
    submission::Times,
};
use std::{
    io::{ErrorKind, Read, Write},
    net::{TcpStream, UdpSocket},
};

const UDP_BATCH: u16 = 96;

mod standings;

#[cfg(test)]
mod late_car;

#[cfg(test)]
mod qualifying;

// Keep the crossing times after the local clock moves on to the next lap.
// Only the local send queue is observable here.
#[derive(Default, serde::Serialize)]
#[serde(rename_all = "camelCase")]
struct FirstRaceLap {
    start_ms: Option<i64>,
    sector_one_ms: i64,
    sector_two_ms: Option<i64>,
    finish_ms: Option<i64>,
}

pub(super) struct Peer {
    pub id: i32,
    pub car: u16,
    pub pit: usize,
    pub grid: Option<usize>,
    pub(super) preceding: Option<u16>,
    welcome_type: u8,
    welcome_length_flag: u8,
    pub models: BTreeMap<u16, u8>,
    pub incoming: BTreeMap<u16, [u8; 63]>,
    requested: BTreeMap<u16, Instant>,
    pub conn: u16,
    pub session: Session,
    closed_qualifying: Option<u8>,
    pub times: Times,
    first_race_lap: Option<FirstRaceLap>,
    standings: standings::History,
    pub seq: u8,
    pub release: Option<u64>,
    pub display: i32,
    tcp: TcpStream,
    udp: UdpSocket,
    rx: Vec<u8>,
    tx: Vec<u8>,
    location: Option<(u64, u8)>,
    heartbeat: Instant,
    reads: crate::udp_timing::Reads,
    pub(super) connected: Instant,
    ready: bool,
    pub stopped_since: Option<Instant>,
    pub low_rpm: bool,
    pub last_pos: Option<[f64; 3]>,
    pub step_position: Option<[f64; 3]>,
}
fn matches_server(circuit: Circuit, track: &str, welcome_port: u16, selected_port: u16) -> bool {
    track == circuit.name() && welcome_port == selected_port
}
#[test]
fn circuit_and_port_must_both_match() {
    for selected in Circuit::ALL {
        for server in Circuit::ALL {
            assert_eq!(
                matches_server(selected, server.name(), 9231, 9231),
                selected == server
            );
        }
        assert!(!matches_server(selected, selected.name(), 9232, 9231));
        assert!(!matches_server(selected, "unknown", 9231, 9231));
    }
}
impl Peer {
    pub fn open(spec: Join, id: i32, circuit: Circuit) -> io::Result<Self> {
        let (tcp, udp, response) = spec.connect()?;
        let w = Welcome::read(&response).map_err(|_| err("Invalid server welcome"))?;
        if !matches_server(circuit, &w.track, w.udp_port, spec.udp) {
            return Err(err(
                "Server track or UDP port does not match the selected profile",
            ));
        }
        let car = u16::try_from(w.car_index).map_err(|_| err("Invalid car index"))?;
        let own = w
            .spawns
            .get(&car)
            .ok_or_else(|| err("Missing assigned car"))?;
        let pit = usize::from(own.slots[0]);
        if own.model != spec.model || !(1..=25).contains(&pit) {
            return Err(err(format!(
                "Unexpected model or pit assignment {pit} for #{}",
                spec.number
            )));
        }
        tcp.set_nonblocking(true)?;
        tcp.set_nodelay(true)?;
        udp.set_nonblocking(true)?;
        let now = Instant::now();
        let mut p = Self {
            id,
            car,
            pit,
            display: own.number,
            grid: None,
            preceding: None,
            welcome_type: w.formation_type,
            welcome_length_flag: w.fast_rolling_start,
            models: w.spawns.iter().map(|(&k, m)| (k, m.model)).collect(),
            incoming: BTreeMap::new(),
            requested: BTreeMap::new(),
            conn: w.conn_id,
            session: Session::default(),
            closed_qualifying: None,
            times: Times::default(),
            first_race_lap: None,
            standings: Default::default(),
            seq: 0,
            release: None,
            tcp,
            udp,
            rx: Vec::new(),
            tx: Vec::new(),
            location: None,
            heartbeat: now,
            reads: Default::default(),
            connected: now,
            ready: false,
            stopped_since: None,
            low_rpm: false,
            last_pos: None,
            step_position: None,
        };
        p.location(0);
        p.flush()?;
        p.register()?;
        Ok(p)
    }
    // Only an explicit garage or grid placement starts a new movement check.
    pub fn placed(&mut self, position: [f64; 3]) {
        self.closed_qualifying = None;
        self.step_position = Some(position);
        self.last_pos = None;
        self.stopped_since = None;
        self.low_rpm = false;
    }

    /// The server can change the assignment before the simulator places the car.
    /// Keep both values. Do not copy a qualifying lap start to the race report.
    pub(super) fn formation_report(&self, placed: Option<usize>, lap_start: Option<i64>) -> Value {
        let schedule = &self.session.schedule;
        let green = (self.session.valid != 0 && schedule.kind == 10).then_some(schedule.bounds[3]);
        let short = match self.welcome_length_flag {
            0 => Some(false),
            1 => Some(true),
            _ => None,
        };
        json!({
            "welcomeType": self.welcome_type,
            "welcomeShortFormation": short,
            "assignedSlot": self.grid,
            "placedSlot": placed,
            "greenMs": green,
            "lapStartMs": placed.and(lap_start),
            "firstRaceLap": self.first_race_lap,
            "serverOrder": self.standings,
        })
    }
    fn register(&mut self) -> io::Result<()> {
        let [a, b] = self.conn.to_le_bytes();
        self.udp.send(&[0x13, a, b])?;
        self.heartbeat = Instant::now();
        Ok(())
    }
    pub fn location(&mut self, loc: u8) {
        let next = Some((self.session.epoch, loc));
        if next != self.location {
            let [a, b] = self.car.to_le_bytes();
            self.tx.extend_from_slice(&[4, 0, 0x32, a, b, loc]);
            self.location = next;
        }
    }
    pub fn contact(&mut self, other: u16, stamp: u32) {
        if other == self.car || !self.models.contains_key(&other) {
            return;
        }
        self.tx.extend_from_slice(&[10, 0, 0x19]);
        self.tx.extend_from_slice(&self.car.to_le_bytes());
        self.tx.extend_from_slice(&other.to_le_bytes());
        self.tx.extend_from_slice(&stamp.to_le_bytes());
        self.tx.push(255);
    }
    pub fn sample(&mut self, c: crate::clock::Crossing, start: Option<i64>) {
        if self.session.schedule.kind != 10 || self.grid.is_some() {
            let first = self.session.schedule.kind == 10 && self.times.laps == 0;
            let before = self.tx.len();
            self.times
                .clock_crossing(&self.session, c, start, &mut self.tx);
            if first && self.tx.len() > before {
                // A new sector one can replace an incomplete attempt.
                match (c.sector, &mut self.first_race_lap) {
                    (0, lap) => {
                        *lap = Some(FirstRaceLap {
                            start_ms: start,
                            sector_one_ms: c.stamp,
                            ..Default::default()
                        })
                    }
                    (1, Some(lap)) => lap.sector_two_ms = Some(c.stamp),
                    (2, Some(lap)) => lap.finish_ms = Some(c.stamp),
                    _ => {}
                }
            }
        }
    }
    pub fn flush(&mut self) -> io::Result<()> {
        if self.tx.len() > 65536 {
            return Err(err("Game connection stalled"));
        }
        while !self.tx.is_empty() {
            match self.tcp.write(&self.tx) {
                Ok(0) => return Err(err("Server closed the connection")),
                Ok(n) => {
                    self.tx.drain(..n);
                }
                Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                Err(e) => return Err(e),
            }
        }
        Ok(())
    }
    pub fn send(&mut self, bytes: &[u8]) -> io::Result<()> {
        // Each car has its own clock offset. The server needs the first
        // heartbeat reply to relate the restored simulation time to its clock.
        // The server can accept a late qualifying position as the first
        // race position. Wait for placement, not just the race clock.
        // The poll loop still sends heartbeat replies.
        if !self.ready || self.closed_qualifying.is_some() {
            return self.flush();
        }
        match self.udp.send(bytes) {
            Ok(_) => {
                self.seq = self.seq.wrapping_add(1);
            }
            Err(e) if e.kind() == ErrorKind::WouldBlock => (),
            Err(e) => return Err(e),
        }
        self.flush()
    }
    fn parse(&mut self, poll_ms: u32) -> io::Result<()> {
        let mut used = 0;
        while self.rx.len() - used >= 2 {
            let length = usize::from(u16::from_le_bytes([self.rx[used], self.rx[used + 1]]));
            if length == 0 {
                return Err(err("Empty game frame"));
            }
            let end = used + 2 + length;
            let Some(data) = self.rx.get(used + 2..end) else {
                break;
            };
            let old = self.session.epoch;
            let mut schedule_changed = false;
            match data[0] {
                0x28 if self.ready => {
                    if let Some(s) = Schedule::decode(data) {
                        if let Some(index) = self.closed_qualifying {
                            // A practice session or a second qualifying session
                            // does not require a starting grid.
                            if s.present != 0
                                && (s.kind == 0
                                    || (s.kind == 4
                                        && (s.index != index
                                            || self.session.schedule.present == 0)))
                            {
                                self.closed_qualifying = None;
                            }
                        }
                        self.session.update(s);
                        schedule_changed = true;
                    } else {
                        self.standings.grid(false);
                    }
                }
                0x36 => self
                    .standings
                    .observe(&self.session, data, self.car, poll_ms),
                0x23 => {
                    if let Ok(spawn) = crate::roster::Reader(&data[1..]).spawn() {
                        self.models.insert(spawn.car, spawn.model);
                        self.requested.remove(&spawn.car);
                    }
                }
                0x24 if data.len() >= 3 => {
                    let car = u16::from_le_bytes([data[1], data[2]]);
                    self.models.remove(&car);
                    if self.preceding == Some(car) {
                        self.preceding = None;
                    }
                    self.incoming.remove(&car);
                    self.requested.remove(&car);
                }
                0x3f => {
                    let rows = grid(&data[1..]).map_err(|_| err("Invalid starting grid"))?;
                    self.grid = rows
                        .iter()
                        .find(|row| row.car_id == self.car)
                        .map(|row| usize::from(row.slot));
                    // Slots start at one. An unknown start type must not
                    // enable the extra control for the short formation.
                    self.preceding = self
                        .grid
                        .filter(|_| self.welcome_length_flag == 1)
                        .and_then(|slot| slot.checked_sub(2))
                        .map(|i| rows[i].car_id);
                    self.standings.grid(self.grid.is_some());
                }
                0x3e => {
                    let schedule = self.session.schedule;
                    // A results table includes all sessions through its last index.
                    if data == [0x3e, 0] {
                        self.closed_qualifying = None;
                    } else if schedule.kind == 4
                        && data.get(1).and_then(|n| n.checked_sub(1)) == Some(schedule.index)
                    {
                        self.closed_qualifying = Some(schedule.index);
                    }
                    self.session.reset(data != [0x3e, 0]);
                }
                0x40 => {
                    self.closed_qualifying = None;
                    self.session.reset(false);
                }
                _ => (),
            }
            if self.session.epoch != old {
                self.times = Times::default();
                self.first_race_lap = None;
            }
            if schedule_changed {
                self.standings
                    .schedule(&self.session, self.session.epoch != old);
            } else if self.session.epoch != old {
                self.standings = Default::default();
            }
            used = end;
        }
        self.rx.drain(..used);
        Ok(())
    }
    pub fn poll(
        &mut self,
        stamp: u32,
        buf: &mut [u8],
        observe: bool,
        owned: &[u16],
    ) -> io::Result<()> {
        let mut count = 0;
        let mut motion = false;
        for _ in 0..UDP_BATCH {
            match self.udp.recv(buf) {
                Ok(n) if n >= 5 && buf[0] == 0x14 => {
                    count += 1;
                    let mut reply = [0u8; 11];
                    reply[0] = 0x16;
                    reply[1..3].copy_from_slice(&self.conn.to_le_bytes());
                    reply[3..7].copy_from_slice(&buf[1..5]);
                    reply[7..].copy_from_slice(&stamp.to_le_bytes());
                    self.udp.send(&reply)?;
                    self.ready = true;
                    self.heartbeat = Instant::now();
                    self.reads.beat(
                        self.heartbeat,
                        u32::from_le_bytes(reply[3..7].try_into().unwrap()),
                    );
                }
                Ok(n) => {
                    count += 1;
                    let slice = match &buf[..n] {
                        [0x1e, body @ ..] if body.len() == 63 => body,
                        [0x39, rows, body @ ..] if body.len() == *rows as usize * 63 => body,
                        _ => continue,
                    };
                    // Each connection needs the model for a contact report
                    // if another car joins later. Only the primary connection
                    // supplies positions to the shared simulation.
                    motion |= !slice.is_empty();
                    for row in slice.as_chunks::<63>().0 {
                        let car = u16::from_le_bytes([row[0], row[1]]);
                        if owned.contains(&car) {
                            continue;
                        }
                        if self.models.contains_key(&car) {
                            if observe {
                                self.incoming.insert(car, *row);
                            }
                        } else if self.requested.len() < 64
                            && self
                                .requested
                                .get(&car)
                                .is_none_or(|when| when.elapsed() > Duration::from_secs(1))
                        {
                            let [a, b] = self.conn.to_le_bytes();
                            self.udp.send(&[0x22, row[0], row[1], a, b])?;
                            self.requested.insert(car, Instant::now());
                        }
                    }
                }
                Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                Err(e) => return Err(e),
            }
        }
        let now = Instant::now();
        self.reads.poll(now, count, motion);
        // Check the receive queue before we retry registration or time out.
        if !self.ready {
            if self.connected.elapsed() > Duration::from_secs(12) {
                return Err(err("No server heartbeat"));
            }
            if self.heartbeat.elapsed() >= Duration::from_millis(400) {
                self.register()?;
            }
        } else if now.duration_since(self.connected) > Duration::from_secs(12)
            && now.duration_since(self.heartbeat) > Duration::from_secs(10)
        {
            let age = now.duration_since(self.heartbeat).as_millis();
            let details = self.reads.details(now, UDP_BATCH);
            return Err(err(format!(
                "Server heartbeat lost after {age} ms. {details}"
            )));
        }
        for _ in 0..8 {
            match self.tcp.read(buf) {
                Ok(0) => return Err(err("Server disconnected the bot")),
                Ok(n) => {
                    self.rx.extend_from_slice(&buf[..n]);
                    self.parse(stamp)?;
                }
                Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                Err(e) => return Err(e),
            }
        }
        self.flush()
    }
}

#[cfg(test)]
fn local_pair() -> io::Result<(Peer, UdpSocket, TcpStream)> {
    use std::net::TcpListener;
    let listener = TcpListener::bind("127.0.0.1:0")?;
    let tcp = TcpStream::connect(listener.local_addr()?)?;
    let (control, _) = listener.accept()?;
    tcp.set_nonblocking(true)?;
    let server = UdpSocket::bind("127.0.0.1:0")?;
    let udp = UdpSocket::bind("127.0.0.1:0")?;
    udp.connect(server.local_addr()?)?;
    server.connect(udp.local_addr()?)?;
    server.set_read_timeout(Some(Duration::from_secs(2)))?;
    udp.set_nonblocking(true)?;
    let now = Instant::now();
    let peer = Peer {
        id: 1,
        car: 1001,
        pit: 1,
        grid: None,
        preceding: None,
        welcome_type: 0,
        welcome_length_flag: 0,
        models: BTreeMap::new(),
        incoming: BTreeMap::new(),
        requested: BTreeMap::new(),
        conn: 2,
        session: Session::default(),
        closed_qualifying: None,
        times: Times::default(),
        first_race_lap: None,
        standings: Default::default(),
        seq: 0,
        release: None,
        display: 1,
        tcp,
        udp,
        rx: Vec::new(),
        tx: Vec::new(),
        location: None,
        heartbeat: now,
        reads: Default::default(),
        connected: now,
        ready: false,
        stopped_since: None,
        low_rpm: false,
        last_pos: None,
        step_position: None,
    };
    Ok((peer, server, control))
}

#[cfg(test)]
fn wait_for_packet(udp: &UdpSocket) -> io::Result<()> {
    udp.set_nonblocking(false)?;
    udp.set_read_timeout(Some(Duration::from_secs(2)))?;
    udp.peek(&mut [0; 128])?;
    udp.set_nonblocking(true)
}

#[test]
fn follow_only_the_preceding_slot_on_a_short_grid() -> io::Result<()> {
    let (mut peer, _server, _control) = local_pair()?;
    let [a, b] = peer.car.to_le_bytes();
    let two = [
        18, 0, 0x3f, 2, 41, 0, 3, 1, 2, 3, 4, 5, a, b, 9, 11, 12, 13, 14, 2,
    ];
    for flag in [0, 2, 1] {
        peer.welcome_length_flag = flag;
        peer.rx.extend_from_slice(&two);
        peer.parse(0)?;
        assert_eq!(peer.preceding, (flag == 1).then_some(41));
    }
    peer.rx.extend_from_slice(&[3, 0, 0x24, 41, 0]);
    peer.parse(0)?;
    assert_eq!(peer.preceding, None);
    peer.rx.extend_from_slice(&two);
    peer.rx
        .extend_from_slice(&[10, 0, 0x3f, 1, a, b, 9, 11, 12, 13, 14, 2]);
    peer.parse(0)?;
    assert_eq!(peer.grid, Some(1));
    assert_eq!(peer.preceding, None);
    Ok(())
}

#[test]
fn report_the_received_grid_separately_from_local_placement() -> io::Result<()> {
    let (mut peer, _server, _control) = local_pair()?;
    let mut schedule = Schedule {
        kind: 4,
        present: 0x3f,
        ..Schedule::default()
    };
    schedule.bounds[3..6].copy_from_slice(&[1000., 2000., 3000.]);
    peer.session.update(schedule);
    assert_eq!(
        peer.formation_report(None, Some(900)),
        json!({"welcomeType":0,"welcomeShortFormation":false,"assignedSlot":null,"placedSlot":null,
               "greenMs":null,"lapStartMs":null,"firstRaceLap":null,
               "serverOrder":{"latest":null,"beforeGreen":null}})
    );
    peer.welcome_length_flag = 1;
    assert_eq!(
        peer.formation_report(None, None)["welcomeShortFormation"],
        true
    );
    peer.welcome_type = 3;
    // The local car is second on the server grid and first in the pit lane.
    let [a, b] = peer.car.to_le_bytes();
    peer.rx.extend_from_slice(&[
        18, 0, 0x3f, 2, 41, 0, 3, 1, 2, 3, 4, 5, a, b, 9, 11, 12, 13, 14, 2,
    ]);
    peer.parse(0)?;
    schedule.kind = 10;
    schedule.present = 7;
    peer.session.update(schedule);
    assert_eq!(
        peer.formation_report(Some(4), None),
        json!({"welcomeType":3,"welcomeShortFormation":true,"assignedSlot":2,"placedSlot":4,
               "greenMs":null,"lapStartMs":null,"firstRaceLap":null,
               "serverOrder":{"latest":null,"beforeGreen":null}})
    );
    schedule.present = 0x3f;
    peer.session.update(schedule);
    assert_eq!(
        peer.formation_report(Some(2), Some(950)),
        json!({"welcomeType":3,"welcomeShortFormation":true,"assignedSlot":2,"placedSlot":2,
               "greenMs":1000.0,"lapStartMs":950,"firstRaceLap":null,
               "serverOrder":{"latest":null,"beforeGreen":null}})
    );
    peer.session.reset(true);
    peer.rx.extend_from_slice(&[2, 0, 0x3f, 0]);
    peer.parse(0)?;
    let report = peer.formation_report(None, None);
    assert_eq!(report["assignedSlot"], Value::Null);
    assert_eq!(report["greenMs"], Value::Null);
    assert_eq!(report["welcomeShortFormation"], true);
    peer.welcome_length_flag = 2;
    assert_eq!(
        peer.formation_report(None, None)
            .get("welcomeShortFormation"),
        Some(&Value::Null)
    );
    Ok(())
}

#[test]
fn keep_the_first_queued_race_lap_until_the_session_changes() -> io::Result<()> {
    let (mut peer, _server, _control) = local_pair()?;
    let schedule = Schedule {
        kind: 10,
        index: 1,
        present: 63,
        bounds: [0., 100., 125., 250., 2000., 3000., 0.],
    };
    let event = |sector, stamp| crate::clock::Crossing {
        sector,
        stamp,
        splits: [100; 3],
        reason: 4,
    };
    let report = |p: &Peer| p.formation_report(Some(4), Some(800))["firstRaceLap"].clone();
    peer.session.update(schedule);
    peer.sample(event(0, 300), Some(200)); // No grid slot.
    peer.grid = Some(4);
    peer.sample(event(0, 225), Some(125)); // Sector ends before green.
    assert!(report(&peer).is_null());
    assert!(peer.tx.is_empty());
    peer.sample(event(0, 300), Some(200));
    let partial = json!({
        "startMs":200,"sectorOneMs":300,"sectorTwoMs":null,"finishMs":null
    });
    assert_eq!(report(&peer), partial);
    peer.sample(event(1, 399), Some(200)); // The split does not match.
    assert_eq!(report(&peer), partial);
    peer.sample(event(1, 400), Some(200));
    peer.sample(event(2, 500), Some(500));
    let complete = json!({
        "startMs":200,"sectorOneMs":300,"sectorTwoMs":400,"finishMs":500
    });
    assert_eq!(report(&peer), complete);
    for i in 0..3 {
        peer.sample(event(i, 600 + 100 * i64::from(i)), Some(500));
    }
    assert_eq!((peer.times.laps, peer.times.eligible), (2, 0));
    assert_eq!(peer.tx.len(), 114);
    assert_eq!(report(&peer), complete);
    peer.rx.extend_from_slice(&[1, 0, 0x40]);
    peer.parse(0)?;
    assert!(report(&peer).is_null());
    peer.session.update(Schedule {
        kind: 4,
        ..schedule
    });
    peer.sample(event(0, 600), Some(500));
    assert_eq!(peer.times.sectors, 1);
    assert!(report(&peer).is_null());
    Ok(())
}

#[test]
fn replace_incomplete_first_lap_without_a_guessed_start() -> io::Result<()> {
    let (mut peer, _server, _control) = local_pair()?;
    peer.session.update(Schedule {
        kind: 10,
        present: 63,
        bounds: [0., 100., 125., 250., 2000., 3000., 0.],
        ..Schedule::default()
    });
    peer.grid = Some(1);
    for (sector, stamp, start) in [(0, 300, Some(200)), (1, 400, Some(200)), (0, 800, None)] {
        peer.sample(
            crate::clock::Crossing {
                sector,
                stamp,
                reason: 1,
                splits: [100; 3],
            },
            start,
        );
    }
    assert_eq!(peer.times.sectors, 3);
    assert_eq!(
        peer.formation_report(Some(1), None)["firstRaceLap"],
        json!({"startMs":null,"sectorOneMs":800,"sectorTwoMs":null,"finishMs":null})
    );
    Ok(())
}

#[test]
fn remove_only_the_car_that_jumps_before_the_next_send() -> io::Result<()> {
    let (mut a, stopped, _first) = local_pair()?;
    let (mut b, moving, _second) = local_pair()?;
    a.ready = true;
    b.ready = true;
    b.id = 2;
    let mut peers = Peers::from([(11, a), (12, b)]);
    for p in peers.values_mut() {
        p.placed([2500., 480., -1200.]);
    }
    for step in 1..=100 {
        assert!(check_positions(&mut peers, |_| Ok([
            2500. + step as f64 * 0.2,
            480.,
            -1200.
        ]))?
        .is_empty());
    }
    let removed = check_positions(&mut peers, |id| {
        Ok(if id == 1 {
            [0., 0.5, 0.]
        } else {
            [2520.2, 480., -1200.]
        })
    })?;
    assert_eq!(removed, [(11, 1)]);
    assert_eq!(peers.keys().copied().collect::<Vec<_>>(), [12]);
    for p in peers.values_mut() {
        p.send(&[0x1e, 2, 0])?;
    }
    let mut buf = [0; 16];
    assert_eq!(moving.recv(&mut buf)?, 3);
    stopped.set_nonblocking(true)?;
    assert_eq!(
        stopped.recv(&mut buf).unwrap_err().kind(),
        ErrorKind::WouldBlock
    );
    Ok(())
}

#[test]
fn allow_grid_and_pit_placement_but_check_the_first_step() -> io::Result<()> {
    let (p, _udp, _tcp) = local_pair()?;
    let mut peers = Peers::from([(1, p)]);
    for x in [900., -10., 5., 900.] {
        let p = peers.get_mut(&1).unwrap();
        p.last_pos = Some([0.; 3]);
        p.stopped_since = Some(Instant::now());
        p.low_rpm = true;
        p.placed([x, 0., 0.]);
        assert!(p.last_pos.is_none() && p.stopped_since.is_none() && !p.low_rpm);
        assert!(check_positions(&mut peers, |_| Ok([x + 0.1, 0., 0.]))?.is_empty());
    }
    peers.get_mut(&1).unwrap().placed([12., 0., 0.]);
    assert_eq!(check_positions(&mut peers, |_| Ok([0.; 3]))?, [(1, 1)]);
    Ok(())
}

#[test]
fn reject_non_finite_movement_and_missing_placement() -> io::Result<()> {
    for value in [None, Some(f64::NAN), Some(f64::INFINITY)] {
        let (mut p, _udp, _tcp) = local_pair()?;
        if value.is_some() {
            p.placed([0.; 3]);
        }
        let mut peers = Peers::from([(1, p)]);
        assert_eq!(
            check_positions(&mut peers, |_| Ok([0., value.unwrap_or(0.), 0.]))?,
            [(1, 1)]
        );
        assert!(peers.is_empty());
    }
    Ok(())
}

#[test]
fn send_motion_only_after_the_first_heartbeat_reply() -> io::Result<()> {
    let (mut peer, server, _control) = local_pair()?;
    let now = Instant::now();
    let mut buf = [0; 64];
    let motion = [0x1e, 2, 0];
    peer.send(&motion)?;
    assert_eq!(peer.seq, 0);
    peer.heartbeat = now - Duration::from_secs(1);
    peer.poll(123, &mut buf, false, &[])?;
    let n = server.recv(&mut buf)?;
    assert_eq!(&buf[..n], &[0x13, 2, 0]);
    server.send(&[0x14, 1, 2, 3, 4])?;
    wait_for_packet(&peer.udp)?;
    peer.heartbeat = now - Duration::from_secs(1);
    peer.poll(456, &mut buf, false, &[])?;
    let n = server.recv(&mut buf)?;
    assert_eq!(&buf[..n], &[0x16, 2, 0, 1, 2, 3, 4, 200, 1, 0, 0]);
    peer.send(&motion)?;
    assert_eq!(peer.seq, 1);
    let n = server.recv(&mut buf)?;
    assert_eq!(&buf[..n], &motion);
    Ok(())
}

#[test]
fn report_motion_on_a_secondary_connection_without_changing_opponents() -> io::Result<()> {
    let (mut peer, server, _control) = local_pair()?;
    let mut buf = [0; 128];
    let now = Instant::now();
    peer.connected = now - Duration::from_secs(20);
    peer.ready = true;
    peer.heartbeat = now - Duration::from_secs(11);
    peer.reads.beat(peer.heartbeat - Duration::from_secs(1), 20);
    peer.reads.beat(peer.heartbeat, 1020);
    peer.models.insert(7, 35);
    let mut packet = [0u8; 65];
    packet[..3].copy_from_slice(&[0x39, 1, 7]);
    server.send(&packet)?;
    wait_for_packet(&peer.udp)?;
    let msg = peer
        .poll(123, &mut buf, false, &[])
        .unwrap_err()
        .to_string();
    assert!(msg.contains("Server heartbeat lost"));
    assert!(msg.contains("Last motion packet"));
    assert!(msg.contains("Maximum poll gap"));
    assert!(msg.contains("1/96"));
    assert!(msg.contains("1000 ms locally and 1000 ms on the server"));
    assert!(peer.incoming.is_empty());
    Ok(())
}

#[test]
fn a_queued_heartbeat_takes_priority_over_a_timeout() -> io::Result<()> {
    let (mut peer, server, _control) = local_pair()?;
    let mut buf = [0; 128];
    let now = Instant::now();
    peer.connected = now - Duration::from_secs(20);
    peer.ready = true;
    peer.heartbeat = now - Duration::from_secs(11);
    peer.reads.beat(peer.heartbeat, 30);
    server.send(&[0x14, 12, 0, 0, 0])?;
    wait_for_packet(&peer.udp)?;
    peer.poll(123, &mut buf, true, &[])?;
    assert!(peer.heartbeat >= now);
    let n = server.recv(&mut buf)?;
    assert_eq!(&buf[..n], &[0x16, 2, 0, 12, 0, 0, 0, 123, 0, 0, 0]);
    let details = peer.reads.details(Instant::now(), UDP_BATCH);
    assert!(details.contains("No motion packets"));
    assert!(!details.contains("interval"));
    Ok(())
}

#[test]
fn empty_and_incomplete_updates_do_not_count_as_motion() -> io::Result<()> {
    let (mut peer, server, _control) = local_pair()?;
    let mut buf = [0; 128];
    let now = Instant::now();
    peer.connected = now - Duration::from_secs(20);
    peer.ready = true;
    peer.heartbeat = now - Duration::from_secs(11);
    for data in [[0x39, 0], [0x39, 1], [0x1e, 0]] {
        server.send(&data)?;
        wait_for_packet(&peer.udp)?;
        let msg = peer.poll(123, &mut buf, true, &[]).unwrap_err().to_string();
        assert!(msg.contains("No motion packets."));
    }
    Ok(())
}
