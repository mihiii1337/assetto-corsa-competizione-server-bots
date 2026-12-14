//! A bot owns exactly one connection and its own timing generation.
use super::*;
use crate::{
    join::Join,
    roster::{grid, Welcome},
    schedule::{self, Schedule, Session, Submission},
};
use std::{
    io::{ErrorKind, Read, Write},
    net::{TcpStream, UdpSocket},
};

#[derive(Default)]
pub(super) struct Times {
    proposed: Submission,
    pub sectors: u32,
    pub laps: u32,
    pub eligible: u32,
    pub measured: u32,
    pub last: Option<i32>,
    pub verdict: Option<&'static str>,
}
impl Times {
    fn crossing(&mut self, session: &Session, c: crate::clock::Crossing, tx: &mut Vec<u8>) {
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
            self.last = Some(ms);
            self.measured += 1;
            self.verdict = Some(match flags {
                0 => "Eligible",
                1 => "Invalid",
                _ => "Non-best",
            });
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
        let mut next = Submission::default();
        let mut frame = [0; 29];
        let n = schedule::bridge_submission(session, &self.proposed, &cross, &mut next, &mut frame);
        if n != 0 {
            tx.extend_from_slice(&frame[..n as usize]);
            self.proposed = next;
            self.sectors += 1;
            if c.sector == 2 {
                self.laps += 1;
                self.eligible += u32::from(flags == 0);
            }
        }
    }
}
pub(super) struct Peer {
    pub id: i32,
    pub car: u16,
    pub pit: usize,
    pub grid: Option<usize>,
    pub models: BTreeMap<u16, u8>,
    pub incoming: BTreeMap<u16, [u8; 63]>,
    requested: BTreeMap<u16, Instant>,
    pub conn: u16,
    pub session: Session,
    pub times: Times,
    pub seq: u8,
    pub release: Option<u64>,
    pub display: i32,
    tcp: TcpStream,
    udp: UdpSocket,
    rx: Vec<u8>,
    tx: Vec<u8>,
    location: Option<(u64, u8)>,
    heartbeat: Instant,
    pub(super) connected: Instant,
    ready: bool,
    pub stopped_since: Option<Instant>,
    pub last_pos: Option<[f64; 3]>,
}
impl Peer {
    pub fn open(spec: Join, id: i32) -> io::Result<Self> {
        let (tcp, udp, response) = spec.connect()?;
        let w = Welcome::read(&response).map_err(|_| err("Invalid server welcome"))?;
        if w.track != "misano" || w.udp_port != spec.udp {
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
            models: w.spawns.iter().map(|(&k, m)| (k, m.model)).collect(),
            incoming: BTreeMap::new(),
            requested: BTreeMap::new(),
            conn: w.conn_id,
            session: Session::default(),
            times: Times::default(),
            seq: 0,
            release: None,
            tcp,
            udp,
            rx: Vec::new(),
            tx: Vec::new(),
            location: None,
            heartbeat: now,
            connected: now,
            ready: false,
            stopped_since: None,
            last_pos: None,
        };
        p.location(0);
        p.flush()?;
        p.register()?;
        Ok(p)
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
    pub fn sample(&mut self, c: crate::clock::Crossing) {
        if self.session.schedule.kind != 10 || self.grid.is_some() {
            self.times.crossing(&self.session, c, &mut self.tx);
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
        match self.udp.send(bytes) {
            Ok(_) => {
                self.seq = self.seq.wrapping_add(1);
            }
            Err(e) if e.kind() == ErrorKind::WouldBlock => (),
            Err(e) => return Err(e),
        }
        self.flush()
    }
    fn parse(&mut self) -> io::Result<()> {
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
            match data[0] {
                0x28 if self.ready => {
                    if let Some(s) = Schedule::decode(data) {
                        self.session.update(s);
                    }
                }
                0x23 => {
                    if let Ok(spawn) = crate::roster::Reader(&data[1..]).spawn() {
                        self.models.insert(spawn.car, spawn.model);
                        self.requested.remove(&spawn.car);
                    }
                }
                0x24 if data.len() >= 3 => {
                    let car = u16::from_le_bytes([data[1], data[2]]);
                    self.models.remove(&car);
                    self.incoming.remove(&car);
                    self.requested.remove(&car);
                }
                0x3f => {
                    let rows = grid(&data[1..]).map_err(|_| err("Invalid starting grid"))?;
                    self.grid = rows
                        .iter()
                        .find(|row| row.car_id == self.car)
                        .map(|row| usize::from(row.slot));
                }
                0x3e => self.session.reset(data != [0x3e, 0]),
                0x40 => self.session.reset(false),
                _ => (),
            }
            if self.session.epoch != old {
                self.times = Times::default();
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
        if !self.ready && self.heartbeat.elapsed() >= Duration::from_millis(400) {
            self.register()?;
        }
        if self.connected.elapsed() > Duration::from_secs(12)
            && self.heartbeat.elapsed() > Duration::from_secs(10)
        {
            return Err(err("Server heartbeat lost"));
        }
        if !self.ready && self.connected.elapsed() > Duration::from_secs(12) {
            return Err(err("No server heartbeat"));
        }
        for _ in 0..96 {
            match self.udp.recv(buf) {
                Ok(n) if n >= 5 && buf[0] == 0x14 => {
                    self.ready = true;
                    self.heartbeat = Instant::now();
                    let mut reply = [0u8; 11];
                    reply[0] = 0x16;
                    reply[1..3].copy_from_slice(&self.conn.to_le_bytes());
                    reply[3..7].copy_from_slice(&buf[1..5]);
                    reply[7..].copy_from_slice(&stamp.to_le_bytes());
                    self.udp.send(&reply)?;
                }
                Ok(n) if observe => {
                    let slice = match &buf[..n] {
                        [0x1e, body @ ..] if body.len() == 63 => body,
                        [0x39, count, body @ ..] if body.len() == *count as usize * 63 => body,
                        _ => continue,
                    };
                    for row in slice.as_chunks::<63>().0 {
                        let car = u16::from_le_bytes([row[0], row[1]]);
                        if owned.contains(&car) {
                            continue;
                        }
                        if self.models.contains_key(&car) {
                            self.incoming.insert(car, *row);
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
                Ok(_) => (),
                Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                Err(e) => return Err(e),
            }
        }
        for _ in 0..8 {
            match self.tcp.read(buf) {
                Ok(0) => return Err(err("Server disconnected the bot")),
                Ok(n) => {
                    self.rx.extend_from_slice(&buf[..n]);
                    self.parse()?;
                }
                Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                Err(e) => return Err(e),
            }
        }
        self.flush()
    }
}
#[cfg(test)]
mod tests {
    use super::*;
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
        }
    }
}
