//! Transport for one car. Dropping the connection stops its reader.
use super::{relay, PrivateSession};
use crate::{
    independent::{Assignment, Observation, StartPlan},
    join::Join,
    schedule::Schedule,
};
use std::{
    collections::BTreeMap,
    io::{self, Read, Write},
    net::{Shutdown, TcpStream, UdpSocket},
    sync::mpsc::{self, Receiver},
    thread,
    time::{Duration, Instant},
};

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
            Some(last) if now.duration_since(last) >= Duration::from_secs(10) => {
                Err(io::Error::other("Lost the server UDP heartbeat."))
            }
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
    heartbeat: Heartbeat,
    pub car: Assignment,
    pub plan: StartPlan,
    pub grid: Option<Vec<u8>>,
    pub schedule: Option<(Schedule, Vec<u8>)>,
    pub sequence: u8,
    incoming: Receiver<Vec<u8>>,
    tcp: TcpStream,
    udp: UdpSocket,
}
impl Drop for Peer {
    fn drop(&mut self) {
        let _ = self.tcp.shutdown(Shutdown::Both);
    }
}

impl Peer {
    pub fn open(s: &PrivateSession, number: u16, lap_m: f64, group: u64) -> io::Result<Self> {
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
        let (tcp, udp, welcome) = join.connect()?;
        let car = Assignment::read(&welcome, &s.track).map_err(io::Error::other)?;
        if (car.number, car.model, car.udp_port) != (join.number, join.model, join.udp) {
            return Err(io::Error::other(
                "Check the car number, car model and UDP port on the server.",
            ));
        }
        let plan = StartPlan::read(&welcome, &s.track, lap_m).map_err(io::Error::other)?;
        tcp.set_nodelay(true)?;
        tcp.set_write_timeout(Some(Duration::from_secs(1)))?;
        udp.set_nonblocking(true)?;
        let mut input = tcp.try_clone()?;
        let (tx, incoming) = mpsc::sync_channel(64);
        thread::Builder::new()
            .name(format!("field-{number}"))
            .spawn(move || {
                let mut length = [0; 2];
                while input.read_exact(&mut length).is_ok() {
                    let mut packet = vec![0; usize::from(u16::from_le_bytes(length))];
                    if packet.is_empty() || input.read_exact(&mut packet).is_err() {
                        break;
                    }
                    if matches!(packet[0], 40 | 63) && tx.send(packet).is_err() {
                        break;
                    }
                }
            })?;
        Ok(Self {
            heartbeat: Heartbeat {
                start: None,
                last: None,
            },
            car,
            plan,
            grid: None,
            schedule: None,
            sequence: 0,
            tcp,
            udp,
            incoming,
        })
    }
    pub fn poll(
        &mut self,
        ping: bool,
        origin: Instant,
        mut outside: Option<&mut Outside>,
    ) -> io::Result<bool> {
        // Registration resets the server clock estimator. Stop retries
        // after the first heartbeat. Reply to each later heartbeat below.
        if ping && self.heartbeat.last.is_none() {
            let [lo, hi] = self.car.connection_id.to_le_bytes();
            self.udp.send(&[0x13, lo, hi])?;
            self.heartbeat.register(Instant::now());
        }
        for _ in 0..64 {
            match self.incoming.try_recv() {
                Ok(frame) if frame[0] == 63 => self.grid = Some(frame),
                Ok(frame) => {
                    let clock = Schedule::decode(&frame)
                        .ok_or_else(|| io::Error::other("Invalid session clock."))?;
                    if clock.present != 0 {
                        self.schedule = Some((clock, frame));
                    }
                }
                Err(mpsc::TryRecvError::Empty) => break,
                Err(_) => {
                    return Err(io::Error::other(format!(
                        "Car #{} lost the connection.",
                        self.car.number
                    )))
                }
            }
        }
        let mut bytes = [0; 2048];
        for _ in 0..256 {
            match self.udp.recv(&mut bytes) {
                Ok(n) if n > 0 && matches!(bytes[0], 0x1e | 0x39) => {
                    if let Some(cache) = outside.as_deref_mut() {
                        for row in relay::rows(&bytes[..n]).map_err(io::Error::other)? {
                            cache.store(row, Instant::now())?;
                        }
                    }
                }
                Ok(n) => {
                    let now = Instant::now();
                    let stamp = now.duration_since(origin).as_millis() as u32;
                    if let Some(reply) =
                        self.heartbeat
                            .acknowledge(&bytes[..n], self.car.connection_id, stamp, now)
                    {
                        self.udp.send(&reply)?;
                    }
                }
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                Err(e) => return Err(e),
            }
        }
        self.heartbeat
            .ready(Instant::now())
            .map_err(|e| io::Error::other(format!("Car #{}: {e}", self.car.number)))
    }
    pub fn send(&mut self, motion: bool, bytes: &[u8]) -> io::Result<()> {
        if motion {
            self.udp.send(bytes)?;
            self.sequence = self.sequence.wrapping_add(1);
            Ok(())
        } else {
            self.tcp.write_all(bytes)
        }
    }
}

// Use the relay on the first socket. Do not feed the local field back
// into itself. Keep a stable observation number for each other car.
#[derive(Default)]
pub(super) struct Outside {
    pub local: Vec<u16>,
    cars: BTreeMap<u16, (Instant, Observation)>,
}
impl Outside {
    pub fn len(&self) -> usize {
        self.cars.len()
    }
    pub fn reset(&mut self) {
        self.cars.clear();
    }
    fn store(&mut self, row: &[u8; 63], now: Instant) -> io::Result<()> {
        let id = u16::from_le_bytes([row[0], row[1]]);
        if self.local.contains(&id) {
            return Ok(());
        }
        let number = match self.cars.get(&id) {
            Some((_, car)) => car.number,
            None => (901..=924)
                .find(|&n| self.cars.values().all(|(_, car)| car.number != n))
                .ok_or_else(|| io::Error::other("More than 24 other cars."))?,
        };
        // The other car uses a separate clock. Start the local age at receipt.
        let stamp = u32::from_le_bytes(row[3..7].try_into().unwrap());
        let car = relay::observe(row, number, f64::from(stamp), 0).map_err(io::Error::other)?;
        self.cars.insert(id, (now, car));
        Ok(())
    }
    pub fn snapshot(&mut self, now: Instant) -> Vec<Observation> {
        self.cars
            .retain(|_, (time, _)| now.duration_since(*time) <= Duration::from_millis(70));
        self.cars
            .values()
            .map(|&(time, mut car)| {
                let dt = now.duration_since(time).as_secs_f64();
                car.x_m += car.vx_mps * dt;
                car.z_m += car.vz_mps * dt;
                car
            })
            .collect()
    }
}
#[cfg(test)]
mod tests {
    use super::*;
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
    fn skip_local_cars_and_expire_other_cars() {
        let mut cache = Outside::default();
        cache.local.push(1001);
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
