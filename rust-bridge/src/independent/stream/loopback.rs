//! Opt-in integration test. Use a fresh, isolated ACCD server on loopback.
use super::*;
use crate::{independent::Assignment, join::Join, schedule::Schedule};
use std::{
    collections::{BTreeMap, BTreeSet},
    net::{Ipv4Addr, Shutdown, TcpStream, UdpSocket},
    sync::mpsc::{self, Receiver},
    thread,
    time::{Duration, Instant},
};

struct Peer {
    car: Assignment,
    tcp: TcpStream,
    udp: UdpSocket,
    incoming: Receiver<Vec<u8>>,
    sequence: u8,
    best: Option<u64>,
    moving: BTreeSet<u16>,
    location: Option<u8>,
    grid: Option<Vec<u8>>,
}

impl Drop for Peer {
    fn drop(&mut self) {
        let _ = self.tcp.shutdown(Shutdown::Both);
    }
}

impl Peer {
    fn open(i: u16, track: &str) -> Self {
        let join = Join {
            host: Ipv4Addr::LOCALHOST,
            tcp: 49632,
            udp: 49631,
            team: "Local test".into(),
            first: "Test".into(),
            last: format!("Car{i}"),
            password: String::new(),
            short: "TST".into(),
            identity: format!("S9000000000000{i:04}"),
            number: 101 + (i * 7 + 4) % 24,
            model: 35,
        };
        let (tcp, udp, welcome) = join.connect().unwrap();
        let car = Assignment::read(&welcome, track).unwrap();
        assert_eq!(
            (car.udp_port, car.number, car.model),
            (join.udp, join.number, join.model)
        );
        tcp.set_nodelay(true).unwrap();
        tcp.set_write_timeout(Some(Duration::from_secs(1))).unwrap();
        udp.set_nonblocking(true).unwrap();
        let (tx, incoming) = mpsc::sync_channel(32);
        let mut input = tcp.try_clone().unwrap();
        thread::spawn(move || {
            let mut length = [0; 2];
            while input.read_exact(&mut length).is_ok() {
                let mut packet = vec![0; u16::from_le_bytes(length) as usize];
                if input.read_exact(&mut packet).is_err() {
                    break;
                }
                if matches!(packet.first(), Some(40 | 63)) && tx.send(packet).is_err() {
                    break;
                }
            }
        });
        Self {
            car,
            tcp,
            udp,
            incoming,
            sequence: 0,
            best: None,
            moving: BTreeSet::new(),
            location: None,
            grid: None,
        }
    }

    fn poll(&mut self, start: &mut Option<(Vec<u8>, Instant)>) {
        for _ in 0..32 {
            match self.incoming.try_recv() {
                Ok(m) if m[0] == 63 => self.grid = Some(m),
                Ok(m) => {
                    let s = Schedule::decode(&m).expect("Invalid schedule");
                    if s.kind == 4 && s.present == 63 && start.is_none() {
                        *start = Some((m, Instant::now()));
                    }
                }
                Err(mpsc::TryRecvError::Empty) => break,
                Err(_) => panic!("Car {} lost the connection.", self.car.number),
            }
        }
        let mut bytes = [0; 2048];
        for _ in 0..256 {
            match self.udp.recv(&mut bytes) {
                Ok(n) if n > 0 && matches!(bytes[0], 0x1e | 0x39) => {
                    for row in relay::rows(&bytes[..n]).unwrap() {
                        let id = u16::from_le_bytes([row[0], row[1]]);
                        let speed =
                            |i: usize| f32::from_le_bytes(row[i..i + 4].try_into().unwrap());
                        let (vx, vz) = (speed(33), speed(41));
                        assert!(
                            vx.is_finite() && vz.is_finite(),
                            "Invalid velocity for car {id}."
                        );
                        if id != self.car.car_id && vx.hypot(vz) > 5. {
                            self.moving.insert(id);
                        }
                    }
                }
                Ok(_) => (),
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                Err(e) => panic!("{e}"),
            }
        }
    }
}

#[test]
#[ignore = "requires an isolated loopback server, qualifying, a race and local circuit files"]
fn private_qualifying() {
    let track = std::env::var("BOT_TEST_TRACK").unwrap();
    let folder = std::env::var_os("BOT_TEST_LAYOUTS").unwrap();
    let count: u16 = std::env::var("BOT_TEST_CARS").unwrap().parse().unwrap();
    assert!((2..=24).contains(&count));
    let mut args = vec![
        "--server-track".into(),
        track.clone().into(),
        folder,
        "--motion".into(),
        "12".into(),
        "--location-frames".into(),
        "--timing-frames".into(),
        "--timing".into(),
    ];
    if let Ok(metres) = std::env::var("BOT_TEST_DISTANCES") {
        let values: Vec<_> = metres
            .split_whitespace()
            .map(|v| v.parse::<f64>().unwrap().to_string())
            .collect();
        assert_eq!(values.len(), 3);
        args.extend(values.into_iter().map(OsString::from));
    } else {
        args.push("default".into())
    }
    let (course, reports) = course(&args).unwrap();
    let mut peers = BTreeMap::new();
    for i in 0..count {
        let peer = Peer::open(i, &track);
        assert!(peers.insert(peer.car.number, peer).is_none());
    }
    let mut start = None;
    let mut field = None;
    let mut locations = updates::Locations::default();
    let mut next_ping = Instant::now();
    let mut deadline = next_ping + Duration::from_secs(15);
    let mut tick = 0;
    let mut done = false;
    while peers.values().any(|p| p.grid.is_none()) {
        let ping = Instant::now() >= next_ping;
        assert!(
            Instant::now() < deadline,
            "Check the qualifying schedule and the race grid."
        );
        for peer in peers.values_mut() {
            if ping {
                let [lo, hi] = peer.car.connection_id.to_le_bytes();
                peer.udp.send(&[0x13, lo, hi]).unwrap();
            }
            peer.poll(&mut start);
        }
        if ping {
            next_ping = Instant::now() + Duration::from_secs(1);
        }
        if done || peers.values().any(|p| p.grid.is_some()) || start.is_none() {
            thread::sleep(Duration::from_millis(10));
            continue;
        }
        let (schedule, origin) = start.as_ref().unwrap();
        let request = if field.is_none() {
            let end_ms = Schedule::decode(schedule).unwrap().bounds[5];
            assert!((0.0..=2_400_000.0).contains(&end_ms));
            deadline = *origin + Duration::from_millis(end_ms as u64 + 60_000);
            let cars: Vec<_> = peers
                .values()
                .map(|p| json!({"number":p.car.number,"slot":p.car.slot}))
                .collect();
            json!({"op":"pitclock","index":schedule[1],"schedule":schedule,"epoch":1,"startMs":0,"cars":cars})
        } else {
            let target = *origin + Duration::from_millis((tick + 12) * 5 / 2);
            thread::sleep(target.saturating_duration_since(Instant::now()));
            let dest: Vec<_> = peers
                .values()
                .map(|p| {
                    json!({"number":p.car.number,"carId":p.car.car_id,
                    "connectionId":p.car.connection_id,"sequence":p.sequence})
                })
                .collect();
            json!({"op":"advance","epoch":1,"ticks":12,"updates":dest})
        };
        let Response::Once(reply) = handle(
            &course,
            reports,
            &mut field,
            &mut locations,
            request.to_string().as_bytes(),
        )
        .unwrap() else {
            unreachable!()
        };
        let row = reply.fields;
        tick = row["tick"].as_u64().unwrap();
        for key in ["locationFrames", "updates", "timingFrames"] {
            let frames = if key == "updates" {
                json!(reply.updates)
            } else {
                row[key].clone()
            };
            for frame in frames.as_array().into_iter().flatten() {
                let number = u16::try_from(frame["number"].as_u64().unwrap()).unwrap();
                let p = peers.get_mut(&number).unwrap();
                let bytes: Vec<u8> = serde_json::from_value(frame["bytes"].clone()).unwrap();
                if key == "updates" {
                    p.udp.send(&bytes).unwrap();
                    p.sequence = p.sequence.wrapping_add(1);
                } else {
                    if key == "locationFrames" {
                        let [lo, hi] = p.car.car_id.to_le_bytes();
                        let next = match p.location {
                            None => 2,
                            Some(2) => 1,
                            _ => panic!("Unexpected location change for car {number}."),
                        };
                        assert_eq!(bytes, [4, 0, 0x32, lo, hi, next]);
                        p.location = Some(next);
                        println!("Car {number} location {next} at {} ms.", tick * 5 / 2);
                    }
                    p.tcp.write_all(&bytes).unwrap();
                }
            }
        }
        for lap in row["laps"].as_array().unwrap() {
            assert_eq!(lap["valid"], true);
            let number = lap["number"].as_u64().unwrap() as u16;
            let ms = lap["elapsedMs"].as_u64().unwrap();
            let p = peers.get_mut(&number).unwrap();
            p.best = Some(ms.min(p.best.unwrap_or(ms)));
            println!("Lap {number} {ms} {}", lap["sectorsMs"]);
        }
        done = row["results"]
            .as_array()
            .is_some_and(|results| results.len() == count as usize);
    }
    let grid = peers.values().next().unwrap().grid.as_ref().unwrap();
    let rows = crate::grid::grid(&grid[1..]).unwrap();
    assert_eq!(rows.len(), count as usize);
    for peer in peers.values() {
        assert_eq!(peer.grid.as_ref(), Some(grid));
        let row = rows.iter().find(|r| r.car_id == peer.car.car_id).unwrap();
        println!(
            "Car {} box {} moving {} best {:?} grid {} ms {}",
            peer.car.number,
            peer.car.slot,
            peer.moving.len(),
            peer.best,
            row.slot,
            row.qualifying_ms
        );
        assert_eq!(peer.location, Some(1));
        for other in peers.values().filter(|p| p.car != peer.car) {
            assert!(
                peer.moving.contains(&other.car.car_id),
                "Car {} did not receive motion from car {}.",
                peer.car.number,
                other.car.number
            );
        }
        let best = peer
            .best
            .expect("Allow more time for the last car to set a lap.");
        assert_eq!(u64::from(row.qualifying_ms), best);
    }
    assert!(rows
        .windows(2)
        .all(|r| r[0].qualifying_ms <= r[1].qualifying_ms));
}
