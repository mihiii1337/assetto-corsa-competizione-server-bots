//! Run the private session on loopback sockets with a fixed test clock.
use super::super::{Roster, RosterChange};
use super::*;
use crate::independent::stream::ClosedCourse;
use std::net::{Ipv4Addr, TcpListener};
use std::sync::atomic::{AtomicBool, Ordering};

struct Server {
    race_start_ms: Option<f32>,
    tcp: TcpStream,
    udp: UdpSocket,
}

fn car(slot: u8, kind: u8) -> (Peer, Server) {
    let address = (Ipv4Addr::LOCALHOST, 0);
    let listener = TcpListener::bind(address).unwrap();
    let tcp = TcpStream::connect(listener.local_addr().unwrap()).unwrap();
    let remote = listener.accept().unwrap().0;
    let udp = UdpSocket::bind(address).unwrap();
    let socket = UdpSocket::bind(address).unwrap();
    socket.connect(udp.local_addr().unwrap()).unwrap();
    udp.connect(socket.local_addr().unwrap()).unwrap();
    udp.set_nonblocking(true).unwrap();
    socket.set_nonblocking(true).unwrap();
    let number = 70 + u16::from(slot);
    let frame = clock_frame(kind);
    let start_tables = Arc::new(StartTables::default());
    let peer = Peer {
        requested: 100 + u16::from(slot),
        car: Assignment {
            number,
            slot,
            car_id: number + 100,
            connection_id: number + 200,
            udp_port: socket.local_addr().unwrap().port(),
            model: 35,
        },
        plan: crate::independent::assignment::Formation {
            zones: [0.75, 0.95, 0.98],
            short: true,
            extra_lap_ms: 0.,
        }
        .session("misano", 250., 3)
        .unwrap(),
        grid: None,
        schedule: Some((Schedule::decode(&frame).unwrap(), frame)),
        received_clock: false,
        pit_ended: false,
        sequence: 0,
        results: None,
        incoming: read_frames(&tcp, number, number + 100, start_tables.clone()).unwrap(),
        start_tables,
        tcp,
        udp,
        reads: diagnostics::Reads::default(),
        heartbeat: Heartbeat {
            start: None,
            last: Some(Instant::now()),
        },
        send_error: None,
    };
    (
        peer,
        Server {
            race_start_ms: None,
            tcp: remote,
            udp: socket,
        },
    )
}

fn run(
    kind: u8,
    count: u8,
    step: impl FnMut(&mut [Server], &serde_json::Value, &mpsc::Sender<RosterChange>) -> bool,
) -> io::Result<()> {
    recorded(kind, count, &mut Default::default(), step)
}

fn recorded(
    kind: u8,
    count: u8,
    record: &mut crate::independent::SessionRecord,
    mut step: impl FnMut(&mut [Server], &serde_json::Value, &mpsc::Sender<RosterChange>) -> bool,
) -> io::Result<()> {
    // Each session uses real sockets and a clock that cannot pause. Run only
    // one timed session at a time. Wait before the first heartbeat and the
    // clock origin so that this wait cannot consume a deadline.
    static SESSION: std::sync::Mutex<()> = std::sync::Mutex::new(());
    let _session = SESSION.lock().unwrap_or_else(|error| error.into_inner());

    let course = ClosedCourse::mixed().unwrap();
    let (peers, mut servers): (Vec<_>, Vec<_>) = (1..=count).map(|i| car(i, kind)).unzip();
    let config = PrivateSession {
        host: Ipv4Addr::LOCALHOST,
        tcp: 0,
        udp: 0,
        track: String::new(),
        password: String::new(),
        count,
        folder: Default::default(),
        timing: None,
    };
    let stop = AtomicBool::new(false);
    let (tx, rx) = mpsc::channel();
    let origin = Instant::now();
    thread::scope(|scope| {
        let mut roster = Roster::new(scope, &config, &stop, &rx, 0, origin);
        PrivateSession::drive(
            &mut roster,
            &stop,
            &course,
            peers,
            origin,
            |row| {
                assert!(
                    origin.elapsed() < Duration::from_secs(15),
                    "No progress: {row}"
                );
                // The simulated server starts the countdown at the first open
                // report. Use the driver's clock and one time for all cars.
                // Take the time before a test delays delivery of the grid.
                if row["phase"] == "open" && servers[0].race_start_ms.is_none() {
                    let start = origin.elapsed().as_millis() as f32;
                    for server in &mut servers {
                        server.race_start_ms = Some(start);
                    }
                }
                if step(&mut servers, &row, &tx) {
                    stop.store(true, Ordering::Relaxed);
                }
            },
            record,
        )
    })
}

#[test]
fn keep_the_session_clock_and_relay_after_the_first_socket_closes() {
    let mut lost_at = 0;
    let mut resumed = false;
    let mut observed = false;
    run(0, 3, |servers, row, tx| {
        let tick = row["tick"].as_u64().unwrap_or_default();
        if tick < 120 {
            return false;
        }
        if lost_at == 0 {
            servers[0].tcp.shutdown(Shutdown::Both).unwrap();
            lost_at = tick;
        }
        let mut packet = [0; 64];
        packet[0] = 0x1e;
        packet[1] = 45;
        packet[4..8].copy_from_slice(&(tick as u32).to_le_bytes());
        packet[10..14].copy_from_slice(&800_f32.to_le_bytes());
        servers[1].udp.send(&packet).unwrap();
        let Some(loss) = row["lastDisconnect"].as_str() else {
            return false;
        };
        assert!(loss.contains("#71"));
        assert_eq!(row["epoch"], 1);
        assert!(tick > lost_at);
        assert_eq!(row["cars"][0]["number"], 72);
        assert_eq!(row["cars"][0]["slot"], 2);
        if !resumed {
            assert_eq!(row["connected"], 2);
            assert_eq!(row["rosterRevision"], 0);
            tx.send(RosterChange::Remove {
                epoch: 1,
                number: 73,
            })
            .unwrap();
            resumed = true;
        } else {
            assert_eq!(row["rosterRevision"], 1);
            assert_eq!(row["rosterError"], false);
            assert_eq!(row["connected"], 1);
            observed |= row["observed"] == 1;
        }
        observed && tick > lost_at + 240
    })
    .unwrap();
    assert!(resumed && observed);
}

#[test]
fn keep_qualifying_with_one_heartbeat_and_two_timeouts() {
    let mut continued = false;
    let mut warnings = String::new();
    run(4, 3, |servers, row, _| {
        servers[1].udp.send(&[0x14, 0, 0, 0, 0]).unwrap();
        if let Some(message) = row["lastDisconnect"].as_str() {
            warnings.push_str(message);
        }
        if row["connected"] == 1 {
            assert_eq!(row["session"], "qualifying");
            assert_eq!(row["cars"][0]["number"], 72);
            assert!(warnings.contains("#71") && warnings.contains("#73"));
            assert!(warnings.contains("timeout"));
            assert!(warnings.contains("UDP heartbeat"));
            assert!(warnings.contains("poll gap"));
            if continued {
                return true;
            }
            continued = true;
        }
        false
    })
    .unwrap();
    assert!(continued);
}

#[test]
fn keep_the_report_interval_when_a_late_batch_stops_the_group() {
    let mut delayed = false;
    let mut record = Default::default();
    let error = recorded(4, 1, &mut record, |_, row, _| {
        if !delayed && row["phase"] == "open" {
            delayed = true;
            thread::sleep(Duration::from_millis(2150));
        }
        false
    })
    .unwrap_err();
    assert!(delayed && error.to_string().contains("two seconds behind"));
    let saved = serde_json::to_value(record).unwrap();
    assert_eq!(saved["reason"], "simulation-delay");
    assert_eq!(saved["heartbeatTimeouts"], 0);
    let interval = &saved["lateBatch"];
    assert!(interval["delayMs"].as_u64().unwrap() >= 2000);
    assert!(interval["reportMs"].as_u64().unwrap() >= 2100);
}

#[test]
fn stop_on_an_invalid_clock_or_an_empty_message() {
    for frame in [&[1, 0, 40][..], &[0, 0]] {
        let mut sent = false;
        let mut record = Default::default();
        let err = recorded(0, 2, &mut record, |servers, row, _| {
            if !sent && row["phase"] == "open" {
                servers[1].tcp.write_all(frame).unwrap();
                sent = true;
            }
            false
        })
        .unwrap_err();
        assert!(sent && !connection_lost(&err), "{err}");
        let end = serde_json::to_value(record).unwrap();
        assert_eq!(end["reason"], "worker-failure");
        assert!(end.get("lateBatch").is_none());
        assert_eq!(end["phase"], "open");
        assert_eq!(end["session"], "practice");
    }
}

#[test]
fn stop_if_the_last_car_or_a_car_on_hold_loses_tcp() {
    for count in [1, 2] {
        let mut closed = false;
        let mut record = Default::default();
        let error = recorded(0, count, &mut record, |servers, row, _| {
            if !closed
                && ((count == 1 && row["phase"] == "open") || (count == 2 && row["tick"] == 0))
            {
                servers[0].tcp.shutdown(Shutdown::Both).unwrap();
                closed = true;
            }
            false
        })
        .unwrap_err();
        assert!(closed && connection_lost(&error), "{error}");
        let end = serde_json::to_value(record).unwrap();
        assert_eq!(end["active"], count - 1);
        assert_eq!(
            end["reason"],
            if count == 1 {
                "all-connections-lost"
            } else {
                "connection-loss"
            }
        );
    }
}

#[test]
fn defer_a_failed_write_until_the_next_poll() {
    let (mut peer, _server) = car(1, 0);
    peer.tcp.shutdown(Shutdown::Write).unwrap();
    peer.send(false, &[1, 0, 1], "open").unwrap();
    peer.send(true, &[42], "open").unwrap();
    assert_eq!(peer.sequence, 0);
    assert!(connection_lost(
        &peer.poll(false, Instant::now(), None).unwrap_err()
    ));
}

#[test]
fn keep_motion_sequences_for_survivors_in_a_full_field() {
    let mut counts = [0_u8; 24];
    let mut sent = false;
    let mut resumed = None;
    run(4, 24, |servers, row, _| {
        for (index, server) in servers.iter().enumerate() {
            let mut packet = [0; 2048];
            while let Ok(size) = server.udp.recv(&mut packet) {
                assert!(size >= 10);
                assert_eq!(
                    u16::from_le_bytes([packet[3], packet[4]]),
                    171 + index as u16
                );
                assert_eq!(packet[5], counts[index]);
                counts[index] = counts[index].wrapping_add(1);
            }
        }
        if !sent && row["phase"] == "open" {
            for index in [0, 11, 23] {
                servers[index].tcp.shutdown(Shutdown::Both).unwrap();
            }
            sent = true;
        }
        if row["connected"] == 21 {
            let cars = row["cars"].as_array().unwrap();
            assert_eq!(cars.len(), 21);
            if let Some(start) = resumed {
                for car in cars {
                    let i = car["slot"].as_u64().unwrap() as usize - 1;
                    assert!(![0, 11, 23].contains(&i));
                    assert_eq!(car["number"], 71 + i);
                    assert!(counts[i] > start);
                }
                return true;
            }
            resumed = Some(counts[1]);
        }
        false
    })
    .unwrap();
    assert!(resumed.is_some());
}

#[test]
fn keep_the_group_stop_when_a_grid_arrives_before_the_disconnect() {
    let mut sent = false;
    let err = run(4, 2, |servers, row, _| {
        if !sent && row["phase"] == "open" {
            servers[0].tcp.write_all(&[1, 0, 63]).unwrap();
            servers[0].tcp.shutdown(Shutdown::Write).unwrap();
            sent = true;
        }
        false
    })
    .unwrap_err();
    assert!(sent && connection_lost(&err), "{err}");
}

#[test]
fn a_race_write_error_without_a_grid_is_immediate() {
    let (mut peer, _server) = car(1, 10);
    peer.tcp.shutdown(Shutdown::Write).unwrap();
    assert!(connection_lost(
        &peer.send(false, &[1, 0, 1], "green").unwrap_err()
    ));
}

#[test]
fn do_not_continue_with_the_previous_clock_after_a_reset() {
    let mut sent = false;
    let result = run(0, 2, |servers, row, _| {
        if !sent && row["phase"] == "open" {
            let mut reset = [0; 34];
            reset[..4].copy_from_slice(&[32, 0, 40, 8]);
            servers[1].tcp.write_all(&reset).unwrap();
            servers[1].tcp.shutdown(Shutdown::Write).unwrap();
            sent = true;
        }
        row["lastDisconnect"].is_string()
    });
    assert!(
        sent && result.as_ref().is_err_and(connection_lost),
        "{result:?}"
    );
}

#[test]
fn stop_at_a_weekend_reset_even_with_the_same_next_session() {
    check_restart(vec![1, 0, 0x40], "weekend");
}

#[test]
fn stop_when_the_server_restarts_the_same_session() {
    let mut reset = vec![0; 34];
    reset[..4].copy_from_slice(&[32, 0, 40, 7]);
    check_restart(reset, "restarted");
}

fn check_restart(mut reset: Vec<u8>, expected: &str) {
    let mut sent = false;
    let result = run(0, 2, |servers, row, _| {
        if !sent && row["phase"] == "open" {
            let next = clock_frame(0);
            reset.extend((next.len() as u16).to_le_bytes());
            reset.extend(next);
            servers[1].tcp.write_all(&reset).unwrap();
            servers[1].tcp.shutdown(Shutdown::Write).unwrap();
            sent = true;
        }
        row["lastDisconnect"].is_string()
    });
    assert!(
        sent && result
            .as_ref()
            .is_err_and(|e| e.to_string().contains(expected)),
        "{result:?}"
    );
}

fn clock_frame(kind: u8) -> Vec<u8> {
    let mut frame = vec![40, 7];
    for value in [0_f32, 0., 0., 0., 60000., 70000.] {
        frame.push(1);
        frame.extend(value.to_le_bytes());
    }
    frame.push(0);
    let mut tail = [0; 23];
    tail[18] = kind;
    frame.extend(tail);
    frame
}

fn practice_results() -> Vec<u8> {
    let mut frame = vec![0x3e, 8];
    for _ in 0..8 {
        frame.extend([0; 23]);
        frame.extend([0, 0, 0, 0, 0, 1, 1, 0]);
        frame.extend([172, 0, 72, 0]);
        frame.extend([0; 30]);
        frame.extend([1, 0]);
    }
    let mut bytes = (frame.len() as u16).to_le_bytes().to_vec();
    bytes.extend(frame);
    bytes
}

#[test]
fn stop_if_a_car_leaves_after_practice_results_before_the_new_clock() {
    let mut sent = false;
    let result = run(0, 2, |servers, row, _| {
        if !sent && row["phase"] == "open" {
            servers[1].tcp.write_all(&practice_results()).unwrap();
            servers[1].tcp.shutdown(Shutdown::Write).unwrap();
            sent = true;
        }
        row["lastDisconnect"].is_string()
    });
    assert!(
        sent && result.as_ref().is_err_and(connection_lost),
        "{result:?}"
    );
}

#[test]
fn open_qualifying_after_practice_results_and_a_new_clock() {
    let mut sent = false;
    let mut started = false;
    run(0, 2, |servers, row, _| {
        if !sent && row["phase"] == "open" {
            let mut data = practice_results();
            let mut empty = [0; 34];
            empty[..4].copy_from_slice(&[32, 0, 40, 8]);
            data.extend(empty);
            let mut next = clock_frame(4);
            next[1] = 8;
            data.extend((next.len() as u16).to_le_bytes());
            data.extend(next);
            for server in servers {
                server.tcp.write_all(&data).unwrap();
            }
            sent = true;
        }
        if row["session"] == "qualifying" && row["phase"] == "open" {
            assert_eq!(row["epoch"], 2);
            assert_eq!(row["connected"], 2);
            started = true;
        }
        started
    })
    .unwrap();
    assert!(started);
}

fn send_frame(server: &mut Server, frame: &[u8]) {
    let mut bytes = (frame.len() as u16).to_le_bytes().to_vec();
    bytes.extend(frame);
    server.tcp.write_all(&bytes).unwrap();
}

fn race_clock(count: usize) -> Vec<u8> {
    race_frame(0., count, 60000., 70000.)
}

fn race_frame(start: f32, count: usize, flag: f32, end: f32) -> Vec<u8> {
    let mut bytes = vec![40, 8];
    for time in [0., 1200., 1200., 3200., flag, end].into_iter().take(count) {
        bytes.push(1);
        bytes.extend((start + time).to_le_bytes());
    }
    bytes.extend(vec![0; 7 - count]);
    let mut tail = [0; 23];
    tail[18] = 10;
    bytes.extend(tail);
    bytes
}

#[test]
fn the_grid_countdown_does_not_use_the_formation_timeout() {
    let (mut peer, _server) = car(1, 10);
    let mut frame = race_clock(2);
    frame[8..12].copy_from_slice(&300_000_f32.to_le_bytes());
    let clock = Schedule::decode(&frame).unwrap();
    assert_eq!(clock.bounds[1], 300_000.);
    peer.schedule = Some((clock, frame));
    peer.grid = Some(vec![63, 1, 171, 0, 1, 0, 0, 0, 0, 2]);
    let mut run = super::super::Run::default();
    let origin = Instant::now();
    run.begin(&clock, peer.grid.clone(), origin, origin);
    assert!(!run.green_timeout(Duration::from_secs(340), peer.plan));
    assert!(!run.green_timeout(Duration::from_secs(600), peer.plan));
    assert!(run.green_timeout(Duration::from_millis(600_001), peer.plan));
}

#[test]
fn only_a_short_formation_sets_the_approach_distance() {
    for short in [false, true] {
        let (mut peer, _server) = car(1, 10);
        peer.plan.rules.short = short;
        peer.plan = peer.plan.rules.session("misano", 250., 3).unwrap();
        let frame = race_clock(2);
        peer.schedule = Some((Schedule::decode(&frame).unwrap(), frame));
        peer.grid = Some(vec![63, 1, 171, 0, 1, 0, 0, 0, 0, 2]);
        let mut run = super::super::Run {
            epoch: 1,
            kind: 4,
            ..Default::default()
        };
        let cmd = run
            .command(
                &[peer],
                &mut Outside::default(),
                Instant::now(),
                &mut crate::independent::SessionRecord::default(),
            )
            .unwrap()
            .unwrap();
        assert_eq!(cmd["op"], "race");
        assert_eq!(cmd.get("formationM").is_some(), short);
        let crate::independent::stream::Command::Race { formation_m, .. } =
            serde_json::from_slice(&serde_json::to_vec(&cmd).unwrap()).unwrap()
        else {
            panic!("Expected a race command.");
        };
        assert_eq!(formation_m, short.then_some(20.));
    }
}

#[test]
fn allow_an_extra_lap_but_keep_the_server_deadline() {
    let (peer, _server) = car(1, 10);
    let mut plan = peer.plan;
    let mut run = super::super::Run {
        release_ms: 30_000.,
        seen: 7,
        ..Default::default()
    };
    let gate = Duration::from_millis(367_890);
    assert!(run.green_timeout(gate, plan));
    plan.rules.extra_lap_ms = 5400. * 3600. / 70.;
    assert!(!run.green_timeout(gate, plan));
    assert!(!run.green_timeout(Duration::from_secs(607), plan));
    assert!(run.green_timeout(Duration::from_secs(608), plan));
    run.release_ms = 3_200_000.;
    assert!(!run.green_timeout(Duration::from_secs(3600), plan));
    assert!(run.green_timeout(Duration::from_millis(3_600_001), plan));
    run.seen = 63;
    assert!(!run.green_timeout(Duration::from_secs(3601), plan));
}

fn send_race_clock(server: &mut Server, count: usize, flag: f32, end: f32) {
    let start = server
        .race_start_ms
        .expect("Wait for the first open report");
    send_frame(server, &race_frame(start, count, flag, end));
}

#[test]
fn late_grid_and_overtime_use_one_clock() {
    let start = 2294.;
    let bounds = |count, end| {
        Schedule::decode(&race_frame(start, count, 4000., end))
            .unwrap()
            .bounds
    };
    let grid = bounds(2, 6000.);
    let green = bounds(6, 6000.);
    let extended = bounds(6, 8000.);
    assert_eq!(&grid[..2], &[2294., 3494.]);
    assert_eq!(&green[..2], &grid[..2]);
    assert_eq!(&green[2..6], &[3494., 5494., 6294., 8294.]);
    assert_eq!(&extended[..5], &green[..5]);
    assert_eq!(extended[5], 10294.);
}

fn start_race(servers: &mut [Server]) {
    // Reverse qualifying order. The pit box is not the race slot.
    let mut grid = vec![63, servers.len() as u8];
    for id in (171..171 + servers.len() as u16).rev() {
        grid.extend(id.to_le_bytes());
        grid.extend([1, 0, 0, 0, 0, 2]);
    }
    for server in servers {
        send_frame(server, &grid);
        send_race_clock(server, 2, 60000., 70000.);
    }
}

fn race_results(numbers: &[u8]) -> Vec<u8> {
    let mut table = practice_results()[2..].to_vec();
    table[1] = 9;
    let mut tail = [0; 23];
    tail[18] = 10;
    table.extend(tail);
    table.extend([0, 0, 0, 0, 0, 1, numbers.len() as u8, 0]);
    for &n in numbers {
        table.extend([100 + n, 0, n, 0]);
        table.extend([0; 30]);
    }
    table.extend([1, 0]);
    table
}

fn live_table(leader: u16, local: u16) -> Vec<u8> {
    let mut table = vec![0x36, 0, 0, 0, 0, 0, 1, 2, 0];
    for (id, laps) in [(171u16, leader), (172, local)] {
        table.extend(id.to_le_bytes());
        table.extend([0; 20]);
        table.extend(laps.to_le_bytes());
        table.extend([0; 10]);
    }
    table.extend([1, 0]);
    table
}

#[test]
fn keep_tables_between_grid_and_race_clock() {
    let grid = [63, 1, 172, 0, 1, 0, 0, 0, 0, 2];
    let mut other = race_clock(0);
    other[1] = 9;
    for (intermediate, keep) in [
        (None, true),
        (Some(race_clock(0)), true),
        (Some(other), false),
        (Some(vec![0x40]), false),
        (Some(vec![0x3e, 0]), false),
        (Some(vec![63, 0]), false),
        (Some(clock_frame(4)), false),
    ] {
        let (peer, mut server) = car(2, 4);
        send_frame(&mut server, &live_table(1, 0));
        send_frame(&mut server, &grid);
        send_frame(&mut server, &live_table(1, 0));
        send_frame(&mut server, &live_table(0, 0));
        if let Some(frame) = &intermediate {
            send_frame(&mut server, frame);
        }
        let clock = race_clock(2);
        send_frame(&mut server, &clock);
        loop {
            let next = peer.incoming.recv_timeout(Duration::from_secs(3)).unwrap();
            if next == clock {
                break;
            }
        }
        let tables = &peer.start_tables;
        if !keep {
            assert!(tables.first.get().is_none() && tables.gap.get().is_none());
        } else {
            let first = tables.first.get().unwrap();
            assert_eq!(first.0, 8);
            assert_eq!(tables.gap.get(), Some(first));
        }
    }
}

#[test]
fn keep_receipt_times_when_a_later_table_clears_the_gap() {
    let mut stage = 0;
    let mut record = crate::independent::SessionRecord::default();
    recorded(4, 2, &mut record, |servers, row, _| {
        match stage {
            0 if row["phase"] == "open" => {
                send_frame(&mut servers[1], &live_table(1, 0));
                start_race(servers);
                send_frame(&mut servers[1], &live_table(0, 0));
            }
            1 if row["session"] == "race" => {
                for server in servers {
                    send_frame(server, &live_table(1, 0));
                    send_frame(server, &live_table(0, 0));
                    send_race_clock(server, 6, 60000., 70000.);
                }
            }
            2 if row["phase"] == "green" => return true,
            _ => return false,
        }
        stage += 1;
        false
    })
    .unwrap();
    assert_eq!(stage, 2);
    let value = serde_json::to_value(record).unwrap();
    let order = &value["startOrder"];
    let first = order["firstTableMs"].as_u64().unwrap();
    let gap = order["firstOneLapGapMs"].as_u64().unwrap();
    assert!(first <= gap && (gap as f64) < order["greenMs"].as_f64().unwrap());
    assert_eq!(order.as_object().unwrap().len(), 3);
}

#[test]
fn do_not_assign_receipts_to_a_different_race() {
    let mut record = crate::independent::SessionRecord::default();
    let (peer, _server) = car(2, 4);
    let now = Instant::now();
    let origin = now - Duration::from_millis(4000);
    peer.start_tables.observe(8, &live_table(1, 0), 172, now);
    let snapshot = |r: &crate::independent::SessionRecord| {
        serde_json::to_value(r).unwrap()["startOrder"].clone()
    };
    record.start_order(std::slice::from_ref(&peer), 7, origin);
    let other = snapshot(&record);
    assert!(other["firstTableMs"].is_null() && other["firstOneLapGapMs"].is_null());
    record.start_order(&[peer], 8, origin);
    let early = snapshot(&record);
    assert!(early["greenMs"].is_null());
    assert_eq!(early["firstTableMs"], 4000);
    assert_eq!(early["firstOneLapGapMs"], 4000);
}

#[test]
fn use_the_accepted_green_time_when_the_server_clock_moves() {
    let mut record = crate::independent::SessionRecord::default();
    let mut stage = 0;
    let mut start = 0.;
    recorded(4, 2, &mut record, |servers, row, _| {
        match stage {
            0 if row["phase"] == "open" => {
                start = servers[0].race_start_ms.unwrap();
                start_race(servers);
            }
            1 if row["session"] == "race" => {
                // The projection moves by 1 s. The interval from release
                // to green is still 2 s. Keep the original release.
                for s in servers {
                    send_frame(s, &race_frame(start + 1000., 6, 60000., 70000.));
                }
            }
            2 if row["phase"] == "green" => {
                for s in servers {
                    send_frame(s, &live_table(1, 0));
                    send_frame(s, &race_frame(start + 2000., 6, 60000., 70000.));
                }
            }
            3 if row["phase"] == "green" => return true,
            _ => return false,
        }
        stage += 1;
        false
    })
    .unwrap();
    assert_eq!(stage, 3);
    let value = serde_json::to_value(record).unwrap();
    let order = &value["startOrder"];
    assert_eq!(order["greenMs"], f64::from(start) + 3200.);
    assert!(order["firstOneLapGapMs"].as_u64().unwrap() >= start as u64 + 3200);
}

#[test]
fn ignore_invalid_tables_and_keep_the_first_exact_gap() {
    let t = Instant::now();
    let tables = StartTables::default();
    tables.observe(8, &live_table(1, 0)[..40], 172, t);
    tables.observe(8, &live_table(1, 0), 100, t);
    assert!(tables.first.get().is_none());
    tables.observe(8, &live_table(1, 0), 171, t);
    tables.observe(8, &live_table(2, 0), 172, t);
    tables.observe(8, &live_table(0, 1), 172, t);
    assert!(tables.gap.get().is_none());
    let second = t + Duration::from_millis(1);
    tables.observe(8, &live_table(1, 0), 172, second);
    tables.observe(8, &live_table(3, 2), 172, second + Duration::from_secs(2));
    assert_eq!(tables.first.get(), Some(&(8, t)));
    assert_eq!(tables.gap.get(), Some(&(8, second)));
}

#[test]
fn collect_previous_write_errors_even_if_the_first_peer_already_has_the_order() {
    for failed in [0, 1] {
        let (mut peers, _servers): (Vec<_>, Vec<_>) = (1..=3).map(|i| car(i, 10)).unzip();
        let frame = race_clock(6);
        for p in &mut peers {
            p.grid = Some(vec![63, 3]);
            p.schedule = Some((Schedule::decode(&frame).unwrap(), frame.clone()));
        }
        peers[failed].tcp.shutdown(Shutdown::Write).unwrap();
        peers[failed].send(false, &[1, 0, 1], "green").unwrap();
        // Put the table in the reader queue before the next poll.
        let (tx, rx) = mpsc::channel();
        peers[0].incoming = rx;
        let survivor = if failed == 0 { 72 } else { 71 };
        tx.send(race_results(&[73, survivor])).unwrap();
        let poll = poll_group(&mut peers, false, Instant::now(), &mut Outside::default()).unwrap();
        assert_eq!(poll.lost.len(), 1);
        assert_eq!(poll.lost[0].0, failed);
        assert!(connection_lost(&poll.lost[0].1));
        let (_, order) = poll.order.unwrap();
        assert_eq!(order.len(), 2);
        assert_eq!(order[1].number, u16::from(survivor));
    }
}

#[test]
fn report_a_failed_write_on_the_last_race_batch() {
    use super::super::{transmit, Reply};
    for phase in ["formation", "green", "flag", "ended"] {
        let (mut peer, _server) = car(2, 10);
        peer.grid = Some(vec![63, 1, 172, 0, 1, 0, 0, 0, 0, 2]);
        let frame = race_clock(6);
        peer.schedule = Some((Schedule::decode(&frame).unwrap(), frame));
        peer.tcp.shutdown(Shutdown::Write).unwrap();
        let batch = Reply {
            fields: serde_json::json!({"phase":phase,"timingFrames":[{"number":72,"bytes":[1,0,1]}]}),
            motion: None,
            updates: None,
        };
        let result = transmit(std::slice::from_mut(&mut peer), &batch);
        if phase == "green" {
            result.unwrap();
            assert!(peer.send_error.as_ref().is_some_and(connection_lost));
        } else {
            assert!(
                result.as_ref().is_err_and(connection_lost),
                "{phase} {result:?}"
            );
        }
    }
}

#[test]
fn stop_if_a_connection_closes_in_formation() {
    let mut stage = 0;
    let result = run(4, 2, |servers, row, _| {
        match stage {
            0 if row["phase"] == "open" => start_race(servers),
            1 if row["session"] == "race" => {
                for server in servers {
                    send_race_clock(server, 6, 60000., 70000.);
                }
            }
            2 if row["phase"] == "formation" => {
                servers[0].tcp.shutdown(Shutdown::Both).unwrap();
            }
            _ => return row["lastDisconnect"].is_string(),
        }
        stage += 1;
        false
    });
    assert_eq!(stage, 3);
    assert!(result.as_ref().is_err_and(connection_lost), "{result:?}");
}

#[test]
fn keep_the_other_23_cars_on_the_same_grid_after_a_race_timeout() {
    let mut stage = 0;
    let mut resumed = None;
    run(4, 24, |servers, row, _| {
        for server in &servers[1..] {
            server.udp.send(&[0x14, 0, 0, 0, 0]).unwrap();
        }
        match stage {
            0 if row["phase"] == "open" => start_race(servers),
            1 if row["session"] == "race" => {
                for server in servers {
                    send_race_clock(server, 6, 60000., 70000.);
                }
            }
            2 if row["connected"] == 23 => {
                assert_eq!(row["epoch"], 2);
                assert_eq!(row["phase"], "green");
                assert!(row["lastDisconnect"]
                    .as_str()
                    .unwrap()
                    .contains("#71 (connection timeout)"));
                let tick = row["tick"].as_u64().unwrap();
                let cars = row["cars"].as_array().unwrap();
                assert_eq!(cars.len(), 23);
                for (i, car) in cars.iter().enumerate() {
                    assert_eq!(car["number"], 72 + i);
                    assert_eq!(car["slot"], 23 - i);
                }
                return tick > *resumed.get_or_insert(tick) + 100;
            }
            _ => return false,
        }
        stage += 1;
        false
    })
    .unwrap();
    assert!(resumed.is_some());
}

#[test]
fn keep_fifteen_cars_until_the_result_in_extended_overtime() {
    let mut stage = 0;
    let mut flag = None;
    let mut record = Default::default();
    let mut heartbeat = None;
    recorded(4, 15, &mut record, |servers, row, _| {
        // This test waits for the result in overtime. Keep all 15 connections
        // active even if preparation used part of the first heartbeat interval.
        let now = Instant::now();
        if heartbeat.is_none_or(|last| now.duration_since(last) >= Duration::from_secs(1)) {
            for server in servers.iter() {
                server.udp.send(&[0x14, 0, 0, 0, 0]).unwrap();
            }
            heartbeat = Some(now);
        }
        let tick = row["tick"].as_u64().unwrap_or(0);
        if row["phase"] == "flag" {
            flag.get_or_insert(tick);
        }
        match stage {
            0 if row["phase"] == "open" => {
                // The server clock starts before the grid arrives. A late
                // grid reduces the number of local ticks before the flag.
                thread::sleep(Duration::from_millis(430));
                start_race(servers);
            }
            1 if row["session"] == "race" => {
                for server in servers {
                    send_race_clock(server, 6, 4000., 6000.);
                }
            }
            // This early change stays in the clock cache until the next
            // message. It must not become valid when the flag falls.
            2 if row["phase"] == "green" => {
                for server in servers {
                    send_race_clock(server, 6, 4000., 7000.);
                }
            }
            3 if flag.is_some_and(|at| tick >= at + 400) => {
                assert_eq!(row["phase"], "flag");
                for server in servers {
                    send_race_clock(server, 6, 4000., 8000.);
                }
            }
            // Measure from the first flag report. The original deadline
            // is two seconds after the flag. The early message gives
            // three seconds. Only the new message gives four seconds.
            4 if flag.is_some_and(|at| tick > at + 1200) => {
                assert_eq!(row["phase"], "flag");
                assert_eq!(row["connected"], 15);
                let order: Vec<_> = (71..=85).rev().collect();
                send_frame(&mut servers[0], &race_results(&order));
            }
            5 if row["serverResults"] == true => {
                assert_eq!(row["cars"].as_array().unwrap().len(), 15);
                assert_eq!(row["cars"][0]["number"], 85);
                assert_eq!(row["connected"], 0);
            }
            _ => return false,
        }
        stage += 1;
        false
    })
    .unwrap();
    assert_eq!(stage, 6);
    assert!(record.confirmed());
    let end = serde_json::to_value(record).unwrap();
    assert_eq!(end["reason"], "confirmed-finish");
    assert_eq!(end["initialFormationType"], 3);
    assert_eq!(end["initialShortFormation"], true);
    assert_eq!(end["active"], 15);
    assert_eq!(end["phase"], "ended");
    assert_eq!(end["session"], "race");
    assert_eq!(
        end["extendedDeadlineMs"].as_u64().unwrap() - end["firstDeadlineMs"].as_u64().unwrap(),
        2000
    );
}

#[test]
fn distinguish_manual_stop_from_deadline_without_a_server_result() {
    for manual in [true, false] {
        let mut record = Default::default();
        let mut stage = 0;
        recorded(4, 2, &mut record, |servers, row, _| {
            match stage {
                0 if row["phase"] == "open" => start_race(servers),
                1 if row["session"] == "race" => {
                    for server in servers {
                        send_race_clock(server, 6, 4000., 4500.);
                    }
                }
                2 if row["phase"] == "green" && manual => return true,
                _ => return false,
            }
            stage += 1;
            false
        })
        .unwrap();
        assert!(!record.confirmed());
        let end = serde_json::to_value(record).unwrap();
        assert_eq!(
            end["reason"],
            if manual {
                "manual-stop"
            } else {
                "local-deadline"
            }
        );
        assert_eq!(end["phase"], if manual { "green" } else { "ended" });
        assert_eq!(end["active"], 2);
        assert!(end["firstDeadlineMs"].is_u64());
        assert!(end["extendedDeadlineMs"].is_null());
    }
}

#[test]
fn keep_racing_after_the_first_driver_and_the_leader_disconnect() {
    let mut stage = 0;
    let mut lost = 0;
    let mut last = 0.;
    run(4, 4, |servers, row, tx| {
        match stage {
            0 if row["phase"] == "open" => start_race(servers),
            1 if row["session"] == "race" => {
                for server in servers {
                    send_race_clock(server, 6, 60000., 70000.);
                }
            }
            2 if row["phase"] == "green" => {
                lost = row["tick"].as_u64().unwrap();
                last = row["cars"][1]["stationM"].as_f64().unwrap();
                for index in [0, 3] {
                    servers[index].tcp.shutdown(Shutdown::Both).unwrap();
                }
            }
            3 if row["connected"] == 2 => {
                assert_eq!(row["epoch"], 2);
                assert_eq!(row["phase"], "green");
                assert!(row["tick"].as_u64().unwrap() > lost);
                assert!(row["cars"][0]["stationM"].as_f64().unwrap() > last);
                assert_eq!(row["cars"][0]["number"], 72);
                assert_eq!(row["cars"][0]["slot"], 3);
                assert_eq!(row["cars"][1]["number"], 73);
                assert_eq!(row["cars"][1]["slot"], 2);
                assert_eq!(row["rosterRevision"], 0);
                tx.send(RosterChange::Remove {
                    epoch: 2,
                    number: 72,
                })
                .unwrap();
            }
            4 if row["rosterRevision"] == 1 => {
                assert_eq!(row["rosterError"], true);
                assert_eq!(row["connected"], 2);
                // Only the new first connection receives the final order.
                send_frame(&mut servers[1], &race_results(&[73, 72]));
            }
            5 if row["serverResults"] == true => {
                assert_eq!(row["cars"][0]["number"], 73);
                assert_eq!(row["cars"][1]["position"], 2);
                assert_eq!(row["cars"].as_array().unwrap().len(), 2);
                stage += 1;
                return true;
            }
            _ => return false,
        }
        stage += 1;
        false
    })
    .unwrap();
    assert_eq!(stage, 6);
}

#[test]
fn stop_all_eight_drivers_if_only_motion_packets_arrive() {
    let mut packets = 0;
    let mut record = Default::default();
    let err = recorded(4, 8, &mut record, |servers, row, _| {
        let Some(tick) = row["tick"].as_u64() else {
            return false;
        };
        let mut packet = [0; 64];
        packet[0] = 0x1e;
        packet[1..3].copy_from_slice(&171_u16.to_le_bytes());
        packet[4..8].copy_from_slice(&(tick as u32).to_le_bytes());
        for server in servers {
            server.udp.send(&packet).unwrap();
        }
        packets += 1;
        false
    })
    .unwrap_err();
    assert!(packets > 10);
    let end = serde_json::to_value(record).unwrap();
    assert_eq!(end["heartbeatTimeouts"], 8);
    assert_eq!(end["active"], 0);
    assert_eq!(end["reason"], "all-connections-lost");
    assert_eq!(err.kind(), io::ErrorKind::TimedOut);
    let message = diagnostics::timeout_report(&err).unwrap();
    assert!(message.contains("UDP heartbeat"));
    assert!(message.contains("Last motion packet"));
    assert!(message.contains("Largest batch"));
}

#[test]
fn wait_once_for_a_silent_server_after_all_local_results() {
    let (a, _first) = car(1, 4);
    let (b, _second) = car(2, 4);
    let mut peers = [a, b];
    let now = Instant::now();
    let oldest = now - Duration::from_secs(10);
    peers[0].heartbeat.last = Some(oldest);
    peers[1].heartbeat.last = Some(oldest + Duration::from_secs(1));
    let lost = [(0, peers[0].reads.timeout(71, now, oldest))];
    let mut state = super::super::Run {
        kind: 4,
        index: 7,
        finished: true,
        ..Default::default()
    };
    assert!(state.wait_for_server(&peers, &lost, now));
    let limit = oldest + Duration::from_secs(15);
    assert_eq!(state.resume_by, Some(limit));
    // The first car recovers. The second car cannot extend the wait.
    peers[0].heartbeat.last = Some(now + Duration::from_secs(2));
    let second = [(
        1,
        peers[1]
            .reads
            .timeout(72, limit, oldest + Duration::from_secs(1)),
    )];
    assert!(state.wait_for_server(&peers, &second, limit - Duration::from_millis(1)));
    let closed = [(0, io::Error::from(io::ErrorKind::ConnectionAborted))];
    assert!(!state.wait_for_server(&peers, &closed, now + Duration::from_secs(3)));
    assert!(!state.wait_for_server(&peers, &second, limit));
    let next = Schedule::decode(&clock_frame(10)).unwrap();
    state.begin(&next, None, now, limit);
    assert_eq!(state.resume_by, None);
}

#[test]
fn require_a_finished_pit_session_and_group_silence_before_waiting() {
    let (a, _first) = car(1, 0);
    let (b, _second) = car(2, 0);
    let mut peers = [a, b];
    let now = Instant::now();
    let last = now - Duration::from_secs(11);
    peers[0].heartbeat.last = Some(last);
    let lost = [(0, peers[0].reads.timeout(71, now, last))];
    let mut state = super::super::Run {
        index: 7,
        finished: true,
        ..Default::default()
    };
    assert!(!state.wait_for_server(&peers, &lost, now));
    peers[1].heartbeat.last = None;
    assert!(!state.wait_for_server(&peers, &lost, now));
    peers[1].heartbeat.last = Some(last);
    state.finished = false;
    assert!(!state.wait_for_server(&peers, &lost, now));
    state.finished = true;
    state.kind = 10;
    assert!(!state.wait_for_server(&peers, &lost, now));
    state.kind = 0;
    state.index = 6;
    assert!(!state.wait_for_server(&peers, &lost, now));
    state.index = 7;
    peers[1].grid = Some(vec![1]);
    assert!(!state.wait_for_server(&peers, &lost, now));
    peers[1].grid = None;
    let other = [(0, io::Error::from(io::ErrorKind::TimedOut))];
    assert!(!state.wait_for_server(&peers, &other, now));
    assert_eq!(state.resume_by, None);
    assert!(state.wait_for_server(&peers, &lost, now));
}

#[test]
fn report_a_simultaneous_heartbeat_timeout_after_a_tcp_failure() {
    let (mut first, _a) = car(1, 4);
    let (mut second, _b) = car(2, 4);
    let (mut third, _c) = car(3, 4);
    first.send_error = Some(io::Error::new(
        io::ErrorKind::BrokenPipe,
        "TCP write failed.",
    ));
    let origin = Instant::now();
    second.heartbeat.last = Some(origin - Duration::from_secs(11));
    third.heartbeat.last = second.heartbeat.last;
    let result = poll_group(
        &mut [first, second, third],
        false,
        origin,
        &mut Outside::default(),
    )
    .unwrap();
    assert_eq!(result.lost.len(), 3);
    let err = stop_error(result.lost);
    assert_eq!(err.kind(), io::ErrorKind::BrokenPipe);
    let msg = err.to_string();
    assert!(msg.starts_with("TCP write failed. Car #72"));
    assert_eq!(msg.matches("UDP heartbeat").count(), 1);
}
