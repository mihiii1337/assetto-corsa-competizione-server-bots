use super::*;
use std::net::Ipv4Addr;
use std::sync::mpsc;
#[test]
#[ignore = "requires a private three-car Misano server in practice or qualifying"]
fn change_private_roster() {
    let config = PrivateSession {
        host: Ipv4Addr::LOCALHOST,
        tcp: 49632,
        udp: 49631,
        track: "misano".into(),
        count: 2,
        password: String::new(),
        folder: std::env::var_os("BOT_TEST_LAYOUTS").unwrap().into(),
        timing: None,
    };
    let (tx, rx) = std::sync::mpsc::sync_channel(1);
    let stop = AtomicBool::new(false);
    let mut sent = 0;
    let mut last_tick = 0;
    let mut initial = Vec::new();
    let mut added = Value::Null;
    let mut done = false;
    config
        .run_with_roster(&stop, &rx, |row| {
            if row["phase"] != "open" {
                return;
            }
            let tick = row["tick"].as_u64().unwrap();
            assert!(tick > last_tick && tick < 18_000);
            last_tick = tick;
            let epoch = row["epoch"].as_u64().unwrap();
            assert_eq!(epoch, 1);
            let cars = row["cars"].as_array().unwrap();
            let revision = row["rosterRevision"].as_u64().unwrap();
            if revision != sent || tick < 2000 {
                return;
            }
            let numbers: Vec<_> = cars
                .iter()
                .map(|c| c["number"].as_u64().unwrap() as u16)
                .collect();
            if revision == 7 && cars[0]["stage"] == "pit" {
                return;
            }
            println!("{tick} {revision} {numbers:?} {}", row["rosterMessage"]);
            assert_eq!(row["rosterError"], matches!(revision, 1 | 3 | 5 | 7));
            let request = match revision {
                0 => {
                    initial = numbers;
                    RosterChange::Add { epoch: epoch + 1 }
                }
                1 => {
                    assert_eq!(numbers, initial);
                    RosterChange::Add { epoch }
                }
                2 => {
                    assert_eq!(numbers.len(), 3);
                    assert_eq!(cars[2]["stage"], "pit");
                    added = cars[2].clone();
                    RosterChange::Add { epoch }
                }
                3 => {
                    assert_eq!(numbers.len(), 3);
                    assert_eq!(numbers[..2], initial);
                    assert_eq!(cars[2]["number"], added["number"]);
                    RosterChange::Remove {
                        epoch,
                        number: initial[0],
                    }
                }
                4 => {
                    assert_eq!(numbers.len(), 2);
                    assert_eq!(numbers[0], initial[1]);
                    RosterChange::Remove {
                        epoch,
                        number: initial[0],
                    }
                }
                5 => RosterChange::Remove {
                    epoch,
                    number: initial[1],
                },
                6 => {
                    assert_eq!(numbers.len(), 1);
                    RosterChange::Remove {
                        epoch,
                        number: numbers[0],
                    }
                }
                7 => {
                    assert_eq!(numbers.len(), 1);
                    assert_eq!(cars[0]["number"], added["number"]);
                    assert!(cars[0]["speedKmh"].as_f64().unwrap() > 1.);
                    RosterChange::Add { epoch }
                }
                8 => {
                    assert_eq!(numbers.len(), 2);
                    assert_eq!(cars[0]["number"], added["number"]);
                    assert_eq!(cars[0]["slot"], added["slot"]);
                    assert_eq!(cars[1]["stage"], "pit");
                    done = true;
                    stop.store(true, Ordering::Relaxed);
                    return;
                }
                _ => unreachable!(),
            };
            tx.try_send(request).unwrap();
            sent += 1;
        })
        .unwrap();
    assert!(done);
}

#[test]
#[ignore = "requires a private Misano server with qualifying and a short race"]
fn race_with_changed_roster() {
    let config = PrivateSession {
        host: Ipv4Addr::LOCALHOST,
        tcp: 49632,
        udp: 49631,
        track: "misano".into(),
        count: 2,
        password: String::new(),
        folder: std::env::var_os("BOT_TEST_LAYOUTS").unwrap().into(),
        timing: None,
    };
    let (tx, rx) = mpsc::sync_channel(1);
    let stop = AtomicBool::new(false);
    let mut sent = 0;
    let mut kept = Vec::new();
    let mut finished = std::collections::BTreeSet::new();
    let mut ended = false;
    let mut previous = String::new();
    config
        .run_with_roster(&stop, &rx, |row| {
            let Some(epoch) = row["epoch"].as_u64() else {
                return;
            };
            let phase = format!("{} {}", row["session"], row["phase"]);
            if previous != phase {
                println!("Phase {phase} {}", row["tick"]);
                previous = phase;
            }
            let cars = row["cars"].as_array().unwrap();
            let numbers: Vec<_> = cars
                .iter()
                .map(|c| c["number"].as_u64().unwrap() as u16)
                .collect();
            let revision = row["rosterRevision"].as_u64().unwrap();
            if row["session"] == "race" {
                assert_eq!(numbers, kept);
                for lap in row["laps"].as_array().unwrap() {
                    println!("{} lap {lap}", row["session"]);
                    if lap["valid"] == true {
                        finished.insert(lap["number"].as_u64().unwrap() as u16);
                    }
                }
                if row["phase"] == "ended" {
                    ended = true;
                }
                if sent == 2 && row["phase"] == "green" {
                    tx.try_send(RosterChange::Remove {
                        epoch,
                        number: kept[0],
                    })
                    .unwrap();
                    sent += 1;
                }
                if revision == 3 {
                    assert_eq!(row["rosterError"], true);
                }
            } else if row["phase"] == "open"
                && row["tick"].as_u64().unwrap() >= 2400
                && revision == sent
            {
                assert_eq!(row["rosterError"], false, "{}", row["rosterMessage"]);
                match sent {
                    0 => {
                        tx.try_send(RosterChange::Add { epoch }).unwrap();
                        sent += 1;
                    }
                    1 => {
                        assert_eq!(numbers.len(), 3);
                        kept = numbers[1..].to_vec();
                        tx.try_send(RosterChange::Remove {
                            epoch,
                            number: numbers[0],
                        })
                        .unwrap();
                        sent += 1;
                    }
                    2 => assert_eq!(numbers, kept),
                    _ => unreachable!(),
                }
            }
            if ended {
                assert_eq!(revision, 3);
            }
        })
        .unwrap();
    assert!(ended && kept.len() == 2);
    assert_eq!(finished, kept.into_iter().collect());
}
