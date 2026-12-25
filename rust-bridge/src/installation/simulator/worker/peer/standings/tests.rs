use super::super::{local_pair, Peer};
use serde_json::{json, Value};
use std::io;

fn frame(body: &[u8]) -> Vec<u8> {
    let mut bytes = (body.len() as u16).to_le_bytes().to_vec();
    bytes.extend_from_slice(body);
    bytes
}

fn schedule(kind: u8, green: Option<f32>) -> Vec<u8> {
    let mut body = vec![0x28, 1];
    for bound in [
        Some(0.),
        Some(10.),
        Some(20.),
        green,
        Some(2000.),
        Some(3000.),
        None,
    ] {
        body.push(u8::from(bound.is_some()));
        if let Some(v) = bound {
            body.extend_from_slice(&v.to_le_bytes());
        }
    }
    let mut tail = [0; 23];
    tail[18] = kind;
    body.extend(tail);
    frame(&body)
}

fn table(rows: &[(u16, u16)], race: bool) -> Vec<u8> {
    let mut v = vec![0x36, 0, 0, 0, 0, 0, u8::from(race)];
    v.extend((rows.len() as u16).to_le_bytes());
    for &(id, laps) in rows {
        v.extend(id.to_le_bytes());
        v.extend(99u16.to_le_bytes()); // Same number on both cars. Use the server ID.
        v.extend([0; 5]);
        if race {
            v.push(0);
        }
        v.extend([0; 12]); // Two empty lists, driver index and two lap times.
        v.extend(laps.to_le_bytes());
        v.extend([0; 10]);
    }
    v.extend([u8::from(race), 0]);
    v
}

fn order(peer: &Peer) -> Value {
    peer.formation_report(None, None)["serverOrder"].clone()
}

#[test]
fn keep_tables_between_grid_and_race_clock() -> io::Result<()> {
    let empty = |index| {
        let mut data = [0; 32];
        data[0] = 40;
        data[1] = index;
        data[27] = 10;
        frame(&data)
    };
    for (intermediate, keep) in [
        (None, true),
        (Some(empty(1)), true),
        (Some(empty(2)), false),
        (Some(frame(&[0x40])), false),
        (Some(frame(&[0x3e, 0])), false),
        (Some(frame(&[0x3f, 0])), false),
        (Some(schedule(4, None)), false),
    ] {
        let (mut p, _s, _t) = local_pair()?;
        p.ready = true;
        let [lo, hi] = p.car.to_le_bytes();
        p.rx = schedule(4, Some(100.));
        p.rx.extend(frame(&[0x3f, 1, lo, hi, 1, 0, 0, 0, 0, 2]));
        p.rx.extend(frame(&table(&[(7, 1), (p.car, 0)], true)));
        p.parse(23)?;
        p.rx = frame(&table(&[(7, 0), (p.car, 0)], true));
        p.parse(47)?;
        assert_eq!(order(&p), json!({"latest":null,"beforeGreen":null}));
        if let Some(data) = &intermediate {
            p.rx.extend(data);
            p.parse(49)?;
            assert_eq!(order(&p), json!({"latest":null,"beforeGreen":null}));
        }
        p.rx.extend(schedule(10, None));
        p.parse(50)?;
        p.rx = schedule(10, Some(100.));
        p.parse(103)?;
        if !keep {
            assert_eq!(order(&p), json!({"latest":null,"beforeGreen":null}));
        } else {
            assert_eq!(order(&p)["firstOneLapGapBeforeGreen"]["pollMs"], 23);
            assert_eq!(order(&p)["beforeGreen"]["pollMs"], 47);
            assert_eq!(order(&p)["latest"]["laps"], 0);
        }
    }
    Ok(())
}

#[test]
fn recover_the_last_poll_before_a_late_or_revised_start_time() -> io::Result<()> {
    let (mut p, _s, _t) = local_pair()?;
    p.ready = true;
    let f = frame(&table(&[(p.car, 0), (7, 0)], true));
    let gap = frame(&table(&[(7, 1), (p.car, 0)], true));
    let [lo, hi] = p.car.to_le_bytes();
    p.rx = schedule(4, Some(20.));
    p.rx.extend(frame(&[0x3f, 1, lo, hi, 1, 0, 0, 0, 0, 2]));
    p.rx.extend(&f);
    p.parse(80)?;
    p.rx = schedule(10, None);
    p.rx.extend(&gap);
    p.parse(90)?;
    p.rx = f.clone();
    p.parse(100)?;
    p.rx = schedule(10, Some(100.));
    p.parse(110)?;
    let key = "firstOneLapGapBeforeGreen";
    let deficit = json!({"pollMs":90,"position":2,"laps":0,"leaderLaps":1});
    assert_eq!(order(&p)["latest"]["pollMs"], 100);
    assert_eq!(order(&p)["beforeGreen"], deficit);
    assert_eq!(order(&p)[key], deficit);

    // A poll exactly at the new signal is no longer a pre-start poll.
    p.rx = schedule(10, Some(90.));
    p.parse(111)?;
    assert_eq!(order(&p)["beforeGreen"]["pollMs"], 80);
    assert!(order(&p).get(key).is_none());
    p.rx = schedule(10, Some(95.));
    p.parse(112)?;
    assert_eq!(order(&p)["beforeGreen"], deficit);
    assert_eq!(order(&p)[key], deficit);
    p.rx = frame(&[0x40]);
    p.rx.extend(schedule(10, Some(120.)));
    p.parse(113)?;
    assert_eq!(order(&p), json!({"latest":null,"beforeGreen":null}));
    assert!(p.tx.is_empty() && p.times.laps == 0);
    Ok(())
}

#[test]
fn retain_one_row_per_poll_and_keep_the_confirmed_row_after_eight_polls() -> io::Result<()> {
    let (mut p, _s, _t) = local_pair()?;
    p.ready = true;
    let equal = frame(&table(&[(p.car, 0), (7, 0)], true));
    let gap = frame(&table(&[(7, 1), (p.car, 0)], true));
    p.rx = schedule(10, None);
    p.rx.extend(&equal);
    p.parse(u32::MAX - 1)?;
    p.rx = gap.clone();
    p.rx.extend(&equal);
    p.parse(u32::MAX)?;
    for time in 0..7 {
        for _ in 0..12 {
            p.rx.extend(&equal);
        }
        p.parse(time)?;
    }
    p.rx = schedule(10, Some(0.));
    p.parse(10)?;
    let previous = json!({"pollMs":u32::MAX,"position":1,"laps":0,"leaderLaps":0});
    assert_eq!(order(&p)["beforeGreen"], previous);
    assert_eq!(order(&p)["firstOneLapGapBeforeGreen"]["position"], 2);
    for time in 11..21 {
        p.rx.extend(&gap);
        p.parse(time)?;
    }
    assert_eq!(order(&p)["beforeGreen"], previous);
    assert_eq!(order(&p)["latest"]["pollMs"], 20);
    assert_eq!(order(&p).as_object().unwrap().len(), 3);
    Ok(())
}

#[test]
fn keep_the_last_table_before_green_after_an_update_at_green() -> io::Result<()> {
    let (mut p, _s, _t) = local_pair()?;
    p.ready = true;
    p.rx = schedule(10, None);
    let f = frame(&table(&[(7, 0), (p.car, 0)], true));
    p.rx.extend(&f[..13]);
    p.parse(91)?;
    assert_eq!(order(&p)["latest"], Value::Null);
    p.rx.extend(&f[13..]);
    p.parse(92)?;
    let early = json!({"pollMs":92,"position":2,"laps":0,"leaderLaps":0});
    assert_eq!(order(&p), json!({"latest":early,"beforeGreen":null}));
    p.rx = schedule(10, Some(100.));
    p.parse(94)?;
    assert_eq!(order(&p)["beforeGreen"], early);
    p.rx = f;
    p.parse(99)?;
    p.rx = frame(&table(&[(7, 1), (p.car, 0)], true));
    p.parse(100)?;
    assert_eq!(
        order(&p),
        json!({
            "latest":{"pollMs":100,"position":2,"laps":0,"leaderLaps":1},
            "beforeGreen":{"pollMs":99,"position":2,"laps":0,"leaderLaps":0}
        })
    );
    assert!(p.tx.is_empty() && p.grid.is_none() && p.times.laps == 0);
    p.rx = schedule(10, Some(98.));
    p.parse(110)?;
    assert_eq!(order(&p)["beforeGreen"], early);
    // No complete table arrived before the poll at 92 ms.
    p.rx = schedule(10, Some(92.));
    p.parse(111)?;
    assert_eq!(order(&p)["beforeGreen"], Value::Null);
    p.rx = frame(&[0x40]);
    p.rx.extend(frame(&table(&[(p.car, 5)], true)));
    p.parse(112)?;
    assert_eq!(order(&p), json!({"latest":null,"beforeGreen":null}));
    Ok(())
}

#[test]
fn keep_the_first_one_lap_gap_even_if_the_next_table_clears_it() -> io::Result<()> {
    let (mut p, _s, _t) = local_pair()?;
    p.ready = true;
    let gap = frame(&table(&[(7, 1), (p.car, 0)], true));
    let equal = frame(&table(&[(p.car, 0), (7, 0)], true));
    let key = "firstOneLapGapBeforeGreen";
    p.rx = schedule(10, None);
    p.rx.extend(frame(&table(&[(7, 2), (p.car, 0)], true)));
    p.rx.extend(frame(&table(&[(7, 0), (p.car, 1)], true)));
    p.parse(90)?;
    p.rx = gap.clone();
    p.rx.extend(&equal);
    p.parse(91)?;
    assert!(order(&p).get(key).is_none());
    p.rx = schedule(10, Some(100.));
    p.rx.extend(&gap);
    p.parse(92)?;
    p.rx = equal.clone();
    p.parse(93)?;
    p.rx = equal;
    p.parse(110)?;
    let first = json!({"pollMs":91,"position":2,"laps":0,"leaderLaps":1});
    assert_eq!(order(&p)[key], first);
    assert_eq!(order(&p)["beforeGreen"]["pollMs"], 93);
    assert_eq!(order(&p)["latest"]["pollMs"], 110);
    assert_eq!(order(&p)["beforeGreen"]["leaderLaps"], 0);
    assert!(p.tx.is_empty() && p.grid.is_none() && p.times.laps == 0);

    p.rx = schedule(10, Some(91.));
    p.parse(111)?;
    assert!(order(&p).get(key).is_none());
    p.rx = schedule(10, Some(95.));
    p.parse(112)?;
    assert_eq!(order(&p)[key], first);
    p.rx = schedule(4, Some(200.));
    p.rx.extend(schedule(10, Some(200.)));
    p.parse(120)?;
    assert!(order(&p).get(key).is_none());
    p.rx = gap;
    p.parse(200)?;
    assert!(order(&p).get(key).is_none());
    Ok(())
}

#[test]
fn check_a_gap_across_clock_wrap_and_clear_it_on_reset() -> io::Result<()> {
    let (mut p, _s, _t) = local_pair()?;
    p.ready = true;
    let key = "firstOneLapGapBeforeGreen";
    p.rx = schedule(10, Some(100.));
    p.rx.extend(frame(&table(&[(7, 1), (p.car, 0), (p.car, 0)], true)));
    p.parse(u32::MAX - 1)?;
    assert!(order(&p).get(key).is_none());
    p.rx = frame(&table(&[(7, 1), (p.car, 0)], true));
    p.parse(u32::MAX)?;
    assert_eq!(order(&p)[key]["pollMs"], u32::MAX);
    p.rx = frame(&[0x40]);
    p.parse(1)?;
    assert!(order(&p).get(key).is_none());
    Ok(())
}

#[test]
fn reject_other_sessions_duplicates_truncation_and_trailing_bytes() -> io::Result<()> {
    let (mut p, _s, _t) = local_pair()?;
    p.ready = true;
    let good = table(&[(p.car, 1), (7, 0)], true);
    p.rx = schedule(4, Some(100.));
    p.rx.extend(frame(&good));
    p.parse(90)?;
    assert_eq!(order(&p)["latest"], Value::Null);
    p.rx = schedule(10, Some(100.));
    p.rx.extend(frame(&good));
    p.parse(u32::MAX)?;
    let old = order(&p);
    assert_eq!(
        old["beforeGreen"],
        json!({"pollMs":u32::MAX,"position":1,"laps":1,"leaderLaps":1})
    );
    let body = table(&[(7, 1), (p.car, 0)], true);
    for end in 1..body.len() {
        p.rx.extend(frame(&body[..end]));
    }
    p.rx.extend(frame(&table(&[(p.car, 2)], false)));
    p.rx.extend(frame(&table(&[(p.car, 3), (p.car, 2)], true)));
    p.rx.extend(frame(&table(&[(7, 3), (7, 2), (p.car, 1)], true)));
    p.rx.extend(frame(&table(&[(7, 1)], true)));
    p.rx.extend(frame(&[body.as_slice(), &[0]].concat()));
    p.parse(101)?;
    assert_eq!(order(&p), old);
    p.rx = schedule(4, Some(150.));
    p.parse(120)?;
    assert_eq!(order(&p), json!({"latest":null,"beforeGreen":null}));
    Ok(())
}
