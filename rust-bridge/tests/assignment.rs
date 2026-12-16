//! Use synthetic server welcomes. No game data or network is necessary.
mod common;

use misano_bridge::independent::{Assignment, Entry, LocalCar};
use serde_json::{json, Value};
use std::{
    io::Write,
    process::{Command, Output, Stdio},
};

fn spawn(id: u16, slot: u8, number: i32, model: u8) -> Vec<u8> {
    let mut row = id.to_le_bytes().to_vec();
    row.extend([slot, 11]);
    let mut info = [0; 45];
    info[8..12].copy_from_slice(&number.to_le_bytes());
    row.extend(info);
    row.extend([0, 0, 1]);
    row.extend(65u32.to_le_bytes());
    row.extend([0; 6]);
    row.extend([0, model, 0, 0, 0, 0, 0]);
    row.extend([0; 28]);
    row
}

fn welcome(rows: &[Vec<u8>]) -> Vec<u8> {
    let mut bytes = vec![11];
    bytes.extend(9124u16.to_le_bytes());
    bytes.extend([18, 0, 0]);
    bytes.extend(1001u32.to_le_bytes());
    for name in ["Server name", "indianapolis"] {
        bytes.extend((name.len() as u16).to_le_bytes());
        bytes.extend(name.as_bytes());
    }
    bytes.push(rows.len() as u8);
    for row in rows {
        bytes.extend(row);
    }
    // Empty season, session, leaderboard, weather and extension lists.
    bytes.extend([0; 102 + 2 + 1 + 7 + 23]);
    bytes.extend([0; 10]);
    bytes.extend([0; 48 + 4 + 68 + 1 + 2 + 6 + 6 + 1 + 6 + 4 + 4 + 3]);
    bytes
}

fn run(track: &str, message: &[u8]) -> Output {
    let mut child = Command::new(env!("CARGO_BIN_EXE_driver"))
        .args(["--assignment", track])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    child.stdin.take().unwrap().write_all(message).unwrap();
    child.wait_with_output().unwrap()
}

#[test]
fn use_the_local_car_id_and_return_only_the_assignment() {
    // The two IDs have the same low byte. The grid position is different.
    let data = welcome(&[spawn(745, 1, 7, 8), spawn(1001, 3, 720, 35)]);
    let a = Assignment::read(&data, "indianapolis").unwrap();
    assert_eq!(
        a.pit_entry(),
        Entry {
            number: 720,
            slot: 3
        }
    );
    assert_eq!(
        a.local_car(),
        LocalCar {
            number: 720,
            car_id: 1001
        }
    );
    let out = run("indianapolis", &data);
    assert!(out.status.success());
    let car: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(
        car,
        json!({"number":720,"slot":3,"connectionId":0,
        "carId":1001,"model":35,"udpPort":9124})
    );
    let start = json!({"op":"pits","session":"practice","epoch":1,"releaseMs":0,
        "cars":[{"number":car["number"],"slot":car["slot"]}]});
    let advance = json!({"op":"advance","epoch":1,"ticks":12,"updates":[{
        "number":car["number"],"connectionId":car["connectionId"],"carId":car["carId"],"sequence":0}]});
    let plain = common::run(&[start.to_string()]);
    assert_eq!(plain[0]["cars"][0]["number"], 720);
    let replies = common::run_with(
        &[start.to_string(), advance.to_string()],
        &["--motion", "12"],
    );
    assert_eq!(replies[0]["cars"][0]["slot"], 3);
    let bytes: Vec<u8> = serde_json::from_value(replies[1]["updates"][0]["bytes"].clone()).unwrap();
    assert_eq!(&bytes[..6], &[30, 0, 0, 233, 3, 0]);
}

#[test]
fn reject_wrong_tracks_partial_frames_and_trailing_bytes() {
    let mut data = welcome(&[spawn(1001, 24, 999, 35)]);
    assert!(Assignment::read(&data, "indianapolis").is_ok());
    for end in 0..data.len() {
        assert!(
            Assignment::read(&data[..end], "indianapolis").is_err(),
            "{end}"
        );
    }
    for name in ["", "misano", "INDIANAPOLIS"] {
        let out = run(name, &data);
        assert!(!out.status.success() && out.stdout.is_empty());
        assert!(!String::from_utf8_lossy(&out.stderr).contains("Server name"));
    }
    data.push(0);
    assert!(Assignment::read(&data, "indianapolis").is_err());
    data.resize(65536, 0);
    assert!(!run("indianapolis", &data).status.success());
}

#[test]
fn reject_missing_ambiguous_or_unsupported_assignments() {
    for rows in [
        vec![],
        vec![spawn(745, 1, 720, 35)],
        vec![spawn(1001, 1, 6, 35), spawn(1001, 2, 7, 35)],
        vec![spawn(1001, 0, 1, 35)],
        vec![spawn(1001, 25, 1, 35)],
        vec![spawn(1001, 1, 0, 35)],
        vec![spawn(1001, 1, -1, 35)],
        vec![spawn(1001, 1, 1000, 35)],
    ] {
        assert!(Assignment::read(&welcome(&rows), "indianapolis").is_err());
    }
    for (i, b) in [(0, 0), (3, 0), (8, 1)] {
        let mut data = welcome(&[spawn(1001, 1, 720, 35)]);
        data[i] = b;
        assert!(Assignment::read(&data, "indianapolis").is_err());
    }
    for (i, v) in [(1, 0_u16), (4, u16::MAX)] {
        let mut data = welcome(&[spawn(1001, 1, 720, 35)]);
        data[i..i + 2].copy_from_slice(&v.to_le_bytes());
        assert!(Assignment::read(&data, "indianapolis").is_err());
    }
}
