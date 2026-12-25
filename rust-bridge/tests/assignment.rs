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

fn event(name: &str, zones: [f32; 3]) -> Vec<u8> {
    formation_event(name, zones, 1)
}

fn formation_event(name: &str, zones: [f32; 3], short: u8) -> Vec<u8> {
    let mut bytes = welcome(&[spawn(1001, 3, 720, 35)]);
    let offset =
        bytes.len() - (2 + 1 + 7 + 23 + 10 + 48 + 4 + 68 + 1 + 2 + 6 + 6 + 1 + 6 + 4 + 4 + 3);
    let mut data = vec![1, 0, name.len() as u8];
    for c in name.bytes() {
        data.extend(u32::from(c).to_le_bytes());
    }
    let mut info = [0; 136];
    bytes[offset - 102 + 51] = short;
    info[..3].copy_from_slice(&[1, 32, 3]);
    for (i, v) in zones.iter().enumerate() {
        info[3 + 4 * i..7 + 4 * i].copy_from_slice(&v.to_le_bytes());
    }
    data.extend(info);
    bytes.splice(offset..offset + 2, data);
    bytes
}

#[test]
fn distinguish_formation_lengths_with_the_same_procedure_and_zones() {
    use misano_bridge::independent::StartPlan;
    let read = |flag, mode| {
        let mut bytes = formation_event("indianapolis", [0.80, 0.91, 0.95], flag);
        let procedure = bytes.len() - 3;
        bytes[procedure] = mode;
        StartPlan::read(&bytes, "indianapolis", 5400.)
    };
    for mode in [0, 3] {
        assert_ne!(read(0, mode).unwrap(), read(1, mode).unwrap());
        assert!(read(2, mode).is_err());
    }
    // Both procedures must allow time for one full lap.
    assert_eq!(read(0, 0).unwrap(), read(0, 3).unwrap());
}

#[test]
fn read_the_start_procedure_without_changing_the_grid() {
    use misano_bridge::independent::StartPlan;
    let mut data = event("indianapolis", [0.80, 0.91, 0.95]);
    let offset = data.len() - 3;
    let mut plan = |mode| {
        data[offset] = mode;
        StartPlan::read(&data, "indianapolis", 5400.).unwrap()
    };
    let long = plan(0);
    let short = plan(3);
    assert_ne!(long, short);
    assert_eq!(
        serde_json::to_value(long).unwrap(),
        serde_json::to_value(short).unwrap()
    );
    for mode in [1, 4, 5] {
        assert_eq!(plan(mode), short);
    }
}

#[test]
fn the_short_cota_grid_uses_the_marker_across_the_line() {
    use misano_bridge::independent::StartPlan;
    use server_bots_sim::race::{AssignedField, ClosedCourse};
    let mut course = ClosedCourse::mixed().unwrap();
    let scale = 5400. / course.length_m();
    let points: Vec<_> = course
        .outline()
        .iter()
        .map(|[x, y]| [x * scale, y * scale])
        .collect();
    course = ClosedCourse::from_sector_fractions(&points, 4900., [0.25, 0.67]).unwrap();
    let length = course.length_m();
    let zones = [0.8815, 0.0454, 0.0606];
    let mut data = event("cota", zones);
    // Replace the track in the outer welcome too.
    let at = data.windows(12).position(|w| w == b"indianapolis").unwrap();
    data.splice(at - 2..at + 12, [4, 0, b'c', b'o', b't', b'a']);
    let p = StartPlan::read(&data, "cota", length).unwrap();
    assert_eq!(serde_json::to_value(p).unwrap()["staggered"], true);
    let course = p.apply(course).unwrap();
    let slots = [24, 2, 1, 5, 18];
    let field = AssignedField::short_at(&course, &slots, 0, p.formation_m).unwrap();
    // Rows are 14 m apart. Even slots are 4.5 m behind their row partner.
    for (car, behind) in field.cars().iter().zip([158.5, 4.5, 0., 28., 116.5]) {
        let u = ((car.station_m - course.finish_m()) / length).rem_euclid(1.);
        assert!((0.88..0.95).contains(&u));
        assert!(((u - f64::from(zones[0])) * length - (168.5 - behind)).abs() < 0.01);
    }
    let full = AssignedField::new(&course, &slots).unwrap();
    assert!((full.cars()[0].station_m + 99.).abs() < 0.01);
    assert!(full.cars()[1].station_m.abs() < 0.01);
    assert!(full.cars()[2].station_m.abs() < 0.01);

    // Keep the default approach for other tracks and custom zones.
    let other = event("indianapolis", zones);
    let normal = StartPlan::read(&other, "indianapolis", length).unwrap();
    assert!((normal.formation_m - length * 0.08).abs() < 0.01);
    let mut custom = event("cota", [zones[0], zones[1], 0.061]);
    custom.splice(at - 2..at + 12, [4, 0, b'c', b'o', b't', b'a']);
    let normal = StartPlan::read(&custom, "cota", length).unwrap();
    assert!((normal.formation_m - length * 0.08).abs() < 0.01);
}

#[test]
fn plan_from_one_event_and_keep_the_assignment_private() {
    let input = event("indianapolis", [0.75, 0.9375, 0.98]);
    let start = misano_bridge::independent::StartPlan::read(&input, "indianapolis", 4000.).unwrap();
    let plan = serde_json::to_value(start).unwrap();
    assert_eq!(plan, json!({"shortGreen":0.9375,"formationM":320.0}));
    assert!(run("indianapolis", &input).status.success());
}

#[test]
fn plan_handles_both_sides_of_the_finish_and_a_narrow_approach() {
    use misano_bridge::independent::StartPlan;
    for zones in [
        [0.8, 1., 0.018],
        [0.8, 0., 0.02],
        [0.87, 0.04, 0.066],
        [0.75, 0.98, 0.01],
        [0.94, 0.995, 1.],
        [0.9434, 0.9933, 1.],
    ] {
        let p = StartPlan::read(&event("indianapolis", zones), "indianapolis", 5000.).unwrap();
        assert_eq!(p.short_green, f64::from(zones[1]).rem_euclid(1.));
        let space = (p.short_green - f64::from(zones[0])).rem_euclid(1.);
        let approach = p.formation_m / 5000.;
        assert!(approach > 0. && approach < space && approach <= 0.08);
        assert!(space <= 0.05 || approach > 0.05);
    }
}

#[test]
fn refuse_a_start_plan_with_incomplete_or_inconsistent_input() {
    use misano_bridge::independent::StartPlan;
    let id = "indianapolis";
    let data = event(id, [0.7, 0.95, 1.]);
    for length in [f64::NAN, f64::INFINITY, -1000., 0., 0.5] {
        assert!(StartPlan::read(&data, id, length).is_err());
    }
    for invalid in [
        // With this custom zone, a leader at 0.4006 must be below 0.38.
        [0.40, 0.43, 0.46],
        [0.7, 0.95, 0.95],
        [0.7, 0.7, 1.],
        [0., 1., 0.02],
        [0.7, 0.95, 0.8],
        [0.7, f32::NAN, 1.],
        [0.7, 0.95, 1.01],
        [-0.01, 0.9, 0.95],
    ] {
        assert!(StartPlan::read(&event(id, invalid), id, 4000.).is_err());
    }
    assert!(StartPlan::read(&event("other", [0.7, 0.95, 1.]), id, 4000.).is_err());
    assert!(StartPlan::read(&data, "other", 4000.).is_err());
    assert!(StartPlan::read(&welcome(&[spawn(1001, 3, 720, 35)]), id, 4000.).is_err());
    for i in 0..data.len() {
        assert!(StartPlan::read(&data[..i], id, 4000.).is_err());
    }
}

#[test]
fn start_plan_command_rejects_extra_options_before_loading_a_circuit() {
    let out = Command::new(env!("CARGO_BIN_EXE_driver"))
        .args([
            "--start-plan",
            "indianapolis",
            "missing",
            "--timing",
            "default",
            "--short-green",
            "0.4",
        ])
        .stdin(Stdio::null())
        .output()
        .unwrap();
    assert!(!out.status.success());
    assert!(out.stdout.is_empty());
    assert!(String::from_utf8(out.stderr)
        .unwrap()
        .contains("three timing distances"));
}
