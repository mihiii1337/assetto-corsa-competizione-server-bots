//! Use synthetic local assignments. No network connection is necessary.
mod common;
use common::{run, run_with};
use serde_json::{json, Value};
use server_bots_sim::race::ClosedCourse;
use std::f64::consts::{FRAC_PI_2, TAU};

fn grid() -> String {
    json!({"op":"grid","epoch":1,"startMs":u32::MAX-4,
           "releaseMs":50,"greenMs":15000,"cars":[{"number":720,"slot":3},{"number":6,"slot":1}]})
    .to_string()
}

fn advance(ticks: u32) -> Value {
    json!({"op":"advance","epoch":1,"ticks":ticks,"updates":[
        {"number":6,"connectionId":258,"carId":1,"sequence":77},
        {"number":720,"connectionId":2,"carId":257,"sequence":255}]})
}

fn bytes(packet: &Value) -> Vec<u8> {
    let b: Vec<u8> = serde_json::from_value(packet["bytes"].clone()).unwrap();
    assert_eq!(b.len(), 68);
    b
}

#[test]
fn report_the_pit_exit_once_for_each_local_car() {
    let start = json!({"op":"pits","session":"practice","epoch":1,"releaseMs":0,
        "cars":[{"number":720,"slot":3},{"number":6,"slot":1}]})
    .to_string();
    let mut commands = vec![start];
    commands.extend(vec![advance(400).to_string(); 60]);
    let replies = run_with(&commands, &["--motion", "400", "--location-frames"]);
    let mut previous = [0, 0];
    let mut counts = [0, 0];
    for r in &replies[1..] {
        assert_eq!(r["ok"], true);
        let mut expected = vec![];
        for (i, c) in r["cars"].as_array().unwrap().iter().enumerate() {
            let code = if c["stage"] == "pit" { 2 } else { 1 };
            if previous[i] != code {
                counts[i] += 1;
                previous[i] = code;
                expected.push(
                    json!({"number":c["number"],"slot":c["slot"],"bytes":[4,0,50,1,1-i,code]}),
                );
            }
        }
        assert_eq!(r["locationFrames"], json!(expected));
    }
    assert_eq!(counts, [2, 2]);
    assert_eq!(previous, [1, 1]);
}

#[test]
fn repeat_the_location_only_for_a_new_assignment() {
    let start = json!({"op":"pits","session":"qualifying","epoch":1,"releaseMs":0,
        "cars":[{"number":720,"slot":3},{"number":6,"slot":1}]});
    let mut second = start.clone();
    second["epoch"] = json!(2);
    let mut moved = advance(1);
    moved["updates"][1]["carId"] = json!(521);
    let mut bad = moved.clone();
    bad["ticks"] = json!(0);
    let mut end = advance(1);
    end["epoch"] = json!(2);
    let replies = run_with(
        &[
            start.to_string(),
            advance(1).to_string(),
            advance(1).to_string(),
            bad.to_string(),
            moved.to_string(),
            json!({"op":"leave","epoch":1,"number":6}).to_string(),
            json!({"op":"join","epoch":1,"car":{"number":6,"slot":1}}).to_string(),
            moved.to_string(),
            second.to_string(),
            end.to_string(),
        ],
        &["--motion", "400", "--location-frames"],
    );
    assert_eq!(replies[1]["updates"], json!([]));
    assert_eq!(replies[1]["locationFrames"].as_array().unwrap().len(), 2);
    assert_eq!(replies[2]["locationFrames"], json!([]));
    assert_eq!(replies[3]["ok"], false);
    assert_eq!(
        replies[4]["locationFrames"],
        json!([{"number":720,"slot":3,"bytes":[4,0,50,9,2,2]}])
    );
    assert_eq!(
        replies[7]["locationFrames"],
        json!([{"number":6,"slot":1,"bytes":[4,0,50,1,0,2]}])
    );
    assert_eq!(replies[9]["locationFrames"], replies[1]["locationFrames"]);
}

#[test]
fn track_locations_need_the_option_and_the_car_assignments() {
    let commands = [grid(), advance(1).to_string()];
    let default = run_with(&commands, &["--motion", "12"]);
    assert!(default[1].get("locationFrames").is_none());
    let replies = run_with(&commands, &["--motion", "12", "--location-frames"]);
    assert!(replies[0].get("locationFrames").is_none());
    assert_eq!(
        replies[1]["locationFrames"],
        json!([
            {"number":720,"slot":3,"bytes":[4,0,50,1,1,1]},
            {"number":6,"slot":1,"bytes":[4,0,50,1,0,1]}
        ])
    );
}

#[test]
fn match_assignments_and_clock_at_each_sample_even_across_rollover() {
    let replies = run_with(
        &[
            grid(),
            advance(1).to_string(),
            advance(20).to_string(),
            json!({"op":"advance","epoch":1,"ticks":1}).to_string(),
        ],
        &["--motion", "3"],
    );
    assert!(replies[0].get("updates").is_none());
    assert_eq!(replies[1]["updates"], json!([]));
    assert!(replies[3].get("updates").is_none());
    let packets = replies[2]["updates"].as_array().unwrap();
    assert_eq!(packets.len(), 14);
    for (i, packet) in packets.iter().enumerate() {
        let tick = (i / 2 + 1) * 3;
        let (number, conn, id, sequence) = if i % 2 == 0 {
            (720, 2u16, 257u16, 255u8)
        } else {
            (6, 258, 1, 77)
        };
        assert_eq!(packet["number"], number);
        assert_eq!(packet["tick"], tick);
        let b = bytes(packet);
        assert_eq!(b[0], 30);
        assert_eq!(&b[1..3], &conn.to_le_bytes());
        assert_eq!(&b[3..5], &id.to_le_bytes());
        assert_eq!(b[5], sequence.wrapping_add((i / 2) as u8));
        let ms = (u32::MAX - 4).wrapping_add((tick * 5 / 2) as u32);
        assert_eq!(&b[6..10], &ms.to_le_bytes());
        if tick <= 18 {
            assert_eq!(&b[46..52], &[127; 6]);
        }
    }
}

#[test]
fn a_bad_destination_cannot_advance_the_clock() {
    let good = advance(12);
    let mut commands = vec![grid()];
    for key in ["number", "connectionId", "carId"] {
        let mut bad = good.clone();
        bad["updates"][0][key] = bad["updates"][1][key].clone();
        commands.push(bad.to_string());
    }
    for (key, value) in [
        ("sequence", 256),
        ("number", 4),
        ("connectionId", 65536),
        ("carId", -1),
    ] {
        let mut bad = good.clone();
        bad["updates"][0][key] = json!(value);
        commands.push(bad.to_string());
    }
    for list in [
        json!(null),
        json!([]),
        json!([good["updates"][0]]),
        json!([[6, 2, 3, 4], [720, 3, 4, 5]]),
    ] {
        let mut bad = good.clone();
        bad["updates"] = list;
        commands.push(bad.to_string());
    }
    let mut mixed = good.clone();
    let mut packet = vec![30, 1, 0, 0];
    packet.extend((u32::MAX - 4).to_le_bytes());
    packet.resize(64, 0);
    mixed["relay"] = json!({"tick":0,"observed":[{"carId":1,"number":22}],"packets":[packet]});
    commands.push(mixed.to_string());
    mixed["relay"]["observed"][0]["carId"] = json!(4);
    mixed["relay"]["packets"][0][1] = json!(4);
    commands.push(mixed.to_string());
    let replies = run_with(&commands, &["--motion", "12"]);
    for reply in &replies[1..replies.len() - 1] {
        assert_eq!(reply["ok"], false, "{reply}");
        assert!(reply.get("updates").is_none());
    }
    assert_eq!(replies.last().unwrap()["tick"], 12);
    assert_eq!(
        replies.last().unwrap()["updates"].as_array().unwrap().len(),
        2
    );
    assert_eq!(run(&[grid(), good.to_string()])[1]["ok"], false);
}

#[test]
fn return_only_completed_samples_when_a_pit_session_ends() {
    let start = json!({"op":"pits","session":"qualifying","epoch":1,
        "releaseMs":0,"flagMs":50,"endMs":65,"cars":[{"number":720,"slot":3}]})
    .to_string();
    let join = json!({"op":"join","epoch":1,"car":{"number":6,"slot":1}}).to_string();
    let replies = run_with(
        &[
            start,
            advance(100).to_string(),
            join,
            advance(100).to_string(),
        ],
        &["--motion", "12"],
    );
    assert_eq!(replies[1]["ok"], false);
    assert_eq!(replies[2]["ok"], true);
    assert_eq!(replies[3]["tick"], 26);
    let updates = replies[3]["updates"].as_array().unwrap();
    assert_eq!(updates.len(), 4);
    assert_eq!(updates[3]["tick"], 24);
}

#[test]
fn motion_values_follow_the_car_and_wrap_at_the_finish() {
    let course = ClosedCourse::mixed().unwrap();
    let mut commands = vec![grid()];
    for n in 0..14 {
        let mut command = advance(400);
        for i in 0..2 {
            command["updates"][i]["sequence"] = json!((n * 20) % 256);
        }
        commands.push(command.to_string());
    }
    let replies = run_with(&commands, &["--motion", "20"]);
    let mut crossed = false;
    let mut rolling = false;
    let mut last = 0.;
    for reply in &replies[1..] {
        assert_eq!(reply["ok"], true);
        for (i, packet) in reply["updates"].as_array().unwrap().iter().enumerate() {
            let c = &reply["motion"][i / 2]["cars"][i % 2];
            let b = bytes(packet);
            let value = |k: usize| f32::from_le_bytes(b[k..k + 4].try_into().unwrap()) as f64;
            let field = |key: &str| c[key].as_f64().unwrap();
            for (k, name) in [
                (10, "xM"),
                (14, "yM"),
                (18, "zM"),
                (34, "vxMps"),
                (42, "vzMps"),
            ] {
                assert_eq!(value(k), field(name) as f32 as f64);
            }
            let angle = (value(22) + FRAC_PI_2 - field("yawRad")).rem_euclid(TAU);
            assert!(angle.min(TAU - angle) < 1e-6);
            assert_eq!(
                u16::from_le_bytes([b[52], b[53]]),
                field("rpm").round() as u16
            );
            assert_eq!(b[54], field("gear") as u8 + 1);
            for (k, name) in [(55, "throttle"), (56, "brake")] {
                assert!((f64::from(b[k]) / 255. - field(name)).abs() < 0.002);
            }
            if field("speedKmh") > 20. {
                rolling = true;
                assert!(b[46..50].iter().all(|&w| w > 127));
            }
            let position = value(57);
            assert!((0.0..1.0).contains(&position));
            let delta = field("stationM") - course.finish_m();
            assert!(
                (position * course.length_m() - delta.rem_euclid(course.length_m())).abs() < 0.001
            );
            if i % 2 == 0 {
                crossed |= last > 0.99 && position < 0.01;
                last = position;
            }
        }
    }
    assert!(rolling && crossed);
}
