//! Compare synthetic race messages with explicit slots and times on Mixed.
mod common;
use common::run;
use serde_json::{json, Value};

fn grid(ids: &[u16]) -> Vec<u8> {
    let mut bytes = vec![63, ids.len() as u8];
    for (i, id) in ids.iter().enumerate() {
        bytes.extend(id.to_le_bytes());
        bytes.push(1);
        // Qualifying times run in the opposite order to the assigned slots.
        bytes.extend((100_000 - i as u32 * 100).to_le_bytes());
        bytes.push(2);
    }
    bytes
}

fn schedule() -> Vec<u8> {
    let mut bytes = vec![40, 7];
    for ms in [0_f32, 3000., 3000., 11765., 95000., 115000.] {
        bytes.push(1);
        bytes.extend(ms.to_le_bytes());
    }
    bytes.push(0);
    let mut tail = [0; 23];
    tail[18] = 10;
    bytes.extend(tail);
    bytes
}

fn race(epoch: u32) -> Value {
    let mut ids: Vec<u16> = (0..24).collect();
    ids[1] = 260;
    ids[2] = 41;
    ids[23] = u16::MAX;
    json!({"op":"race","epoch":epoch,"startMs":0,"formationM":150,
        "local":[{"carId":260,"number":720},{"carId":41,"number":6}],
        "grid":grid(&ids),"schedule":schedule()})
}

fn regrid(epoch: u32, bytes: &[u8]) -> String {
    json!({"op":"regrid","epoch":epoch,"grid":bytes}).to_string()
}

fn advance(ticks: u32) -> String {
    json!({"op":"advance","epoch":1,"ticks":ticks}).to_string()
}

#[test]
fn the_timing_window_can_arrive_with_green_but_cannot_be_missing_at_green() {
    let partial = |times: usize| {
        let mut raw = schedule();
        raw.splice(2 + 5 * times..32, vec![0; 6 - times]);
        raw
    };
    let mut start = race(1);
    start["schedule"] = json!(partial(4));
    let mut pending = race(1);
    pending["schedule"] = json!(partial(3));
    let signal = |s: Vec<u8>| json!({"op":"signal","epoch":1,"schedule":s}).to_string();
    let mut commands = vec![
        start.to_string(),
        pending.to_string(),
        signal(partial(4)),
        signal(schedule()),
    ];
    commands.extend(vec![advance(400); 93]);
    let replies = common::run_with(&commands, &["--timing-frames"]);
    for (i, r) in replies.iter().enumerate() {
        assert_eq!(r["ok"], i != 0 && i != 2, "{r}");
    }
    assert!(replies.iter().any(|r| r["timingFrames"]
        .as_array()
        .is_some_and(|frames| frames.iter().any(|f| f["sector"] == 3))));
}

#[test]
fn short_green_preserves_the_station_origin_and_the_reassigned_rows() {
    let commands = [race(1).to_string(), regrid(1, &grid(&[41, 4, 260]))];
    let replies = common::run_with(&commands, &["--short-green", "0"]);
    for (i, slots) in [[2, 3], [3, 1]].into_iter().enumerate() {
        assert_eq!(replies[i]["ok"], true);
        for (c, slot) in slots.into_iter().enumerate() {
            let car = &replies[i]["cars"][c];
            assert_eq!(car["slot"], slot);
            // Mixed has its finish at station 100. The short grid
            // starts 150 m before the requested signal at the finish.
            let station = -50. - f64::from((slot - 1) / 2) * 9.;
            assert!((car["stationM"].as_f64().unwrap() - station).abs() < 0.01);
        }
    }
}

#[test]
fn updates_use_the_race_ids_after_a_change_of_grid() {
    let advance = |id| {
        json!({"op":"advance","epoch":1,"ticks":12,"updates":[
            {"number":6,"carId":41,"connectionId":5,"sequence":0},
            {"number":720,"carId":id,"connectionId":18,"sequence":1}
        ]})
        .to_string()
    };
    let replies = common::run_with(
        &[
            race(1).to_string(),
            regrid(1, &grid(&[41, 4, 260])),
            advance(4),
            advance(260),
        ],
        &["--motion", "12"],
    );
    assert_eq!(replies[1]["ok"], true);
    assert_eq!(replies[2]["ok"], false);
    assert_eq!(replies[3]["tick"], 12);
    let samples = &replies[3]["motion"][0]["cars"];
    for (i, number, slot, id) in [(0, 720, 3, 260_u16), (1, 6, 1, 41)] {
        let packet = &replies[3]["updates"][i];
        assert_eq!(packet["number"], number);
        assert_eq!(samples[i]["slot"], slot);
        let bytes: Vec<u8> = serde_json::from_value(packet["bytes"].clone()).unwrap();
        assert_eq!(&bytes[3..5], &id.to_le_bytes());
    }
}

#[test]
fn a_relay_cannot_assign_a_local_car_id_to_another_number() {
    let relay = |id: u16| {
        let mut bytes = vec![30];
        bytes.extend(id.to_le_bytes());
        bytes.resize(64, 0);
        json!({"op":"advance","epoch":1,"ticks":40,"relay":{"tick":0,
            "observed":[{"carId":id,"number":7}],"packets":[bytes]}})
        .to_string()
    };
    let replies = run(&[race(1).to_string(), relay(260), relay(4)]);
    assert_eq!(replies[1]["ok"], false);
    assert_eq!(replies[2]["tick"], 40);
}

#[test]
fn reordered_grid_matches_explicit_slots_through_formation_laps_and_finish() {
    // Car 4 and car 260 have the same low byte. Only car 260 is local.
    let mut ids: Vec<u16> = (0..24).collect();
    ids[0] = 41;
    ids[23] = 260;
    let mut commands = vec![
        race(1).to_string(),
        advance(400),
        regrid(1, &grid(&ids)),
        advance(400),
        advance(400),
        advance(1),
    ];
    commands.extend(vec![advance(400); 8]);
    commands.push(advance(305));
    let green = commands.len();
    commands.push(advance(1));
    commands.extend(vec![advance(400); 104]);

    let options = ["--motion", "400", "--timing", "default"];
    let replies = common::run_with(&commands, &options);
    commands[0] = json!({"op":"grid","epoch":1,"startMs":0,"formationM":150,
        "releaseMs":3000,"greenMs":11765,"flagMs":95000,"endMs":115000,
        "cars":[{"number":720,"slot":2},{"number":6,"slot":3}]})
    .to_string();
    commands[2] = json!({"op":"assign","epoch":1,
        "cars":[{"number":720,"slot":24},{"number":6,"slot":1}]})
    .to_string();
    for (i, (actual, manual)) in replies
        .iter()
        .zip(common::run_with(&commands, &options))
        .enumerate()
    {
        assert_eq!(actual["ok"], true, "command {i}: {actual}");
        assert_eq!(*actual, manual, "command {i}");
    }
    for (i, tick, phase) in [
        (2, 400, "hold"),
        (4, 1200, "hold"),
        (5, 1201, "formation"),
        (green - 1, 4706, "formation"),
        (green, 4707, "green"),
        (replies.len() - 1, 46000, "ended"),
    ] {
        assert_eq!(replies[i]["tick"], tick);
        assert_eq!(replies[i]["phase"], phase);
    }
    assert_eq!(replies[2]["motion"], json!([]));
    for (i, (number, slot)) in [(720, 24), (6, 1)].into_iter().enumerate() {
        let car = &replies[6]["motion"][0]["cars"][i];
        assert_eq!(car["number"], number);
        assert_eq!(car["slot"], slot);
        let lap = replies
            .iter()
            .flat_map(|r| r["laps"].as_array().unwrap())
            .find(|lap| lap["number"] == number)
            .unwrap();
        assert_eq!(lap["slot"], slot);
        assert_eq!(lap["valid"], true);
        assert!(replies
            .iter()
            .flat_map(|r| r["crossings"].as_array().unwrap())
            .any(|c| {
                c["number"] == number
                    && c["slot"] == slot
                    && c["sector"] == 3
                    && c["timeMs"] == lap["finishMs"]
            }));
    }
}

#[test]
fn rejected_messages_preserve_the_clock_local_cars_and_next_epoch() {
    let mut commands = vec![race(1).to_string(), advance(37)];
    let valid = grid(&[41, 0, 260]);
    let mut wrong_type = valid.clone();
    wrong_type[0] = 40;
    let mut long = valid.clone();
    long.push(0);
    let mut oversized: Vec<u16> = (0..23).collect();
    oversized.extend([260, 41]);
    for bytes in [
        vec![],
        grid(&[]),
        grid(&[41, 260, 41]),
        grid(&[41, 0, 260, 0]),
        grid(&[41, 4]),
        grid(&oversized),
        wrong_type,
        valid[1..].to_vec(),
        valid[..valid.len() - 1].to_vec(),
        long,
    ] {
        commands.push(regrid(1, &bytes));
        let mut next = race(2);
        next["grid"] = json!(bytes);
        commands.push(next.to_string());
    }
    for local in [
        json!([]),
        json!([[260, 720]]),
        json!([{"carId":260,"number":720},{"carId":260,"number":6}]),
        json!([{"carId":260,"number":720},{"carId":41,"number":720}]),
    ] {
        let mut next = race(2);
        next["local"] = local;
        commands.push(next.to_string());
    }
    let mut missing_start = race(2);
    missing_start.as_object_mut().unwrap().remove("startMs");
    commands.push(missing_start.to_string());
    commands.push(race(1).to_string());
    commands.push(regrid(2, &valid));
    commands.push(json!({"op":"assign","epoch":1,"cars":[{"number":6,"slot":1}]}).to_string());
    commands.push(
        json!({"op":"regrid","epoch":1,"grid":valid,
        "local":[{"carId":0,"number":10}]})
        .to_string(),
    );

    let resume = commands.len();
    let mut next = race(2);
    next.as_object_mut().unwrap().remove("formationM");
    commands.extend([
        advance(1),
        regrid(1, &valid),
        advance(400),
        next.to_string(),
    ]);
    let replies = run(&commands);
    for i in 2..resume {
        assert_eq!(replies[i]["ok"], false, "accepted {}", commands[i]);
    }
    commands.drain(2..resume);
    let clean = run(&commands);
    assert!(clean.iter().all(|r| r["ok"] == true), "{clean:?}");
    assert_eq!(replies[resume..], clean[2..]);
}

#[test]
fn regrid_requires_a_server_race_and_stops_at_the_release_tick() {
    let commands = [
        race(1).to_string(),
        advance(400),
        advance(400),
        advance(399),
        regrid(1, &grid(&[41, 260])),
        advance(1),
        regrid(1, &grid(&[260, 41])),
        advance(1),
        json!({"op":"grid","epoch":2,"releaseMs":3000,"greenMs":11765,
            "cars":[{"number":6,"slot":3}]})
        .to_string(),
        regrid(2, &grid(&[41, 260])),
    ];
    let replies = run(&commands);
    for (i, reply) in replies.iter().enumerate() {
        assert_eq!(reply["ok"], !matches!(i, 6 | 9), "command {i}: {reply}");
    }
    assert_eq!(replies[4]["tick"], 1199);
    assert_eq!(replies[5]["tick"], 1200);
    assert_eq!(replies[5]["phase"], "hold");
    assert_eq!(replies[7]["phase"], "formation");
    assert_eq!(replies[7]["cars"][0]["slot"], 2);
    assert_eq!(replies[7]["cars"][1]["slot"], 1);
}
