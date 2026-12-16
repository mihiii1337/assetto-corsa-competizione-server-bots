//! Offline replays of the countdown, formation and green messages.
mod common;
use common::{run, run_with};
use serde_json::{json, Value};

fn clock(times: &[f32]) -> Vec<u8> {
    let mut body = vec![40, 7];
    for ms in times {
        body.push(1);
        body.extend(ms.to_le_bytes());
    }
    body.extend(std::iter::repeat_n(0, 7 - times.len()));
    let mut tail = [0; 23];
    tail[18] = 10;
    body.extend(tail);
    body
}

fn race(start: u32, times: &[f32]) -> Value {
    json!({"op":"race","epoch":1,"startMs":start,
        "local":[{"carId":41,"number":6}],
        "grid":[63,1,41,0,0,0,0,0,0,0],"schedule":clock(times)})
}

fn signal(times: &[f32]) -> String {
    json!({"op":"signal","epoch":1,"schedule":clock(times)}).to_string()
}

fn advance(ticks: u32) -> String {
    json!({"op":"advance","epoch":1,"ticks":ticks}).to_string()
}

#[test]
fn release_and_green_keep_fractions_across_clock_wrap() {
    let start = u32::MAX - 999;
    // The first message uses negative times for the previous clock cycle.
    // A later clock estimate moves every reading by the same 12 ms.
    let full = [-1488., 12.25, 312., 2012.5, 2212., 2412.];
    let replies = run(&[
        race(start, &[-1500., 0.25]).to_string(),
        advance(400),
        advance(1),
        advance(1),
        signal(&full),
        advance(400),
        advance(399),
        advance(1),
        advance(80),
        advance(400),
        advance(1),
    ]);
    for (i, phase) in [
        "hold",
        "hold",
        "hold",
        "formation",
        "formation",
        "formation",
        "formation",
        "green",
        "flag",
        "ended",
    ]
    .iter()
    .enumerate()
    {
        assert_eq!(replies[i]["phase"], *phase, "reply {i}: {}", replies[i]);
    }
    assert_eq!(replies[1]["stampMs"], 0.);
    assert_eq!(replies[6]["stampMs"], 2002.5);
    assert_eq!(replies[9]["stampMs"], 2400.);
    assert_eq!(replies[10]["ok"], false);
}

#[test]
fn a_late_signal_never_rewinds_or_repeats_the_last_batch() {
    let full = [0., 0., 3000., 11765., 95000., 120000.];
    let mut init = race(0, &[0., 0.]);
    init["formationM"] = json!(150);
    let mut commands = vec![init.to_string()];
    commands.extend(vec![advance(400); 13]);
    commands.extend([signal(&full), advance(400)]);
    commands.extend(vec![advance(400); 101]);
    let original = commands.clone();
    let repeated = commands.len();
    commands.extend([signal(&full), advance(400), advance(400)]);
    let options = ["--timing", "default", "--motion", "400"];
    let replies = run_with(&commands, &options);
    for (i, row) in replies.iter().enumerate() {
        assert_eq!(row["ok"], true, "reply {i}: {row}");
    }
    assert_eq!(replies[13]["phase"], "formation");
    assert_eq!(replies[15]["phase"], "green");
    for i in [14, repeated] {
        let mut before = replies[i - 1]["cars"].clone();
        if i == 14 {
            // The first green message also activates scoring.
            before[0]["finishMs"] = Value::Null;
        }
        assert_eq!(replies[i]["cars"], before);
        for key in ["tick", "phase", "traffic"] {
            assert_eq!(replies[i][key], replies[i - 1][key]);
        }
        for key in ["laps", "motion", "crossings"] {
            assert_eq!(replies[i][key], json!([]));
        }
    }
    assert!(
        replies[repeated - 1]["cars"][0]["completed"]
            .as_u64()
            .unwrap()
            > 0
    );
    let mut clean = original;
    clean.extend([advance(400), advance(400)]);
    assert_eq!(
        replies[repeated + 1..],
        run_with(&clean, &options)[repeated..]
    );
}

#[test]
fn invalid_signals_do_not_change_a_pending_start() {
    let good = clock(&[0., 1000., 2000., 4000., 5000., 6000.]);
    let mut commands = vec![race(0, &[0., 1000.]).to_string(), advance(400), advance(1)];
    let mut wrong_index = good.clone();
    wrong_index[1] += 1;
    let mut wrong_kind = good.clone();
    let kind = wrong_kind.len() - 5;
    wrong_kind[kind] = 4;
    let mut hole = clock(&[0., 1000., 2000.]);
    hole[12] = 0;
    hole[13] = 1;
    let mut extra = good.clone();
    extra.push(0);
    for body in [
        vec![],
        clock(&[]),
        clock(&[0.]),
        clock(&[0., 1000., f32::NAN]),
        clock(&[0., 1000., f32::MAX]),
        clock(&[0., 1000., 900.]),
        clock(&[0., 1010., 2000.]),
        clock(&[0., 1000., 1000., 1500.]),
        clock(&[0., 1000., 1000., 5000000.]),
        clock(&[0., 1000., 1000., 2000., 3000.]),
        clock(&[0., 1000., 1000., 2000., 2000., 3000.]),
        clock(&[0., 1000., 1000., 2000., 3000., 3000.]),
        wrong_kind,
        wrong_index,
        hole,
        extra,
        good[1..].to_vec(),
        good[..good.len() - 1].to_vec(),
    ] {
        commands.push(json!({"op":"signal","epoch":1,"schedule":body}).to_string());
    }
    commands.push(json!({"op":"signal","epoch":2,"schedule":good}).to_string());
    let resume = commands.len();
    commands.extend([
        signal(&[0., 1000., 2000.]),
        advance(400),
        json!({"op":"signal","epoch":1,"schedule":good}).to_string(),
        advance(400),
        advance(400),
    ]);
    let replies = run(&commands);
    for i in 3..resume {
        assert_eq!(replies[i]["ok"], false, "accepted {}", commands[i]);
    }
    commands.drain(3..resume);
    let clean = run(&commands);
    assert!(clean.iter().all(|row| row["ok"] == true));
    assert_eq!(replies[resume..], clean[3..]);
}

#[test]
fn use_one_clock_for_one_race_only() {
    let times = [0., 0., 1000., 2000., 3000., 4000.];
    let replies = run(&[
        race(0, &[0., 0.]).to_string(),
        advance(400),
        advance(400),
        advance(400),
        signal(&times),
        signal(&[0., 0., 1000., 2000., 4000., 5000.]),
        signal(&[0., 0., 1000.]),
        signal(&[0., 0., 1000., 3000., 4000., 5000.]),
        advance(1),
        json!({"op":"grid","epoch":2,"cars":[{"slot":1,"number":6}],
            "releaseMs":0,"greenMs":2000})
        .to_string(),
        json!({"op":"signal","epoch":2,"schedule":clock(&times)}).to_string(),
    ]);
    for (i, row) in replies.iter().enumerate() {
        assert_eq!(row["ok"], !matches!(i, 4 | 6 | 7 | 10), "reply {i}: {row}");
    }
    assert_eq!(replies[8]["phase"], "green");
}
