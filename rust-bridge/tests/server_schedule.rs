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
fn compare_the_marker_and_green_in_the_same_clock_projection() {
    // Before rollover, the last formation marker rounds up to 2^32.
    // After rollover its precise time is 50 ms before green.
    let start = u32::MAX - 3071;
    let full = [-3072., -2048., -100., -50., 10000., 20000.];
    let rows = run(&[
        race(start, &[4294964224., 4294965248., 4294967296.]).to_string(),
        advance(400),
        advance(400),
        advance(400),
        advance(29),
        signal(&full),
        signal(&full),
        advance(1),
    ]);
    assert_eq!(rows[4]["phase"], "formation");
    assert_eq!(rows[5]["ok"], true);
    assert_eq!(rows[6]["ok"], true);
    assert_eq!(rows[7]["phase"], "green");
}

#[test]
fn a_coarse_release_cannot_hide_a_changed_green_to_flag_interval() {
    let start = u32::MAX - 3071;
    let first = [4294964224., 4294965248., 100., 1000., 5000., 10000.];
    let mut bad = first;
    bad[4] += 200.;
    let rows = run(&[
        race(start, &first).to_string(),
        signal(&bad),
        signal(&[-3072., -2048., 100., 1000., 5000., 10000.]),
    ]);
    for (i, row) in rows.iter().enumerate() {
        assert_eq!(row["ok"], i != 1, "reply {i}: {row}");
    }
}

#[test]
fn keep_the_tighter_interval_after_a_precise_signal() {
    let start = u32::MAX - 3071;
    let coarse = [4294964224., 4294965248., 4294967296.];
    let precise = [-3072., -2048., -100., -50., 10000., 20000.];
    let changed = [-3072., -2048., -300., -50., 10000., 20000.];
    let rows = run(&[
        race(start, &coarse).to_string(),
        signal(&precise),
        advance(400),
        signal(&changed),
        signal(&precise),
    ]);
    for (i, row) in rows.iter().enumerate() {
        assert_eq!(row["ok"], i != 3, "reply {i}: {row}");
    }
    assert_eq!(rows[4]["tick"], 400);
}

#[test]
fn a_coarse_green_message_cannot_widen_the_original_marker_tolerance() {
    let start = u32::MAX - 3071;
    let rows = run(&[
        race(start, &[-3072., -2048., -100.]).to_string(),
        signal(&[4294964224., 4294965248., 4294967296., 4294967808.]),
        signal(&[-3072., -2048., 200., 512.]),
        signal(&[-3072., -2048., -100., 512.]),
    ]);
    for (i, row) in rows.iter().enumerate() {
        assert_eq!(row["ok"], i != 2, "reply {i}: {row}");
    }
}

#[test]
fn never_use_a_previous_marker_to_repair_a_reversed_message() {
    let t = 1_073_741_824_f32;
    let rows = run(&[
        race(t as u32, &[t, t, t + 2048.]).to_string(),
        signal(&[t, t, t + 2176., t + 2048.]),
        signal(&[t, t, t + 2048., t + 4096.]),
    ]);
    assert_eq!(rows[0]["ok"], true);
    assert_eq!(rows[1]["ok"], false);
    assert_eq!(rows[2]["ok"], true);
}

#[test]
fn a_clock_shift_keeps_the_precision_of_the_original_marker() {
    // The first formation marker is just above 2048. Its spacing as
    // an f32 is twice that of the corrected marker below 2048.
    let rows = run(&[
        race(0, &[0., 0.]).to_string(),
        signal(&[0.4, 0.4, 2048.1]),
        signal(&[0., 0., 2047.7, 5000.]),
        signal(&[0., 0., 2047.7, 5000.]),
        signal(&[0., 0., 2047.69, 5000.]),
    ]);
    for (i, row) in rows.iter().enumerate() {
        assert_eq!(row["ok"], i != 4, "reply {i}: {row}");
    }
}

#[test]
fn a_fractional_flag_and_end_apply_at_the_first_step_that_reaches_them() {
    let times = [0., 0., 1000., 2000., 3002.25, 4002.25];
    let drive = [advance(400), advance(400), advance(400), advance(1)];
    let mut commands = vec![race(0, &times).to_string()];
    commands.extend(drive.clone());
    commands.extend([advance(400), advance(1)]);
    let rows = run(&commands);
    assert_eq!(rows[3]["phase"], "green");
    assert_eq!(rows[4]["phase"], "flag");
    assert_eq!(rows[4]["tick"], 1201);
    assert_eq!(rows[5]["phase"], "ended");
    assert_eq!(rows[5]["tick"], 1601);
    assert_eq!(rows[5]["results"].as_array().unwrap().len(), 1);
    assert_eq!(rows[6]["ok"], false);

    let mut pending = vec![race(0, &times[..2]).to_string()];
    pending.extend(drive);
    pending.extend([signal(&times), advance(1)]);
    let rows = run(&pending);
    assert_eq!(rows[5]["ok"], false);
    assert_eq!(rows[6]["phase"], "formation");
    assert_eq!(rows[6]["tick"], 1202);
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
fn a_server_signal_can_end_the_race_at_the_flag() {
    let replies = run(&[
        race(0, &[0., 1000.]).to_string(),
        advance(400),
        advance(1),
        signal(&[0., 1000., 1000., 2000., 3000., 3000.]),
        advance(400),
        advance(398),
        advance(1),
        advance(1),
    ]);
    assert_eq!(replies[3]["ok"], true);
    assert_eq!(replies[4]["phase"], "green");
    assert_eq!(replies[5]["phase"], "green");
    assert_eq!(replies[6]["phase"], "ended");
    assert_eq!(replies[6]["stampMs"], 3000.);
    assert_eq!(replies[7]["ok"], false);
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
        clock(&[0., 1000., 1000., 2000., 3000., 2999.]),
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
fn three_clock_projections_must_admit_one_common_schedule() {
    let m = 4294967296_f32;
    let repeat = signal(&[m - 1792., m - 256., 2080.]);
    let replies = run(&[
        race(u32::MAX - 3839, &[m - 3840., m - 2304., m - 256.]).to_string(),
        repeat.clone(),
        // Each pair overlaps, but 1664 + 2208 exceeds the 3840 ms limit.
        signal(&[
            m - 512.,
            m + 1536.,
            m + 3584.,
            m + 5120.,
            m + 8192.,
            m + 12288.,
        ]),
        repeat,
        advance(1),
    ]);
    for (i, row) in replies.iter().enumerate() {
        assert_eq!(row["ok"], i != 2, "{i}: {row}");
    }
    assert_eq!(replies[4]["tick"], 1);
}

#[test]
fn a_long_countdown_to_finish_interval_can_cross_half_the_clock_range() {
    // The finish time moves up by one f32 step after a 65 ms correction.
    // Both projections put the finish less than half a cycle after release.
    let replies = run(&[
        race(0, &[-100., 0., 1000., 2000., 3000., 2147483520.]).to_string(),
        signal(&[-35., 65., 1065., 2065., 3065., 2147483648.]),
    ]);
    assert!(replies.iter().all(|r| r["ok"] == true), "{replies:?}");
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
