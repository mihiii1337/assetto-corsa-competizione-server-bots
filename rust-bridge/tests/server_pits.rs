//! Read one pit clock from the server. The driver only receives local input.
mod common;
use common::{run, run_with};
use serde_json::{json, Value};

fn schedule(kind: u8, times: &[f32]) -> Vec<u8> {
    let mut body = vec![40, 7];
    for ms in times {
        body.push(1);
        body.extend(ms.to_le_bytes());
    }
    body.extend(std::iter::repeat_n(0, 7 - times.len()));
    let mut tail = [0; 23];
    tail[18] = kind;
    body.extend(tail);
    body
}

fn start(kind: u8, origin: u32, times: &[f32]) -> Value {
    json!({"op":"pitclock","epoch":1,"startMs":origin,"index":7,
        "cars":[{"number":720,"slot":2}],"schedule":schedule(kind,times)})
}

fn advance(ticks: u32) -> String {
    json!({"op":"advance","epoch":1,"ticks":ticks}).to_string()
}

#[test]
fn clock_wrap_and_partial_final_batch_preserve_fractional_boundaries() {
    let request = start(0, u32::MAX - 999, &[-1200., 2.5, 2.5, 2.5, 12.25, 20.5]);
    let replies = run(&[
        request.to_string(),
        advance(400),
        advance(1),
        advance(1),
        advance(2),
        advance(1),
        advance(400),
        advance(1),
    ]);
    for (i, phase) in ["hold", "hold", "hold", "open", "open", "flag", "ended"]
        .iter()
        .enumerate()
    {
        assert_eq!(replies[i]["phase"], *phase, "{i}");
        assert_eq!(replies[i]["session"], "practice");
    }
    assert_eq!(replies[1]["stampMs"], 0.);
    assert_eq!(replies[6]["tick"], 409);
    assert_eq!(replies[7]["ok"], false);
}

#[test]
fn a_late_join_keeps_the_remaining_time_and_sends_identical_laps() {
    for (kind, name) in [(0, "practice"), (4, "qualifying")] {
        // The server opened two hours before the client clock started.
        let mut server = vec![start(
            kind,
            0,
            &[-7203000., -7200000., -7200000., -7200000., 175000., 190000.],
        )
        .to_string()];
        server.extend(vec![advance(400); 190]);
        let mut manual = server.clone();
        manual[0] = json!({"op":"pits","session":name,"epoch":1,"releaseMs":0,
            "flagMs":175000,"endMs":190000,"cars":[{"number":720,"slot":2}]})
        .to_string();
        let options = ["--timing-frames"];
        let expected = run_with(&manual, &options);
        let actual = run_with(&server, &options);
        assert!(actual.iter().any(|r| r["timingFrames"][0]["sector"] == 3));
        assert!(actual.last().unwrap()["results"][0]["bestMs"].is_number());
        for (a, b) in actual.iter().zip(&expected) {
            assert_eq!(a, b);
        }
    }
}

#[test]
fn qualifying_starts_with_new_locations_and_can_have_zero_overtime() {
    let practice = start(0, 0, &[0., 0., 0., 0., 1000., 2000.]);
    let mut qualifying = start(4, 30, &[30., 30., 30., 30., 60., 60.]);
    qualifying["epoch"] = json!(2);
    qualifying["index"] = json!(8);
    qualifying["schedule"][1] = json!(8);
    let step = |epoch: u32| {
        json!({"op":"advance","epoch":epoch,"ticks":12,
        "updates":[{"number":720,"connectionId":26,"carId":1001,"sequence":0}]})
        .to_string()
    };
    let replies = run_with(
        &[
            practice.to_string(),
            step(1),
            qualifying.to_string(),
            step(1),
            step(2),
        ],
        &["--motion", "12", "--location-frames", "--timing-frames"],
    );
    for i in [1, 4] {
        assert_eq!(
            replies[i]["locationFrames"][0]["bytes"],
            json!([4, 0, 50, 233, 3, 2])
        );
    }
    assert_eq!(replies[2]["session"], "qualifying");
    assert_eq!(replies[2]["tick"], 0);
    assert_eq!(replies[3]["ok"], false);
    assert_eq!(replies[4]["phase"], "ended");
    assert_eq!(replies[4]["stampMs"], 60.);
    assert_eq!(replies[4]["updates"].as_array().unwrap().len(), 1);
}

#[test]
fn wrong_or_incomplete_schedules_leave_the_field_running() {
    let good = [0., 3000., 3000., 3000., 60000., 70000.];
    let mut commands = vec![start(0, 0, &good).to_string(), advance(400)];
    commands.push(start(4, 0, &good).to_string());
    let mut bad = start(4, 0, &good);
    bad["epoch"] = json!(2);
    for (index, body) in [
        (8, schedule(4, &good)),
        (7, schedule(10, &good)),
        (7, schedule(4, &[])),
        (7, schedule(0, &good[..5])),
        (7, schedule(0, &[0., 0., 1., 1., 2., 3.])),
        (7, schedule(4, &[4., 0., 0., 0., 2., 3.])),
        (7, schedule(4, &[-5000., -2000., -2000., -2000., 0., 3.])),
        // Each reading is within half a cycle of entry. The session is longer.
        (7, schedule(0, &[-2e9, -2e9, -2e9, -2e9, 1e8, 2e8])),
        (7, schedule(4, &[0., 0., 0., 0., 2., 1.])),
        (7, schedule(4, &[0., 0., 0., 0., 2., f32::NAN])),
        (7, schedule(4, &[0., 0., 0., 0., 2., 1e20])),
    ] {
        bad["index"] = json!(index);
        bad["schedule"] = json!(body);
        commands.push(bad.to_string());
    }
    commands.push(advance(400));
    let replies = run(&commands);
    for r in &replies[2..replies.len() - 1] {
        assert_eq!(r["ok"], false, "{r}");
    }
    let last = replies.last().unwrap();
    assert_eq!(last["session"], "practice");
    assert_eq!(last["tick"], 800);
}
