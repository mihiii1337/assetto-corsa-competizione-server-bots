//! Compare each optional timing record with the same driver's local crossing.
mod common;
use serde_json::{json, Value};

fn pits(session: &str) -> Value {
    json!({"op":"pits","session":session,"epoch":1,"releaseMs":0,
        "startMs":u32::MAX-89999,"flagMs":175000,"endMs":190000,
        "cars":[{"number":720,"slot":2},{"number":15,"slot":1}]})
}

fn step() -> String {
    json!({"op":"advance","epoch":1,"ticks":400}).to_string()
}

#[test]
fn practice_and_qualifying_keep_the_sector_times_with_their_occupants() {
    for name in ["practice", "qualifying"] {
        let mut commands = vec![pits(name).to_string()];
        commands.extend(vec![step(); 190]);
        let replies = common::run_with(&commands, &["--timing-frames", "--timing", "default"]);
        let mut counts = [0; 2];
        let mut next = [1; 2];
        for reply in replies {
            assert_eq!(reply["ok"], true, "{reply}");
            let frames = reply["timingFrames"].as_array().unwrap();
            let lines: Vec<_> = reply["crossings"]
                .as_array()
                .unwrap()
                .iter()
                .filter(|c| c["sector"] != 0)
                .collect();
            assert_eq!(frames.len(), lines.len());
            for (f, c) in frames.iter().zip(lines) {
                let i = c["slot"].as_u64().unwrap() as usize - 1;
                assert_eq!(f["slot"], c["slot"]);
                assert_eq!(f["number"], [15, 720][i]);
                assert_eq!(f["sector"], next[i]);
                assert_eq!(f["sector"], c["sector"]);
                let bytes: Vec<u8> = serde_json::from_value(f["bytes"].clone()).unwrap();
                let read =
                    |offset| u32::from_le_bytes(bytes[offset..offset + 4].try_into().unwrap());
                assert_eq!(bytes.len(), if next[i] == 3 { 29 } else { 14 });
                assert_eq!(&bytes[0..3], &[12, 0, 32]);
                assert_eq!(bytes[7] as usize, next[i] - 1);
                assert_eq!(read(3), c["splitsMs"][next[i] - 1]);
                assert_eq!(read(8), c["stampMs"]);
                if next[i] == 3 {
                    let lap = reply["laps"]
                        .as_array()
                        .unwrap()
                        .iter()
                        .find(|l| l["number"] == f["number"])
                        .unwrap();
                    assert_eq!(&bytes[14..17], &[13, 0, 33]);
                    assert_eq!(read(17), lap["elapsedMs"]);
                    assert_eq!(read(21), c["stampMs"]);
                    assert_eq!(
                        read(21),
                        (u32::MAX - 89999).wrapping_add(lap["finishMs"].as_u64().unwrap() as u32)
                    );
                    counts[i] += 1;
                }
                next[i] = next[i] % 3 + 1;
            }
        }
        assert!(counts.iter().all(|&n| n > 0));
    }
}

#[test]
fn a_missing_window_preserves_the_active_session_and_the_option_is_explicit() {
    let mut request = pits("practice");
    let first = request.to_string();
    request["epoch"] = json!(2);
    for key in ["flagMs", "endMs"] {
        request.as_object_mut().unwrap().remove(key);
    }
    let commands = [first, request.to_string(), step()];
    let replies = common::run_with(&commands, &["--timing-frames"]);
    assert_eq!(replies[0]["timingFrames"], json!([]));
    assert_eq!(replies[1]["ok"], false);
    assert!(replies[1].get("timingFrames").is_none());
    assert_eq!(replies[2]["epoch"], 1);
    assert_eq!(replies[2]["tick"], 400);
    for r in common::run(&commands[..2]) {
        assert_eq!(r["ok"], true);
        assert!(r.get("timingFrames").is_none());
    }
}
