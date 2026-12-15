//! Optional local regressions. Both variables point to existing position-only
//! CSV files outside the repository. These tests only read them.
use server_bots_sim::{guidance, tracking, trajectory};
use std::{env, fs};

#[test]
#[ignore = "requires a 150 s Misano recording in ACC_BOT_LONG_TRACE"]
fn misano_long_trace() -> Result<(), Box<dyn std::error::Error>> {
    let path = env::var_os("ACC_BOT_LONG_TRACE").ok_or("set ACC_BOT_LONG_TRACE")?;
    let points = trajectory::positions(&fs::read_to_string(path)?)?;
    assert_eq!(points.len(), 60_001);
    let run = guidance::follow_path(&points)?;
    println!("{run}");
    assert_eq!(run.duration_s, 150.0);
    assert!(run.length_m > 4000.0, "incomplete driving reference");
    assert!((run.length_m - run.progress_m).abs() <= 20.0);
    assert!(run.position.rms() < 5.0 && run.position.peak < 15.0);
    assert!(run.cross_track.rms() < 1.0 && run.cross_track.peak < 3.0);
    assert!(run.speed.rms() < 2.0);
    Ok(())
}

#[test]
#[ignore = "requires the 32 s Misano #6 slot 2 trace in ACC_BOT_REFERENCE_OUT"]
fn misano_pit_exit() -> Result<(), Box<dyn std::error::Error>> {
    let path = env::var_os("ACC_BOT_REFERENCE_OUT").ok_or("set ACC_BOT_REFERENCE_OUT")?;
    let points = trajectory::positions(&fs::read_to_string(path)?)?;
    assert_eq!(points.len(), 12_801);

    // follow_speed rejects position jumps before evaluating speed feedback.
    let run = tracking::follow_speed(&points)?;
    println!("{run}");
    assert_eq!(run.duration_s, 32.0);
    assert!(run.reference_m > 400.0);
    assert!((run.reference_m - run.simulated_m).abs() < 10.0);
    assert!(run.rms_mps < 1.0 && run.peak_mps < 3.0);

    // A quarter turn around the vertical axis and an arbitrary translation
    // must preserve path lengths and longitudinal feedback.
    let moved: Vec<_> = points
        .iter()
        .map(|&[x, y, z]| [z + 123.0, y - 45.0, 67.0 - x])
        .collect();
    let other = tracking::follow_speed(&moved)?;
    assert!((run.reference_m - other.reference_m).abs() < 1e-6);
    assert!((run.simulated_m - other.simulated_m).abs() < 1e-6);
    assert!((run.rms_mps - other.rms_mps).abs() < 1e-6);
    assert!((run.peak_mps - other.peak_mps).abs() < 1e-6);

    // Also check steering and the conversion back to the recorded frame.
    let (guided, path) = guidance::simulate_path(&points)?;
    println!("{guided}");
    assert!(guided.progress_m > 400.0);
    assert!(guided.position.rms() < 1.0 && guided.position.peak < 2.0);
    assert!(guided.cross_track.peak < 1.0);
    assert!(guided.speed.rms() < 1.0 && guided.speed.peak < 3.0);
    let (_, rotated) = guidance::simulate_path(&moved)?;
    assert_eq!(path.len(), points.len());
    assert_eq!(rotated.len(), path.len());
    let mut squared = 0.0;
    for (tick, ([x, z], [rx, rz])) in path.into_iter().zip(rotated).enumerate() {
        let [px, _, pz] = points[tick];
        squared += (x - px).powi(2) + (z - pz).powi(2);
        assert!(
            (rx - (z + 123.0)).hypot(rz - (67.0 - x)) < 1e-6,
            "tick {tick}"
        );
    }
    // The initial pose contributes zero error. Only post-step samples count.
    let measured = (squared / (points.len() - 1) as f64).sqrt();
    assert!((measured - guided.position.rms()).abs() < 1e-6);
    Ok(())
}
