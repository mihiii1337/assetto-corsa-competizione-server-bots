//! Compare a private pit layout with separate wall measurements.
use super::{server_track, Named};
use serde::Deserialize;
use serde_json::json;
use server_bots_sim::{gearing::Calibration, race::PitClearance};
use std::sync::atomic::{AtomicBool, Ordering};
use std::{
    ffi::OsString,
    fs::File,
    io::{self, Read},
    path::Path,
};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Walls {
    track: String,
    segments: Vec<[[f64; 2]; 2]>,
}

pub fn check_pit_walls(args: &[OsString]) -> io::Result<()> {
    let [id, folder, file] = args else {
        return Err(io::Error::other(
            "Use driver --check-pit-walls track_id folder walls.private.json.",
        ));
    };
    let id = id
        .to_str()
        .ok_or_else(|| io::Error::other("Check the circuit ID."))?;
    let results = measure_pit_walls(
        id,
        Path::new(folder),
        Path::new(file),
        None,
        None,
        &AtomicBool::new(false),
    )?;
    write_report(id, &results)
}

/// Run the offline practice departure with the same local inputs as the session.
/// Keep rows with a zero lower bound so that the caller can identify the box.
pub fn measure_pit_walls(
    id: &str,
    folder: &Path,
    file: &Path,
    timing: Option<[f64; 3]>,
    gearing: Option<Calibration>,
    stop: &AtomicBool,
) -> io::Result<Vec<PitClearance>> {
    const LIMIT: u64 = 128 * 1024;
    let mut bytes = Vec::new();
    let input = File::open(file)?;
    if !input.metadata()?.is_file() {
        return Err(io::Error::other("Select a local wall file."));
    }
    input.take(LIMIT + 1).read_to_end(&mut bytes)?;
    if bytes.len() as u64 > LIMIT {
        return Err(io::Error::other("Use a wall file of at most 128 KiB."));
    }
    let Named(walls): Named<Walls> = serde_json::from_slice(&bytes)?;
    if id != walls.track {
        return Err(io::Error::other("Check the circuit ID in the wall file."));
    }
    let cancelled = || stop.load(Ordering::Relaxed);
    if cancelled() {
        return Err(io::ErrorKind::Interrupted.into());
    }
    let course = server_track::load_with_gearing(id.as_ref(), folder, timing, gearing)?;
    course
        .check_pit_walls_until(&walls.segments, cancelled)
        .map_err(io::Error::other)
}

fn write_report(id: &str, results: &[PitClearance]) -> io::Result<()> {
    let rows: Vec<_> = results
        .iter()
        .map(|r| {
            json!({
                "slot": r.slot, "segment": r.segment, "tick": r.tick,
                "centerXZ": r.centre, "sampleGapM": r.gap_m,
                "lowerBoundM": r.lower_bound_m, "boundEndTick": r.bound_end_tick,
                "joinTick": r.join_tick
            })
        })
        .collect();
    println!(
        "{}",
        json!({"track":id,"hz":server_bots_sim::dynamics::HZ,"cars":rows})
    );
    if results.iter().any(|r| r.lower_bound_m == 0.) {
        return Err(io::Error::other(
            "Cannot confirm separation from the supplied walls. Check the report.",
        ));
    }
    Ok(())
}
