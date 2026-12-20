//! Compare a private pit layout with separate wall measurements.
use super::{server_track, Named};
use serde::Deserialize;
use serde_json::json;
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
    const LIMIT: u64 = 128 * 1024;
    let mut bytes = Vec::new();
    File::open(file)?.take(LIMIT + 1).read_to_end(&mut bytes)?;
    if bytes.len() as u64 > LIMIT {
        return Err(io::Error::other("Use a wall file of at most 128 KiB."));
    }
    let Named(walls): Named<Walls> = serde_json::from_slice(&bytes)?;
    if id.to_str() != Some(&walls.track) {
        return Err(io::Error::other("Check the circuit ID in the wall file."));
    }
    let course = server_track::load(id, Path::new(folder), None)?;
    let results = course
        .check_pit_walls(&walls.segments)
        .map_err(io::Error::other)?;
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
        json!({"track":walls.track,"hz":server_bots_sim::dynamics::HZ,"cars":rows})
    );
    if results.iter().any(|r| r.lower_bound_m == 0.) {
        return Err(io::Error::other(
            "Cannot confirm separation from the supplied walls. Check the report.",
        ));
    }
    Ok(())
}
