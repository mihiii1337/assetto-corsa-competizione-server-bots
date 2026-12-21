//! Verify the prepared Nürburgring GP folder before using its pit references.
use super::{bad, check_header, file_hash, json, physics_file, rows, sibling, Track};
use crate::reference_files;
use serde::Deserialize;
use std::{
    collections::BTreeMap,
    io,
    path::{Path, PathBuf},
};

const TRACK: Track = Track::Nurburgring;

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Manifest {
    version: u8,
    track: Track,
    input_sha256: BTreeMap<String, String>,
    profile_sha256: BTreeMap<String, String>,
}

// Derive every file name from the selected folder. Do not open paths from the manifest.
impl Manifest {
    fn check(&mut self, dir: &Path, path: &Path, copied: bool) -> io::Result<()> {
        let name = path
            .strip_prefix(dir)
            .ok()
            .and_then(Path::to_str)
            .ok_or_else(|| bad("Invalid profile file name."))?
            .replace('\\', "/");
        let digest = file_hash(path)?;
        if self.profile_sha256.remove(&name).as_ref() != Some(&digest)
            || (copied && self.input_sha256.get(&name) != Some(&digest))
        {
            return Err(bad(format!(
                "The Nürburgring GP file {name} does not match the profile."
            )));
        }
        Ok(())
    }
}

pub(super) fn verify(dir: &Path, base: &Path, flying: &Path, grid: &Path) -> io::Result<PathBuf> {
    let mut manifest: Manifest =
        serde_json::from_reader(reference_files::open(dir.join("provenance.private.json"))?)?;
    if manifest.version != 1 || manifest.track != TRACK {
        return Err(bad("Invalid Nürburgring GP profile manifest."));
    }
    let early = physics_file(&dir.join("session-start/checkpoint"))?;
    if physics_file(&dir.join("race-start/grid-reference"))? != grid {
        return Err(bad("The race grid does not match its header."));
    }
    check_header(&early, TRACK, "Qualifying")?;
    for path in [base, flying, &early, grid] {
        for kind in ['H', 'P', 'R'] {
            manifest.check(dir, &sibling(path, kind), true)?;
        }
        if path != grid {
            manifest.check(dir, &sibling(path, 'U'), true)?;
        }
    }
    for name in [
        "drivers.private.json",
        "driver-checkpoint-hashes.private.json",
        "flying/drivers.private.json",
        "flying/driver-checkpoint-hashes.private.json",
        "garage.private.json",
        "race-start/original-grid-physics.private.jsonl.gz",
        "race-start/original-formation-slot-rules.private.jsonl.gz",
    ] {
        manifest.check(dir, &dir.join(name), true)?;
    }
    let pits = dir.join("pit-starts.private.json");
    manifest.check(dir, &pits, false)?;
    manifest.check(dir, &dir.join(TRACK.cache()), false)?;
    let pits = json(&pits)?;
    if !manifest.profile_sha256.is_empty()
        || pits["version"] != 1
        || pits["track"] != TRACK.id()
        || rows(&pits, "drivers")?.len() != 24
        || rows(&pits, "pitSlots")?.len() != 25
        || rows(&json(&dir.join("garage.private.json"))?, "cars")?.len() != 25
    {
        return Err(bad("Invalid Nürburgring GP profile or pit references."));
    }
    Ok(early)
}
