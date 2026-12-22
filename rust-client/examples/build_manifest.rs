//! Build a manifest for an unchanged set of local measurements.
//! Supply one folder named after the circuit ID. Keep all files private.
#[path = "../../checkpoint_json.rs"]
mod checkpoint_json;
#[path = "shared/qualifying_pair.rs"]
mod qualifying_pair;
#[allow(dead_code)]
#[path = "../../reference_files.rs"]
mod reference_files;
#[path = "shared/inventory.rs"]
mod shared;

use checkpoint_json::game_json;
use flate2::read::MultiGzDecoder;
use reference_files::circuit::Circuit;
use serde::Deserialize;
use serde_json::{json, Value};
use sha2::{Digest, Sha256};
use shared::invalid;
use std::{
    collections::BTreeMap,
    env, fs,
    io::{self, BufReader, Read, Write},
    path::Path,
};

const MANIFEST: &str = "provenance.private.json";
type Files = BTreeMap<String, Vec<u8>>;
type Hashes = BTreeMap<String, String>;

#[derive(Deserialize)]
struct Scene {
    identity: Identity,
    #[serde(rename = "scene")]
    _scene: serde::de::IgnoredAny,
}
#[derive(Deserialize)]
struct Identity {
    track: Circuit,
    checkpoints: Vec<String>,
}

#[derive(Deserialize)]
struct Reference {
    track: Circuit,
}

// Read every record, including the last one in a multi-member gzip stream.
fn check_compressed(files: &Files, track: Circuit, checkpoints: &[&str]) -> io::Result<()> {
    for (name, data) in files.iter().filter(|(name, _)| name.ends_with(".gz")) {
        let mut input =
            BufReader::new(MultiGzDecoder::new(data.as_slice()).take(512 * 1024 * 1024));
        if name == &track.cache() {
            let scene: Scene = serde_json::from_reader(&mut input)?;
            if scene.identity.track != track || scene.identity.checkpoints != checkpoints {
                return Err(invalid(
                    "The scene does not match the circuit and checkpoints.",
                ));
            }
        } else {
            let mut rows = serde_json::Deserializer::from_reader(&mut input)
                .into_iter::<Reference>()
                .peekable();
            if rows.peek().is_none() {
                return Err(invalid(format!("Empty race reference in {name}.")));
            }
            for row in rows {
                if row?.track != track {
                    return Err(invalid(format!("Wrong circuit in {name}.")));
                }
            }
        }
        if input.get_ref().limit() == 0 {
            return Err(invalid(format!("Too much uncompressed data in {name}.")));
        }
    }
    Ok(())
}

fn check_sources(files: &Files, hashes: &Hashes, track: Circuit) -> io::Result<()> {
    let pits = game_json(&files["pit-starts.private.json"])?;
    let garage = game_json(&files["garage.private.json"])?;
    if pits["version"] != 1
        || pits["track"] != track.id()
        || pits["drivers"].as_array().map(Vec::len) != Some(24)
        || pits["pitSlots"].as_array().map(Vec::len) != Some(25)
        || garage["cars"].as_array().map(Vec::len) != Some(25)
    {
        return Err(invalid(
            "Check the circuit, pit starts and garage positions.",
        ));
    }

    // Derive checkpoint paths from the inventory. Never open a path from JSON.
    let mut checkpoints = Vec::new();
    for folder in [
        "checkpoint",
        "flying/checkpoint",
        "session-start/checkpoint",
        "race-start/grid-reference",
    ] {
        let header = files
            .keys()
            .find(|key| key.starts_with(&format!("{folder}/")) && key.ends_with("H.json"))
            .ok_or_else(|| invalid("Missing checkpoint header."))?;
        let head = game_json(&files[header])?;
        let grid = folder == "race-start/grid-reference";
        let session = if grid { "Race" } else { "Qualifying" };
        if head["trackName"] != track.id() || head["sessionType"] != session {
            return Err(invalid(format!("Wrong circuit or session in {header}.")));
        }
        if grid {
            continue;
        }
        let stem = header.trim_end_matches("H.json");
        let physics = format!("{stem}P.json");
        let race = format!("{stem}R.json");
        if folder != "flying/checkpoint" {
            let source = if folder == "checkpoint" {
                &pits["baseline"]
            } else {
                &pits["early"]
            };
            if source["physics"] != physics
                || source["race"] != race
                || source["physicsSha256"] != hashes[&physics]
                || source["raceSha256"] != hashes[&race]
            {
                return Err(invalid(format!("The pit starts do not match {folder}.")));
            }
        }
        if folder == "session-start/checkpoint" {
            continue;
        }
        let prefix = if folder == "checkpoint" {
            ""
        } else {
            "flying/"
        };
        let drivers = format!("{prefix}drivers.private.json");
        let samples: Value = serde_json::from_slice(&files[&drivers])?;
        let bound: Hashes = serde_json::from_slice(
            &files[&format!("{prefix}driver-checkpoint-hashes.private.json")],
        )?;
        let physics_name = physics.rsplit('/').next().unwrap();
        let race_name = race.rsplit('/').next().unwrap();
        if samples["track"] != track.id()
            || samples["session"] != session
            || samples["checkpoint"] != race_name
            || samples["cars"].as_object().map(|cars| cars.len()) != Some(24)
            || bound.len() != 3
            || bound.get(physics_name) != Some(&hashes[&physics])
            || bound.get(race_name) != Some(&hashes[&race])
            || bound.get("drivers.private.json") != Some(&hashes[&drivers])
        {
            return Err(invalid(format!("The driver data does not match {folder}.")));
        }
        checkpoints.extend([hashes[&physics].as_str(), hashes[&race].as_str()]);
    }
    qualifying_pair::check(files, "")?;
    check_compressed(files, track, &checkpoints)
}

fn build(dir: &Path) -> io::Result<()> {
    let dir = std::path::absolute(dir)?;
    let track = dir
        .file_name()
        .and_then(|name| name.to_str())
        .and_then(Circuit::from_id)
        .ok_or_else(|| invalid("Use the circuit ID as the folder name."))?;
    if track == Circuit::Misano {
        return Err(invalid("Misano does not use a manifest."));
    }
    let root = dir
        .parent()
        .ok_or_else(|| invalid("Specify a circuit folder."))?;
    let output = dir.join(MANIFEST);
    if output.try_exists()? {
        return Err(io::Error::new(
            io::ErrorKind::AlreadyExists,
            "The profile already has a manifest.",
        ));
    }
    let keys = shared::inventory(root, Some(track))?;
    let files: Files = shared::read_files(root, keys)?
        .into_iter()
        .map(|(key, data)| (key.split_once('/').unwrap().1.to_owned(), data))
        .collect();
    let hashes: Hashes = files
        .iter()
        .map(|(name, data)| (name.clone(), format!("{:x}", Sha256::digest(data))))
        .collect();
    check_sources(&files, &hashes, track)?;

    // The utility copies and transforms no measurements. Both sets are identical.
    let manifest = serde_json::to_vec_pretty(&json!({
        "version": 1, "track": track,
        "inputSha256": hashes, "profileSha256": hashes
    }))?;
    fs::File::create_new(output)?.write_all(&manifest)?;
    println!(
        "Created {MANIFEST} for {}. Keep the folder private.",
        track.label()
    );
    Ok(())
}

fn main() -> io::Result<()> {
    let args: Vec<_> = env::args_os().skip(1).collect();
    let [dir] = args.as_slice() else {
        return Err(invalid("Usage: build_manifest CIRCUIT_FOLDER"));
    };
    build(Path::new(dir))
}

#[cfg(test)]
mod tests {
    use super::*;
    use flate2::{write::GzEncoder, Compression};

    fn compressed(data: &[u8]) -> io::Result<Vec<u8>> {
        let mut out = GzEncoder::new(Vec::new(), Compression::fast());
        out.write_all(data)?;
        out.finish()
    }

    #[test]
    fn require_matching_scene_and_every_race_record() -> io::Result<()> {
        let track = Circuit::Spa;
        let mut files = Files::from([(
            track.cache(),
            compressed(br#"{"identity":{"track":"spa","checkpoints":["a","b"]},"scene":{}}"#)?,
        )]);
        let name = "race-start/original-grid-physics.private.jsonl.gz";
        let row = compressed(b"{\"track\":\"spa\"}\n")?;
        files.insert(name.into(), row.clone());
        check_compressed(&files, track, &["a", "b"])?;
        assert!(check_compressed(&files, track, &["b", "a"]).is_err());
        let mut wrong = row;
        wrong.extend(compressed(br#"{"track":"zolder"}"#)?);
        files.insert(name.into(), wrong);
        assert!(check_compressed(&files, track, &["a", "b"]).is_err());
        Ok(())
    }

    #[test]
    fn incomplete_profiles_and_existing_manifests_are_unchanged() -> io::Result<()> {
        let root = env::temp_dir().join(format!("manifest-{}", std::process::id()));
        fs::create_dir(&root)?;
        for id in ["unknown", "misano", "nurburgring_24h"] {
            let dir = root.join(id);
            fs::create_dir(&dir)?;
            assert!(build(&dir).is_err());
            let output = dir.join(MANIFEST);
            assert!(!output.exists());
            fs::write(&output, b"existing")?;
            assert!(build(&dir).is_err());
            assert_eq!(fs::read(output)?, b"existing");
        }
        fs::remove_dir_all(root)
    }
}
