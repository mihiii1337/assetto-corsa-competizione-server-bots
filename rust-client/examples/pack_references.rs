//! Compile one or more complete local profiles. Keep the output private.
#[path = "../../checkpoint_json.rs"]
mod checkpoint_json;
#[allow(dead_code)]
#[path = "../../reference_files.rs"]
mod reference_files;
use reference_files::circuit::Circuit;

use std::{
    collections::BTreeMap,
    env, fs,
    io::{self, Read, Write},
    path::{Path, PathBuf},
};

#[path = "shared/qualifying_pair.rs"]
mod qualifying_pair;
#[path = "shared/inventory.rs"]
mod shared;
use shared::{check_directory, checked_metadata, invalid};

fn inventory(root: &Path) -> io::Result<Vec<String>> {
    shared::inventory(root, None)
}

#[derive(serde::Deserialize)]
struct Recorded {
    track: Circuit,
    packages: Vec<(String, u64, i64)>,
}

fn check_scene(track: &str, scene: &[u8]) -> io::Result<Recorded> {
    #[derive(serde::Deserialize)]
    struct Metadata {
        identity: Recorded,
        #[serde(rename = "trafficSpacing")]
        spacing: Option<misano_bridge::TrafficPlan>,
    }
    let reader = flate2::read::MultiGzDecoder::new(scene).take(512 * 1024 * 1024);
    let metadata: Metadata = serde_json::from_reader(io::BufReader::new(reader))
        .map_err(|e| invalid(format!("Cannot read the {track} scene. {e}")))?;
    if let Some(plan) = metadata.spacing {
        plan.validate().map_err(|_| {
            invalid(format!(
                "Invalid trafficSpacing for {track}. Check the version, lengthM and section limits."
            ))
        })?;
    }
    Ok(metadata.identity)
}

fn main() -> io::Result<()> {
    let args: Vec<PathBuf> = env::args_os().skip(1).map(PathBuf::from).collect();
    let [input, output, game] = args.as_slice() else {
        return Err(io::Error::other(
            "Usage: pack_references INPUT_DIR OUTPUT_BIN GAME_FOLDER",
        ));
    };
    let input = std::path::absolute(input)?;
    let output = std::path::absolute(output)?;
    let parent = output
        .parent()
        .ok_or_else(|| invalid("Specify an output file."))?;
    check_directory(parent)?;
    if output
        .file_name()
        .is_none_or(|s| s.to_string_lossy().contains(':'))
    {
        return Err(invalid("Invalid output file name."));
    }
    let mut sources = BTreeMap::<Circuit, Vec<String>>::new();
    for key in inventory(&input)? {
        let id = key
            .split_once('/')
            .and_then(|(id, _)| Circuit::from_id(id))
            .ok_or_else(|| invalid("Unknown track."))?;
        sources.entry(id).or_default().push(key);
    }
    let packages = std::path::absolute(game)?.join("AC2/Content/Paks");
    check_directory(&packages)?;
    let hashes = reference_files::package_hashes(&packages)?;
    // Bind the new fingerprints only to the package set used for each capture.
    let mut current = Vec::new();
    for entry in fs::read_dir(&packages)? {
        let path = entry?.path();
        if !path
            .extension()
            .is_some_and(|s| s.eq_ignore_ascii_case("pak"))
        {
            continue;
        }
        let meta = checked_metadata(&path)?;
        let stamp = meta
            .modified()?
            .duration_since(std::time::UNIX_EPOCH)
            .map_err(io::Error::other)?
            .as_nanos();
        current.push((
            path.file_name().unwrap().to_string_lossy().into_owned(),
            meta.len(),
            i64::try_from(stamp).map_err(io::Error::other)?,
        ));
    }
    current.sort_by_cached_key(|p| p.0.to_lowercase());
    let mut bundle = reference_files::INDEX.to_vec();
    for (circuit, keys) in sources {
        let track = circuit.id();
        let mut files = shared::read_files(&input, keys)?;
        qualifying_pair::check(&files, &format!("{track}/"))?;
        let scene = &files[&format!("{track}/{track}.private.json.gz")];
        let identity = check_scene(track, scene)?;
        if identity.track != circuit {
            return Err(invalid(format!("Wrong circuit in the {track} scene.")));
        }
        if identity.packages != current {
            return Err(invalid(
                "The game packages do not match the source recordings.",
            ));
        }
        files.insert(format!("{track}/packages.sha256"), hashes.clone());
        let pack = reference_files::encode(&files)?;
        reference_files::append(&mut bundle, circuit, &pack)?;
        println!("Compiled {} files for {}.", files.len(), circuit.label());
    }
    fs::File::create_new(output)?.write_all(&bundle)?;
    println!("Keep the package private.");
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn use_the_driver_checks_before_the_compiler_writes_the_bundle() -> io::Result<()> {
        use serde_json::json;
        let mut scene = json!({"identity":{"track":"mount_panorama","packages":[]}});
        let check = |value: &serde_json::Value| {
            let mut encoder =
                flate2::write::GzEncoder::new(Vec::new(), flate2::Compression::fast());
            encoder.write_all(value.to_string().as_bytes())?;
            check_scene("mount_panorama", &encoder.finish()?)
        };
        check(&scene)?;
        scene["trafficSpacing"] = json!({"version":1,"lengthM":6164,
            "windows":[{"start":0.589,"end":0.598,"mode":"closing"}]});
        let error = check(&scene)
            .err()
            .expect("Reject a section shorter than 1%.");
        assert_eq!(error.kind(), io::ErrorKind::InvalidData);
        assert!(error
            .to_string()
            .contains("trafficSpacing for mount_panorama"));
        scene["trafficSpacing"]["windows"][0]["start"] = json!(0.588);
        check(&scene)?;
        scene["trafficSpacing"]["windows"][0]["mode"] = json!("invalid");
        assert!(check(&scene).is_err());
        Ok(())
    }

    fn fixture(root: &Path, tracks: &[&str]) -> io::Result<()> {
        let put = |key: &str| -> io::Result<()> {
            let path = root.join(key);
            fs::create_dir_all(path.parent().unwrap())?;
            fs::write(path, b"{}")
        };
        for &track in tracks {
            put(&format!("{track}/{track}.private.json.gz"))?;
            for name in [
                "drivers.private.json",
                "driver-checkpoint-hashes.private.json",
                "flying/drivers.private.json",
                "flying/driver-checkpoint-hashes.private.json",
                "race-start/original-grid-physics.private.jsonl.gz",
                "race-start/original-formation-slot-rules.private.jsonl.gz",
            ] {
                put(&format!("{track}/{name}"))?;
            }
            for kind in "HPRU".chars() {
                put(&format!("{track}/checkpoint/101{kind}.json"))?;
                put(&format!("{track}/flying/checkpoint/102{kind}.json"))?;
                if kind != 'U' {
                    put(&format!("{track}/race-start/grid-reference/103{kind}.json"))?;
                }
                if track != "misano" {
                    put(&format!("{track}/session-start/checkpoint/104{kind}.json"))?;
                }
            }
            if track != "misano" {
                for name in ["garage", "pit-starts", "provenance"] {
                    put(&format!("{track}/{name}.private.json"))?;
                }
            }
        }
        Ok(())
    }

    #[test]
    fn accept_a_single_new_circuit_and_all_25_circuits() -> io::Result<()> {
        let root = env::temp_dir().join(format!("pack-all-circuits-{}", std::process::id()));
        fs::create_dir(&root)?;
        assert!(inventory(&root).is_err());
        fixture(&root, &["spa"])?;
        assert_eq!(inventory(&root)?.len(), 25);
        fixture(&root, &Circuit::ALL.map(Circuit::id))?;
        assert_eq!(inventory(&root)?.len(), 18 + 24 * 25);
        fs::remove_file(root.join("nurburgring_24h/session-start/checkpoint/104R.json"))?;
        assert!(inventory(&root).is_err());
        fs::remove_dir_all(root)
    }

    #[test]
    fn require_complete_profiles_and_reject_extras() -> io::Result<()> {
        let root = env::temp_dir().join(format!("pack-references-{}", std::process::id()));
        fs::create_dir(&root)?;
        fixture(&root, &["misano", "nurburgring"])?;
        let keys = inventory(&root)?;
        assert_eq!(keys.len(), 43);
        assert!(keys.iter().any(|s| s == "misano/checkpoint/101P.json"));
        for extra in [
            "settings.json",
            "misano/flying/other.json",
            "nurburgring/race-start/grid-reference/103U.json",
        ] {
            let path = root.join(extra);
            fs::write(&path, b"{}")?;
            assert!(inventory(&root).is_err());
            fs::remove_file(path)?;
        }
        fs::create_dir(root.join("other"))?;
        assert!(inventory(&root).is_err());
        fs::remove_dir(root.join("other"))?;
        let path = root.join("misano/checkpoint/101P.json");
        for wrong in ["P.json", "xP.json", "101p.json", "102P.json", "0101P.json"] {
            let renamed = path.with_file_name(wrong);
            fs::remove_file(&path)?;
            fs::write(&renamed, b"{}")?;
            assert!(inventory(&root).is_err());
            fs::remove_file(renamed)?;
            fs::write(&path, b"{}")?;
        }
        assert!(inventory(&root).is_ok());
        fs::write(&path, [])?;
        assert!(inventory(&root).is_err());
        fs::remove_file(path)?;
        assert!(inventory(&root).is_err());
        fs::remove_dir_all(root)
    }
}
