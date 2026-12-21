//! Compile two complete local profiles. Keep the output private.
#[allow(dead_code)]
#[path = "../../reference_files.rs"]
mod reference_files;

use std::{
    collections::{BTreeMap, BTreeSet},
    env, fs,
    io::{self, Read, Write},
    path::{Path, PathBuf},
};

fn invalid(message: impl Into<String>) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, message.into())
}

fn checked_metadata(path: &Path) -> io::Result<fs::Metadata> {
    let meta = fs::symlink_metadata(path)?;
    #[cfg(windows)]
    {
        use std::os::windows::fs::MetadataExt;
        const FILE_ATTRIBUTE_REPARSE_POINT: u32 = 0x400;
        if meta.file_attributes() & FILE_ATTRIBUTE_REPARSE_POINT != 0 {
            return Err(invalid("Do not use reparse points."));
        }
    }
    if meta.is_symlink() {
        return Err(invalid("Do not use symbolic links."));
    }
    Ok(meta)
}

fn check_directory(dir: &Path) -> io::Result<()> {
    for part in dir.ancestors().collect::<Vec<_>>().into_iter().rev() {
        if !checked_metadata(part)?.is_dir() {
            return Err(invalid("Expected a directory."));
        }
    }
    Ok(())
}

fn save_names(files: &BTreeSet<String>, kinds: &str) -> io::Result<BTreeSet<String>> {
    let number = files
        .iter()
        .find_map(|name| name.strip_suffix("P.json"))
        .filter(|n| !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()))
        .ok_or_else(|| invalid("Expected a numbered physics checkpoint."))?;
    Ok(kinds
        .chars()
        .map(|kind| format!("{number}{kind}.json"))
        .collect())
}

enum Required<'a> {
    Files(&'a [&'a str]),
    Save(&'a str),
}

// Check every directory before opening any profile file. Only visit named folders.
fn inventory(root: &Path) -> io::Result<Vec<String>> {
    use Required::{Files, Save};
    check_directory(root)?;
    let mut keys = Vec::new();
    let mut folder = |relative: &str, dirs: &[&str], required: Required| -> io::Result<()> {
        let mut missing: BTreeSet<_> = dirs.iter().copied().collect();
        let mut files = BTreeSet::new();
        for entry in fs::read_dir(root.join(relative))? {
            let entry = entry?;
            let name = entry
                .file_name()
                .into_string()
                .map_err(|_| invalid("Invalid file name."))?;
            let meta = checked_metadata(&entry.path())?;
            if meta.is_dir() && missing.remove(name.as_str()) {
                continue;
            }
            if !meta.is_file() || meta.len() == 0 || !files.insert(name) {
                return Err(invalid(format!(
                    "Unexpected or empty entry in profiles/{relative}."
                )));
            }
        }
        let expected = match required {
            Files(names) => names.iter().map(|s| s.to_string()).collect(),
            Save(kinds) => save_names(&files, kinds)?,
        };
        if !missing.is_empty() || files != expected {
            return Err(invalid(format!(
                "Missing or extra entries in profiles/{relative}."
            )));
        }
        keys.extend(files.into_iter().map(|name| format!("{relative}/{name}")));
        Ok(())
    };

    let tracks = ["misano", "nurburgring"];
    folder("", &tracks, Files(&[]))?;
    let drivers = [
        "drivers.private.json",
        "driver-checkpoint-hashes.private.json",
    ];
    for track in tracks {
        let scene = format!("{track}.private.json.gz");
        let mut names = drivers.to_vec();
        names.push(&scene);
        let mut dirs = vec!["checkpoint", "flying", "race-start"];
        if track == "nurburgring" {
            names.extend([
                "garage.private.json",
                "pit-starts.private.json",
                "provenance.private.json",
            ]);
            dirs.push("session-start");
        }
        folder(track, &dirs, Files(&names))?;
        folder(&format!("{track}/checkpoint"), &[], Save("HPRU"))?;
        folder(&format!("{track}/flying"), &["checkpoint"], Files(&drivers))?;
        folder(&format!("{track}/flying/checkpoint"), &[], Save("HPRU"))?;
        folder(
            &format!("{track}/race-start"),
            &["grid-reference"],
            Files(&[
                "original-grid-physics.private.jsonl.gz",
                "original-formation-slot-rules.private.jsonl.gz",
            ]),
        )?;
        folder(
            &format!("{track}/race-start/grid-reference"),
            &[],
            Save("HPR"),
        )?;
    }
    folder("nurburgring/session-start", &["checkpoint"], Files(&[]))?;
    folder("nurburgring/session-start/checkpoint", &[], Save("HPRU"))?;
    Ok(keys)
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
    let mut files = BTreeMap::new();
    let mut remaining = reference_files::MAX;
    for key in inventory(&input)? {
        let limit = remaining.min(reference_files::MAX_FILE);
        let mut bytes = Vec::new();
        fs::File::open(input.join(&key))?
            .take(limit as u64 + 1)
            .read_to_end(&mut bytes)?;
        if bytes.is_empty() || bytes.len() > limit {
            return Err(invalid("Empty or oversized reference data."));
        }
        remaining -= bytes.len();
        files.insert(key, bytes);
    }
    let packages = std::path::absolute(game)?.join("AC2/Content/Paks");
    check_directory(&packages)?;
    let hashes = reference_files::package_hashes(&packages)?;
    // Bind the new fingerprints only to the package set used for both captures.
    #[derive(serde::Deserialize)]
    struct Metadata {
        identity: Recorded,
    }
    #[derive(serde::Deserialize)]
    struct Recorded {
        packages: Vec<(String, u64, i64)>,
    }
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
    for track in ["misano", "nurburgring"] {
        let scene = &files[&format!("{track}/{track}.private.json.gz")];
        let reader = flate2::read::MultiGzDecoder::new(&scene[..]).take(512 * 1024 * 1024);
        let metadata: Metadata = serde_json::from_reader(io::BufReader::new(reader))?;
        if metadata.identity.packages != current {
            return Err(invalid(
                "The game packages do not match the source recordings.",
            ));
        }
        files.insert(format!("{track}/packages.sha256"), hashes.clone());
    }
    let pack = reference_files::encode(&files)?;
    fs::File::create_new(output)?.write_all(&pack)?;
    println!(
        "Compiled {} local files. Keep the package private.",
        files.len()
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fixture(root: &Path) -> io::Result<()> {
        let put = |key: &str| -> io::Result<()> {
            let path = root.join(key);
            fs::create_dir_all(path.parent().unwrap())?;
            fs::write(path, b"{}")
        };
        for track in ["misano", "nurburgring"] {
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
                if track == "nurburgring" {
                    put(&format!("{track}/session-start/checkpoint/104{kind}.json"))?;
                }
            }
        }
        for name in ["garage", "pit-starts", "provenance"] {
            put(&format!("nurburgring/{name}.private.json"))?;
        }
        Ok(())
    }

    #[test]
    fn require_complete_profiles_and_reject_extras() -> io::Result<()> {
        let root = env::temp_dir().join(format!("pack-references-{}", std::process::id()));
        fs::create_dir(&root)?;
        fixture(&root)?;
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
