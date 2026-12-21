use crate::reference_files::{self, circuit::Circuit};
use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    io::{self, Read},
    path::Path,
};

pub(super) fn invalid(message: impl Into<String>) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, message.into())
}

pub(super) fn checked_metadata(path: &Path) -> io::Result<fs::Metadata> {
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

pub(super) fn check_directory(dir: &Path) -> io::Result<()> {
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
pub(super) fn inventory(root: &Path, new_manifest: Option<Circuit>) -> io::Result<Vec<String>> {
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

    let tracks = if let Some(track) = new_manifest {
        check_directory(&root.join(track.id()))?;
        vec![track.id()]
    } else {
        let tracks: Vec<_> = Circuit::ALL
            .into_iter()
            .map(Circuit::id)
            .filter(|id| root.join(id).is_dir())
            .collect();
        if tracks.is_empty() {
            return Err(invalid("Supply at least one complete circuit folder."));
        }
        folder("", &tracks, Files(&[]))?;
        tracks
    };
    let drivers = [
        "drivers.private.json",
        "driver-checkpoint-hashes.private.json",
    ];
    for track in tracks {
        let scene = format!("{track}.private.json.gz");
        let mut names = drivers.to_vec();
        names.push(&scene);
        let mut dirs = vec!["checkpoint", "flying", "race-start"];
        if track != "misano" {
            names.extend(["garage.private.json", "pit-starts.private.json"]);
            if new_manifest.is_none() {
                names.push("provenance.private.json");
            }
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
        if track != "misano" {
            folder(
                &format!("{track}/session-start"),
                &["checkpoint"],
                Files(&[]),
            )?;
            folder(
                &format!("{track}/session-start/checkpoint"),
                &[],
                Save("HPRU"),
            )?;
        }
    }
    Ok(keys)
}

pub(super) fn read_files(input: &Path, keys: Vec<String>) -> io::Result<BTreeMap<String, Vec<u8>>> {
    let mut files = BTreeMap::new();
    let mut remaining = reference_files::MAX;
    for key in keys {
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

    Ok(files)
}
