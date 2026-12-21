//! Read the local build inputs in memory. Disk-only builds use portable folders.
use super::{reference_files, storage, Track};
use std::{
    io,
    path::{Path, PathBuf},
};

static PACK: &[u8] = include_bytes!(env!("LOCAL_REFERENCE_FILE"));
type Entries = std::collections::BTreeMap<Track, &'static [u8]>;
static INDEX: std::sync::OnceLock<io::Result<Entries>> = std::sync::OnceLock::new();

pub const INVALID_INDEX: &str =
    "Invalid Game Engine reference index. Replace Server Bots.exe with a valid copy.";

fn read_index(pack: &'static [u8]) -> io::Result<Entries> {
    if pack.is_empty() {
        return Ok(Entries::new());
    }
    reference_files::index(pack)
}

fn entries() -> io::Result<&'static Entries> {
    INDEX
        .get_or_init(|| read_index(PACK))
        .as_ref()
        .map_err(|_| io::Error::new(io::ErrorKind::InvalidData, INVALID_INDEX))
}

pub fn included() -> io::Result<bool> {
    Ok(!entries()?.is_empty())
}

pub fn embedded(track: Track) -> io::Result<bool> {
    Ok(entries()?.contains_key(&track))
}

pub fn pack_for(track: Track) -> io::Result<&'static [u8]> {
    entries()?.get(&track).copied().ok_or_else(|| {
        io::Error::other(format!(
            "No built-in Game Engine profile for {}.",
            track.label()
        ))
    })
}

pub fn check_pack() -> io::Result<()> {
    for (&track, pack) in entries()? {
        reference_files::check_entry(track, pack)?;
    }
    Ok(())
}

pub fn executable(dir: &Path) -> PathBuf {
    let subpath = "Binaries/Win64/AC2-Win64-Shipping.exe";
    if dir
        .file_name()
        .is_some_and(|n| n.eq_ignore_ascii_case("AC2"))
    {
        dir.join(subpath)
    } else {
        dir.join("AC2").join(subpath)
    }
}

pub fn resolve(root: &Path, track: Track) -> io::Result<PathBuf> {
    if embedded(track)? {
        reference_files::mount(pack_for(track)?)?;
        return Ok(reference_files::folder(track.id()));
    }
    disk_folder(root, track)
}

pub(super) fn disk_folder(root: &Path, track: Track) -> io::Result<PathBuf> {
    for relative in ["profiles", "stock-mesh-local/tracks"] {
        let dir = storage::child(&root.join(relative), track.id())?;
        if storage::child(&dir, "drivers.private.json")?.is_file()
            && super::discovery::has_inputs(&dir, track, root)
        {
            return Ok(dir);
        }
    }
    Err(io::Error::other(format!("This build has no {} reference data. Use a build with the local data pack, select your reference folder in Advanced or use Native Engine.",track.label())))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_an_absent_pack_allows_an_empty_index() {
        assert!(read_index(&[]).unwrap().is_empty());
        for invalid in [b"broken".as_slice(), reference_files::INDEX] {
            assert_eq!(
                read_index(invalid).unwrap_err().kind(),
                io::ErrorKind::InvalidData
            );
        }
    }

    // Run with SERVER_BOTS_LOCAL_PACK set to a nonempty malformed file to
    // check that neither the UI nor the worker can fall back to a disk path.
    #[test]
    fn session_sources_agree_with_the_compiled_index() {
        if let Ok(expected) = read_index(PACK) {
            for track in Track::ALL {
                assert_eq!(embedded(track).unwrap(), expected.contains_key(&track));
            }
            return;
        }
        use crate::{discovery, Preferences, Settings, Worker};
        let mut prefs = Preferences::default();
        *prefs.folder_mut() = "manual".into();
        assert_eq!(discovery::status(&prefs), discovery::Status::InvalidIndex);
        assert_eq!(
            resolve(Path::new("data"), prefs.track)
                .unwrap_err()
                .to_string(),
            INVALID_INDEX
        );
        for (check, folder) in [(true, ""), (false, ""), (false, "manual")] {
            let mut settings = Settings::setup("fixture".into(), prefs.track, folder.into());
            settings.check_profile_only = check;
            let error = Worker::launch(settings).err().expect("invalid index");
            assert_eq!(error.to_string(), INVALID_INDEX);
        }
    }

    #[test]
    fn game_ids_match_the_server_catalog() {
        let ids = misano_bridge::independent::circuit_files();
        assert_eq!(ids.len(), Track::ALL.len());
        for &(id, _) in ids {
            let t = Track::from_id(id).unwrap();
            assert_eq!(t.id(), id);
            assert_eq!(t.label(), crate::circuits::label(id));
            assert_eq!(serde_json::to_value(t).unwrap(), id);
            assert_eq!(
                serde_json::from_value::<Track>(serde_json::json!(id)).unwrap(),
                t
            );
        }
    }

    #[test]
    fn accept_the_installation_root_and_the_ac2_folder() {
        let root = Path::new("Games/Assetto Corsa Competizione");
        assert_eq!(executable(root), executable(&root.join("AC2")));
        assert_eq!(
            executable(root),
            root.join("AC2/Binaries/Win64/AC2-Win64-Shipping.exe")
        );
    }
}
