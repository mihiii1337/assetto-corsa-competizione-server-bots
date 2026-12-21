//! Read the local build inputs in memory. Disk-only builds use portable folders.
use super::{reference_files, storage, Track};
use std::{
    io,
    path::{Path, PathBuf},
};

static PACK: &[u8] = include_bytes!(env!("LOCAL_REFERENCE_FILE"));
type Entries = std::collections::BTreeMap<Track, &'static [u8]>;
static INDEX: std::sync::OnceLock<io::Result<Entries>> = std::sync::OnceLock::new();

pub fn included() -> bool {
    !PACK.is_empty()
}

fn entries() -> io::Result<&'static Entries> {
    INDEX
        .get_or_init(|| reference_files::index(PACK))
        .as_ref()
        .map_err(|_| io::Error::other("Invalid Game Engine reference index."))
}

pub fn embedded(track: Track) -> bool {
    included() && entries().is_ok_and(|data| data.contains_key(&track))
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
    if included() && entries()?.contains_key(&track) {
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
