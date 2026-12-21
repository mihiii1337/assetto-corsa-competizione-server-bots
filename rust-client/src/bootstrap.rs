//! Read the local build inputs in memory. Disk-only builds use portable folders.
use super::{reference_files, storage, Track};
use std::{
    io,
    path::{Path, PathBuf},
};

pub static PACK: &[u8] = include_bytes!(env!("LOCAL_REFERENCE_FILE"));
pub fn included() -> bool {
    !PACK.is_empty()
}

pub fn check_pack() -> io::Result<()> {
    reference_files::mount(PACK)?;
    for track in [Track::Misano, Track::Nurburgring] {
        let dir = reference_files::folder(track.id());
        if !reference_files::is_file(dir.join(track.cache()))
            || !reference_files::is_file(dir.join("drivers.private.json"))
        {
            return Err(io::Error::other("Incomplete local Game Engine pack."));
        }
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
    if included() {
        check_pack()?;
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
    fn accept_the_installation_root_and_the_ac2_folder() {
        let root = Path::new("Games/Assetto Corsa Competizione");
        assert_eq!(executable(root), executable(&root.join("AC2")));
        assert_eq!(
            executable(root),
            root.join("AC2/Binaries/Win64/AC2-Win64-Shipping.exe")
        );
    }
}
