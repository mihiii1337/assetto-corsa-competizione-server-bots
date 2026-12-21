//! Suggest existing local files. Only the worker can verify a game profile.
use super::{data_dir, game_ready, profile, Preferences, Track};
use std::{
    env,
    fs::File,
    io::Read,
    path::{Component, Path, PathBuf, Prefix},
};

const GAME: &str =
    "steamapps/common/Assetto Corsa Competizione/AC2/Binaries/Win64/AC2-Win64-Shipping.exe";

fn has_line(exe: &Path, track: Track) -> bool {
    exe.ancestors().nth(3).is_some_and(|dir| {
        dir.join("Content/Cache")
            .join(track.id())
            .join("fastlane.ai")
            .is_file()
    })
}

// Read only local drive paths from Steam's library index. Do not follow
// network paths, device names or relative paths from a malformed entry.
fn library(line: &str) -> Option<PathBuf> {
    let value = line.trim().strip_prefix("\"path\"")?.trim();
    let path = value.strip_prefix('"')?.strip_suffix('"')?;
    if path.contains(['"', '\0']) {
        return None;
    }
    let path = PathBuf::from(path.replace("\\\\", "\\"));
    let mut components = path.components();
    match components.next()? {
        Component::Prefix(p) if matches!(p.kind(), Prefix::Disk(_)) => {}
        _ => return None,
    }
    if components.next()? != Component::RootDir || components.any(|c| c == Component::ParentDir) {
        return None;
    }
    Some(path)
}

fn find_game(root: &Path, track: Track) -> Option<String> {
    let check = |library: &Path| {
        let exe = library.join(GAME);
        if exe.is_file() && has_line(&exe, track) {
            return exe.to_str().map(str::to_owned);
        }
        None
    };
    if let Some(exe) = check(root) {
        return Some(exe);
    }
    let mut index = String::new();
    File::open(root.join("steamapps/libraryfolders.vdf"))
        .ok()?
        .take(1024 * 1024)
        .read_to_string(&mut index)
        .ok()?;
    index
        .lines()
        .filter_map(library)
        .take(64)
        .find_map(|dir| check(&dir))
}

fn scene_exists(dir: &Path, track: Track, data: Option<&Path>) -> bool {
    let cache = track.cache();
    dir.join(&cache).is_file()
        || (track == Track::Misano
            && data.is_some_and(|d| d.join("scene-cache").join(cache).is_file()))
}

pub(super) fn has_inputs(dir: &Path, track: Track, root: &Path) -> bool {
    scene_exists(dir, track, Some(root)) && profile_inputs(dir, track)
}

fn profile_inputs(dir: &Path, track: Track) -> bool {
    let save = |folder: &str, kinds: &str| {
        let Ok(files) = std::fs::read_dir(dir.join(folder)) else {
            return false;
        };
        let mut numbers = files.flatten().filter_map(|f| {
            let name = f.file_name();
            let prefix = name.to_str()?.strip_suffix("P.json")?;
            (!prefix.is_empty() && prefix.bytes().all(|b| b.is_ascii_digit()))
                .then(|| prefix.to_owned())
        });
        let Some(id) = numbers.next() else {
            return false;
        };
        numbers.next().is_none()
            && kinds
                .chars()
                .all(|kind| dir.join(folder).join(format!("{id}{kind}.json")).is_file())
    };
    dir.join("drivers.private.json").is_file()
        && dir.join("driver-checkpoint-hashes.private.json").is_file()
        && dir.join("flying/drivers.private.json").is_file()
        && dir
            .join("flying/driver-checkpoint-hashes.private.json")
            .is_file()
        && dir
            .join("race-start/original-grid-physics.private.jsonl.gz")
            .is_file()
        && dir
            .join("race-start/original-formation-slot-rules.private.jsonl.gz")
            .is_file()
        && save("checkpoint", "HPRU")
        && save("flying/checkpoint", "HPRU")
        && save("race-start/grid-reference", "HPR")
        && (track == Track::Misano
            || (dir.join("provenance.private.json").is_file()
                && dir.join("garage.private.json").is_file()
                && dir.join("pit-starts.private.json").is_file()
                && save("session-start/checkpoint", "HPRU")))
}

fn suggest_profiles(p: &mut Preferences, root: &Path) {
    for track in Track::ALL {
        if !p.folder_for(track).is_empty() {
            continue;
        }
        if let Ok(dir) = super::bootstrap::disk_folder(root, track) {
            if let Some(path) = dir.to_str() {
                *p.folder_for_mut(track) = path.to_owned();
            }
        }
    }
}

pub(super) fn detect(p: &mut Preferences) {
    if super::bootstrap::included().is_err() {
        return;
    }
    if p.game.is_empty() {
        if let Some(game) = ["ProgramFiles(x86)", "ProgramFiles"]
            .into_iter()
            .filter_map(env::var_os)
            .map(PathBuf::from)
            .filter(|dir| dir.is_absolute())
            .find_map(|dir| find_game(&dir.join("Steam"), p.track))
        {
            p.game = game;
        }
    }
    if let Ok(root) = data_dir() {
        suggest_profiles(p, &root);
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Status {
    InvalidIndex,
    SelectGame,
    MissingCircuit,
    MissingProfile,
    IncompleteProfile,
    MissingCache,
    Found,
}

impl Status {
    pub(super) fn label(self) -> &'static str {
        match self {
            Self::InvalidIndex => "Invalid reference index",
            Self::SelectGame => "Select game",
            Self::MissingCircuit => "Circuit not installed",
            Self::MissingProfile => "Profile required",
            Self::IncompleteProfile => "Incomplete profile",
            Self::MissingCache => "Cache required",
            Self::Found => "Local files found",
        }
    }

    pub(super) fn problem(self, track: Track) -> Option<String> {
        let name = track.label();
        Some(match self {
            Self::InvalidIndex => super::bootstrap::INVALID_INDEX.into(),
            Self::SelectGame => {
                "Select the folder that contains AC2 or select AC2-Win64-Shipping.exe.".into()
            }
            Self::MissingCircuit => format!("Check that the game installation includes {name}."),
            Self::MissingProfile | Self::IncompleteProfile => format!(
                "Select a complete {name} profile in Advanced or put it in data/profiles/{}/.",
                track.id()
            ),
            Self::MissingCache => format!("Put {} in the {name} profile folder.", track.cache()),
            Self::Found => return None,
        })
    }
}

// Check file names only. The worker verifies the file contents.
pub(super) fn status(p: &Preferences) -> Status {
    match super::bootstrap::embedded(p.track) {
        Ok(embedded) => status_for(p, embedded),
        Err(_) => Status::InvalidIndex,
    }
}

fn status_for(p: &Preferences, embedded: bool) -> Status {
    if !game_ready(p) {
        return Status::SelectGame;
    }
    if !has_line(Path::new(&p.game), p.track) {
        return Status::MissingCircuit;
    }
    if embedded {
        return Status::Found;
    }
    if p.folder().is_empty() {
        return Status::MissingProfile;
    }
    let dir = profile::directory(Path::new(p.folder()), p.track);
    if !profile_inputs(&dir, p.track) {
        return Status::IncompleteProfile;
    }
    if !scene_exists(&dir, p.track, data_dir().ok().as_deref()) {
        return Status::MissingCache;
    }
    Status::Found
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    fn fixture(name: &str) -> PathBuf {
        let dir = env::temp_dir().join(format!("bot-discovery-{name}-{}", std::process::id()));
        fs::create_dir(&dir).unwrap();
        dir
    }

    #[test]
    fn use_only_local_drive_paths_from_the_library_index() {
        assert_eq!(
            library(r#"  "path"   "D:\\Game files\\Steam" "#),
            Some(PathBuf::from(r"D:\Game files\Steam"))
        );
        for line in [
            r#""path" "D:relative""#,
            r#""path" "\\\\server\\library""#,
            r#""path" "D:\\Steam\\..\\other""#,
            r#""label" "D:\\other""#,
        ] {
            assert_eq!(library(line), None);
        }
    }

    #[test]
    fn find_a_second_library_and_require_the_selected_circuit() {
        let dir = fixture("game");
        let library = dir.join("Other games");
        let exe = library.join(GAME);
        fs::create_dir_all(exe.parent().unwrap()).unwrap();
        fs::write(&exe, []).unwrap();
        fs::create_dir(dir.join("steamapps")).unwrap();
        fs::write(
            dir.join("steamapps/libraryfolders.vdf"),
            format!("\"path\"\t{:?}", library),
        )
        .unwrap();
        assert!(find_game(&dir, Track::Misano).is_none());
        let lane = exe.ancestors().nth(3).unwrap().join("Content/Cache/misano");
        fs::create_dir_all(&lane).unwrap();
        fs::write(lane.join("fastlane.ai"), []).unwrap();
        assert_eq!(find_game(&dir, Track::Misano).as_deref(), exe.to_str());
        assert!(find_game(&dir, Track::Nurburgring).is_none());
        let mut prefs = Preferences {
            game: String::new(),
            track: Track::Nurburgring,
            ..Preferences::default()
        };
        assert_eq!(status_for(&prefs, false), Status::SelectGame);
        prefs.game = exe.to_str().unwrap().to_owned();
        assert_eq!(status_for(&prefs, false), Status::MissingCircuit);
        prefs.track = Track::Misano;
        assert_eq!(status_for(&prefs, true), Status::Found);
        assert_eq!(status_for(&prefs, false), Status::MissingProfile);
        prefs.track = Track::Nurburgring;
        let gp = lane.with_file_name("nurburgring");
        fs::create_dir(&gp).unwrap();
        fs::write(gp.join("fastlane.ai"), []).unwrap();
        let profile = dir.join("gp");
        fs::create_dir_all(profile.join("checkpoint")).unwrap();
        fs::write(profile.join("drivers.private.json"), []).unwrap();
        prefs.nurburgring_runtime = profile.to_str().unwrap().to_owned();
        assert_eq!(status_for(&prefs, false), Status::IncompleteProfile);
        fs::write(profile.join("provenance.private.json"), []).unwrap();
        assert_eq!(status_for(&prefs, false), Status::IncompleteProfile);
        write_profile_files(&profile);
        assert_eq!(status_for(&prefs, false), Status::MissingCache);
        fs::write(profile.join(Track::Nurburgring.cache()), []).unwrap();
        assert_eq!(status_for(&prefs, false), Status::Found);
        fs::remove_dir_all(dir).unwrap();
    }

    fn write_profile_files(folder: &Path) {
        for sub in [
            "checkpoint",
            "flying/checkpoint",
            "race-start/grid-reference",
            "session-start/checkpoint",
        ] {
            fs::create_dir_all(folder.join(sub)).unwrap();
            for kind in "HPRU".chars() {
                fs::write(folder.join(sub).join(format!("1{kind}.json")), []).unwrap();
            }
        }
        for file in [
            "drivers.private.json",
            "flying/drivers.private.json",
            "driver-checkpoint-hashes.private.json",
            "flying/driver-checkpoint-hashes.private.json",
            "race-start/original-grid-physics.private.jsonl.gz",
            "race-start/original-formation-slot-rules.private.jsonl.gz",
            "garage.private.json",
            "pit-starts.private.json",
        ] {
            fs::write(folder.join(file), []).unwrap();
        }
    }

    #[test]
    fn local_profile_must_match_the_selected_layout_and_have_all_inputs() {
        let dir = fixture("local");
        let exe = dir.join(GAME);
        fs::create_dir_all(exe.parent().unwrap()).unwrap();
        fs::write(&exe, []).unwrap();
        let track = Track::Nurburgring24h;
        let lane = exe
            .ancestors()
            .nth(3)
            .unwrap()
            .join("Content/Cache")
            .join(track.id());
        fs::create_dir_all(&lane).unwrap();
        fs::write(lane.join("fastlane.ai"), []).unwrap();
        let mut prefs = Preferences {
            game: exe.display().to_string(),
            track,
            nurburgring_runtime: "gp".into(),
            ..Default::default()
        };
        let profile = dir.join("profiles").join(track.id());
        write_profile_files(&profile);
        fs::write(profile.join("provenance.private.json"), []).unwrap();
        fs::write(profile.join(Track::Nurburgring.cache()), []).unwrap();
        suggest_profiles(&mut prefs, &dir);
        assert_eq!(status_for(&prefs, false), Status::MissingProfile);
        assert_eq!(status_for(&prefs, true), Status::Found);
        fs::write(profile.join(track.cache()), []).unwrap();
        suggest_profiles(&mut prefs, &dir);
        assert_eq!(Path::new(prefs.folder()), profile);
        assert_eq!(prefs.nurburgring_runtime, "gp");
        assert_eq!(status_for(&prefs, false), Status::Found);
        fs::remove_file(profile.join("session-start/checkpoint/1R.json")).unwrap();
        assert_eq!(status_for(&prefs, false), Status::IncompleteProfile);
        fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn keep_manual_paths_and_require_the_gp_cache_next_to_its_manifest() {
        let dir = fixture("profiles");
        let mut p = Preferences {
            runtime: "selected".into(),
            ..Preferences::default()
        };
        fs::create_dir(dir.join("scene-cache")).unwrap();
        for track in [Track::Misano, Track::Nurburgring] {
            let folder = dir.join("profiles").join(track.id());
            write_profile_files(&folder);
            fs::write(dir.join("scene-cache").join(track.cache()), []).unwrap();
        }
        let primary = dir.join("profiles/misano");
        let alternate = dir.join("stock-mesh-local/tracks/misano");
        fn copy_fixture(from: &Path, to: &Path) {
            fs::create_dir_all(to).unwrap();
            for entry in fs::read_dir(from).unwrap() {
                let entry = entry.unwrap();
                let dest = to.join(entry.file_name());
                if entry.file_type().unwrap().is_dir() {
                    copy_fixture(&entry.path(), &dest);
                } else {
                    fs::copy(entry.path(), dest).unwrap();
                }
            }
        }
        copy_fixture(&primary, &alternate);
        let baseline = primary.join("checkpoint/1U.json");
        fs::remove_file(&baseline).unwrap();
        let mut moved = crate::load_from(&dir).unwrap();
        suggest_profiles(&mut moved, &dir);
        assert_eq!(Path::new(&moved.runtime), alternate);
        assert_eq!(
            crate::bootstrap::disk_folder(&dir, Track::Misano).unwrap(),
            alternate
        );
        fs::write(baseline, []).unwrap();
        let gp = dir.join("profiles/nurburgring");
        fs::write(gp.join("provenance.private.json"), []).unwrap();
        suggest_profiles(&mut p, &dir);
        assert_eq!(p.runtime, "selected");
        assert!(p.nurburgring_runtime.is_empty());
        p.runtime.clear();
        fs::write(gp.join(Track::Nurburgring.cache()), []).unwrap();
        suggest_profiles(&mut p, &dir);
        assert_eq!(Path::new(&p.runtime), dir.join("profiles/misano"));
        assert_eq!(Path::new(&p.nurburgring_runtime), gp);
        assert_eq!(p.track, Track::Misano);
        let fallback = dir.join("stock-mesh-local/tracks/nurburgring");
        fs::create_dir_all(fallback.parent().unwrap()).unwrap();
        fs::rename(&gp, &fallback).unwrap();
        fs::create_dir_all(&gp).unwrap();
        for file in [
            "provenance.private.json",
            "nurburgring.private.json.gz",
            "drivers.private.json",
        ] {
            fs::write(gp.join(file), []).unwrap();
        }
        let mut prefs = crate::load_from(&dir).unwrap();
        suggest_profiles(&mut prefs, &dir);
        assert_eq!(Path::new(&prefs.nurburgring_runtime), fallback);
        assert_eq!(
            crate::bootstrap::disk_folder(&dir, Track::Nurburgring).unwrap(),
            fallback
        );
        fs::remove_file(fallback.join("flying/checkpoint/1U.json")).unwrap();
        assert!(crate::bootstrap::disk_folder(&dir, Track::Nurburgring).is_err());
        fs::remove_dir_all(dir).unwrap();
    }
}
