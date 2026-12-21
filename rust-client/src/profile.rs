use crate::reference_files;
use flate2::read::MultiGzDecoder;
use serde::de::{IgnoredAny, MapAccess, SeqAccess, Visitor};
use serde::{Deserialize, Deserializer, Serialize};
use serde_json::Value;
use sha2::{Digest, Sha256};
use std::{
    collections::{BTreeMap, BTreeSet},
    fmt,
    fs::{self, File},
    io::{self, BufReader},
    path::{Path, PathBuf},
    time::UNIX_EPOCH,
};

// Keep this check in sync with the build the bridge can load.
const SUPPORTED_GAME_HASH: &str =
    "2b2679c269ad710f61ac5c0fe84439799f770c79535378bc98983268c1f937e0";

pub use reference_files::circuit::Circuit as Track;

fn bad(msg: impl Into<String>) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, msg.into())
}
fn path_error(path: &Path, e: io::Error) -> io::Error {
    io::Error::new(e.kind(), format!("{}: {e}", path.display()))
}
fn data(path: &Path) -> io::Result<Vec<u8>> {
    reference_files::read(path).map_err(|e| path_error(path, e))
}
fn hash(bytes: &[u8]) -> String {
    format!("{:x}", Sha256::digest(bytes))
}
fn file_hash(path: &Path) -> io::Result<String> {
    reader_hash(reference_files::open(path)?)
}
fn reader_hash(mut reader: impl io::Read) -> io::Result<String> {
    let mut digest = Sha256::new();
    io::copy(&mut reader, &mut digest)?;
    Ok(format!("{:x}", digest.finalize()))
}
#[path = "../../checkpoint_json.rs"]
mod checkpoint_json;
use checkpoint_json::game_json;
fn json(path: &Path) -> io::Result<Value> {
    game_json(&data(path)?).map_err(|e| bad(format!("{}: {e}", path.display())))
}
fn rows<'a>(v: &'a Value, k: &str) -> io::Result<&'a Vec<Value>> {
    v[k].as_array()
        .ok_or_else(|| bad(format!("Missing {k} in the checkpoint")))
}
fn num(v: &Value, k: &str) -> io::Result<u64> {
    v[k].as_u64()
        .ok_or_else(|| bad(format!("Invalid {k} in the profile")))
}
fn time(v: &Value, k: &str) -> io::Result<f64> {
    v[k].as_f64()
        .filter(|f| f.is_finite())
        .ok_or_else(|| bad(format!("Invalid {k} in session clock")))
}
fn physics_file(dir: &Path) -> io::Result<PathBuf> {
    let mut hits = vec![];
    for path in reference_files::list(dir)? {
        if reference_files::is_file(&path)
            && path
                .file_name()
                .and_then(|s| s.to_str())
                .is_some_and(|s| s.ends_with("P.json"))
        {
            hits.push(path)
        }
    }
    if hits.len() != 1 {
        return Err(bad(format!(
            "Expected one physics checkpoint in {}",
            dir.display()
        )));
    }
    let path = hits.remove(0);
    let number = path
        .file_name()
        .and_then(|s| s.to_str())
        .and_then(|name| name.strip_suffix("P.json"));
    if !number.is_some_and(|n| !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit())) {
        return Err(bad("Use a numbered physics checkpoint."));
    }
    Ok(path)
}
fn sibling(path: &Path, kind: char) -> PathBuf {
    let name = path
        .file_name()
        .unwrap()
        .to_str()
        .unwrap()
        .strip_suffix("P.json")
        .unwrap();
    path.with_file_name(format!("{name}{kind}.json"))
}

#[derive(Serialize)]
pub struct Profile {
    pub track: Track,
    pub directory: PathBuf,
    pub baseline: PathBuf,
    pub rolling: PathBuf,
    pub early: PathBuf,
    pub car_id: u64,
    pub model_slot: u64,
    pub departures: Vec<(u64, u64, f64)>,
}
struct Checkpoint {
    path: PathBuf,
    hashes: [String; 2],
    entrants: BTreeMap<u64, (u64, u64)>,
    candidates: BTreeMap<u64, u64>,
    departures: BTreeMap<(u64, u64), f64>,
}
fn check_header(path: &Path, track: Track, session: &str) -> io::Result<()> {
    let head = json(&sibling(path, 'H'))?;
    if head["trackName"] != track.id() || head["sessionType"] != session {
        return Err(bad(format!("Expected a {} {session} save.", track.label())));
    }
    Ok(())
}

// The grid reader selects the only H file, then takes its matching P and R files.
fn grid_reference(dir: &Path, track: Track) -> io::Result<PathBuf> {
    let mut grid = None;
    for path in reference_files::list(dir.join("race-start/grid-reference"))? {
        if let Some(prefix) = path
            .file_name()
            .and_then(|n| n.to_str())
            .and_then(|n| n.strip_suffix("H.json"))
        {
            if grid
                .replace(path.with_file_name(format!("{prefix}P.json")))
                .is_some()
            {
                return Err(bad("Use one race grid header."));
            }
        }
    }
    let grid = grid.ok_or_else(|| bad("Missing race grid header."))?;
    check_header(&grid, track, "Race")?;
    if !reference_files::is_file(&grid) || !reference_files::is_file(sibling(&grid, 'R')) {
        return Err(bad("Missing race grid checkpoint files."));
    }
    Ok(grid)
}

fn checkpoint(dir: &Path, track: Track) -> io::Result<Checkpoint> {
    let path = physics_file(&dir.join("checkpoint"))?;
    let race_path = sibling(&path, 'R');
    check_header(&path, track, "Qualifying")?;
    let physical = data(&path)?;
    let race_bytes = data(&race_path)?;
    let sample = data(&dir.join("drivers.private.json"))?;
    let hp = hash(&physical);
    let hr = hash(&race_bytes);
    let hd = hash(&sample);
    let bound: BTreeMap<String, String> =
        serde_json::from_slice(&data(&dir.join("driver-checkpoint-hashes.private.json"))?)?;
    let race_name = race_path.file_name().unwrap().to_str().unwrap();
    let expected = BTreeMap::from([
        (
            path.file_name().unwrap().to_str().unwrap().to_owned(),
            hp.clone(),
        ),
        (race_name.to_owned(), hr.clone()),
        ("drivers.private.json".into(), hd),
    ]);
    if bound != expected {
        return Err(bad(
            "Saved drivers and checkpoints have different fingerprints",
        ));
    }
    let race = game_json(&race_bytes)?;
    let phy = game_json(&physical)?;
    let driver_doc: Value = serde_json::from_slice(&sample)?;
    if driver_doc["session"] != "Qualifying"
        || driver_doc["track"] != track.id()
        || driver_doc["checkpoint"] != race_name
    {
        return Err(bad(
            "Driver samples do not match the selected circuit and save",
        ));
    }
    let states = rows(&race, "carStates")?;
    if rows(&phy, "cars")?.len() != states.len() {
        return Err(bad("Unequal physical and timing car counts"));
    }
    let drivers = driver_doc["cars"]
        .as_object()
        .ok_or_else(|| bad("Missing driver samples"))?;
    let mut entries = BTreeMap::new();
    for car in rows(&race["officialTiming"], "entryList")? {
        if entries
            .insert(
                num(car, "carId")?,
                (num(car, "raceNumber")?, num(car, "carModel")?),
            )
            .is_some()
        {
            return Err(bad("Duplicate car ID in timing roster"));
        }
    }
    let mut entrants = BTreeMap::new();
    let mut candidates = BTreeMap::new();
    let cars = rows(&phy, "cars")?;
    for (key, driver) in drivers {
        let id = num(driver, "carId")?;
        let model = num(driver, "carModel")?;
        let number = num(driver, "raceNumber")?;
        if key != &id.to_string() || entries.get(&id) != Some(&(number, model)) {
            return Err(bad("Driver identity differs from its timing entry"));
        }
        let physical_car = usize::try_from(id).ok().and_then(|index| cars.get(index));
        if physical_car.and_then(|car| car.get("ai")).is_none() {
            return Err(bad(
                "AI driver is missing from its physical checkpoint slot",
            ));
        }
        entrants.insert(id, (number, model));
        if let Some(slot) = driver["modelSlot"].as_u64() {
            if matches!((slot, model), (0, 6) | (1, 8)) {
                candidates.insert(id, slot);
            }
        }
    }
    let current = &race["sessionManager"]["currentSession"];
    let boundary = &current["racePreStartTimeEnd"];
    if boundary["isSet"] != true || current["sessionDefinition"]["sessionType"] != 4 {
        return Err(bad("Missing qualifying green boundary"));
    }
    let green = time(boundary, "endTimeMS")?;
    let physics_time = time(&race, "physicsTime")?;
    let mut commands = BTreeMap::new();
    for state in states {
        if commands
            .insert(num(state, "carId")?, num(state, "aiCommand")?)
            .is_some()
        {
            return Err(bad("Duplicate car ID in qualifying state"));
        }
    }
    let mut departures = BTreeMap::new();
    let mut delays = BTreeSet::new();
    for car in rows(&json(&sibling(&path, 'U'))?, "cars")? {
        let id = num(car, "carId")?;
        if let Some(entry) = entrants.get(&id) {
            let strategy = &car["strategy"];
            let start = time(strategy, "startTimeMs")?;
            let delay = start - green;
            if strategy["isStartTimeSet"] != true
                || !(0.0..1800000.0).contains(&delay)
                || commands.get(&id) != Some(&(if start <= physics_time { 2 } else { 4 }))
            {
                return Err(bad(format!("Invalid qualifying departure for car {id}")));
            }
            if departures.insert(*entry, delay).is_some() || !delays.insert(delay.to_bits()) {
                return Err(bad("Duplicate qualifying departure"));
            }
        }
    }
    if entrants.len() != 24 || departures.len() != 24 || candidates.is_empty() {
        return Err(bad("Incomplete qualifying field"));
    }
    Ok(Checkpoint {
        path,
        hashes: [hp, hr],
        entrants,
        candidates,
        departures,
    })
}

#[derive(Clone, Deserialize, Serialize, PartialEq)]
struct Identity {
    version: u8,
    track: Track,
    install: PathBuf,
    build: String,
    line: String,
    packages: Vec<(String, u64, i64)>,
    checkpoints: Vec<String>,
}
impl Identity {
    fn supported(&self) -> bool {
        self.build == SUPPORTED_GAME_HASH
            && !self.packages.is_empty()
            && self.checkpoints.len() == 4
    }
}
fn identity(game: &Path, track: Track, hashes: Vec<String>) -> io::Result<(Identity, usize)> {
    let content = game
        .ancestors()
        .nth(3)
        .ok_or_else(|| bad("Invalid game path"))?
        .join("Content");
    let line_path = content.join("Cache").join(track.id()).join("fastlane.ai");
    let line = fs::read(&line_path).map_err(|e| path_error(&line_path, e))?;
    if line.len() < 16 {
        return Err(bad("Incomplete installed racing line"));
    }
    let version = u32::from_le_bytes(line[..4].try_into().unwrap());
    let nodes = u32::from_le_bytes(line[4..8].try_into().unwrap()) as usize;
    if version != 8 || !(11..=12000).contains(&nodes) {
        return Err(bad("Unsupported installed racing line"));
    }
    let mut packages = vec![];
    for entry in fs::read_dir(content.join("Paks"))? {
        let e = entry?;
        let p = e.path();
        if !p.extension().is_some_and(|x| x.eq_ignore_ascii_case("pak")) {
            continue;
        }
        let metadata = e.metadata()?;
        let nanos = metadata
            .modified()?
            .duration_since(UNIX_EPOCH)
            .map_err(io::Error::other)?
            .as_nanos();
        packages.push((
            e.file_name()
                .into_string()
                .map_err(|_| bad("Invalid package filename"))?,
            metadata.len(),
            i64::try_from(nanos).map_err(io::Error::other)?,
        ));
    }
    packages.sort_by_cached_key(|row| row.0.to_lowercase());
    let key = Identity {
        version: 1,
        track,
        install: fs::canonicalize(game)?,
        build: reader_hash(File::open(game)?)?,
        line: hash(&line),
        packages,
        checkpoints: hashes,
    };
    if !key.supported() {
        return Err(bad("Unsupported game build or missing game packages."));
    }
    Ok((key, nodes))
}

#[cfg(test)]
mod tests {
    use super::*;
    use flate2::{write::GzEncoder, Compression};
    use serde_json::json;
    use std::{io::Write, time::SystemTime};

    #[test]
    #[ignore = "Requires an offline qualifying pair under ACC_BOT_TEST_QUALIFYING"]
    fn measured_qualifying_pair_matches_the_selected_circuit() {
        let root = PathBuf::from(std::env::var_os("ACC_BOT_TEST_QUALIFYING").unwrap());
        let track = Track::from_id(&std::env::var("ACC_BOT_TEST_CIRCUIT").unwrap()).unwrap();
        let base = checkpoint(&root, track).expect("Stationary qualifying field");
        let flying = checkpoint(&root.join("flying"), track).expect("Moving qualifying field");
        assert_eq!(base.entrants, flying.entrants);
        assert_eq!(base.departures, flying.departures);
        assert_eq!(base.departures.len(), 24);
        assert_ne!(base.hashes, flying.hashes);
        for other in Track::ALL {
            if other != track {
                assert!(checkpoint(&root, other).is_err());
            }
        }
    }

    #[test]
    #[ignore = "Requires a local game installation and a complete measured profile"]
    fn measured_profile_matches_installed_line() {
        let path = |key| PathBuf::from(std::env::var_os(key).unwrap());
        let root = path("ACC_BOT_TEST_PROFILE");
        let game = path("ACC_BOT_TEST_GAME");
        let track = Track::from_id(root.file_name().unwrap().to_str().unwrap()).unwrap();
        let (_, key) = prepare(&root, &game, track).unwrap();
        assert!(key.check(&root.join(track.cache())).unwrap());
    }

    #[test]
    fn profile_check_requires_the_same_build_as_the_bridge() {
        let bridge = include_str!("../../rust-bridge/src/installation.rs");
        let build = bridge
            .split_once("const GAME_HASH: &str =")
            .unwrap()
            .1
            .split('"')
            .nth(1)
            .unwrap();
        assert_eq!(SUPPORTED_GAME_HASH, build);
    }

    #[test]
    fn reject_non_numeric_and_ambiguous_saves() {
        let dir = std::env::temp_dir().join(format!("profile-checkpoints-{}", std::process::id()));
        fs::create_dir(&dir).unwrap();
        for name in ["P.json", "sampleP.json", "5xP.json"] {
            fs::write(dir.join(name), b"{}").unwrap();
            assert!(physics_file(&dir).is_err());
            fs::remove_file(dir.join(name)).unwrap();
        }
        fs::write(dir.join("1P.json"), b"{}").unwrap();
        assert_eq!(physics_file(&dir).unwrap(), dir.join("1P.json"));
        fs::write(dir.join("2P.json"), b"{}").unwrap();
        assert!(physics_file(&dir).is_err());
        fs::remove_file(dir.join("1P.json")).unwrap();
        fs::remove_file(dir.join("2P.json")).unwrap();
        fs::remove_dir(dir).unwrap();
    }

    #[test]
    fn qualifying_numbers_must_be_unique_and_fit_the_driver_message() {
        let mut cars: Vec<_> = (1..=24).map(|n| (n, 6, 0.)).collect();
        assert!(roster(&cars).is_ok());
        cars[0].0 = 999;
        assert!(roster(&cars).is_ok());
        for invalid in [(2, 8, 0.), (1000, 6, 0.), (65536, 6, 0.), (1, 256, 0.)] {
            cars[0] = invalid;
            assert!(roster(&cars).is_err());
        }
    }

    #[test]
    #[ignore = "requires both local profile folders and the Misano cache"]
    fn both_cached_rosters_match_their_checkpoints_without_loading_a_game() {
        let path = |key| PathBuf::from(std::env::var_os(key).unwrap());
        let gp = path("ACC_BOT_GP_PROFILE");
        for (track, dir, scene) in [
            (
                Track::Misano,
                path("ACC_BOT_TEST_MISANO_PROFILE"),
                path("ACC_BOT_TEST_MISANO_SCENE"),
            ),
            (
                Track::Nurburgring,
                gp.clone(),
                gp.join(Track::Nurburgring.cache()),
            ),
        ] {
            let (p, hashes) = references(&dir, track).unwrap();
            let cached = Cache::read(&scene).unwrap();
            let want = SceneKey {
                identity: Identity {
                    track,
                    checkpoints: hashes,
                    ..cached.identity.clone()
                },
                nodes: cached
                    .scene
                    .lane
                    .calibration
                    .as_ref()
                    .map_or(cached.scene.lane.nodes.0, |c| c.columns[0].len()),
                drivers: roster(&p.departures).unwrap(),
            };
            assert!(want.matches_data(cached));
        }
    }

    #[test]
    #[ignore = "requires a prepared local Nürburgring GP profile"]
    fn gp_references_are_bound_to_the_selected_track_and_its_own_session_start() {
        let folder = PathBuf::from(std::env::var_os("ACC_BOT_GP_PROFILE").unwrap());
        let (profile, hashes) = references(&folder, Track::Nurburgring).unwrap();
        assert_eq!(profile.departures.len(), 24);
        assert_eq!(hashes.len(), 4);
        assert_eq!(
            serde_json::to_value(&profile).unwrap()["track"],
            "nurburgring"
        );
        assert!(profile.directory.is_absolute());
        assert!(profile
            .baseline
            .starts_with(profile.directory.join("checkpoint")));
        assert!(profile
            .rolling
            .starts_with(profile.directory.join("flying/checkpoint")));
        assert!(profile
            .early
            .starts_with(profile.directory.join("session-start/checkpoint")));
        assert!(references(&folder, Track::Misano).is_err());
    }

    #[test]
    fn accepts_game_save_encodings_and_rejects_incomplete_utf16() {
        let source = r#"{"driver":"Zoë 🚗"}"#;
        let reference: Value = serde_json::from_str(source).unwrap();
        for le in [false, true] {
            let encoded: Vec<_> = source
                .encode_utf16()
                .flat_map(|w| if le { w.to_le_bytes() } else { w.to_be_bytes() })
                .collect();
            assert_eq!(game_json(&encoded).unwrap(), reference);
            let mut with_bom = if le { vec![255, 254] } else { vec![254, 255] };
            with_bom.extend(encoded);
            assert_eq!(game_json(&with_bom).unwrap(), reference);
            with_bom.pop();
            assert!(game_json(&with_bom).is_err());
        }
        assert_eq!(
            game_json(&[&[239, 187, 191][..], source.as_bytes()].concat()).unwrap(),
            reference
        );
        assert!(game_json(&[255, 254, 0, 216]).is_err());
    }

    #[test]
    fn stale_misshapen_and_truncated_caches_do_not_pass() {
        let path = std::env::temp_dir().join(format!(
            "misano-cache-test-{}-{}",
            std::process::id(),
            SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let install = fs::canonicalize(std::env::current_exe().unwrap()).unwrap();
        let identity = json!({"version":1,"track":"misano","install":install,"build":SUPPORTED_GAME_HASH,"line":"line",
            "packages":[["game.pak",23,100]],"checkpoints":["bp","br","fp","fr"]});
        let mut want = SceneKey {
            identity: serde_json::from_value(identity.clone()).unwrap(),
            nodes: 11,
            drivers: (1..=24).map(|n| (100 + n, 6)).collect(),
        };
        let models: BTreeMap<_, _> = (1..=24)
            .map(|i| (i, json!({"carId":i,"carModel":6,"raceNumber":100+i})))
            .collect();
        let mut record = json!({"identity":identity,"scene":{"lane":{"length":100.,"nodes":vec![0;11],"metadataU32":vec![[0];11],"cacheSHA256":"line","flag78":0},
            "routes":{"pit":1},"merge":[1],"pit_grid":[1],"surfaces":[1],"environment":{"temp":1},"brakes":[1],
            "models":models}});
        let save = |v: &Value| {
            let mut gzip = GzEncoder::new(Vec::new(), Compression::fast());
            gzip.write_all(&serde_json::to_vec(v).unwrap()).unwrap();
            fs::write(&path, gzip.finish().unwrap()).unwrap();
        };
        save(&record);
        assert!(want.matches(&path));
        let mut measured = record.clone();
        measured["scene"]["lane"] = json!({
           "cacheSHA256":"line", "flag78":1, "length":100.,
           "calibration":{"columns":vec![vec![1.;11];7]}
        });
        save(&measured);
        assert!(want.matches(&path));
        want.nodes += 1;
        assert!(!want.matches(&path));
        want.nodes -= 1;
        let mut invalid = measured.clone();
        invalid["scene"]["lane"]
            .as_object_mut()
            .unwrap()
            .remove("length");
        save(&invalid);
        assert!(!want.matches(&path));
        invalid["scene"]["lane"]["length"] = json!(0.);
        save(&invalid);
        assert!(!want.matches(&path));
        for field in ["nodes", "metadataU32"] {
            let mut mixed = measured.clone();
            mixed["scene"]["lane"][field] = record["scene"]["lane"][field].clone();
            save(&mixed);
            assert!(!want.matches(&path));
        }
        for values in [
            json!([0.]),
            json!(vec![1.0e100; 11]),
            json!(vec!["bad"; 11]),
        ] {
            measured["scene"]["lane"]["calibration"]["columns"][6] = values;
            save(&measured);
            assert!(!want.matches(&path));
        }
        save(&record);
        want.identity.track = Track::Nurburgring;
        assert!(!want.matches(&path));
        record["identity"]["track"] = json!(want.identity.track);
        save(&record);
        assert!(want.matches(&path));
        want.identity.track = Track::Misano;
        assert!(!want.matches(&path));
        record["identity"]["track"] = json!(want.identity.track);
        save(&record);
        want.nodes += 1;
        assert!(!want.matches(&path));
        want.nodes -= 1;
        let bytes = fs::read(&path).unwrap();
        fs::write(&path, &bytes[..bytes.len() - 4]).unwrap();
        assert!(!want.matches(&path));
        for (field, value) in [
            ("/scene/models/1/carId", json!(2)),
            ("/scene/models/1/raceNumber", json!(102)),
            ("/scene/models/1/carModel", json!(8)),
            ("/scene/models/1/raceNumber", json!(65536)),
            ("/scene/models/1/carModel", json!(256)),
            ("/scene/brakes", json!([0])),
            ("/scene/lane/flag78", json!(2)),
            ("/identity/build", json!("changed")),
        ] {
            let mut invalid = record.clone();
            *invalid.pointer_mut(field).unwrap() = value;
            save(&invalid);
            assert!(!want.matches(&path), "Accepted {field}");
        }
        let mut missing = record.clone();
        for id in [0, 25] {
            let mut invalid = record.clone();
            let models = invalid["scene"]["models"].as_object_mut().unwrap();
            let mut model = models.remove("24").unwrap();
            model["carId"] = json!(id);
            models.insert(id.to_string(), model);
            save(&invalid);
            assert!(!want.matches(&path), "Accepted simulation ID {id}");
        }
        missing["scene"]["models"]
            .as_object_mut()
            .unwrap()
            .remove("24");
        save(&missing);
        assert!(!want.matches(&path));
        // Even a matching identity must use a supported installation.
        for (key, value) in [
            ("build", json!("unsupported")),
            ("packages", json!([])),
            ("checkpoints", json!(["bp", "br"])),
        ] {
            let mut invalid = record.clone();
            invalid["identity"][key] = value;
            want.identity = serde_json::from_value(invalid["identity"].clone()).unwrap();
            save(&invalid);
            assert!(!want.matches(&path), "Accepted {key}");
        }
        fs::remove_file(path).unwrap();
    }
}

// Count the shape of large cached arrays without allocating a second copy of the physics world.
#[derive(Default)]
struct Items(usize);
impl<'de> Deserialize<'de> for Items {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        struct Count;
        impl<'de> Visitor<'de> for Count {
            type Value = Items;
            fn expecting(&self, f: &mut fmt::Formatter) -> fmt::Result {
                f.write_str("an array or object")
            }
            fn visit_seq<A: SeqAccess<'de>>(self, mut a: A) -> Result<Items, A::Error> {
                let mut n = 0;
                while a.next_element::<IgnoredAny>()?.is_some() {
                    n += 1
                }
                Ok(Items(n))
            }
            fn visit_map<A: MapAccess<'de>>(self, mut a: A) -> Result<Items, A::Error> {
                let mut n = 0;
                while a.next_entry::<IgnoredAny, IgnoredAny>()?.is_some() {
                    n += 1
                }
                Ok(Items(n))
            }
        }
        d.deserialize_any(Count)
    }
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Calibration {
    columns: [Vec<f32>; 7],
}
#[derive(Deserialize)]
struct Lane {
    length: f64,
    calibration: Option<Calibration>,
    #[serde(default)]
    nodes: Items,
    #[serde(rename = "metadataU32", default)]
    metadata: Items,
    #[serde(rename = "cacheSHA256")]
    hash: String,
    flag78: u8,
}
impl Lane {
    fn matches_count(&self, nodes: usize) -> bool {
        if !(11..=12000).contains(&nodes) || !self.length.is_finite() || self.length <= 0. {
            return false;
        }
        match &self.calibration {
            Some(data) => {
                self.nodes.0 == 0
                    && self.metadata.0 == 0
                    && data
                        .columns
                        .iter()
                        .all(|column| column.len() == nodes && column.iter().all(|x| x.is_finite()))
            }
            None => self.nodes.0 == nodes && self.metadata.0 == nodes,
        }
    }
}
#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Model {
    car_id: i32,
    race_number: u16,
    car_model: u8,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Scene {
    lane: Lane,
    routes: Items,
    merge: Items,
    pit_grid: Items,
    surfaces: Items,
    environment: Items,
    brakes: Vec<f32>,
    models: BTreeMap<i32, Model>,
}
#[derive(Deserialize)]
struct Cache {
    identity: Identity,
    scene: Scene,
}
impl Cache {
    fn read(path: &Path) -> io::Result<Self> {
        let reader = MultiGzDecoder::new(BufReader::new(reference_files::open(path)?));
        Ok(serde_json::from_reader(BufReader::new(reader))?)
    }
}
fn roster(departures: &[(u64, u64, f64)]) -> io::Result<BTreeMap<u16, u8>> {
    let mut drivers = BTreeMap::new();
    for &(number, model, _) in departures {
        if number > 999 {
            return Err(bad("Use a race number from 0 to 999."));
        }
        let number = number as u16;
        let model = u8::try_from(model).map_err(|_| bad("Invalid car model."))?;
        if drivers.insert(number, model).is_some() {
            return Err(bad("Duplicate race number in the qualifying field."));
        }
    }
    if drivers.len() != 24 {
        return Err(bad("Expected 24 qualifying drivers."));
    }
    Ok(drivers)
}
pub fn directory(runtime: &Path, track: Track) -> PathBuf {
    if reference_files::is_dir(runtime.join("checkpoint")) {
        runtime.to_owned()
    } else {
        runtime.join("stock-mesh-local/tracks").join(track.id())
    }
}
#[derive(Serialize)]
pub struct SceneKey {
    identity: Identity,
    nodes: usize,
    drivers: BTreeMap<u16, u8>,
}
impl SceneKey {
    pub fn matches(&self, path: &Path) -> bool {
        self.check(path).unwrap_or(false)
    }
    fn check(&self, path: &Path) -> io::Result<bool> {
        let mut cached = Cache::read(path)?;
        if reference_files::embedded(path) {
            cached.identity.install = self.identity.install.clone();
            if cached.identity.packages != self.identity.packages {
                let dir = self
                    .identity
                    .install
                    .ancestors()
                    .nth(3)
                    .ok_or_else(|| bad("Invalid game directory."))?
                    .join("Content/Paks");
                if !reference_files::package_match(&dir, self.identity.track.id())? {
                    return Ok(false);
                }
                cached.identity.packages.clone_from(&self.identity.packages);
            }
        } else {
            cached.identity.install = fs::canonicalize(&cached.identity.install)?;
        }
        Ok(self.matches_data(cached))
    }
    fn matches_data(&self, cached: Cache) -> bool {
        let c = cached.scene;
        let mut drivers = self.drivers.clone();
        cached.identity == self.identity
            && cached.identity.supported()
            && c.lane.hash == self.identity.line
            && c.lane.matches_count(self.nodes)
            && c.lane.flag78 <= 1
            && [c.routes, c.merge, c.pit_grid, c.surfaces, c.environment]
                .iter()
                .all(|x| x.0 > 0)
            && (1..=65536).contains(&c.brakes.len())
            && c.brakes.iter().all(|n| n.is_finite() && *n > 0.)
            && c.models.len() == 24
            && c.models.iter().all(|(&id, m)| {
                (1..=24).contains(&id)
                    && id == m.car_id
                    && drivers.remove(&m.race_number) == Some(m.car_model)
            })
    }
}
fn references(runtime: &Path, track: Track) -> io::Result<(Profile, Vec<String>)> {
    let dir = if reference_files::embedded(runtime) {
        directory(runtime, track)
    } else {
        directory(&std::path::absolute(runtime)?, track)
    };
    let base = checkpoint(&dir, track)?;
    let flying = checkpoint(&dir.join("flying"), track)?;
    if base.entrants != flying.entrants || base.departures != flying.departures {
        return Err(bad(
            "Checkpoints disagree on the roster or pit departure order",
        ));
    }
    let (&id, &slot) = flying
        .candidates
        .iter()
        .min_by(|(a, _), (b, _)| {
            base.departures[&flying.entrants[a]].total_cmp(&base.departures[&flying.entrants[b]])
        })
        .unwrap();
    let grid = grid_reference(&dir, track)?;
    let early = match track {
        Track::Misano => base.path.clone(),
        _ => gp::verify(track, &dir, &base.path, &flying.path, &grid)?,
    };
    Ok((
        Profile {
            track,
            directory: dir,
            baseline: base.path,
            rolling: flying.path,
            early,
            car_id: id,
            model_slot: slot,
            departures: base
                .departures
                .into_iter()
                .map(|((n, m), d)| (n, m, d))
                .collect(),
        },
        base.hashes.into_iter().chain(flying.hashes).collect(),
    ))
}

mod gp;

pub fn prepare(runtime: &Path, game: &Path, track: Track) -> io::Result<(Profile, SceneKey)> {
    let (profile, hashes) = references(runtime, track)?;
    let drivers = roster(&profile.departures)?;
    let (key, nodes) = identity(game, track, hashes)?;
    Ok((
        profile,
        SceneKey {
            identity: key,
            nodes,
            drivers,
        },
    ))
}
