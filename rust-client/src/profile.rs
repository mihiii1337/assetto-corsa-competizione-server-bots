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

fn bad(msg: impl Into<String>) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, msg.into())
}
fn data(path: &Path) -> io::Result<Vec<u8>> {
    fs::read(path).map_err(|e| io::Error::new(e.kind(), format!("{}: {e}", path.display())))
}
fn hash(bytes: &[u8]) -> String {
    format!("{:x}", Sha256::digest(bytes))
}
fn file_hash(path: &Path) -> io::Result<String> {
    let mut digest = Sha256::new();
    io::copy(&mut File::open(path)?, &mut digest)?;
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
        .ok_or_else(|| bad(format!("Missing {k} in Misano checkpoint")))
}
fn num(v: &Value, k: &str) -> io::Result<u64> {
    v[k].as_u64()
        .ok_or_else(|| bad(format!("Invalid {k} in Misano profile")))
}
fn time(v: &Value, k: &str) -> io::Result<f64> {
    v[k].as_f64()
        .filter(|f| f.is_finite())
        .ok_or_else(|| bad(format!("Invalid {k} in session clock")))
}
fn physics_file(dir: &Path) -> io::Result<PathBuf> {
    let mut hits = vec![];
    for entry in fs::read_dir(dir)? {
        let path = entry?.path();
        if path.is_file()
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
    Ok(hits.remove(0))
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
    pub track: &'static str,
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
fn checkpoint(dir: &Path) -> io::Result<Checkpoint> {
    let path = physics_file(&dir.join("checkpoint"))?;
    let race_path = sibling(&path, 'R');
    let head = json(&sibling(&path, 'H'))?;
    if head["trackName"] != "misano" || head["sessionType"] != "Qualifying" {
        return Err(bad("Expected a Misano qualifying save"));
    }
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
        || driver_doc["track"] != "misano"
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
        return Err(bad("Incomplete Misano qualifying field"));
    }
    Ok(Checkpoint {
        path,
        hashes: [hp, hr],
        entrants,
        candidates,
        departures,
    })
}

#[derive(Deserialize, Serialize, PartialEq)]
struct Identity {
    version: u8,
    track: String,
    install: PathBuf,
    build: String,
    line: String,
    packages: Vec<(String, u64, i64)>,
    checkpoints: Vec<String>,
}
fn identity(game: &Path, hashes: Vec<String>) -> io::Result<(Identity, usize)> {
    let content = game
        .ancestors()
        .nth(3)
        .ok_or_else(|| bad("Invalid game path"))?
        .join("Content");
    let line = data(&content.join("Cache/misano/fastlane.ai"))?;
    if line.len() < 16 {
        return Err(bad("Incomplete installed Misano racing line"));
    }
    let version = u32::from_le_bytes(line[..4].try_into().unwrap());
    let nodes = u32::from_le_bytes(line[4..8].try_into().unwrap()) as usize;
    if version != 8 || !(11..=12000).contains(&nodes) {
        return Err(bad("Unsupported installed Misano racing line"));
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
    Ok((
        Identity {
            version: 1,
            track: "misano".into(),
            install: fs::canonicalize(game)?,
            build: file_hash(game)?,
            line: hash(&line),
            packages,
            checkpoints: hashes,
        },
        nodes,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use flate2::{write::GzEncoder, Compression};
    use serde_json::json;
    use std::{io::Write, time::SystemTime};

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
        let identity = json!({"version":1,"track":"misano","install":install,"build":"game","line":"line",
            "packages":[],"checkpoints":["base","flying"]});
        let want: Identity = serde_json::from_value(identity.clone()).unwrap();
        let mut record = json!({"identity":identity,"scene":{"lane":{"nodes":[1,2],"metadataU32":[[1],[2]],"cacheSHA256":"line"},
            "routes":{"pit":1},"merge":[1],"pit_grid":[1],"surfaces":[1],"environment":{"temp":1},"brakes":[1],
            "models":{"1":{"carId":1}}}});
        let save = |v: &Value| {
            let mut gzip = GzEncoder::new(Vec::new(), Compression::fast());
            gzip.write_all(&serde_json::to_vec(v).unwrap()).unwrap();
            fs::write(&path, gzip.finish().unwrap()).unwrap();
        };
        save(&record);
        assert!(matches_cache(&path, &want, 2));
        assert!(!matches_cache(&path, &want, 1));
        let bytes = fs::read(&path).unwrap();
        fs::write(&path, &bytes[..bytes.len() - 4]).unwrap();
        assert!(!matches_cache(&path, &want, 2));
        record["scene"]["models"]["1"]["carId"] = json!(2);
        save(&record);
        assert!(!matches_cache(&path, &want, 2));
        record["scene"]["models"]["1"]["carId"] = json!(1);
        record["identity"]["build"] = json!("changed");
        save(&record);
        assert!(!matches_cache(&path, &want, 2));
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
struct Lane {
    nodes: Items,
    #[serde(rename = "metadataU32")]
    metadata: Items,
    #[serde(rename = "cacheSHA256")]
    hash: String,
}
#[derive(Deserialize)]
struct Model {
    #[serde(rename = "carId")]
    id: u64,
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
    brakes: Items,
    models: BTreeMap<u64, Model>,
}
#[derive(Deserialize)]
struct Cache {
    identity: Identity,
    scene: Scene,
}
fn matches_cache(path: &Path, want: &Identity, nodes: usize) -> bool {
    let load = || -> io::Result<bool> {
        let mut cached: Cache = serde_json::from_reader(BufReader::new(MultiGzDecoder::new(
            BufReader::new(File::open(path)?),
        )))?;
        cached.identity.install = fs::canonicalize(&cached.identity.install)?;
        let c = cached.scene;
        Ok(&cached.identity == want
            && c.lane.hash == want.line
            && c.lane.nodes.0 == nodes
            && c.lane.metadata.0 == nodes
            && [
                c.routes,
                c.merge,
                c.pit_grid,
                c.surfaces,
                c.environment,
                c.brakes,
            ]
            .iter()
            .all(|x| x.0 > 0)
            && !c.models.is_empty()
            && c.models.iter().all(|(id, m)| *id == m.id))
    };
    load().unwrap_or(false)
}
pub fn directory(runtime: &Path) -> PathBuf {
    if runtime.join("checkpoint").is_dir() {
        runtime.to_owned()
    } else {
        runtime.join("stock-mesh-local/tracks/misano")
    }
}
#[derive(Serialize)]
pub struct SceneKey {
    identity: Identity,
    nodes: usize,
}
impl SceneKey {
    pub fn matches(&self, path: &Path) -> bool {
        matches_cache(path, &self.identity, self.nodes)
    }
}
pub fn prepare(runtime: &Path, game: &Path) -> io::Result<(Profile, SceneKey)> {
    let dir = directory(runtime);
    let base = checkpoint(&dir)?;
    let flying = checkpoint(&dir.join("flying"))?;
    if base.entrants != flying.entrants || base.departures != flying.departures {
        return Err(bad(
            "Misano checkpoints disagree on the roster or pit departure order",
        ));
    }
    let (&id, &slot) = flying
        .candidates
        .iter()
        .min_by(|(a, _), (b, _)| {
            base.departures[&flying.entrants[a]].total_cmp(&base.departures[&flying.entrants[b]])
        })
        .unwrap();
    let (key, nodes) = identity(game, base.hashes.into_iter().chain(flying.hashes).collect())?;
    Ok((
        Profile {
            track: "misano",
            directory: dir,
            baseline: base.path.clone(),
            rolling: flying.path,
            early: base.path,
            car_id: id,
            model_slot: slot,
            departures: base
                .departures
                .into_iter()
                .map(|((n, m), d)| (n, m, d))
                .collect(),
        },
        SceneKey {
            identity: key,
            nodes,
        },
    ))
}
