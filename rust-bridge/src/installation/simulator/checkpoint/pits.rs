//! Read the selected circuit's pit index. Validate every reference
//! against the original observations before permitting a pit assignment.
use super::*;
use serde::Deserialize;
use std::collections::BTreeSet;

#[cfg(test)]
mod builder;

#[cfg_attr(test, derive(serde::Serialize))]
#[derive(Deserialize, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[serde(rename_all = "lowercase")]
enum Source {
    Baseline,
    Early,
}
impl Source {
    fn select<'a>(self, base: &'a Saved, early: &'a Saved) -> &'a Saved {
        match self {
            Self::Baseline => base,
            Self::Early => early,
        }
    }
}
#[cfg_attr(test, derive(serde::Serialize))]
#[derive(Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct Files {
    physics: String,
    race: String,
    physics_sha256: String,
    race_sha256: String,
}
#[cfg_attr(test, derive(serde::Serialize))]
#[derive(Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct Driver {
    baseline_car_id: i32,
    race_number: i32,
    car_model: i32,
    source_set: Source,
    source_car_id: i32,
}
#[cfg_attr(test, derive(serde::Serialize))]
#[derive(Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct Slot {
    slot: usize,
    garage_car_id: usize,
    position: [f64; 3],
    progress: f64,
    source_set: Source,
    source_car_id: i32,
}
#[cfg_attr(test, derive(serde::Serialize))]
#[derive(Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct Index {
    version: u8,
    track: Circuit,
    baseline: Files,
    early: Files,
    drivers: Vec<Driver>,
    pit_slots: Vec<Slot>,
}
#[derive(Deserialize)]
struct Garage {
    id: usize,
    xyz_m: [f64; 3],
}
#[derive(Deserialize)]
struct Map {
    cars: Vec<Garage>,
}

const BOX_TOLERANCE_M: f64 = 0.5;

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1]).hypot(a[2] - b[2])
}

impl Files {
    fn read(
        &self,
        root: &Path,
        path: &Path,
        folder: &str,
        circuit: Circuit,
    ) -> Result<(Json, Json)> {
        let prefix = path
            .file_name()
            .and_then(|f| f.to_str())
            .and_then(|f| f.strip_suffix("P.json"))
            .filter(|s| !s.is_empty() && s.bytes().all(|b| b.is_ascii_digit()))
            .ok_or(INVALID)?;
        // Verify the index paths. Only open paths derived from the local profile.
        if path.parent() != Some(root.join(folder).as_path())
            || self.physics != format!("{folder}/{prefix}P.json")
            || self.race != format!("{folder}/{prefix}R.json")
        {
            return Err(INVALID);
        }
        let load = |kind: char, digest: Option<&str>| -> Result<Json> {
            let data =
                crate::reference_files::read(path.with_file_name(format!("{prefix}{kind}.json")))
                    .map_err(|_| INVALID)?;
            if digest.is_some_and(|d| d != format!("{:x}", Sha256::digest(&data))) {
                return Err(INVALID);
            }
            game_json(&data).map_err(|_| INVALID)
        };
        let header = load('H', None)?;
        if qualifying_circuit(&header)? != circuit {
            return Err(INVALID);
        }
        Ok((
            load('P', Some(&self.physics_sha256))?,
            load('R', Some(&self.race_sha256))?,
        ))
    }
}

pub(super) struct Starts {
    early: Saved,
    drivers: BTreeMap<i32, (Source, i32)>,
    slots: Vec<([f64; 3], f64)>,
}
impl Starts {
    pub(super) fn driver<'a>(&'a self, base: &'a Saved, id: i32) -> Result<(&'a Saved, i32)> {
        let &(source, owner) = self.drivers.get(&id).ok_or(INVALID)?;
        Ok((source.select(base, &self.early), owner))
    }
    pub(super) fn slot(&self, index: usize) -> Result<([f64; 3], f64)> {
        self.slots.get(index).copied().ok_or(INVALID)
    }
    pub(super) fn load(base: &Saved, file: &Path, early: &Path) -> Result<Self> {
        let root = file.parent().and_then(Path::parent).ok_or(INVALID)?;
        let bytes = read(root.join("pit-starts.private.json")).map_err(|_| INVALID)?;
        Self::from_index(base, file, early, &bytes)
    }
    fn from_index(base: &Saved, file: &Path, early: &Path, bytes: &[u8]) -> Result<Self> {
        let root = file.parent().and_then(Path::parent).ok_or(INVALID)?;
        let index: Index = serde_json::from_slice(bytes).map_err(|_| INVALID)?;
        if index.version != 1 || index.track != base.circuit {
            return Err(INVALID);
        }
        let map: Map =
            serde_json::from_slice(&read(root.join("garage.private.json")).map_err(|_| INVALID)?)
                .map_err(|_| INVALID)?;
        let (p, r) = index
            .baseline
            .read(root, file, "checkpoint", base.circuit)?;
        if p != base.physics || r != base.race {
            return Err(INVALID);
        }
        let (p, r) = index
            .early
            .read(root, early, "session-start/checkpoint", base.circuit)?;
        let early = Saved::from_parts(base.circuit, p, r, Json::Null)?;
        Self::validate(base, early, index, map)
    }
    fn validate(base: &Saved, early: Saved, index: Index, map: Map) -> Result<Self> {
        if index.drivers.len() != 24
            || index.pit_slots.len() != 25
            || map.cars.len() != 25
            || base.drivers["cars"]
                .as_object()
                .is_none_or(|cars| cars.len() != 24)
            || !base.entries.keys().eq(early.entries.keys())
        {
            return Err(INVALID);
        }
        for source in [base, &early] {
            if source.physics["cars"]
                .as_array()
                .is_none_or(|v| v.len() != 25)
                || source
                    .entries
                    .values()
                    .copied()
                    .collect::<BTreeSet<_>>()
                    .into_iter()
                    .ne(0..25)
                || source.states.keys().copied().ne(0..25)
            {
                return Err(INVALID);
            }
        }
        let mut boxes = BTreeMap::new();
        for g in map.cars {
            if g.id >= 25
                || !g.xyz_m.iter().all(|v| v.is_finite())
                || boxes.values().any(|&p| distance(p, g.xyz_m) <= 1.)
                || boxes.insert(g.id, g.xyz_m).is_some()
            {
                return Err(INVALID);
            }
        }
        let mut drivers = BTreeMap::new();
        for driver in index.drivers {
            let id = driver.baseline_car_id;
            let key = (driver.race_number, driver.car_model);
            let source = driver.source_set.select(base, &early);
            let owner = driver.source_car_id;
            let sample = &base.drivers["cars"][id.to_string()];
            if base.entries.get(&key) != Some(&id)
                || source.entries.get(&key) != Some(&owner)
                || integer(&sample["carId"])? != id
                || integer(&sample["raceNumber"])? != key.0
                || integer(&sample["carModel"])? != key.1
                || drivers.insert(id, (driver.source_set, owner)).is_some()
            {
                return Err(INVALID);
            }
            source.waiting(owner)?;
            let measured = crate::garage::position(&source.body(owner)?["body"]).ok_or(INVALID)?;
            let expected = *boxes
                .get(&usize::try_from(id).map_err(|_| INVALID)?)
                .ok_or(INVALID)?;
            if distance(measured, expected) > BOX_TOLERANCE_M {
                return Err(INVALID);
            }
        }
        let mut slots = Vec::with_capacity(25);
        let mut positions = BTreeSet::new();
        for (i, slot) in index.pit_slots.into_iter().enumerate() {
            let source = slot.source_set.select(base, &early);
            source.stationary(slot.source_car_id)?;
            let p = crate::garage::position(&source.body(slot.source_car_id)?["body"])
                .ok_or(INVALID)?;
            if slot.slot != i + 1
                || slot.garage_car_id != i
                || boxes.get(&i) != Some(&slot.position)
                || distance(p, slot.position) > BOX_TOLERANCE_M
                || !(0. ..=1.).contains(&slot.progress)
                || source.progress(slot.source_car_id)? != slot.progress
                || !positions.insert(slot.progress.to_bits())
            {
                return Err(INVALID);
            }
            slots.push((slot.position, slot.progress));
        }
        Ok(Self {
            early,
            drivers,
            slots,
        })
    }
}
