//! Reconstruct the standing field from the qualifying order, stopped
//! race checkpoint, and two independent observations of the original start.
use crate::{checkpoint_json::game_json, reference_files, Result, INVALID};
mod placement;
use flate2::read::MultiGzDecoder;
use serde::Serialize;
use serde_json::{json, Value};
use sha2::{Digest, Sha256};
use std::{
    collections::{BTreeMap, BTreeSet},
    ffi::OsString,
    io::{BufRead, BufReader, Read},
    os::windows::ffi::OsStringExt,
    path::{Path, PathBuf},
    slice,
};

fn rows<'a>(obj: &'a Value, key: &str) -> Result<&'a Vec<Value>> {
    obj[key].as_array().ok_or(INVALID)
}
fn integer(v: &Value) -> Result<usize> {
    usize::try_from(v.as_u64().ok_or(INVALID)?).map_err(|_| INVALID)
}
fn scalar(v: &Value) -> Result<f64> {
    v.as_f64().filter(|v| v.is_finite()).ok_or(INVALID)
}
fn cars(v: &Value) -> Result<&Vec<Value>> {
    rows(v, "cars")
}
fn word_at<const N: usize>(v: &Value, offset: usize) -> Result<[u8; N]> {
    let s = v.as_str().ok_or(INVALID)?.as_bytes();
    let mut out = [0; N];
    for (i, dst) in out.iter_mut().enumerate() {
        let start = (offset + i) * 2;
        let hex =
            std::str::from_utf8(s.get(start..start + 2).ok_or(INVALID)?).map_err(|_| INVALID)?;
        *dst = u8::from_str_radix(hex, 16).map_err(|_| INVALID)?;
    }
    Ok(out)
}

fn observations(blob: &[u8]) -> impl Iterator<Item = Result<Value>> + '_ {
    let input = MultiGzDecoder::new(blob).take(512 * 1024 * 1024);
    BufReader::new(input).lines().map(|line| {
        let line = line.map_err(|_| INVALID)?;
        serde_json::from_str(&line).map_err(|_| INVALID)
    })
}
fn require_track(v: &Value, track: &str) -> Result<()> {
    if v.get("track").is_some_and(|s| s.as_str() != Some(track)) {
        return Err(INVALID);
    }
    Ok(())
}

#[derive(Serialize)]
pub(crate) struct Reference {
    physics_path: PathBuf,
    race_path: PathBuf,
    physics: Value,
    race: Value,
    hashes: BTreeMap<String, String>,
    order: Vec<[usize; 2]>,
    slot_sides: Vec<i32>,
    progress: Vec<f64>,
    drivers: BTreeMap<usize, Value>,
    simulation_ms: f64,
    phases: Vec<Value>,
    modes: Vec<Value>,
    close_order_u: f64,
}

pub(crate) struct Grid {
    reference: Reference,
    frames: Vec<placement::Frame>,
    entries: BTreeMap<[usize; 2], usize>,
}
pub(crate) struct StartingCar<'a> {
    pub saved: Value,
    pub sample: &'a Value,
    pub progress: f64,
    pub side: i32,
}
impl Grid {
    pub(crate) fn starting_positions(&self) -> &[f64] {
        &self.reference.progress
    }

    /// Express travel from a local slot in the same coordinates as the
    /// recorded close-order point. This does not move a car or set its clock.
    pub(crate) fn formation_progress(&self, slot: usize, position: f64) -> Result<f64> {
        formation_progress(&self.reference.progress, slot, position)
    }

    #[cfg(test)]
    pub(crate) fn recorded_order(&self) -> &[[usize; 2]] {
        &self.reference.order
    }
    #[cfg(test)]
    pub(crate) fn measured_schedule(&self) -> Result<[f64; 4]> {
        let r = &self.reference;
        let time = |v: &Value| scalar(&v["timeMs"]);
        let start = time(&r.phases[0])?;
        Ok([
            0.,
            time(&r.phases[1])? - start,
            time(&r.modes[2])? - start,
            time(&r.phases[3])? - start,
        ])
    }
    pub(crate) fn release_parameters(&self) -> Result<(f64, f64)> {
        let phases = &self.reference.phases;
        Ok((
            scalar(&phases[2]["timeMs"])? - scalar(&phases[1]["timeMs"])?,
            self.reference.close_order_u,
        ))
    }
    pub(crate) fn open(dir: &Path, cache: &Path, circuit: crate::track::Circuit) -> Result<Self> {
        let reference = Reference::open(dir, circuit.name())?;
        let frames = reference.road_frames(cache)?;
        let entries = rows(&reference.race["officialTiming"], "entryList")?
            .iter()
            .map(|e| {
                Ok((
                    [integer(&e["raceNumber"])?, integer(&e["carModel"])?],
                    integer(&e["carId"])?,
                ))
            })
            .collect::<Result<_>>()?;
        Ok(Self {
            reference,
            frames,
            entries,
        })
    }
    pub(crate) fn header(&self) -> Result<serde_json::Map<String, Value>> {
        Ok(self
            .reference
            .physics
            .as_object()
            .ok_or(INVALID)?
            .iter()
            .filter(|(k, _)| *k != "cars")
            .map(|(k, v)| (k.clone(), v.clone()))
            .collect())
    }
    pub(crate) fn starting_car(
        &self,
        identity: [usize; 2],
        slot: usize,
    ) -> Result<StartingCar<'_>> {
        let id = *self.entries.get(&identity).ok_or(INVALID)?;
        let dest = slot.checked_sub(1).ok_or(INVALID)?;
        let source = self
            .reference
            .order
            .iter()
            .position(|key| *key == identity)
            .ok_or(INVALID)?;
        let mut saved = cars(&self.reference.physics)?
            .get(id)
            .cloned()
            .ok_or(INVALID)?;
        let from = &self.frames[source];
        let to = self.frames.get(dest).ok_or(INVALID)?;
        if dest != source {
            from.place_body(to, &mut saved["body"])?;
            from.place_body(to, &mut saved["fuelTankBody"])?;
            let wheels = saved["suspBodies"]
                .as_array_mut()
                .filter(|v| v.len() == 4)
                .ok_or(INVALID)?;
            for wheel in wheels {
                from.place_body(to, wheel)?;
            }
        }
        Ok(StartingCar {
            saved,
            sample: self.reference.drivers.get(&id).ok_or(INVALID)?,
            progress: self.reference.progress[dest],
            side: self.reference.slot_sides[dest],
        })
    }
}

fn formation_progress(grid: &[f64], slot: usize, position: f64) -> Result<f64> {
    let start = *grid
        .get(slot.checked_sub(1).ok_or(INVALID)?)
        .ok_or(INVALID)?;
    if slot == 1 || !(0.0..=1.).contains(&position) {
        // Preserve the original pole sample. Never wrap an invalid sample
        // into the range that can start close order.
        return Ok(position);
    }
    Ok((position + (grid[0] - start)).rem_euclid(1.))
}

#[test]
fn use_distance_from_the_assigned_slot_for_close_order() {
    let grid = [0.125, 0.0625, 0., 1., 0.9375];
    for (n, start) in grid.iter().enumerate() {
        let slot = n + 1;
        assert_eq!(formation_progress(&grid, slot, *start), Ok(0.125));
        assert_eq!(
            formation_progress(&grid, slot, (start + 0.25) % 1.),
            Ok(0.375)
        );
    }
    assert_eq!(formation_progress(&grid, 1, 1.), Ok(1.));
    assert!(formation_progress(&grid, 0, 0.).is_err());
    assert!(formation_progress(&grid, 6, 0.).is_err());
    for invalid in [f64::NAN, -0.01, 1.01] {
        assert!(!(0.0..=1.).contains(&formation_progress(&grid, 2, invalid).unwrap()));
    }
}

// Use the order in the qualifying result. The grid can extend across
// position zero. The two positions at this boundary can read 0 and 1.
fn grid_progress(sample: &Value, ids: &[usize]) -> Result<Vec<f64>> {
    let mut positions = BTreeMap::new();
    for car in cars(sample)? {
        let u = scalar(&car["u"])?;
        if !(0.0..=1.).contains(&u) || positions.insert(integer(&car["id"])?, u).is_some() {
            return Err(INVALID);
        }
    }
    if ids.len() != 25 || positions.len() != ids.len() {
        return Err(INVALID);
    }
    let progress = ids
        .iter()
        .map(|id| positions.remove(id).ok_or(INVALID))
        .collect::<Result<Vec<_>>>()?;
    let mut wrapped = false;
    for pair in progress.windows(2) {
        if pair[0] == pair[1] {
            return Err(INVALID);
        }
        if pair[0] < pair[1] {
            if wrapped {
                return Err(INVALID);
            }
            wrapped = true;
        }
    }
    // Compare the endpoints directly. Adding all gaps can round a span
    // of exactly half a lap down and accept an ambiguous order.
    let end_difference = progress[0] - progress[progress.len() - 1];
    let valid = if wrapped {
        -1. < end_difference && end_difference < -0.5
    } else {
        0. < end_difference && end_difference < 0.5
    };
    if !valid {
        return Err(INVALID);
    }
    Ok(progress)
}

// A short start must reach close order in less than half a lap.
// Use the signed difference to exclude a point exactly half a lap away.
fn short_formation(start: f64, close: f64) -> bool {
    let delta = close - start;
    (0.0 < delta && delta < 0.5) || (-1.0 < delta && delta < -0.5)
}

#[test]
fn check_forward_distance_to_close_order() {
    assert!(short_formation(0.91, 0.03));
    assert!(short_formation(0.81, 0.99));
    assert!(!short_formation(0.75, 0.75));
    assert!(!short_formation(0.75, 0.25));
    assert!(!short_formation(0.25, 0.75));
    assert!(!short_formation(0.75, 0.74));
}

// Current surveys record individual values. Read the original two
// profile formats when the named fields are absent.
fn slot_and_side(car: &Value) -> Result<(usize, i32)> {
    match (
        car.get("gridSlot"),
        car.get("gridSide"),
        car.get("privateFormationState"),
    ) {
        (Some(slot), Some(side), None) => Ok((
            integer(slot)?,
            i32::try_from(integer(side)?).map_err(|_| INVALID)?,
        )),
        (None, None, Some(raw)) => Ok((
            usize::from(u16::from_le_bytes(word_at(raw, 0x1d8)?)),
            i32::from_le_bytes(word_at(raw, 0x1dc)?),
        )),
        _ => Err(INVALID),
    }
}

// The player can qualify ahead of another car. The recording has a
// stationary body for the player and explicit slot numbers for the AI.
// Keep an AI car on pole because its movement sets the close order point.
fn grid_columns(rules: &Value, ids: &[usize], player: usize) -> Result<(Vec<i32>, Value)> {
    let mut sides = Vec::<i32>::new();
    let mut body = None;
    for (index, &id) in ids.iter().enumerate() {
        let car = cars(rules)?.iter().find(|c| c["id"] == id).ok_or(INVALID)?;
        let side = if id == player {
            if body.is_some() || !car["playerGridBody"].is_object() {
                return Err(INVALID);
            }
            body = Some(car["playerGridBody"].clone());
            1 - sides.last().ok_or(INVALID)?
        } else {
            let (slot, side) = slot_and_side(car)?;
            if slot != index + 1 || !(0..=1).contains(&side) || sides.last() == Some(&side) {
                return Err(INVALID);
            }
            side
        };
        sides.push(side);
    }
    Ok((sides, body.ok_or(INVALID)?))
}

fn mode(sample: &Value, modes: &mut Vec<Value>) -> Result<Option<i32>> {
    let mut values = BTreeSet::new();
    for car in cars(sample)? {
        match (car.get("mode"), car.get("privateDriverBytes")) {
            (Some(value), None) => {
                values.insert(i32::try_from(integer(value)?).map_err(|_| INVALID)?);
            }
            (None, Some(bytes)) => {
                values.insert(i32::from_le_bytes(word_at(bytes, 0x408)?));
            }
            (None, None) => (),
            _ => return Err(INVALID),
        }
    }
    if values.len() > 1 {
        return Err(INVALID);
    }
    if let Some(&m) = values.first() {
        if modes.last().is_none_or(|p| p["mode"] != m) {
            modes.push(json!({"mode":m, "timeMs": scalar(&sample["simMs"])?}));
        }
    }
    Ok(values.first().copied())
}
fn phase_sequence(blob: &[u8], track: &str) -> Result<(Value, Vec<Value>, Vec<Value>)> {
    let mut samples = observations(blob);
    let first = samples.next().ok_or(INVALID)??;
    require_track(&first, track)?;
    let mut modes = vec![];
    mode(&first, &mut modes)?;
    let mut phases = vec![];
    let mut prev = None;
    let initial_remaining = scalar(&first["remainingMs"])?;
    // On some starts, the drivers return to mode 5 just before green.
    // Keep the observed transition only if command 2 stays in effect.
    let mut return_before_green = false;
    for sample in samples {
        let sample = sample?;
        require_track(&sample, track)?;
        let observed = mode(&sample, &mut modes)?;
        let commands = cars(&sample)?
            .iter()
            .filter(|c| c["id"] != sample["playerId"])
            .map(|c| integer(&c["aiCommand"]))
            .collect::<Result<BTreeSet<_>>>()?;
        // The race clock updates more often than the driver mode.
        // Do not apply the last mode to a sample without a mode.
        if modes.len() == 5 && observed == Some(5) {
            let remaining = scalar(&sample["remainingMs"])?;
            if prev != Some((2, false))
                || commands.len() != 1
                || !commands.contains(&2)
                || remaining != initial_remaining
            {
                return Err(INVALID);
            }
            return_before_green = true;
        }
        if commands.len() != 1 {
            continue;
        }
        let key = (
            *commands.first().unwrap(),
            scalar(&sample["remainingMs"])? < initial_remaining,
        );
        if prev != Some(key) {
            phases.push(json!({"command":key.0,"racing":key.1,"timeMs":scalar(&sample["simMs"])?}));
            prev = Some(key);
        }
    }
    let expected: &[i64] = if return_before_green {
        &[1, 2, 5, 6, 5, 1]
    } else {
        &[1, 2, 5, 6, 1]
    };
    if !modes
        .iter()
        .map(|v| v["mode"].as_i64())
        .eq(expected.iter().copied().map(Some))
        || !phases
            .iter()
            .map(|v| (v["command"].as_u64(), v["racing"].as_bool()))
            .eq([(0, false), (3, false), (2, false), (2, true)].map(|(a, b)| (Some(a), Some(b))))
    {
        return Err(INVALID);
    }
    Ok((first, phases, modes))
}

impl Reference {
    pub(crate) fn open(dir: &Path, track: &str) -> Result<Self> {
        let base = dir.join("grid-reference");
        let mut headers = reference_files::list(&base)
            .map_err(|_| INVALID)?
            .into_iter()
            .filter(|p| {
                p.file_name()
                    .and_then(|s| s.to_str())
                    .is_some_and(|s| s.ends_with("H.json"))
            });
        let h = headers.next().ok_or(INVALID)?;
        if headers.next().is_some() {
            return Err(INVALID);
        }
        let head =
            game_json(&reference_files::read(&h).map_err(|_| INVALID)?).map_err(|_| INVALID)?;
        if head["trackName"] != track || head["sessionType"] != "Race" {
            return Err(INVALID);
        }
        let prefix = h
            .file_name()
            .and_then(|s| s.to_str())
            .and_then(|s| s.strip_suffix("H.json"))
            .ok_or(INVALID)?;
        let physics_path = base.join(format!("{prefix}P.json"));
        let race_path = base.join(format!("{prefix}R.json"));
        let mut hashes = BTreeMap::new();
        let mut read = |p: &Path| -> Result<Vec<u8>> {
            let bytes = reference_files::read(p).map_err(|_| INVALID)?;
            hashes.insert(
                p.file_name()
                    .and_then(|n| n.to_str())
                    .ok_or(INVALID)?
                    .to_owned(),
                format!("{:x}", Sha256::digest(&bytes)),
            );
            Ok(bytes)
        };
        let mut physics = game_json(&read(&physics_path)?).map_err(|_| INVALID)?;
        let mut race = game_json(&read(&race_path)?).map_err(|_| INVALID)?;
        let (first, phases, modes) = phase_sequence(
            &read(&dir.join("original-grid-physics.private.jsonl.gz"))?,
            track,
        )?;
        let rules = read(&dir.join("original-formation-slot-rules.private.jsonl.gz"))?;
        let mut samples = observations(&rules);
        let first_rules = samples.next().ok_or(INVALID)??;
        require_track(&first_rules, track)?;
        if first_rules
            .get("playerId")
            .is_some_and(|v| v != &first["playerId"])
            || cars(&first_rules)?.len() != 25
        {
            return Err(INVALID);
        }
        let mut qualifying = rows(&race["sessionResults"], "results")?
            .iter()
            .filter(|s| s["sessionDef"]["sessionType"] == 4);
        let qual = qualifying.next().ok_or(INVALID)?;
        if qualifying.next().is_some() {
            return Err(INVALID);
        }
        let ids = rows(&qual["snapShot"], "leaderBoardLines")?
            .iter()
            .map(|v| integer(&v["car"]["carId"]))
            .collect::<Result<Vec<_>>>()?;
        let progress = grid_progress(&first, &ids)?;
        let entries = rows(&race["officialTiming"], "entryList")?
            .iter()
            .map(|e| {
                Ok((
                    integer(&e["carId"])?,
                    [integer(&e["raceNumber"])?, integer(&e["carModel"])?],
                ))
            })
            .collect::<Result<BTreeMap<_, _>>>()?;
        let order = ids
            .iter()
            .map(|id| entries.get(id).copied().ok_or(INVALID))
            .collect::<Result<Vec<_>>>()?;
        if entries.len() != 25 || order.iter().collect::<BTreeSet<_>>().len() != 25 {
            return Err(INVALID);
        }
        let mut close = None;
        for row in samples {
            let row = row?;
            require_track(&row, track)?;
            if row["enginePhase"] == 6 {
                let pole = cars(&row)?
                    .iter()
                    .find(|c| c["id"] == ids[0])
                    .ok_or(INVALID)?;
                close = Some(scalar(&pole["u"])?);
                break;
            }
        }
        let close_order_u = close
            .filter(|&v| v > 0. && v < 1. && short_formation(progress[0], v))
            .ok_or(INVALID)?;
        let player = integer(&first["playerId"])?;
        let (slot_sides, body) = grid_columns(&first_rules, &ids, player)?;
        let phys = physics
            .get_mut("cars")
            .and_then(Value::as_array_mut)
            .filter(|cars| cars.len() == 25)
            .ok_or(INVALID)?;
        phys.get_mut(player).ok_or(INVALID)?["body"] = body;
        let states = race
            .get_mut("carStates")
            .and_then(Value::as_array_mut)
            .ok_or(INVALID)?;
        let mut drivers = BTreeMap::new();
        let keys = ["0x1c", "0x418", "0x90", "0xe4", "0xe8", "0x3c8"];
        for c in cars(&first)? {
            let id = integer(&c["id"])?;
            if id == player {
                continue;
            }
            let native = &c["physical"];
            let ignition_off =
                native["isEngineIgnitionOn"] == false || native["isEngineIgnitionOn"] == 0;
            if c["aiCommand"] != 0
                || !ignition_off
                || scalar(&c["speedKmh"])? > 0.2
                || rows(native, "suspBodies")?.len() != 4
            {
                return Err(INVALID);
            }
            let car = phys.get_mut(id).ok_or(INVALID)?;
            for key in [
                "body",
                "fuelTankBody",
                "suspBodies",
                "ai",
                "isEngineIgnitionOn",
            ] {
                car[key] = native.get(key).ok_or(INVALID)?.clone();
            }
            car["drivetrain"]
                .as_object_mut()
                .ok_or(INVALID)?
                .extend(native["drivetrain"].as_object().ok_or(INVALID)?.clone());
            let state = states
                .iter_mut()
                .find(|s| s["carId"] == id)
                .ok_or(INVALID)?;
            state["aiCommand"] = c["aiCommand"].clone();
            state["carCache"]["lerpSplinePosition"] = c["u"].clone();
            state["carCache"]["sessionPhase"] = 0.into();
            let mut other = c["driverFields"].as_object().ok_or(INVALID)?.clone();
            let mut operating = serde_json::Map::new();
            for key in keys {
                operating.insert(key.into(), other.remove(key).ok_or(INVALID)?);
            }
            drivers.insert(
                id,
                json!({"driverFields":operating,"steeringReference":{
                "driver":other,"controls":c["controls"],"session":first["engineSession"],
                "isSteeringEnabled":1,"simulationTime":first["simMs"]}}),
            );
        }
        if drivers.len() != 24 {
            return Err(INVALID);
        }
        let simulation_ms = scalar(&first["simMs"])?;
        race["physicsTime"] = first["simMs"].clone();
        Ok(Self {
            physics_path,
            race_path,
            physics,
            race,
            hashes,
            order,
            slot_sides,
            progress,
            drivers,
            simulation_ms,
            phases,
            modes,
            close_order_u,
        })
    }
}

/// # Safety
/// Supply a local reference folder as UTF-16 and a byte count output. The
/// caller owns the returned byte slice and must release it with the paired free.
#[no_mangle]
pub unsafe extern "C" fn bridge_race_reference(
    path: *const u16,
    len: usize,
    count: &mut usize,
) -> *mut u8 {
    *count = 0;
    if path.is_null() || !(1..=32767).contains(&len) {
        return std::ptr::null_mut();
    }
    let path = PathBuf::from(OsString::from_wide(slice::from_raw_parts(path, len)));
    let Ok(raw) = Reference::open(&path, crate::track::Circuit::Misano.name())
        .and_then(|r| serde_json::to_vec(&r).map_err(|_| INVALID))
    else {
        return std::ptr::null_mut();
    };
    *count = raw.len();
    Box::into_raw(raw.into_boxed_slice()).cast::<u8>()
}
/// # Safety
/// Return the same pointer and size produced by bridge_race_reference exactly once.
#[no_mangle]
pub unsafe extern "C" fn bridge_race_reference_free(data: *mut u8, len: usize) {
    if !data.is_null() {
        drop(Box::from_raw(std::ptr::slice_from_raw_parts_mut(data, len)));
    }
}

#[cfg(test)]
mod grid_tests {
    use super::*;

    fn sample() -> Value {
        let cars = (0..25)
            .rev()
            .map(|id| {
                let u = if id < 17 {
                    (16 - id) as f64 / 1000.
                } else {
                    1. - (id - 17) as f64 / 1000.
                };
                json!({"id":id,"u":u})
            })
            .collect::<Vec<_>>();
        json!({"cars":cars})
    }

    #[test]
    fn use_qualifying_order_across_zero() {
        let ids = (0..25).collect::<Vec<_>>();
        let progress = grid_progress(&sample(), &ids).unwrap();
        assert_eq!(&progress[15..19], &[0.001, 0., 1., 0.999]);
        let mut normal = sample();
        for (i, car) in normal["cars"]
            .as_array_mut()
            .unwrap()
            .iter_mut()
            .enumerate()
        {
            car["u"] = json!(0.8 + i as f64 / 1000.);
        }
        assert_eq!(grid_progress(&normal, &ids).unwrap()[24], 0.8);
        let mut other = ids.clone();
        other.rotate_left(1);
        assert!(grid_progress(&sample(), &other).is_err());
        for k in 0..24 {
            let mut reversed = ids.clone();
            reversed.swap(k, k + 1);
            assert!(grid_progress(&sample(), &reversed).is_err());
        }
        for bad in [json!(-0.1), json!(1.2), Value::Null] {
            let mut damaged = sample();
            damaged["cars"][2]["u"] = bad;
            assert!(grid_progress(&damaged, &ids).is_err());
        }
        let mut duplicate = sample();
        duplicate["cars"][0]["id"] = json!(1);
        assert!(grid_progress(&duplicate, &ids).is_err());
    }

    #[test]
    fn reject_a_grid_that_spans_half_a_lap() {
        let ids = (0..25).collect::<Vec<_>>();
        let mut field = sample();
        for car in field["cars"].as_array_mut().unwrap() {
            let id = integer(&car["id"]).unwrap();
            car["u"] = json!(if id == 24 {
                0.625
            } else {
                0.125 - id as f64 * 0.002
            });
        }
        assert!(grid_progress(&field, &ids).is_err());
        field["cars"][0]["u"] = json!(0.626);
        assert!(grid_progress(&field, &ids).is_ok());

        // Check the same boundary on a grid that does not cross zero.
        for car in field["cars"].as_array_mut().unwrap() {
            let id = integer(&car["id"]).unwrap();
            car["u"] = json!(0.75 - id as f64 / 48.);
        }
        assert!(grid_progress(&field, &ids).is_err());
        field["cars"][0]["u"] = json!(0.251);
        assert!(grid_progress(&field, &ids).is_ok());
        field["cars"][0]["u"] = json!(0.249);
        assert!(grid_progress(&field, &ids).is_err());
    }

    fn start_trace(steps: &[(i32, i32, u32)]) -> Vec<u8> {
        use flate2::{write::GzEncoder, Compression};
        use std::io::Write;
        let mut out = GzEncoder::new(Vec::new(), Compression::fast());
        for (i, &(mode, command, remaining)) in steps.iter().enumerate() {
            let mut sample = json!({
                "track":"monza", "playerId":0, "simMs":100*i, "remainingMs":remaining,
                "cars":[{"id":0},{"id":1,"aiCommand":command}]
            });
            if mode >= 0 { sample["cars"][1]["mode"] = json!(mode); }
            writeln!(out, "{sample}").unwrap();
        }
        out.finish().unwrap()
    }

    #[test]
    fn accept_one_return_to_formation_before_green() {
        let mut steps = vec![
            (1, 0, 1000), (1, 0, 1000), (2, 3, 1000),
            (5, 2, 1000), (6, 2, 1000), (1, 2, 900)
        ];
        let (_, phases, modes) = phase_sequence(&start_trace(&steps), "monza").unwrap();
        steps.insert(5, (5, 2, 1000));
        let (_, observed, drivers) = phase_sequence(&start_trace(&steps), "monza").unwrap();
        assert_eq!(&observed[..3], &phases[..3]);
        assert_eq!(observed[3]["timeMs"], 600.0);
        assert_eq!(&drivers[..4], &modes[..4]);
        assert_eq!(drivers[4]["mode"], 5);
        assert_eq!(drivers[5]["mode"], 1);
        for bad in [(5, 2, 950), (5, 2, 1100), (5, 3, 1000), (2, 2, 1000)] {
            steps[5] = bad;
            assert!(phase_sequence(&start_trace(&steps), "monza").is_err());
        }
        steps[5] = (5, 2, 1000);
        steps.insert(6, (-1, 2, 950));
        assert!(phase_sequence(&start_trace(&steps), "monza").is_ok());
        let mut late_command = steps.clone();
        late_command[3].1 = 3;
        late_command[4].1 = 3;
        assert!(phase_sequence(&start_trace(&late_command), "monza").is_err());
        steps[6] = (6, 2, 1000);
        assert!(phase_sequence(&start_trace(&steps), "monza").is_err());
    }

    #[test]
    fn use_the_player_grid_body_in_either_column() {
        let ids = (0..25).rev().collect::<Vec<_>>();
        for pole in [0, 1] {
            let sides = (0..25).map(|i| (i + pole) % 2).collect::<Vec<_>>();
            for place in 1..25 {
                let player = ids[place];
                let mut cars = ids.iter().enumerate().map(|(index,&id)|{
                    if id == player {
                        json!({"id":id,"playerGridBody":{"marker":id}})
                    } else {
                        json!({"id":id,"gridSlot":index+1,"gridSide":sides[index]})
                    }
                }).collect::<Vec<_>>();
                cars.reverse();
                let (columns, body) = grid_columns(&json!({"cars":cars}), &ids, player).unwrap();
                assert_eq!(columns, sides);
                assert_eq!(body["marker"], player);
            }
        }
    }

    #[test]
    fn reject_inconsistent_measurements_around_the_player() {
        let mut sample = json!({"cars":[
            {"id":2,"gridSlot":1,"gridSide":1},
            {"id":0,"playerGridBody":{}},
            {"id":1,"gridSlot":3,"gridSide":0}
        ]});
        let check = |s: &Value| grid_columns(s, &[2,0,1],0);
        assert!(check(&sample).is_err());
        sample["cars"][2]["gridSide"] = json!(1);
        assert!(check(&sample).is_ok());
        assert!(grid_columns(&sample, &[0,2,1],0).is_err());
        sample["cars"][2]["gridSlot"] = json!(2);
        assert!(check(&sample).is_err());
        sample["cars"][2]["gridSlot"] = json!(3);
        sample["cars"][1]["playerGridBody"] = Value::Null;
        assert!(check(&sample).is_err());
    }

    #[test]
    fn read_legacy_slot_side_and_mode() {
        let raw = format!("{}1200000001000000", "00".repeat(0x1d8));
        assert_eq!(
            slot_and_side(&json!({"privateFormationState":raw})).unwrap(),
            (18, 1)
        );
        let raw = format!("{}06000000", "00".repeat(0x408));
        let mut modes = Vec::new();
        mode(
            &json!({"cars":[{"privateDriverBytes":raw}],"simMs":82}),
            &mut modes,
        )
        .unwrap();
        assert_eq!(modes[0]["mode"], 6);
    }

    #[test]
    fn require_consistent_numeric_formation_records() {
        let mut modes = Vec::new();
        mode(
            &json!({"cars":[{"mode":2},{"mode":2}],"simMs":5}),
            &mut modes,
        )
        .unwrap();
        assert_eq!(modes[0]["mode"], 2);
        assert!(mode(
            &json!({"cars":[{"mode":2},{"mode":5}],"simMs":6}),
            &mut modes
        )
        .is_err());
        assert!(mode(
            &json!({"cars":[{"mode":5,"privateDriverBytes":""}],"simMs":6}),
            &mut modes
        )
        .is_err());
        assert_eq!(
            slot_and_side(&json!({"gridSlot":18,"gridSide":0})).unwrap(),
            (18, 0)
        );
        assert!(slot_and_side(&json!({"gridSlot":18})).is_err());
        assert!(
            slot_and_side(&json!({"gridSlot":18,"gridSide":0,"privateFormationState":""})).is_err()
        );
    }

    #[test]
    #[ignore = "Requires a private race checkpoint and two start measurements"]
    fn check_recorded_start() {
        let root = PathBuf::from(std::env::var_os("ACC_BOT_TEST_RACE").unwrap());
        let id = std::env::var("ACC_BOT_TEST_CIRCUIT").unwrap();
        let track = crate::track::Circuit::from_id(&id).unwrap();
        let r = Reference::open(&root, track.name()).expect("Check the race start");
        assert_eq!(r.order.len(), 25);
        assert_eq!(r.slot_sides.len(), 25);
        assert_eq!(r.progress.len(), 25);
        assert_eq!(r.drivers.len(), 24);
        println!(
            "{} checked {} positions, {} driver modes and {} phases",
            id,
            r.order.len(),
            r.modes.len(),
            r.phases.len()
        );
    }
}
