//! Local preparation only. Read measured saves and check the result with the driver loader.
use super::*;
use std::{env, io::Write};

fn input(key: &str) -> PathBuf {
    env::var_os(key)
        .filter(|v| !v.is_empty())
        .unwrap_or_else(|| panic!("Set {key}"))
        .into()
}

fn checkpoint(root: &Path, folder: &str) -> (PathBuf, Files, Circuit) {
    let mut saves = fs::read_dir(root.join(folder))
        .expect("Read the checkpoint folder")
        .map(|entry| entry.unwrap().path())
        .filter(|path| {
            path.is_file()
                && path
                    .file_name()
                    .and_then(|n| n.to_str())
                    .and_then(|n| n.strip_suffix("P.json"))
                    .is_some_and(|n| !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()))
        });
    let file = saves
        .next()
        .unwrap_or_else(|| panic!("Missing physics save in {folder}"));
    assert!(saves.next().is_none(), "Multiple physics saves in {folder}");
    let name = file.file_name().unwrap().to_str().unwrap();
    let prefix = name.strip_suffix("P.json").unwrap();
    let race = format!("{prefix}R.json");
    let header = read(file.with_file_name(format!("{prefix}H.json"))).expect("Read save header");
    let circuit = qualifying_circuit(&game_json(&header).expect("Parse save header"))
        .expect("Use a qualifying save from a supported circuit");
    let hash = |p| format!("{:x}", Sha256::digest(read(p).expect("Read save")));
    let files = Files {
        physics: format!("{folder}/{name}"),
        race: format!("{folder}/{race}"),
        physics_sha256: hash(file.as_path()),
        race_sha256: hash(&file.with_file_name(race)),
    };
    (file, files, circuit)
}

fn at_box(save: &Saved, id: i32, position: [f64; 3]) -> bool {
    save.body(id)
        .ok()
        .and_then(|car| crate::garage::position(&car["body"]))
        .is_some_and(|p| distance(p, position) <= BOX_TOLERANCE_M)
}

// A car can be stationary after the driver has already received the departure command.
// Use its position for the box, but require a waiting driver for the launch state.
fn observations(base: &Saved, early: &Saved, mut map: Map) -> (Vec<Driver>, Vec<Slot>) {
    map.cars.sort_by_key(|g| g.id);
    let sources = [(Source::Baseline, base), (Source::Early, early)];
    let mut drivers = Vec::new();
    let mut slots = Vec::new();
    for garage in map.cars {
        let id = i32::try_from(garage.id).expect("Invalid garage ID");
        let position = garage.xyz_m;
        if let Some(driver) = base.drivers["cars"].get(id.to_string()) {
            let race_number = integer(&driver["raceNumber"]).expect("Missing race number");
            let car_model = integer(&driver["carModel"]).expect("Missing car model");
            let (source_set, source_car_id) = sources
                .iter()
                .find_map(|&(set, save)| {
                    let &owner = save.entries.get(&(race_number, car_model))?;
                    (save.waiting(owner).is_ok() && at_box(save, owner, position))
                        .then_some((set, owner))
                })
                .unwrap_or_else(|| panic!("No waiting driver in garage {id}"));
            drivers.push(Driver {
                baseline_car_id: id,
                race_number,
                car_model,
                source_set,
                source_car_id,
            });
        }
        let slot = sources
            .iter()
            .find_map(|&(set, save)| {
                let mut matches = save.states.keys().copied().filter(|&owner| {
                    save.stationary(owner).is_ok() && at_box(save, owner, position)
                });
                let owner = matches.next()?;
                assert!(matches.next().is_none(), "Multiple cars in garage {id}");
                let progress = save
                    .progress(owner)
                    .ok()
                    .filter(|p| (0. ..=1.).contains(p))?;
                Some(Slot {
                    slot: garage.id + 1,
                    garage_car_id: garage.id,
                    position,
                    progress,
                    source_set: set,
                    source_car_id: owner,
                })
            })
            .unwrap_or_else(|| panic!("No stationary observation for garage {id}"));
        slots.push(slot);
    }
    (drivers, slots)
}

fn build(root: &Path) -> Vec<u8> {
    let (file, baseline, track) = checkpoint(root, "checkpoint");
    assert_ne!(track, Circuit::Misano, "Misano uses its single checkpoint");
    let (start, early, circuit) = checkpoint(root, "session-start/checkpoint");
    assert_eq!(track, circuit, "Mixed qualifying circuits");
    let base = Saved::load(&file, track).expect("Check the baseline and its driver hashes");
    let (physics, race) = early
        .read(root, &start, "session-start/checkpoint", track)
        .expect("Read the early qualifying save");
    let saved = Saved::from_parts(track, physics, race, Json::Null).expect("Read the early roster");
    let garage = read(root.join("garage.private.json")).expect("Read measured garage positions");
    let (drivers, pit_slots) = observations(
        &base,
        &saved,
        serde_json::from_slice(&garage).expect("Read garage map"),
    );
    let index = Index {
        version: 1,
        track,
        baseline,
        early,
        drivers,
        pit_slots,
    };
    let bytes = serde_json::to_vec(&index).unwrap();
    Starts::from_index(&base, &file, &start, &bytes).expect("Validate all pit references");
    bytes
}

#[test]
fn stationary_box_can_use_a_different_save_than_its_waiting_driver() {
    use serde_json::json;
    let sample = |command, progress: f64| {
        let physics = json!({"cars":[{
            "body":{"velocity":{"x":0,"y":0,"z":0},"matrix":{"position":{"x":2,"y":4,"z":6}}},
            "ai":{"currentSpline":1},"isEngineIgnitionOn":false
        }]});
        let race = json!({
            "officialTiming":{"entryList":[{"carId":0,"raceNumber":7,"carModel":3}]},
            "carStates":[{"carId":0,"aiCommand":command,"carCache":{"lerpSplinePosition":progress}}]
        });
        let drivers = json!({"cars":{"0":{"carId":0,"raceNumber":7,"carModel":3}}});
        Saved::from_parts(Circuit::Spa, physics, race, drivers).unwrap()
    };
    let map = Map {
        cars: vec![Garage {
            id: 0,
            xyz_m: [2., 4., 6.],
        }],
    };
    let (drivers, slots) = observations(&sample(0, 0.1), &sample(4, 0.2), map);
    assert!(drivers[0].source_set == Source::Early);
    assert!(slots[0].source_set == Source::Baseline);
    assert_eq!(slots[0].progress, 0.1);
}

#[test]
#[ignore = "Set ACC_BOT_PIT_PROFILE and ACC_BOT_PIT_OUTPUT to a private profile and a new file"]
fn build_measured_pit_index() {
    let output = input("ACC_BOT_PIT_OUTPUT");
    let bytes = build(&input("ACC_BOT_PIT_PROFILE"));
    let mut file = fs::File::create_new(output).expect("Select a new output file");
    file.write_all(&bytes).expect("Write the pit index");
    file.sync_all().expect("Save the pit index");
}

#[test]
#[ignore = "Requires ACC_BOT_TEST_GP_PROFILE with the original measured pit index"]
fn derived_gp_index_matches_measured_reference() {
    let root = input("ACC_BOT_TEST_GP_PROFILE");
    let index: Json = serde_json::from_slice(&build(&root)).unwrap();
    let original: Json =
        serde_json::from_slice(&read(root.join("pit-starts.private.json")).unwrap()).unwrap();
    for key in [
        "version", "track", "baseline", "early", "drivers", "pitSlots",
    ] {
        assert!(
            index[key] == original[key],
            "Different {key} in the derived pit index"
        );
    }
}
