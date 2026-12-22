//! Private, data-only checks. Never open the game, start a simulator or join a server.
use super::*;
use crate::{race_reference::Grid, track::scene};
use serde_json::json;
use std::{collections::BTreeSet, env};

fn path(key: &str) -> PathBuf {
    PathBuf::from(env::var_os(key).expect("Set a private test input"))
}
fn save(folder: &Path) -> PathBuf {
    let paths = fs::read_dir(folder.join("checkpoint"))
        .unwrap()
        .map(|e| e.unwrap().path())
        .filter(|p| p.file_name().unwrap().to_string_lossy().ends_with("P.json"))
        .collect::<Vec<_>>();
    assert_eq!(paths.len(), 1);
    paths.into_iter().next().unwrap()
}

#[test]
#[ignore = "Requires a moving qualifying save with three measured gates"]
fn measured_sector_gates() {
    let root = path("ACC_BOT_TEST_QUALIFYING");
    let name = env::var("ACC_BOT_TEST_CIRCUIT").expect("Circuit ID");
    let circuit = Circuit::ALL.into_iter().find(|c| c.name() == name).unwrap();
    let file = save(&root.join("flying"));
    let gates = timing::gates(&file, Some(circuit)).expect("Check all three gates");
    assert_eq!(timing::gates(&file, None).unwrap(), gates);
    assert!(crate::clock::Clock::new(gates, 1000.).is_some());
    println!("{} measured gates {gates:?}", circuit.name());
}

#[test]
fn qualifying_headers_require_canonical_circuit_ids() {
    let header = |id: &str| json!({"trackName":id, "sessionType":"Qualifying"});
    for circuit in Circuit::ALL {
        assert_eq!(
            qualifying_circuit(&header(circuit.name())).unwrap(),
            circuit
        );
        assert_eq!(
            serde_json::from_value::<Circuit>(Json::from(circuit.name())).unwrap(),
            circuit
        );
        assert_eq!(serde_json::to_value(circuit).unwrap(), circuit.name());
    }
    for other in ["", "Misano", "nordschleife", "../misano", "unknown"] {
        assert!(qualifying_circuit(&header(other)).is_err());
        assert!(serde_json::from_value::<Circuit>(Json::from(other)).is_err());
    }
    let mut race = header("spa");
    race["sessionType"] = Json::from("Race");
    assert!(qualifying_circuit(&race).is_err());
}

#[test]
fn prepared_profile_requires_the_selected_scene_and_manifest() {
    let root = env::temp_dir().join(format!("driver-profile-{}", std::process::id()));
    fs::create_dir(&root).unwrap();
    let mut hashes = json!({});
    let write = |name: &str| {
        let path = root.join(name);
        fs::create_dir_all(path.parent().unwrap()).unwrap();
        fs::write(path, name).unwrap();
        json!(format!("{:x}", Sha256::digest(name)))
    };
    for file in [
        "checkpoint/1P.json",
        "checkpoint/1R.json",
        "flying/checkpoint/2P.json",
        "flying/checkpoint/2R.json",
        "garage.private.json",
        "pit-starts.private.json",
        "race-start/original-grid-physics.private.jsonl.gz",
        "race-start/original-formation-slot-rules.private.jsonl.gz",
    ] {
        hashes[file] = write(file);
    }
    for circuit in Circuit::ALL {
        if circuit == Circuit::Misano {
            continue;
        }
        let cache = circuit.cache();
        let scene = root.join(&cache);
        let mut files = hashes.clone();
        files[&cache] = write(&cache);
        let manifest = |track: Circuit| {
            fs::write(
                root.join("provenance.private.json"),
                json!({"version":1,"track":track,"profileSha256":files}).to_string(),
            )
            .unwrap();
        };
        let verify = |path| {
            worker::verify_fixture(
                circuit,
                root.clone(),
                root.join("checkpoint/1P.json"),
                root.join("session-start/checkpoint/3P.json"),
                root.join("flying/checkpoint/2P.json"),
                path,
            )
        };
        manifest(Circuit::Misano);
        assert!(verify(&scene).is_err());
        manifest(circuit);
        verify(&scene).unwrap();
        let copy = root.join("copy.private.json.gz");
        fs::copy(&scene, &copy).unwrap();
        assert!(verify(&copy).is_err());
        fs::write(&scene, "different scene").unwrap();
        assert!(verify(&scene).is_err());
    }
    fs::remove_dir_all(root).unwrap();
}

#[test]
#[ignore = "Requires existing private GP and Misano data only"]
fn both_profiles_support_all_pit_and_race_placements() {
    let gp = path("ACC_BOT_TEST_GP_PROFILE");
    let sources = check_profiles([
        (
            Circuit::Nurburgring,
            gp.clone(),
            gp.join(Circuit::Nurburgring.cache()),
        ),
        (
            Circuit::Misano,
            path("ACC_BOT_TEST_MISANO_PROFILE"),
            path("ACC_BOT_TEST_MISANO_SCENE"),
        ),
    ]);
    // In these two reference sets, only four GP drivers needed the earlier save.
    assert_eq!(sources[&Circuit::Nurburgring], 4);
    assert_eq!(sources[&Circuit::Misano], 0);
}

#[test]
#[ignore = "Requires ACC_BOT_TEST_PROFILE with one complete circuit folder"]
fn selected_circuit_supports_all_pit_and_race_placements() {
    let root = path("ACC_BOT_TEST_PROFILE");
    let circuit = root
        .file_name()
        .and_then(|name| name.to_str())
        .and_then(Circuit::from_id)
        .expect("Use a circuit ID for the profile directory");
    let scene = root.join(circuit.cache());
    check_profiles([(circuit, root, scene)]);
}

#[test]
#[ignore = "Requires ACC_BOT_TEST_PROFILES with all 25 private circuit folders"]
fn all_circuits_support_all_pit_and_race_placements() {
    let profiles = path("ACC_BOT_TEST_PROFILES");
    let sources = check_profiles(Circuit::ALL.map(|circuit| {
        let root = profiles.join(circuit.name());
        let scene = root.join(circuit.cache());
        (circuit, root, scene)
    }));
    assert_eq!(sources.len(), Circuit::ALL.len());
}

fn check_profiles(
    profiles: impl IntoIterator<Item = (Circuit, PathBuf, PathBuf)>,
) -> BTreeMap<Circuit, usize> {
    let mut early_drivers = BTreeMap::new();
    for (circuit, root, scene) in profiles {
        let other = match circuit {
            Circuit::Misano => Circuit::Nurburgring,
            Circuit::Nurburgring => Circuit::Nurburgring24h,
            _ => Circuit::Misano,
        };
        let baseline = save(&root);
        let flying = save(&root.join("flying"));
        let early = if circuit != Circuit::Misano {
            save(&root.join("session-start"))
        } else {
            baseline.clone()
        };
        let hashes = worker::verify_fixture(
            circuit,
            root.clone(),
            baseline.clone(),
            early.clone(),
            flying.clone(),
            &scene,
        )
        .expect("Profile metadata");
        let mut base = Saved::load(&baseline, circuit).expect("Baseline");
        let rolling = Saved::load(&flying, circuit).expect("Rolling");
        assert!(Saved::load(&baseline, other).is_err());
        assert!(timing::gates(&flying, Some(other)).is_err());
        if circuit != Circuit::Misano {
            assert!(pits::Starts::load(&base, &baseline, &baseline).is_err());
            base.pits = Some(Box::new(
                pits::Starts::load(&base, &baseline, &early).expect("Pit index"),
            ));
        }
        assert!(scene::read(&scene, other, Some(&hashes)).is_err());
        let mut stale = hashes.clone();
        stale.swap(0, 2);
        assert!(scene::read(&scene, circuit, Some(&stale)).is_err());
        let mut cache = scene::read(&scene, circuit, Some(&hashes))
            .expect("Typed cache, build and checkpoint identities");
        let (lines, extra) = cache
            .take_timing()
            .expect("Check the practice measurements");
        let gates = timing::gates_with_extra(&flying, Some(circuit), extra.as_ref())
            .expect("All three timing gates");
        assert_eq!(
            timing::gates_with_extra(&flying, None, extra.as_ref()).unwrap(),
            gates
        );
        crate::track::crossings::resolve(gates, lines).expect("Check each sector");
        let race = root.join("race-start");
        assert!(Grid::open(&race, &scene, other).is_err());
        let grid = Grid::open(&race, &scene, circuit).expect("Grid frames");
        assert_eq!(cache.models().len(), 24);
        let mut sources = 0;
        let mut assigned = BTreeSet::new();
        for m in cache.models().values() {
            crate::model::check_parameters(m).expect("Measured vehicle parameters");
            rolling.car(m, None).expect("Rolling vehicle");
            assert!(base.car(m, Some(0)).is_err());
            assert!(base.car(m, Some(26)).is_err());
            let key = [
                m["raceNumber"].as_u64().unwrap() as usize,
                m["carModel"].as_u64().unwrap() as usize,
            ];
            for slot in 1..=25 {
                let (saved, sample, progress, source) =
                    base.car(m, Some(slot)).expect("Assigned box");
                if slot == 1 && !std::ptr::eq(source, &base) {
                    sources += 1;
                }
                assert_eq!(sample["raceNumber"], m["raceNumber"]);
                assert_eq!(sample["carModel"], m["carModel"]);
                assert!(progress.is_finite());
                let p = crate::garage::position(&saved["body"]).unwrap();
                assigned.insert((
                    slot,
                    p.map(|v| (v * 1000.).round() as i64),
                    progress.to_bits(),
                ));
                grid.starting_car(key, slot).expect("Assigned race slot");
            }
        }
        assert_eq!(assigned.len(), 25);
        early_drivers.insert(circuit, sources);
        println!(
            "{} checked 600 pit and 600 grid assignments",
            circuit.name()
        );
    }
    early_drivers
}
