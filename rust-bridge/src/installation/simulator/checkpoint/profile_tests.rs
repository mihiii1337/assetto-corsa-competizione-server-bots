//! Private, data-only checks. Never open the game, start a simulator or join a server.
use super::*;
use crate::{race_reference::Grid, track::scene};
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
fn only_two_measured_circuit_ids_are_valid() {
    for circuit in [Circuit::Misano, Circuit::Nurburgring] {
        assert_eq!(
            serde_json::from_value::<Circuit>(Json::from(circuit.name())).unwrap(),
            circuit
        );
        assert_eq!(serde_json::to_value(circuit).unwrap(), circuit.name());
    }
    for other in ["", "Misano", "nurburgring_24h", "../misano", "monza"] {
        assert!(serde_json::from_value::<Circuit>(Json::from(other)).is_err());
    }
}

#[test]
#[ignore = "Requires existing private GP and Misano data only"]
fn both_profiles_support_all_pit_and_race_placements() {
    let gp = path("ACC_BOT_TEST_GP_PROFILE");
    for (circuit, other, root, scene) in [
        (
            Circuit::Nurburgring,
            Circuit::Misano,
            gp.clone(),
            gp.join("nurburgring.private.json.gz"),
        ),
        (
            Circuit::Misano,
            Circuit::Nurburgring,
            path("ACC_BOT_TEST_MISANO_PROFILE"),
            path("ACC_BOT_TEST_MISANO_SCENE"),
        ),
    ] {
        let baseline = save(&root);
        let flying = save(&root.join("flying"));
        let early = if circuit == Circuit::Nurburgring {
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
        assert!(timing::gates(&flying, other.name()).is_err());
        timing::gates(&flying, circuit.name()).expect("All three timing gates");
        if circuit == Circuit::Nurburgring {
            assert!(pits::Starts::load(&base, &baseline, &baseline).is_err());
            base.pits = Some(Box::new(
                pits::Starts::load(&base, &baseline, &early).expect("Pit index"),
            ));
        }
        assert!(scene::read(&scene, other, Some(&hashes)).is_err());
        let mut stale = hashes.clone();
        stale.swap(0, 2);
        assert!(scene::read(&scene, circuit, Some(&stale)).is_err());
        let cache = scene::read(&scene, circuit, Some(&hashes))
            .expect("Typed cache, build and checkpoint identities");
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
        assert_eq!(
            sources,
            if circuit == Circuit::Nurburgring {
                4
            } else {
                0
            }
        );
        println!(
            "{} checked 600 pit and 600 grid assignments",
            circuit.name()
        );
    }
}
