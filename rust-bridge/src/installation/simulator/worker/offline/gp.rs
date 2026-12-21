//! Opt-in cold start with the prepared Nürburgring GP profile.
//! The test runs the numerical world locally. It creates no peers or sockets.
use super::{dist, verify_fixture, Circuit, Crossing, Simulator, OFFLINE_WORLD};
use crate::{
    reference_files,
    schedule::{Schedule, Session},
};
use serde_json::Value;
use std::{
    env,
    path::{Path, PathBuf},
    time::Instant,
};

const FIELD: usize = 24;
type Position = [f64; 3];

fn checkpoint(folder: &Path) -> PathBuf {
    let mut files = reference_files::list(folder.join("checkpoint"))
        .expect("Read the checkpoint folder")
        .into_iter()
        .filter(|p| {
            reference_files::is_file(p)
                && p.file_name()
                    .and_then(|name| name.to_str())
                    .and_then(|name| name.strip_suffix("P.json"))
                    .is_some_and(|s| !s.is_empty() && s.bytes().all(|b| b.is_ascii_digit()))
        });
    let file = files.next().expect("Missing numbered physics checkpoint");
    assert!(files.next().is_none(), "More than one physics checkpoint");
    file
}

fn cold_world(root: &Path) -> Box<Simulator> {
    let game = PathBuf::from(env::var_os("ACC_BOT_TEST_GAME").expect("Set ACC_BOT_TEST_GAME"));
    let baseline = checkpoint(root);
    let early = checkpoint(&root.join("session-start"));
    let rolling = checkpoint(&root.join("flying"));
    let scene = root.join("nurburgring.private.json.gz");
    let track = Circuit::Nurburgring;
    let hashes = verify_fixture(
        track,
        root.to_owned(),
        baseline.clone(),
        early.clone(),
        rolling.clone(),
        &scene,
    )
    .expect("Check the GP profile");
    let mut world =
        Simulator::for_circuit(&game, track).expect("Open the installed numerical runtime");
    world
        .scene_for_profile(&scene, Some(&hashes))
        .expect("Load the measured GP scene");
    let ids: Vec<_> = world.models.keys().copied().collect();
    assert_eq!(ids.len(), FIELD);
    for &id in &ids {
        world
            .construct_driver(id)
            .expect("Construct all GP drivers");
    }
    world
        .restore_field(&rolling)
        .expect("Restore the qualifying field");
    world
        .profile_garages(&baseline, &early)
        .expect("Resolve the pit starts");
    world
        .open_grid(&root.join("race-start"))
        .expect("Load the race grid");
    world.timing(&rolling).expect("Load the three sector lines");
    world
        .accelerate()
        .expect("Enable Windows Hypervisor Platform");
    world
        .prepare_governor()
        .expect("Prepare formation controls");
    for _ in 0..160 {
        world.step().expect("Warm up the complete field");
    }
    let start = Instant::now();
    for _ in 0..800 {
        world.step().expect("Advance the complete field");
    }
    // Host load can change the measured rate. Only the live worker enforces a minimum.
    eprintln!(
        "GP preflight with {FIELD} cars reached {:.1} Hz",
        800. / start.elapsed().as_secs_f64()
    );
    for id in ids {
        world
            .set_member(id, false)
            .expect("Suspend the rolling field");
    }
    world
}

fn sample(world: &mut Simulator, id: i32) -> Position {
    let position = world.position(id).expect("Read the car position");
    assert!(position.iter().all(|x| x.is_finite()));
    let mut crossings = [Crossing::default(); 3];
    let mut location = 0;
    let n = world
        .timing_sample(id, &mut crossings, &mut location)
        .expect("Measure the car");
    assert!(n <= crossings.len() && location <= 2);
    position
}

fn pit_position(world: &mut Simulator, id: i32, slot: usize, boxes: &[Position]) -> Position {
    world
        .park(id, slot)
        .expect("Place the car in its assigned box");
    world.set_member(id, true).expect("Activate the car");
    let p = sample(world, id);
    assert!(
        dist(p, boxes[slot - 1]) < 0.001,
        "Assigned pit position differs by at least 1 mm"
    );
    p
}

fn pit_session(world: &mut Simulator, ids: &[i32], boxes: &[Position], practice: bool) {
    // Rotate and reverse the assignments so the two sessions cover all 25 boxes.
    let mut positions = Vec::with_capacity(FIELD);
    for (i, &id) in ids.iter().enumerate() {
        let slot = if practice { i + 2 } else { FIELD - i };
        let p = pit_position(world, id, slot, boxes);
        assert!(positions.iter().all(|&q| dist(p, q) > 1.));
        positions.push(p);
    }
    // Release three separated cars with the same delay and spacing as the worker.
    let departures = [0, 8, 16];
    for tick in 0..5600 {
        for (offset, &i) in departures.iter().enumerate() {
            if tick == 140 + 1200 * offset {
                world.depart(ids[i]).expect("Leave the assigned pit");
            }
        }
        world.step().expect("Advance the pit session");
    }
    for (i, &id) in ids.iter().enumerate() {
        let p = sample(world, id);
        if departures.contains(&i) {
            assert!(
                dist(p, positions[i]) > 2.,
                "A released car stayed in its box"
            );
        }
        if practice {
            world
                .set_member(id, false)
                .expect("End the practice assignment");
        }
    }
}

#[test]
#[ignore = "Requires ACC_BOT_TEST_GAME, ACC_BOT_TEST_GP_PROFILE and Windows Hypervisor Platform"]
fn cold_start_practice_qualifying_and_grid() {
    let _guard = OFFLINE_WORLD.lock().unwrap_or_else(|e| e.into_inner());
    let root =
        PathBuf::from(env::var_os("ACC_BOT_TEST_GP_PROFILE").expect("Set ACC_BOT_TEST_GP_PROFILE"));
    let mut world = cold_world(&root);
    let ids: Vec<_> = world.drivers.keys().copied().collect();
    assert_eq!(ids.len(), FIELD);
    let index: Value = serde_json::from_slice(
        &reference_files::read(root.join("pit-starts.private.json")).unwrap(),
    )
    .unwrap();
    let boxes: Vec<Position> = index["pitSlots"]
        .as_array()
        .unwrap()
        .iter()
        .map(|row| serde_json::from_value(row["position"].clone()).unwrap())
        .collect();
    assert_eq!(boxes.len(), FIELD + 1);

    // Use synthetic local session windows. Practice and qualifying share the pit path.
    let mut session = Session::default();
    for (index, kind) in [(0, 0), (1, 4), (2, 10)] {
        session.update(Schedule {
            index,
            kind,
            present: 127,
            bounds: [0., 1500., 3000., 31000., 90000., 95000., 99000.],
        });
        assert!(session.accepts(32000., None, kind == 10));
        if kind != 10 {
            pit_session(&mut world, &ids, &boxes, kind == 0);
        }
    }
    let mut grid = Vec::with_capacity(FIELD);
    for (i, &id) in ids.iter().enumerate() {
        let slot = if i + 1 == FIELD { FIELD + 1 } else { i + 1 };
        world
            .place_on_grid(id, slot)
            .expect("Place the car on the grid");
        let p = sample(&mut world, id);
        assert!(grid.iter().all(|&q| dist(p, q) > 2.));
        grid.push(p);
    }
    // Exercise hold, release, close order and green without waiting on a server clock.
    for (stamp, pole, ticks) in [
        (1000., 0.8, 0),
        (2000., 0.8, 40),
        (20000., 0.8, 0),
        (30000., 0.99, 0),
        (31000., 0.99, 3200),
    ] {
        world
            .start_phase(session.schedule.phase(stamp), stamp, pole)
            .expect("Update formation");
        for _ in 0..ticks {
            world.step().expect("Advance the start");
        }
    }
    for (&id, old) in ids.iter().zip(grid) {
        assert!(
            dist(sample(&mut world, id), old) > 1.,
            "A car did not start after green"
        );
    }
    world.end_grid().expect("End the race");
    for (i, &id) in ids.iter().enumerate() {
        pit_position(&mut world, id, i + 1, &boxes);
    }
}
