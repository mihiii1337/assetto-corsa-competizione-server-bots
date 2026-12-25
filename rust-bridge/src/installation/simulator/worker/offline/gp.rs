//! Opt-in cold start with a prepared local circuit profile.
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

mod contacts;
type FollowBytes = [u8; std::mem::size_of::<[crate::spacing::Follow; 25]>()];
mod departures;
mod packed;
mod race_lap;
mod race_recovery;
mod signals;

use super::super::lap_sample_due;

const FIELD: usize = 24;
type Position = [f64; 3];

fn report_contact(car: impl std::fmt::Display, issue: &crate::clock::LapIssue) {
    let step = issue.tick;
    if let Some(sample) = issue.limit_sample {
        eprintln!(
            "First limit sample for car {car} at step {step}: {}",
            serde_json::to_string(&sample).unwrap()
        );
    }
    if let Some(sample) = issue.missing_surface {
        eprintln!(
            "Missing surface for car {car} at step {step}: {}",
            serde_json::to_string(&sample).unwrap()
        );
    }
    if let Some(sample) = issue.low_load {
        eprintln!(
            "Low load for car {car} at step {step}: {}",
            serde_json::to_string(&sample).unwrap()
        );
    }
    if let Some(span) = issue.limit_interval {
        eprintln!(
            "First failed interval for car {car} at step {step}: {}",
            serde_json::to_string(&span).unwrap()
        );
    }
}

// Allow for an out lap and a timed lap.
// The grid can be beyond the timing line when the cars get the green signal.
#[derive(Debug, PartialEq, Eq)]
struct LapLimits {
    solo_s: u32,
    qualifying_s: u32,
    race_s: u32,
}

fn lap_limits(track: Circuit) -> LapLimits {
    let solo_s = if track == Circuit::Nurburgring24h {
        1500
    } else {
        600
    };
    LapLimits {
        solo_s,
        // Keep 72 s for the releases and 50 s for traffic.
        qualifying_s: 72 + solo_s + 50,
        race_s: solo_s.max(1200),
    }
}

#[test]
fn allow_two_long_laps_only_on_the_24_hour_circuit() {
    for track in Circuit::ALL {
        let limits = lap_limits(track);
        let times = (limits.solo_s, limits.qualifying_s, limits.race_s);
        if track == Circuit::Nurburgring24h {
            assert_eq!(times, (1500, 1622, 1500));
        } else {
            assert_eq!(times, (600, 722, 1200), "{track:?}");
        }
    }
}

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

fn cold_world(root: &Path, track: Circuit) -> Box<Simulator> {
    let game = PathBuf::from(env::var_os("ACC_BOT_TEST_GAME").expect("Set ACC_BOT_TEST_GAME"));
    let baseline = checkpoint(root);
    let early = if track == Circuit::Misano {
        // The worker uses one checkpoint for both garage states on this circuit.
        baseline.clone()
    } else {
        checkpoint(&root.join("session-start"))
    };
    let rolling = checkpoint(&root.join("flying"));
    let scene = root.join(track.cache());
    let hashes = verify_fixture(
        track,
        root.to_owned(),
        baseline.clone(),
        early.clone(),
        rolling.clone(),
        &scene,
    )
    .expect("Check the circuit profile");
    let mut world = super::open_world(
        &game,
        track,
        root,
        &scene,
        &hashes,
        |_, _| Ok(true),
        || false,
    )
    .expect("Open the measured world")
    .expect("The offline test always continues");
    let ids: Vec<_> = world.models.keys().copied().collect();
    assert_eq!(ids.len(), FIELD);
    let mut preflight = crate::installation::simulator::preflight::Preflight::default();
    for &id in &ids {
        world
            .build_driver(id, Some(&mut preflight))
            .unwrap_or_else(|code| panic!("Cannot construct driver {id}: {code}"));
    }
    world
        .restore_field(&rolling)
        .expect("Restore the qualifying field");
    world
        .profile_garages(&baseline, &early)
        .expect("Resolve the pit starts");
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
        "{track:?} preflight with {FIELD} cars reached {:.1} Hz",
        800. / start.elapsed().as_secs_f64()
    );
    preflight
        .finish(&mut world)
        .expect("Prepare session drivers");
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
    assert_eq!(
        world.lap_start(id),
        None,
        "Clear the clock when the car parks"
    );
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
    check_start(&root, Circuit::Nurburgring, Order::Assigned, quick_start);
}

#[test]
#[ignore = "Requires ACC_BOT_TEST_GAME, a local profile or pack and Windows Hypervisor Platform"]
fn measured_circuit_start() {
    let _guard = OFFLINE_WORLD.lock().unwrap_or_else(|e| e.into_inner());
    let (root, track) = measured_profile();
    check_start(&root, track, Order::Assigned, measured_start::<0, false>);
}

#[test]
#[ignore = "Requires ACC_BOT_TEST_GAME, a local Austin profile or pack and Windows Hypervisor Platform"]
fn hold_the_grid_after_a_rolling_session() {
    let _guard = OFFLINE_WORLD.lock().unwrap_or_else(|e| e.into_inner());
    let (root, track) = measured_profile();
    assert_eq!(track, Circuit::Cota);
    let mut world = cold_world(&root, track);
    let mut ids: Vec<_> = world.models.keys().copied().collect();
    ids.sort_unstable();
    ids.truncate(15);
    for (i, &id) in ids.iter().enumerate() {
        world.park(id, i + 1).unwrap();
        world.set_member(id, true).unwrap();
    }
    world
        .adapters
        .as_ref()
        .unwrap()
        .limit(&world.g, 70.)
        .unwrap();
    for round in 0..2 {
        let now = world.epoch.unwrap() + world.tick as f64 * 2.5;
        let mut grid = Vec::new();
        for (i, &id) in ids.iter().enumerate() {
            // Assign the last cars after the first wait command.
            if i == 10 {
                world.start_phase(1, now, 0.9).unwrap();
            }
            world.place_on_grid(id, i + 4).unwrap();
            grid.push((id, world.position(id).unwrap()));
        }
        world.start_phase(1, now, 0.9).unwrap();
        let mut max_m = 0.0_f64;
        for _ in 0..3200 {
            world.step().unwrap();
            if lap_sample_due(world.tick) {
                for &(id, initial) in &grid {
                    let [x, _, z] = sample(&mut world, id);
                    let distance = (x - initial[0]).hypot(z - initial[2]);
                    assert!(distance.is_finite());
                    max_m = max_m.max(distance);
                }
            }
        }
        eprintln!("Grid {round}, maximum movement {max_m:.4} m");
        // Allow the tyres and the suspension to settle on the road.
        assert!(max_m < 0.2);
        world.start_phase(2, now + 8000., 0.9).unwrap();
        for _ in 0..400 {
            world.step().unwrap();
        }
        for tick in 0..15200 {
            world
                .start_phase(3, now + 9000. + tick as f64 * 2.5, 0.9)
                .unwrap();
            world.step().unwrap();
        }
        for (id, initial) in grid {
            assert!(
                dist(world.position(id).unwrap(), initial) > 5.,
                "Car {id} did not start"
            );
        }
        world.end_grid().unwrap();
    }
}

#[test]
#[ignore = "Requires ACC_BOT_TEST_GAME, a local Austin profile or pack and Windows Hypervisor Platform"]
fn leave_the_pit_while_other_cars_wait_on_the_grid() {
    let _guard = OFFLINE_WORLD.lock().unwrap_or_else(|e| e.into_inner());
    let (root, track) = measured_profile();
    assert_eq!(track, Circuit::Cota);
    let mut world = cold_world(&root, track);
    let brakes = |world: &Simulator| {
        world
            .adapters
            .as_ref()
            .unwrap()
            .grid_brakes(&world.g)
            .unwrap()
    };
    let mut expected = [0u8; 25];
    // Use different driver IDs, pit numbers and grid positions.
    for (id, pit, slot) in [(3, 1, 4), (24, 2, 5), (7, 3, 6)] {
        world.park(id, pit).unwrap();
        world.set_member(id, true).unwrap();
        world.place_on_grid(id, slot).unwrap();
        expected[id as usize] = 1;
    }
    let now = world.epoch.unwrap() + world.tick as f64 * 2.5;
    world.start_phase(1, now, 0.9).unwrap();
    assert_eq!(brakes(&world), expected);
    let waiting = [3, 7].map(|id| (id, world.position(id).unwrap()));
    let mut maximum = 0.0_f64;
    let mut wait = |world: &mut Simulator, expected: [u8; 25], steps: usize| {
        for _ in 0..steps {
            world.step().unwrap();
            if lap_sample_due(world.tick) {
                assert_eq!(brakes(world), expected);
                sample(world, 24);
                for (id, initial) in waiting {
                    let [x, _, z] = sample(world, id);
                    let distance = (x - initial[0]).hypot(z - initial[2]);
                    assert!(distance.is_finite());
                    maximum = maximum.max(distance);
                }
            }
        }
    };
    wait(&mut world, expected, 400);
    world.park(24, 2).unwrap();
    assert!(!world.grid_slots.contains_key(&24));
    expected[24] = 0;
    assert_eq!(brakes(&world), expected);
    let pit = world.position(24).unwrap();
    world.depart(24).unwrap();
    wait(&mut world, expected, 3200);
    let travel = dist(world.position(24).unwrap(), pit);
    eprintln!("Movement from the box {travel:.3} m, maximum on the grid {maximum:.3} m");
    assert!(travel > 2.);
    assert!(maximum < 0.2);
    world.end_grid().unwrap();
    assert_eq!(brakes(&world), [0; 25]);
}

#[test]
#[ignore = "Requires ACC_BOT_TEST_GAME, a local Austin profile or pack and Windows Hypervisor Platform"]
fn different_green_times_at_austin() {
    let _guard = OFFLINE_WORLD.lock().unwrap_or_else(|e| e.into_inner());
    let (root, track) = measured_profile();
    assert_eq!(track, Circuit::Cota);
    check_start(
        &root,
        track,
        Order::Assigned,
        |world, session, ids, grid| {
            run_start::<1, false>(world, session, ids, grid, Some(signals::Field::new))
        },
    );
}

#[test]
#[ignore = "Requires ACC_BOT_TEST_GAME, a local profile or pack and Windows Hypervisor Platform"]
fn recorded_circuit_start() {
    let _guard = OFFLINE_WORLD.lock().unwrap_or_else(|e| e.into_inner());
    let (root, track) = measured_profile();
    check_start(&root, track, Order::Recorded, measured_start::<0, false>);
}

#[test]
#[ignore = "Requires ACC_BOT_TEST_GAME, a local profile or pack and Windows Hypervisor Platform"]
fn measured_race_lap() {
    check_race::<1, false>();
}

#[test]
#[ignore = "Requires ACC_BOT_TEST_GAME, a local profile or pack and Windows Hypervisor Platform"]
fn three_race_laps() {
    check_race::<3, false>();
}

#[test]
#[ignore = "Requires ACC_BOT_TEST_GAME, a local profile or pack and Windows Hypervisor Platform"]
fn contact_free_formation() {
    check_race::<0, true>();
}

#[test]
#[ignore = "Requires ACC_BOT_TEST_GAME, a local profile or pack and Windows Hypervisor Platform"]
fn contact_free_race() {
    check_race::<3, true>();
}

fn check_race<const LAPS: u32, const CONTACTS: bool>() {
    let order = race_order(env::var_os("ACC_BOT_TEST_RACE_GRID").as_deref())
        .expect("Check ACC_BOT_TEST_RACE_GRID");
    let _guard = OFFLINE_WORLD.lock().unwrap_or_else(|e| e.into_inner());
    let (root, track) = measured_profile();
    check_start(&root, track, order, measured_start::<LAPS, CONTACTS>);
}

#[test]
#[ignore = "Requires ACC_BOT_TEST_GAME, a packed circuit and Windows Hypervisor Platform"]
fn packed_circuit_load() {
    let _guard = OFFLINE_WORLD.lock().unwrap_or_else(|e| e.into_inner());
    let (root, track) = packed::profile().expect("Select the circuit pack");
    let start = Instant::now();
    let world = cold_world(&root, track);
    let elapsed = start.elapsed();
    assert_eq!(world.drivers.len(), FIELD);
    for &id in world.drivers.keys() {
        let position = world.position(id).expect("Read the initial position");
        assert!(position.iter().all(|v| v.is_finite()));
    }
    eprintln!(
        "{track:?} prepared {FIELD} cars in {} ms",
        elapsed.as_millis()
    );
}

fn measured_profile() -> (PathBuf, Circuit) {
    if let Some((root, track)) = packed::profile() {
        assert_ne!(track, Circuit::Misano, "Use the legacy Misano tests");
        return (root, track);
    }
    let root =
        PathBuf::from(env::var_os("ACC_BOT_TEST_PROFILE").expect("Set ACC_BOT_TEST_PROFILE"));
    let track = root
        .file_name()
        .and_then(|s| s.to_str())
        .and_then(Circuit::from_id)
        .expect("Use a circuit ID for the profile directory");
    assert_ne!(
        track,
        Circuit::Misano,
        "Use the Misano tests for the legacy pit profile"
    );
    (root, track)
}

type StartTest = fn(&mut Simulator, Session, &[i32], &[Position]);

enum Order {
    Assigned,
    Recorded,
    Slots(Vec<usize>),
}

// Keep the same driver IDs and pit assignments when only the grid changes.
fn race_order(raw: Option<&std::ffi::OsStr>) -> Result<Order, &'static str> {
    let Some(raw) = raw else {
        return Ok(Order::Assigned);
    };
    let mut slots = Vec::with_capacity(FIELD);
    for field in raw.to_str().ok_or("Use decimal numbers")?.split(',') {
        let slot = field
            .trim()
            .parse::<usize>()
            .ok()
            .filter(|n| (1..=FIELD + 1).contains(n))
            .ok_or("Use a slot from 1 to 25")?;
        if slots.contains(&slot) {
            return Err("Use each slot only once");
        }
        slots.push(slot);
    }
    if slots.len() != FIELD {
        return Err("Supply 24 slots in driver ID order");
    }
    Ok(Order::Slots(slots))
}

#[test]
fn change_only_the_offline_race_grid() {
    assert!(matches!(race_order(None), Ok(Order::Assigned)));
    let text = "25, 1, 3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24";
    let Ok(Order::Slots(slots)) = race_order(Some(text.as_ref())) else {
        panic!("Accept an empty second slot and a different driver on pole");
    };
    assert_eq!(slots, [25, 1].into_iter().chain(3..=24).collect::<Vec<_>>());
}

#[test]
fn reject_incomplete_or_ambiguous_race_grids() {
    let rest = "2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24";
    assert!(race_order(Some(rest.as_ref())).is_err());
    let without_pole = format!("25,{rest}");
    let Ok(Order::Slots(slots)) = race_order(Some(without_pole.as_ref())) else {
        panic!("Accept the local field without the car on pole");
    };
    assert_eq!(slots, [25].into_iter().chain(2..=24).collect::<Vec<_>>());
    for first in ["", "0", "3", "24", "26", "-1", "1,25", "driver"] {
        assert!(race_order(Some(format!("{first},{rest}").as_ref())).is_err());
    }
}

fn recorded_slots(order: &[[usize; 2]], field: &[[usize; 2]]) -> Option<Vec<usize>> {
    if order.len() != field.len() + 1 {
        return None;
    }
    let mut used = vec![false; order.len()];
    let mut slots = Vec::with_capacity(field.len());
    for car in field {
        let mut matches = order.iter().enumerate().filter(|(_, key)| *key == car);
        let (i, _) = matches.next()?;
        if used[i] || matches.next().is_some() {
            return None;
        }
        used[i] = true;
        slots.push(i + 1);
    }
    // The recording has no driver sample for the player. The pole car must have one.
    used[0].then_some(slots)
}

#[test]
fn match_recorded_slots_by_number_and_model() {
    let order = [[5, 2], [8, 3], [5, 3]];
    assert_eq!(recorded_slots(&order, &[[5, 3], [5, 2]]), Some(vec![3, 1]));
    assert_eq!(recorded_slots(&order, &[[5, 2], [8, 3]]), Some(vec![1, 2]));
    assert_eq!(recorded_slots(&order, &[[5, 2], [8, 4]]), None);
    assert_eq!(recorded_slots(&order, &[[5, 2], [5, 2]]), None);
    assert_eq!(recorded_slots(&order, &[[8, 3], [5, 3]]), None);
    assert_eq!(recorded_slots(&order, &[[5, 2]]), None);
    assert_eq!(recorded_slots(&[[5, 2], [5, 2]], &[[5, 2]]), None);
}

fn check_start(root: &Path, track: Circuit, order: Order, test: StartTest) {
    let mut world = cold_world(root, track);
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
    let slots: Vec<_> = match order {
        Order::Assigned => (1..FIELD).chain([FIELD + 1]).collect(),
        Order::Slots(slots) => slots,
        Order::Recorded => {
            let grid = world.race_grid.as_ref().unwrap();
            let field: Vec<_> = ids
                .iter()
                .map(|id| {
                    let row = &world.models[id];
                    [
                        row["raceNumber"].as_u64().unwrap() as usize,
                        row["carModel"].as_u64().unwrap() as usize,
                    ]
                })
                .collect();
            recorded_slots(grid.recorded_order(), &field)
                .expect("Use a complete field with a unique slot per driver and a car on pole")
        }
    };
    let mut grid = Vec::with_capacity(FIELD);
    for (&id, slot) in ids.iter().zip(slots) {
        eprintln!("Grid assignment for driver ID {id} is slot {slot}");
        world
            .place_on_grid(id, slot)
            .expect("Place the car on the grid");
        let p = sample(&mut world, id);
        assert!(grid.iter().all(|&q| dist(p, q) > 2.));
        grid.push(p);
    }
    test(&mut world, session, &ids, &grid);
    world.end_grid().expect("End the race");
    if world.spacing.is_some() {
        assert_eq!(
            world
                .adapters
                .as_ref()
                .unwrap()
                .start_flags(&world.g)
                .unwrap(),
            [0; 25]
        );
        let (length, lift) = world.adapters.as_ref().unwrap().spacing_data().unwrap();
        assert_eq!(world.g.read::<f64>(length).unwrap(), 0.);
        assert_eq!(world.g.read::<[f32; 25]>(lift).unwrap(), [0.; 25]);
        let follow = world.adapters.as_ref().unwrap().follow_address().unwrap();
        assert!(world.g.read::<FollowBytes>(follow).unwrap().iter().all(|v| *v == 0));
    }
    for (i, &id) in ids.iter().enumerate() {
        pit_position(&mut world, id, i + 1, &boxes);
    }
}

fn quick_start(world: &mut Simulator, session: Session, ids: &[i32], grid: &[Position]) {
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
    for (&id, old) in ids.iter().zip(grid.iter().copied()) {
        assert!(
            dist(sample(world, id), old) > 1.,
            "A car did not start after green"
        );
    }
}

// Offline regression criteria. Do not use these thresholds to control a car.
fn formation_pace(peak_kmh: f64, last_two_seconds_m: f64) -> bool {
    (60.0..=70.0).contains(&peak_kmh)
        && last_two_seconds_m.is_finite()
        && last_two_seconds_m >= 20.0
}

#[test]
fn check_speed_and_movement_before_green() {
    assert!(formation_pace(60., 20.));
    assert!(formation_pace(70., 38.));
    assert!(!formation_pace(70.01, 38.));
    assert!(!formation_pace(16.77, 25.));
    assert!(!formation_pace(69., 0.4));
    assert!(!formation_pace(f64::NAN, 30.));
    assert!(!formation_pace(69., f64::INFINITY));
}

fn measured_start<const LAPS: u32, const CONTACTS: bool>(
    world: &mut Simulator,
    session: Session,
    ids: &[i32],
    grid: &[Position],
) {
    run_start::<LAPS, CONTACTS>(world, session, ids, grid, None);
}

fn run_start<const LAPS: u32, const CONTACTS: bool>(
    world: &mut Simulator,
    mut session: Session,
    ids: &[i32],
    grid: &[Position],
    make_field: Option<fn(Schedule) -> signals::Field>,
) {
    let race = LAPS != 0;
    let bounds = world
        .race_grid
        .as_ref()
        .unwrap()
        .measured_schedule()
        .unwrap();
    assert!(bounds.windows(2).all(|v| v[0] < v[1]) && bounds[3] < 300_000.);
    session.schedule.bounds[..4].copy_from_slice(&bounds);
    session.schedule.present = 15;
    let adapter = world.adapters.as_ref().unwrap();
    adapter.limit(&world.g, 70.).unwrap();
    let spacing = world
        .spacing
        .map(|(metres, _)| (metres, adapter.spacing_data().unwrap()));
    let limit_data = adapter.close_data().unwrap();
    world.g.write(limit_data, [0u8; 600]).unwrap();
    let front = (0..ids.len())
        .min_by_key(|&i| world.grid_slots[&ids[i]])
        .unwrap();
    let rear = (0..ids.len())
        .max_by_key(|&i| world.grid_slots[&ids[i]])
        .unwrap();
    let reference = if world.grid_slots[&ids[front]] == 1 {
        "pole"
    } else {
        "formation"
    };
    let mut approach = Vec::new();
    let mut modes = Vec::new();
    let mut before = Vec::new();
    let mut previous = grid.to_vec();
    let mut last = None;
    let mut laps = [race_lap::Lap::default(); FIELD];
    let mut recovery = race.then(|| race_recovery::Recovery::new(world, ids));
    let green = (bounds[3] / 2.5).ceil() as u32;
    let origin = world.epoch.unwrap() + world.tick as f64 * 2.5;
    let mut timing = Session::default();
    let mut times: [crate::submission::Times; FIELD] = std::array::from_fn(|_| Default::default());
    let mut after_start = Vec::new();
    let duration = if race {
        let limits = lap_limits(world.circuit);
        (limits.race_s + (LAPS - 1) * (limits.solo_s / 2)) * 400
    } else {
        3200
    };
    // Align the local race schedule with the clock on each car.
    let mut schedule = session.schedule;
    for stamp in &mut schedule.bounds[..4] {
        *stamp += origin;
    }
    schedule.bounds[4] = schedule.bounds[3] + f64::from(duration) * 2.5 + 1000.;
    schedule.bounds[5] = schedule.bounds[4];
    schedule.present = 63;
    timing.update(schedule);
    let mut signals = make_field.map(|new| new(session.schedule));
    let mut contacts = CONTACTS.then(|| contacts::Check::start(world));
    for tick in 0..green + duration {
        let stamp = f64::from(tick) * 2.5;
        let phase = session.schedule.phase(stamp);
        let control = match signals.as_mut() {
            Some(field) => field.control(stamp, world.green_seen),
            None => session.schedule,
        };
        let pole = world
            .scheduled_phase(&control, stamp)
            .expect("Update formation");
        let cmd = world.formation.unwrap();
        if let Some((metres, (length, lift))) = spacing {
            if last != Some((cmd.mode, cmd.command)) {
                let expected = if tick >= green { metres } else { 0. };
                assert_eq!(world.g.read::<f64>(length).unwrap(), expected);
                let mut flags = [0; 25];
                if tick == green && world.spacing.unwrap().1[0][2] == crate::spacing::START {
                    for &id in ids {
                        flags[id as usize] = 1;
                    }
                }
                assert_eq!(
                    world
                        .adapters
                        .as_ref()
                        .unwrap()
                        .start_flags(&world.g)
                        .unwrap(),
                    flags
                );
            }
            // No driver uses index 0. A second update after green must keep the limit.
            if tick == green {
                world.g.write(lift, 0.25f32).unwrap();
            } else if tick == green + 1 {
                assert_eq!(world.g.read::<f32>(lift).unwrap(), 0.25);
                world.g.write(lift, 0f32).unwrap();
            }
        }
        if last != Some((cmd.mode, cmd.command)) {
            eprintln!(
                "t={stamp} {reference}={pole} mode={} command={}",
                cmd.mode, cmd.command
            );
            last = Some((cmd.mode, cmd.command));
        }
        if modes.last() != Some(&cmd.mode) {
            modes.push(cmd.mode);
        }
        if tick + 800 == green {
            approach = ids
                .iter()
                .map(|&id| world.position(id).unwrap())
                .collect::<Vec<_>>();
        }
        if phase == 4 && before.is_empty() {
            before = ids.iter().map(|&id| world.position(id).unwrap()).collect();
        }
        world.step().expect("Advance the start");
        if let Some(field) = signals.as_mut() {
            field.check(world, limit_data, tick, green);
        }
        if let Some(check) = contacts.as_mut().filter(|_| race || tick < green) {
            if tick == green {
                check.start_race(green);
            }
            check.observe(world, tick);
            if !race && tick + 1 == green {
                check.stop(world);
            }
        }
        if let Some(monitor) = &mut recovery {
            monitor.step(world, tick, green, &laps);
        }
        if race && tick + 1 == green + 3200 {
            after_start = ids.iter().map(|&id| world.position(id).unwrap()).collect();
        }
        if race && lap_sample_due(world.tick) {
            for ((&id, lap), clock) in ids.iter().zip(&mut laps).zip(&mut times) {
                let finished = lap.finish.is_some();
                lap.measure(world, id, &timing, clock, LAPS, tick + 1 >= green);
                if !finished && lap.finish.is_some() {
                    if let Some(check) = &mut contacts {
                        check.finish(id);
                    }
                }
            }
            if tick + 1 >= green + 3200 && laps.iter().all(|lap| lap.finish.is_some()) {
                break;
            }
        }
        if tick % 40 == 0 {
            for (i, &id) in ids.iter().enumerate() {
                let pos = world.position(id).unwrap();
                let old = previous[i];
                assert!(
                    (pos[1] - old[1]).abs() < 1.5 && dist(pos, old) < 12.,
                    "Discontinuity at t={stamp}, id={id}, from {old:.2?} to {pos:.2?}"
                );
                previous[i] = pos;
            }
            if tick % 2000 == 0 {
                eprintln!(
                    "time {stamp}, {reference} u={pole:.5}, front {:?}, rear {:?}",
                    previous[front], previous[rear]
                );
            }
        }
    }
    if let Some(check) = contacts.as_ref().filter(|_| race) {
        check.stop(world);
    }
    assert_eq!(
        approach.len(),
        FIELD,
        "The formation must take at least two seconds"
    );
    let mut failures = Vec::new();
    for (i, (&id, old)) in ids.iter().zip(grid.iter().copied()).enumerate() {
        // The long test has already read the clock on each sample tick.
        let pos = if race {
            assert_eq!(
                laps[i].completed, LAPS,
                "Car {id} did not complete the test"
            );
            let finish = laps[i].first.expect("No first race lap");
            eprintln!(
                "Car {id}: first race lap {:?} ms, reason {}, finish {} ms after green",
                finish.splits,
                finish.reason,
                finish.stamp - timing.schedule.bounds[3].ceil() as i64
            );
            after_start[i]
        } else {
            sample(world, id)
        };
        let travel = dist(pos, old);
        let moved = dist(pos, before[i]);
        let slot = world.grid_slots[&id];
        let ptr = limit_data + 24 * (slot as u64 - 1);
        let peak = world.g.read::<f64>(ptr + 16).unwrap();
        let approach_m = dist(before[i], approach[i]);
        eprintln!("id={id} slot={slot} distance={travel:.1} since green={moved:.1} peak={peak:.2} last2s={approach_m:.1} at {pos:.2?}");
        let ticks = world.g.read::<u64>(ptr).unwrap();
        if !moved.is_finite()
            || moved <= 1.
            || !travel.is_finite()
            || travel < 5.
            || ticks == 0
            || !formation_pace(peak, approach_m)
        {
            failures.push(id);
        }
    }
    assert!(
        failures.is_empty(),
        "Check car movement, approach distance and formation speed for IDs {failures:?}"
    );
    assert_eq!(modes, [1, 2, 5, 6, 1]);
    if let Some(check) = contacts {
        check.check();
    }
    if race {
        let valid = laps
            .iter()
            .filter(|lap| lap.first.is_some_and(|f| f.reason == 1))
            .count();
        eprintln!("{valid} of {FIELD} first race laps were valid");
        if LAPS > 1 {
            let timed = times.iter().filter(|c| c.eligible > 0).count();
            eprintln!("{timed} of {FIELD} cars had a valid time in {LAPS} race laps");
        }
        assert!(valid > 0, "No valid race lap");
    }
    if let Some((metres, (length, lift))) = spacing {
        // Check both resets after the last step. Do not change any driver input in the test.
        if race {
            assert_eq!(
                world
                    .adapters
                    .as_ref()
                    .unwrap()
                    .start_flags(&world.g)
                    .unwrap(),
                [0; 25]
            );
        }
        let follow = world.adapters.as_ref().unwrap().follow_address().unwrap();
        let marker: FollowBytes = [1; std::mem::size_of::<FollowBytes>()];
        world.g.write(follow, marker).unwrap();
        world.g.write(lift, [0.25f32; 25]).unwrap();
        world
            .adapters
            .as_mut()
            .unwrap()
            .sync_roster(&world.g, world.engine)
            .unwrap();
        assert!(world.g.read::<FollowBytes>(follow).unwrap().iter().all(|v| *v == 0));
        assert_eq!(world.g.read::<[f32; 25]>(lift).unwrap(), [0.; 25]);
        assert_eq!(world.g.read::<f64>(length).unwrap(), metres);
        world.g.write(follow, marker).unwrap();
        world.g.write(lift, [0.25f32; 25]).unwrap();
    }
}

#[test]
#[ignore = "Requires ACC_BOT_TEST_GAME, a local profile or pack and Windows Hypervisor Platform"]
fn measured_circuit_lap() {
    let _guard = OFFLINE_WORLD.lock().unwrap_or_else(|e| e.into_inner());
    let (root, track) = measured_profile();
    let mut world = cold_world(&root, track);
    let id = *world.drivers.keys().next().unwrap();
    world.park(id, 2).expect("Park in the assigned box");
    world.set_member(id, true).expect("Activate the car");
    let mut last = world.position(id).unwrap();
    let mut stationary = 0;
    let mut distance = 0.;
    let mut in_pit = false;
    let mut left_pit = false;
    let mut stamps = [None; 2];
    let mut previous_finish = None;
    assert!(lap_sample_due(world.tick));
    let limit = lap_limits(track).solo_s;
    for tick in 0..400 * limit {
        if tick == 140 {
            world.depart(id).expect("Leave the assigned pit");
        }
        world.step().expect("Advance the car");
        if !lap_sample_due(world.tick) {
            continue;
        }
        let mut crossings = [Crossing::default(); 3];
        let mut location = 0;
        let count = world
            .timing_sample(id, &mut crossings, &mut location)
            .expect("Measure the lap");
        let elapsed = tick + 1;
        if elapsed % 100 == 0 {
            let pos = world.position(id).unwrap();
            let moved = dist(pos, last);
            assert!(
                moved < 32. && pos[1] > -500.,
                "Unexpected displacement at {pos:.2?} after {elapsed} steps, d={moved}"
            );
            last = pos;
            distance += moved;
            stationary = if moved < 0.1 { stationary + 1 } else { 0 };
            assert!(stationary < 80, "Car stopped for 20 s at {pos:.2?}");
            if elapsed % 4000 == 0 {
                eprintln!(
                    "t={} s, {distance:.1} m, {pos:.2?}, {:.1} km/h, location {location}",
                    elapsed / 400,
                    moved * 14.4
                );
            }
        }
        if location == 2 {
            in_pit = true;
        }
        if in_pit && world.on_road(id, location) {
            left_pit = true;
        }
        for c in &crossings[..count] {
            eprintln!(
                "sector {} reason {} splits {:?}",
                c.sector, c.reason, c.splits
            );
            if c.sector < 2 {
                stamps[c.sector as usize] = Some(*c);
            }
            if c.sector == 2 && c.reason == 1 {
                let [first, second] = stamps.map(|split| split.expect("Missing sector report"));
                assert_eq!(first.splits[0], c.splits[0]);
                assert_eq!(second.splits[..2], c.splits[..2]);
                if let Some(start) = previous_finish {
                    assert_eq!(first.stamp - start, c.splits[0]);
                }
                assert_eq!(second.stamp - first.stamp, c.splits[1]);
                assert_eq!(c.stamp - second.stamp, c.splits[2]);
                eprintln!("Lap time {} ms", c.splits.iter().sum::<i64>());
                assert!(left_pit && c.splits.iter().all(|&t| t > 0));
                return;
            }
            if c.sector == 2 {
                previous_finish = Some(c.stamp);
                stamps = [None; 2];
            }
        }
    }
    panic!("No valid lap in {limit} s");
}
