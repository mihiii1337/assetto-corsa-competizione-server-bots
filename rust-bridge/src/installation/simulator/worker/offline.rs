//! Local physics regression tests, with no connections to a game server.
use super::*;

mod gp;

// The accelerated runtime binds one CPU per process. Do not race two worlds
// when running these tests with the test harness's default thread count.
static OFFLINE_WORLD: std::sync::Mutex<()> = std::sync::Mutex::new(());

fn world() -> Box<Simulator> {
    let get = |key| PathBuf::from(std::env::var_os(key).unwrap());
    let mut w = Simulator::open(&get("ACC_BOT_TEST_GAME")).unwrap();
    w.scene(&get("ACC_BOT_TEST_SCENE")).unwrap();
    let mut preflight = crate::installation::simulator::preflight::Preflight::default();
    for id in w.models.keys().copied().collect::<Vec<_>>() {
        w.build_driver(id, Some(&mut preflight)).unwrap();
    }
    w.restore_field(&get("ACC_BOT_TEST_CHECKPOINT")).unwrap();
    w.garage_reference(&get("ACC_BOT_TEST_GARAGE")).unwrap();
    w.timing(&get("ACC_BOT_TEST_CHECKPOINT")).unwrap();
    w.accelerate().unwrap();
    w.prepare_governor().unwrap();
    for _ in 0..960 {
        w.step().unwrap();
    }
    preflight.finish(&mut w).expect("Prepare session drivers");
    w
}
fn id(w: &Simulator, n: u16) -> i32 {
    *w.models
        .iter()
        .find(|(_, m)| m["raceNumber"] == n)
        .unwrap()
        .0
}

// One licensed, offline reference run. Positions only: the driver controls
// are unknown, so this is not a matched-input vehicle-model comparison.
#[test]
#[ignore = "Requires an existing local Misano installation and a new private output file"]
fn local_pit_trajectory() {
    use std::io::Write;
    let _guard = OFFLINE_WORLD.lock().unwrap_or_else(|e| e.into_inner());
    let path = PathBuf::from(
        std::env::var_os("ACC_BOT_REFERENCE_OUT").expect("set ACC_BOT_REFERENCE_OUT"),
    );
    assert!(path.is_absolute(), "use an absolute output path");
    // Fixed fixtures keep independent evaluation separate from the short run.
    let (number, slot, seconds) = match path.file_name().and_then(|p| p.to_str()) {
        Some("misano-6.private.csv") => (6, 2, 32),
        Some("misano-76.private.csv") => (76, 6, 150),
        Some("misano-26.private.csv") => (26, 4, 150),
        Some("misano-93.private.csv") => (93, 3, 150),
        _ => panic!("use misano-<number>.private.csv with car 6, 26, 76 or 93"),
    };
    assert!(!path.exists(), "reference path already exists");
    let mut w = world();
    let car = id(&w, number);
    w.park(car, slot).unwrap();
    w.set_member(car, true).unwrap();
    for _ in 0..140 {
        w.step().unwrap();
    }
    w.depart(car).unwrap();
    let mut samples = Vec::with_capacity(400 * seconds + 1);
    let initial = w.position(car).unwrap();
    assert!(initial.iter().all(|v| v.is_finite()));
    samples.push(initial);
    for _ in 0..400 * seconds {
        w.step().unwrap();
        let pos = w.position(car).unwrap();
        assert!(pos.iter().all(|v| v.is_finite()));
        samples.push(pos);
    }
    let distance: f64 = samples.windows(2).map(|p| dist(p[1], p[0])).sum();
    assert!(
        distance > 100.0,
        "car failed to leave its pit, distance {distance:.2} m"
    );
    let file = std::fs::File::create_new(&path).unwrap();
    let mut out = std::io::BufWriter::new(file);
    writeln!(out, "tick,x_m,y_m,z_m").unwrap();
    for (tick, [x, y, z]) in samples.iter().enumerate() {
        writeln!(out, "{tick},{x},{y},{z}").unwrap();
    }
    out.flush().unwrap();
    eprintln!(
        "Offline car #{number}, pit {slot}, {seconds} s, {} samples, {distance:.2} m",
        samples.len()
    );
}

#[test]
#[ignore = "Offline Misano local harness"]
fn local_five() {
    let _guard = OFFLINE_WORLD.lock().unwrap_or_else(|e| e.into_inner());
    let mut w = world();
    let field = [6, 93, 26, 27, 76].map(|n| (n, id(&w, n)));
    let mut monitor = recovery::Monitor::default();
    let mut last = BTreeMap::new();
    let mut distance = BTreeMap::new();
    let mut stationary = BTreeMap::new();
    let mut peak = BTreeMap::new();
    let mut worst_stop = BTreeMap::new();
    let start = Instant::now();
    for t in 0..400 * 175 {
        for (i, &(_, id)) in field.iter().enumerate() {
            if t == i * 160 {
                w.park(id, i + 2).unwrap();
                w.set_member(id, true).unwrap();
            }
            if t == 140 + i * 1200 {
                w.depart(id).unwrap();
            }
        }
        w.step().unwrap();
        if t % 100 != 0 {
            continue;
        }
        for (i, &(n, id)) in field.iter().enumerate() {
            if t < 140 + i * 1200 {
                continue;
            }
            let pos = w.position(id).unwrap();
            let d = dist(pos, last.insert(n, pos).unwrap_or(pos));
            let total = distance.entry(n).or_insert(0.);
            *total += d;
            let wait = stationary.entry(n).or_insert(0);
            if d < 0.1 {
                *wait += 1;
            } else {
                *wait = 0;
            }
            let longest = worst_stop.entry(n).or_insert(0);
            *longest = (*longest).max(*wait);
            let speed = peak.entry(n).or_insert(0f64);
            *speed = speed.max(d * 14.4);
            if t == 400 * 32 || t == 400 * 175 - 100 {
                eprintln!("t={} #{n} distance={total:.1} m, max={speed:.1} km/h, longest stop={} s, at {pos:.1?}",t/400,*longest as f64/4.);
            }
        }
        if monitor.due(w.tick, 1.) {
            monitor.sample(
                &w,
                field
                    .iter()
                    .filter(|(n, _)| stationary.get(n).is_some_and(|v| *v >= 2))
                    .map(|&(n, id)| (n, id, start, 1)),
            );
        }
    }
    eprintln!("Restart requests {:?}", monitor.starters.requests);
    assert_eq!(monitor.errors, 0);
    for (n, _) in field {
        assert!(
            distance[&n] > 4200.,
            "#{n} did not complete the expected distance"
        );
        assert!(peak[&n] > 100., "#{n} did not resume track speed");
        assert!(worst_stop[&n] < 80, "#{n} remained stopped for 20 s");
    }
}
#[test]
#[ignore = "Offline Misano: forced failed initial start with the original physics"]
fn local_stalled_pair() {
    let _guard = OFFLINE_WORLD.lock().unwrap_or_else(|e| e.into_inner());
    let mut w = world();
    let cars = [(93u16, 3), (76, 6)].map(|(n, slot)| {
        let id = id(&w, n);
        w.park(id, slot).unwrap();
        w.set_member(id, true).unwrap();
        w.depart(id).unwrap();
        // Simulate a stalled car with ignition on. Do not inject rpm or motion.
        w.g.write(w.drivers[&id].0 + 0x1182, 0u8).unwrap();
        (n, id, w.position(id).unwrap())
    });
    let mut monitor = recovery::Monitor::default();
    let start = Instant::now();
    let mut moving = [false; 2];
    for tick in 0..400 * 12 {
        w.step().unwrap();
        if !monitor.due(w.tick, 1.) {
            continue;
        }
        let before = Instant::now();
        monitor.sample(
            &w,
            cars.iter()
                .enumerate()
                .filter(|(i, _)| !moving[*i])
                .map(|(_, &(n, id, _))| (n, id, start, 1)),
        );
        let dt = before.elapsed();
        eprintln!("tick {tick} check {dt:?} {:?}", monitor.starters.requests);
        for (i, &(n, id, pos)) in cars.iter().enumerate() {
            let car = w.drivers[&id].0;
            let omega = w.g.read::<f64>(car + 0x1068).unwrap();
            let pedals = w.g.read::<[f32; 2]>(car + 0xf64).unwrap();
            let meters = dist(w.position(id).unwrap(), pos);
            moving[i] = meters > 0.5;
            eprintln!(
                "#{n} rpm={:.1} pedals={pedals:.2?} distance={meters:.2}",
                omega * 9.5493
            );
        }
    }
    for (n, id, pos) in cars {
        assert_eq!(monitor.starters.requests.get(&(n as u32)), Some(&1));
        assert!(dist(w.position(id).unwrap(), pos) > 5.);
    }
    assert_eq!(monitor.errors, 0);
}

/// Test the installed spline reader independently from the garage and race recordings.
#[test]
#[ignore = "requires the supported game installation and all 25 local racing lines"]
fn installed_lines_on_all_circuits() {
    let _world = OFFLINE_WORLD.lock().unwrap();
    let game = PathBuf::from(std::env::var_os("ACC_BOT_TEST_GAME").unwrap());
    let lines = game.ancestors().nth(3).unwrap().join("Content/Cache");
    for track in Circuit::ALL {
        let s = Simulator::for_circuit(&game, track).expect("Open the offline world");
        let mut builder =
            crate::world::WorldBuilder::new(s.g.vm, crate::installation::GAME, s.heap).unwrap();
        let manager = crate::track::scene::create_manager(&mut builder, s.engine, s.track).unwrap();
        let blob = std::fs::read(lines.join(track.name()).join("fastlane.ai")).unwrap();
        let (count, length) = builder
            .check_installed_line(manager + 0xf8, &blob)
            .unwrap_or_else(|_| panic!("Cannot load the racing line for {}", track.name()));
        println!("{}: {count} points, {length:.1} m", track.name());
        assert!((1000.0..30000.0).contains(&length));
    }
}
