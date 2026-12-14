//! Local physics regression tests, with no connections to a game server.
use super::*;

// The accelerated runtime binds one CPU per process. Do not race two worlds
// when running these tests with the test harness's default thread count.
static OFFLINE_WORLD: std::sync::Mutex<()> = std::sync::Mutex::new(());

fn world() -> Box<Simulator> {
    let get = |key| PathBuf::from(std::env::var_os(key).unwrap());
    let mut w = Simulator::open(&get("ACC_BOT_TEST_GAME")).unwrap();
    w.scene(&get("ACC_BOT_TEST_SCENE")).unwrap();
    for id in w.models.keys().copied().collect::<Vec<_>>() {
        w.construct_driver(id).unwrap();
    }
    w.restore_field(&get("ACC_BOT_TEST_CHECKPOINT")).unwrap();
    w.garage_reference(&get("ACC_BOT_TEST_GARAGE")).unwrap();
    w.timing(&get("ACC_BOT_TEST_CHECKPOINT")).unwrap();
    w.accelerate().unwrap();
    w.prepare_governor().unwrap();
    for _ in 0..960 {
        w.step().unwrap();
    }
    for id in w.drivers.keys().copied().collect::<Vec<_>>() {
        w.set_member(id, false).unwrap();
    }
    w
}
fn id(w: &Simulator, n: u16) -> i32 {
    *w.models
        .iter()
        .find(|(_, m)| m["raceNumber"] == n)
        .unwrap()
        .0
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
