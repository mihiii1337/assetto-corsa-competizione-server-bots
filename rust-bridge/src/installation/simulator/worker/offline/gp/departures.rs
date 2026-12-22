//! Exercise every box with a full field and no network traffic.
use super::super::super::recovery::Monitor;
use super::*;

mod qualifying;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Goal {
    Departure,
    Qualifying,
}

struct Departure {
    id: i32,
    slot: usize,
    number: u16,
    origin: Position,
    previous: Position,
    distance: f64,
    stationary: u32,
    in_pit: bool,
    on_track: bool,
    exit_point: Option<Position>,
    accelerated: bool,
    laps: qualifying::Laps,
}

impl Departure {
    fn prepare(world: &mut Simulator, id: i32, slot: usize) -> Self {
        world.park(id, slot).expect("Assign the pit box");
        world.set_member(id, true).expect("Activate the car");
        let origin = world.position(id).unwrap();
        let number = u16::try_from(world.models[&id]["raceNumber"].as_u64().unwrap()).unwrap();
        Self {
            id,
            slot,
            number,
            origin,
            previous: origin,
            distance: 0.,
            stationary: 0,
            in_pit: false,
            on_track: false,
            exit_point: None,
            accelerated: world.circuit != Circuit::Cota,
            laps: qualifying::Laps::default(),
        }
    }

    fn observe(&mut self, world: &mut Simulator, elapsed: u32, goal: Goal) {
        let mut events = [Crossing::default(); 3];
        let mut location = 0;
        let count = world
            .timing_sample(self.id, &mut events, &mut location)
            .unwrap_or_else(|code| panic!("Cannot time car #{}: {code}", self.number));
        if !self.accelerated {
            let car = world.drivers[&self.id].0;
            let chassis = world.g.read::<u64>(car + 0xf10).unwrap();
            let body = world.g.read::<u64>(chassis + 8).unwrap();
            let v = world.g.read::<[f64; 3]>(body + 0x1d8).unwrap();
            let kmh = 3.6 * v.iter().map(|x| x * x).sum::<f64>().sqrt();
            if location != 1 {
                self.exit_point = None;
            } else if self.in_pit && self.exit_point.is_none() {
                self.exit_point = Some(world.position(self.id).unwrap());
            }
            let past_line = self.exit_point.is_some_and(|point| {
                let pos = world.position(self.id).unwrap();
                (pos[0] - point[0]).hypot(pos[2] - point[2]) >= 12.
            });
            if !past_line {
                assert!(
                    kmh <= 50.,
                    "Box {}: car #{} at {kmh:.3} km/h after {elapsed} steps",
                    self.slot,
                    self.number
                );
            } else if kmh > 50. {
                self.accelerated = true;
            }
        }
        if location == 2 {
            self.in_pit = true;
        } else if self.in_pit
            && world.on_road(self.id, location)
            && self.distance > 50.
            && !self.on_track
        {
            self.on_track = true;
            eprintln!(
                "Box {}: car #{} reached the road after {:.2} s",
                self.slot,
                self.number,
                f64::from(elapsed) / 400.
            );
        }

        if goal == Goal::Qualifying {
            for &event in &events[..count] {
                if let Some(issue) = world.lap_issue(self.id, event) {
                    eprintln!(
                        "Car #{}: {} at {:.6}, step {}",
                        self.number,
                        issue.limit_check.unwrap_or(issue.reason),
                        issue.track_fraction,
                        issue.tick
                    );
                }
            }
            self.laps.sample(
                self.number,
                self.on_track,
                world.lap_start(self.id),
                &events[..count],
            );
        }
        if !elapsed.is_multiple_of(40) {
            return;
        }
        let pos = world.position(self.id).unwrap();
        let delta = dist(self.previous, pos);
        assert!(
            delta < 12. && (pos[1] - self.previous[1]).abs() < 1.5,
            "Box {}: car #{} moved from {:?} to {pos:?} in 0.1 s",
            self.slot,
            self.number,
            self.previous
        );
        self.distance += delta;
        self.previous = pos;
        self.stationary = if delta < 0.05 { self.stationary + 1 } else { 0 };
        assert!(
            self.stationary < 200,
            "Box {}: car #{} stopped for 20 s at {pos:?}",
            self.slot,
            self.number
        );
    }

    fn passed(&self) -> bool {
        self.on_track
            && self.accelerated
            && self.distance >= 500.
            && dist(self.origin, self.previous) > 100.
            && self.stationary < 5
    }
}

#[test]
#[ignore = "Requires ACC_BOT_TEST_GAME, a local profile or pack and Windows Hypervisor Platform"]
fn all_box_departures() {
    let _guard = OFFLINE_WORLD.lock().unwrap_or_else(|e| e.into_inner());
    let (root, track) = measured_profile();
    let mut world = cold_world(&root, track);
    let ids: Vec<_> = world.drivers.keys().copied().collect();
    assert_eq!(ids.len(), FIELD);
    // A twenty-fifth driver would exceed the size of the offline field.
    for (first, group) in [(1, &ids[..]), (FIELD + 1, &ids[..1])] {
        let mut cars: Vec<_> = group
            .iter()
            .enumerate()
            .map(|(i, &id)| Departure::prepare(&mut world, id, first + i))
            .collect();
        run(&mut world, &mut cars, Goal::Departure);
        for car in cars {
            world.set_member(car.id, false).unwrap();
        }
    }
}

fn run(world: &mut Simulator, cars: &mut [Departure], goal: Goal) {
    let mut recovery = Monitor::default();
    let start = Instant::now();
    let release = |i: usize| 140 + 1200 * i as u32;
    let departure_limit = release(cars.len() - 1) + 90 * 400;
    let end = match goal {
        Goal::Departure => departure_limit,
        // Include the first 72 seconds. A short circuit can have splits in this interval.
        Goal::Qualifying => lap_limits(world.circuit).qualifying_s * 400,
    };
    let mut departed = false;
    assert!(lap_sample_due(world.tick));
    for tick in 0..end {
        for (i, car) in cars.iter().enumerate() {
            if tick == release(i) {
                world.depart(car.id).expect("Leave the assigned box");
                if i == 0 && goal == Goal::Departure && world.circuit == Circuit::Cota {
                    use crate::installation::simulator::timing::bridge_simulator_timing_reset;
                    assert!(world.pit_exits.contains_key(&car.id));
                    assert_eq!(bridge_simulator_timing_reset(world, car.id), 0);
                    assert!(world.pit_exits.contains_key(&car.id));
                    let (root, _) = measured_profile();
                    world.timing(&checkpoint(&root.join("flying"))).unwrap();
                    assert!(world.pit_exits.contains_key(&car.id));
                }
            }
        }
        world.step().expect("Advance the field");
        if !lap_sample_due(world.tick) {
            continue;
        }
        for (i, car) in cars.iter_mut().enumerate() {
            if let Some(elapsed) = tick.checked_sub(release(i)) {
                car.observe(world, elapsed + 1, goal);
            }
        }
        if recovery.due(world.tick, 1.) {
            recovery.sample(
                world,
                cars.iter()
                    .filter(|c| c.stationary >= 5)
                    .map(|c| (c.number, c.id, start, 1)),
            );
            assert_eq!(recovery.errors, 0);
        }
        departed |= cars.iter().all(Departure::passed);
        if departed && (goal == Goal::Departure || cars.iter().all(|c| c.laps.valid)) {
            return;
        }
        if !departed && tick + 1 >= departure_limit {
            break;
        }
    }
    if departed {
        for c in cars.iter().filter(|c| !c.laps.valid) {
            eprintln!(
                "Car #{}: {} completed laps, {:.1} m, last position={:?}",
                c.number, c.laps.completed, c.distance, c.previous
            );
        }
        panic!("Some cars have no valid time after {} s", end / 400);
    }
    for c in cars.iter().filter(|car| !car.passed()) {
        eprintln!(
            "Box {}: car #{} travelled {:.1} m, pit={}, road={}, last position={:?}",
            c.slot, c.number, c.distance, c.in_pit, c.on_track, c.previous
        );
    }
    panic!("The field did not clear all assigned pit boxes in time");
}
