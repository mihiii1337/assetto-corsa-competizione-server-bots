//! Use the worker starter after green. The offline clock runs at 400 steps per second.
use super::super::super::recovery::Monitor;
use super::{dist, Instant, Position, Simulator};

#[derive(Default)]
struct Motion {
    last: Option<Position>,
    tick: u64,
}

impl Motion {
    fn update(&mut self, tick: u64, position: Position) {
        if self.last.is_none_or(|last| dist(last, position) > 0.5) {
            self.last = Some(position);
            self.tick = tick;
        }
    }

    fn stopped(&self, tick: u64) -> bool {
        self.last.is_some() && tick - self.tick >= 200
    }
}

pub(super) struct Recovery {
    monitor: Monitor,
    session: Instant,
    cars: Vec<(u16, i32, Motion)>,
}

impl Recovery {
    pub(super) fn new(world: &Simulator, ids: &[i32]) -> Self {
        let cars = ids
            .iter()
            .map(|&id| {
                let number =
                    u16::try_from(world.models[&id]["raceNumber"].as_u64().unwrap()).unwrap();
                (number, id, Motion::default())
            })
            .collect();
        Self {
            monitor: Monitor::default(),
            session: Instant::now(),
            cars,
        }
    }

    pub(super) fn step(&mut self, world: &Simulator, tick: u32, green: u32) {
        // Keep the monitor schedule through formation. Do not start a car before green.
        if self.monitor.due(world.tick, 0.) && tick >= green {
            let stopped = self
                .cars
                .iter()
                .filter(|(_, _, motion)| motion.stopped(world.tick))
                .map(|&(number, id, _)| (number, id, self.session, 1));
            self.monitor.sample(world, stopped);
            assert_eq!(self.monitor.errors, 0, "Cannot check a stopped race car");
        }
        // The worker checks motion every 30 ms, after it checks the starter.
        if tick >= green && tick % 12 == 0 {
            for (_, id, motion) in &mut self.cars {
                motion.update(
                    world.tick,
                    world.position(*id).expect("Read the race car position"),
                );
            }
        }
    }
}

#[test]
fn require_half_a_second_without_progress() {
    let mut m = Motion::default();
    assert!(!m.stopped(1000));
    m.update(1012, [0.; 3]);
    m.update(1204, [0.3, 0., 0.]);
    assert!(!m.stopped(1211));
    assert!(m.stopped(1212));
    m.update(1216, [0.51, 0., 0.]);
    assert!(!m.stopped(1216));
    assert!(m.stopped(1416));
}
