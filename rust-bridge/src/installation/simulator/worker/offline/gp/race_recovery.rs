//! Use the worker starter after green. The offline clock runs at 400 steps per second.
use super::super::super::recovery::{low_rpm, Monitor};
use super::{dist, race_lap::Lap, Instant, Position, Simulator};
use crate::world::starter::Car;

fn nearest(
    id: i32,
    position: Position,
    others: impl Iterator<Item = (i32, Position)>,
) -> Option<(i32, f64)> {
    others
        .filter(|(other, _)| *other != id)
        .map(|(other, point)| (other, dist(position, point)))
        .filter(|(_, distance)| distance.is_finite())
        .min_by(|a, b| a.1.total_cmp(&b.1).then(a.0.cmp(&b.0)))
}

fn stop_report(world: &Simulator, number: u16, id: i32, position: Position) -> String {
    let state = world
        .drivers
        .get(&id)
        .and_then(|&(car, _)| Car::owned(&world.g, number, car).ok())
        .and_then(|car| car.engine_and_pedals(&world.g).ok())
        .unwrap_or_else(|| "Engine and pedal data unavailable.".into());
    let active = world.drivers.keys().filter_map(|&other| {
        if world.parked.contains(&other) || !world.members.as_ref()?.active(other) {
            return None;
        }
        Some((other, world.position(other).ok()?))
    });
    match nearest(id, position, active) {
        Some((other, distance)) => {
            format!("{state} Nearest measured active car ID {other} at {distance:.2} m (body positions).")
        }
        None => format!("{state} No other active car position available."),
    }
}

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

    // Use the same 20 s limit as the qualifying test. Allow the starter to
    // recover a car. After the last required lap the driver can stop in the pit.
    fn stalled(&self, tick: u64, lap: &Lap) -> bool {
        lap.finish.is_none() && self.last.is_some() && tick - self.tick >= 20 * 400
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

    pub(super) fn step(&mut self, world: &Simulator, tick: u32, green: u32, laps: &[Lap]) {
        // Keep the monitor schedule through formation. Do not start a car before green.
        if self.monitor.due(world.tick, 0.) && tick >= green {
            let candidates: Vec<_> = self
                .cars
                .iter()
                .zip(laps)
                .filter_map(|(&(number, id, ref motion), lap)| {
                    if lap.finish.is_some() {
                        return None;
                    }
                    let packet = world
                        .motion(id, 1, id as u16, tick as u8, tick)
                        .expect("Read race engine speed");
                    let rolling = self.monitor.starters.track_engine(number, low_rpm(&packet));
                    (rolling || motion.stopped(world.tick)).then_some((
                        number,
                        id,
                        self.session,
                        1,
                        rolling,
                    ))
                })
                .collect();
            self.monitor.check(world, candidates.into_iter());
            assert_eq!(self.monitor.errors, 0, "Cannot check a race car");
        }
        // The worker checks motion every 30 ms, after it checks the starter.
        if tick >= green && tick.is_multiple_of(12) {
            assert_eq!(laps.len(), self.cars.len());
            for ((number, id, motion), lap) in self.cars.iter_mut().zip(laps) {
                let position = world.position(*id).expect("Read the race car position");
                motion.update(world.tick, position);
                assert!(
                    !motion.stalled(world.tick, lap),
                    "Car #{number} (ID {id}) stayed within 0.5 m for 20 s during the race test. Step {}, position {:?}. {}",
                    world.tick, motion.last, stop_report(world, *number, *id, position)
                );
            }
        }
    }
}

#[test]
fn compare_current_body_positions_in_three_dimensions() {
    let position = [1., 2., 3.];
    let cars = [
        (1, position),
        (2, [1., 8., 3.]),
        (3, [4., 2., 7.]),
        (4, [1., 2., f64::NAN]),
    ];
    assert_eq!(nearest(1, position, cars.into_iter()), Some((3, 5.)));
    assert_eq!(nearest(1, position, [cars[0], cars[3]].into_iter()), None);
}

#[test]
fn use_the_lower_id_for_equal_distances() {
    let cars = [(6, [1., 0., 0.]), (4, [-1., 0., 0.])];
    assert_eq!(nearest(1, [0.; 3], cars.into_iter()), Some((4, 1.)));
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

#[test]
fn detect_a_long_stop_only_before_the_required_finish() {
    let mut motion = Motion::default();
    let mut lap = Lap::default();
    assert!(!motion.stalled(10_000, &lap));
    motion.update(10_000, [0.; 3]);
    motion.update(17_999, [0.49, 0., 0.]);
    assert!(!motion.stalled(17_999, &lap));
    assert!(motion.stalled(18_000, &lap));
    lap.finish = Some(Default::default());
    assert!(!motion.stalled(18_000, &lap));
}

#[test]
fn restart_the_wait_when_the_car_moves() {
    let mut motion = Motion::default();
    let lap = Lap::default();
    motion.update(120, [0.; 3]);
    motion.update(8040, [0., 0., 0.51]);
    assert!(!motion.stalled(8124, &lap));
    assert!(!motion.stalled(16039, &lap));
    assert!(motion.stalled(16040, &lap));
}
