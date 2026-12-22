//! Check the speed and the adapter flag separately. Report the course
//! fraction so the operator can compare the exit with a recorded run.
use super::{Position, Simulator};

#[derive(Default)]
pub(super) struct Check {
    road: Option<Position>,
    peak: f64,
    released: bool,
    rise: Option<(u64, f32)>,
}

fn fraction(world: &Simulator, id: i32) -> f32 {
    let value = world.g.read::<f32>(world.drivers[&id].0 + 0x5ff8).unwrap();
    assert!(value.is_finite());
    value
}

impl Check {
    pub(super) fn sample(
        &mut self,
        world: &Simulator,
        id: i32,
        slot: usize,
        saw_pit: bool,
        location: u32,
    ) {
        if !self.released {
            if saw_pit && location == 1 {
                let p = world.position(id).unwrap();
                let start = self.road.get_or_insert(p);
                self.released = (p[0] - start[0]).hypot(p[2] - start[2]) >= 1.;
                if self.released {
                    eprintln!(
                        "Box {slot}: pit control off at {:.7}, peak {:.4} km/h",
                        fraction(world, id),
                        self.peak
                    );
                }
            } else {
                self.road = None;
            }
        }
        let flag = world
            .adapters
            .as_ref()
            .unwrap()
            .pit_lane_flag(&world.g, id)
            .unwrap();
        assert_eq!(
            flag,
            u8::from(!self.released),
            "Box {slot}: pit control flag"
        );
        assert_eq!(
            world.pit_exits.contains_key(&id),
            !self.released,
            "Box {slot}: exit state"
        );
    }

    pub(super) fn step(&mut self, world: &Simulator, id: i32, slot: usize) -> bool {
        let car = world.drivers[&id].0;
        let chassis = world.g.read::<u64>(car + 0xf10).unwrap();
        let body = world.g.read::<u64>(chassis + 8).unwrap();
        let v = world.g.read::<[f64; 3]>(body + 0x1d8).unwrap();
        let kmh = 3.6 * v.iter().map(|x| x * x).sum::<f64>().sqrt();
        self.speed(slot, world.tick, kmh, || fraction(world, id))
    }

    fn speed(&mut self, slot: usize, tick: u64, kmh: f64, position: impl FnOnce() -> f32) -> bool {
        assert!(kmh.is_finite());
        if !self.released {
            self.peak = self.peak.max(kmh);
            assert!(kmh <= 50., "Box {slot}: {kmh:.4} km/h at tick {tick}");
            return false;
        }
        // Ignore brief speed changes. Require 100 ms above the threshold.
        if kmh <= 50.5 {
            self.rise = None;
            return false;
        }
        let (start, position) = *self.rise.get_or_insert_with(|| (tick, position()));
        if tick - start < 40 {
            return false;
        }
        eprintln!("Box {slot}: sustained speed above 50.5 km/h from {position:.7}");
        true
    }
}

#[test]
#[should_panic(expected = "Box 3: 50.0100 km/h at tick 5")]
fn reject_a_peak_between_two_timing_samples() {
    let mut check = Check::default();
    assert!(!check.speed(3, 4, 50., || unreachable!()));
    check.speed(3, 5, 50.01, || unreachable!());
}

#[test]
fn start_the_interval_again_after_a_speed_drop() {
    let mut check = Check {
        released: true,
        ..Check::default()
    };
    for tick in 1..=39 {
        assert!(!check.speed(1, tick, 51., || 0.1));
    }
    assert!(!check.speed(1, 40, 50.5, || unreachable!()));
    for tick in 41..=80 {
        assert!(!check.speed(1, tick, 51., || 0.2));
    }
    assert!(check.speed(1, 81, 52., || unreachable!()));
    assert_eq!(check.rise, Some((41, 0.2)));
}
