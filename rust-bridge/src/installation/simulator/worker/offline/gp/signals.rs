//! Give the control loop two estimates for green. Keep the lap clock unchanged.
use super::super::super::group::control_schedule;
use super::{Schedule, Session, Simulator, FIELD};

const STEPS: u32 = 380;
const STEP_MS: f64 = 2.5;

pub(super) struct Field {
    peers: [Session; FIELD],
    counters: [u64; FIELD + 1],
}

impl Field {
    pub(super) fn new(mut schedule: Schedule) -> Self {
        let green = schedule.bounds[3];
        assert!(green - schedule.bounds[2] > f64::from(STEPS + 1) * STEP_MS);
        schedule.present = 63;
        schedule.bounds[4] = green + 240_000.;
        schedule.bounds[5] = schedule.bounds[4];
        // The last peer has the early time. Selection of that peer alone
        // would remove the limit 950 ms before the last signal.
        let peers = std::array::from_fn(|i| {
            let mut s = schedule;
            if i >= 2 {
                s.bounds[3] -= f64::from(STEPS) * STEP_MS;
            }
            let mut peer = Session::default();
            peer.update(s);
            assert_ne!(peer.valid, 0);
            peer
        });
        Self {
            peers,
            counters: [0; FIELD + 1],
        }
    }

    pub(super) fn control(&mut self, now: f64, green_seen: bool) -> Schedule {
        let late = self.peers[0].schedule;
        let early = self.peers[FIELD - 1].schedule;
        // More cars get the correction while the two times still differ.
        if now >= early.bounds[3] + 400. && self.peers[2].schedule.bounds[3] != late.bounds[3] {
            for peer in &mut self.peers[2..FIELD - 2] {
                peer.update(late);
            }
        }
        control_schedule(self.peers.iter(), now, green_seen).unwrap()
    }

    pub(super) fn check(&mut self, world: &Simulator, data: u64, tick: u32, green: u32) {
        assert_eq!(world.green_seen, tick >= green, "Green at step {tick}");
        if tick == green {
            let control = world.formation.unwrap();
            assert_eq!((control.mode, control.command), (1, 2));
        }
        if !(green - STEPS - 1..green).contains(&tick) {
            return;
        }
        assert_eq!(world.formation.unwrap().mode, 6);
        assert_eq!(world.grid_slots.len(), FIELD);
        for &slot in world.grid_slots.values() {
            let previous = &mut self.counters[slot - 1];
            let ptr = data + 24 * (slot as u64 - 1);
            let count = world.g.read::<u64>(ptr).unwrap();
            if tick >= green - STEPS {
                assert_eq!(count, *previous + 1, "Slot {slot} at step {tick}");
            }
            *previous = count;
            let speed = world.g.read::<f64>(ptr + 8).unwrap();
            assert!(
                (0.0..=70.).contains(&speed),
                "Slot {slot} at step {tick}: {speed} km/h"
            );
        }
    }
}

#[test]
fn use_the_later_signal_on_each_step_when_the_majority_changes() {
    let mut field = Field::new(Schedule {
        kind: 10,
        index: 2,
        present: 15,
        bounds: [0., 1000., 2000., 6000., 0., 0., 0.],
    });
    for tick in 0..=STEPS {
        let now = 6000. - f64::from(STEPS - tick) * STEP_MS;
        let control = field.control(now, false);
        let early = field
            .peers
            .iter()
            .filter(|s| s.schedule.phase(now) == 4)
            .count();
        assert_eq!(
            early,
            match tick {
                0..160 => FIELD - 2,
                160..STEPS => 2,
                _ => FIELD,
            }
        );
        assert_eq!(control.phase(now), if tick < STEPS { 3 } else { 4 });
    }
}
