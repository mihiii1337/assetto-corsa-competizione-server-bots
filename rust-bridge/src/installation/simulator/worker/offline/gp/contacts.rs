//! Monitor pairs in the fixed local field during formation and optional race laps.
use super::{Simulator, FIELD};
use std::collections::BTreeMap;

// Layout of Graph in rust-guest/field.rs. The contact matrix has 64 columns.
const OTHER_COUNT: u64 = 28;
const OWN: u64 = 32;
const OTHER: u64 = OWN + 64 * 8;
const ROW_BYTES: u64 = 64 * 4;

#[derive(Default, Debug, PartialEq)]
struct Contact {
    first: u32,
    last: u32,
    steps: u32,
    intervals: u32,
    current: u32,
    longest: u32,
    longest_start: u32,
}

impl Contact {
    fn step(&mut self, tick: u32) {
        if self.steps == 0 {
            self.first = tick;
        } else if self.last == tick {
            // The contact matrix can report the pair in both directions.
            return;
        }
        if self.steps == 0 || self.last.checked_add(1) != Some(tick) {
            self.intervals += 1;
            self.current = 0;
        }
        self.steps += 1;
        self.last = tick;
        self.current += 1;
        if self.current > self.longest {
            self.longest = self.current;
            self.longest_start = tick - (self.current - 1);
        }
    }

    fn report_intervals(&self) {
        eprintln!(
            "  Contact intervals: {}. Longest interval: {} steps from step {}.",
            self.intervals, self.longest, self.longest_start
        );
    }
}

#[derive(Default)]
pub(super) struct Check {
    base: u64,
    bodies: [u64; FIELD],
    ids: [i32; FIELD],
    counters: [u64; 2],
    previous: [[u32; FIELD]; FIELD],
    pairs: BTreeMap<(usize, usize), Contact>,
    green: Option<u32>,
    finished: [bool; FIELD],
    race_pairs: BTreeMap<(usize, usize), Contact>,
}

impl Check {
    pub(super) fn start(world: &Simulator) -> Self {
        let adapter = world.adapters.as_ref().unwrap();
        let g = &world.g;
        assert_eq!(adapter.roster_counts(g).unwrap(), [FIELD as u32, 0]);
        let base = adapter.contact_base();
        let graph = adapter.contact_graph();
        let bodies = g.read::<[u64; FIELD]>(graph + OWN).unwrap();
        assert_eq!(g.read::<[u64; FIELD]>(graph + OTHER).unwrap(), [0; FIELD]);
        let mut ids = [0; FIELD];
        for (i, body) in bodies.iter().enumerate() {
            assert_ne!(*body, 0);
            assert!(!bodies[..i].contains(body));
            ids[i] = world
                .drivers
                .iter()
                .find_map(|(&id, &(car, _))| {
                    let wrapper = g.read::<u64>(car + 0xf10).unwrap();
                    (g.read::<u64>(wrapper + 8).unwrap() == *body).then_some(id)
                })
                .expect("Match the contact body to a local driver");
        }
        let counters = g.read::<[u64; 2]>(base).unwrap();
        assert_eq!(counters, [0; 2]);
        // Use the local bodies on both axes of the guest contact graph.
        // This changes only the observer. The driver roster stays the same.
        g.write(graph + OTHER, bodies).unwrap();
        g.write(graph + OTHER_COUNT, FIELD as u32).unwrap();
        Self {
            base,
            bodies,
            ids,
            counters,
            ..Self::default()
        }
    }

    pub(super) fn start_race(&mut self, green: u32) {
        assert!(self.green.replace(green).is_none());
    }

    pub(super) fn finish(&mut self, id: i32) {
        let index = self.ids.iter().position(|&driver| driver == id).unwrap();
        assert!(self.green.is_some() && !self.finished[index]);
        self.finished[index] = true;
    }

    pub(super) fn observe(&mut self, world: &Simulator, tick: u32) {
        let g = &world.g;
        let [changes, scans] = g.read::<[u64; 2]>(self.base).unwrap();
        let [last, previous_scans] = self.counters;
        assert!(scans > previous_scans, "No contact scan at step {tick}");
        self.counters = [changes, scans];
        if changes == last {
            return;
        }
        let base = self.base;
        let first = self.update(tick, changes.checked_sub(last).unwrap(), |i| {
            g.read::<[u32; FIELD]>(base + 20 + ROW_BYTES * i as u64)
                .unwrap()
        });
        // A later failure can stop the test before it prints the summaries.
        for (i, j, step) in first {
            let phase = if self.green.is_some() {
                "race"
            } else {
                "formation"
            };
            eprintln!(
                "First {phase} contact at step {step}: {} and {}",
                self.describe(world, i),
                self.describe(world, j)
            );
        }
    }

    fn update(
        &mut self,
        tick: u32,
        changes: u64,
        mut read: impl FnMut(usize) -> [u32; FIELD],
    ) -> Vec<(usize, usize, u32)> {
        let mut first = Vec::new();
        let mut delta = 0u64;
        for (i, row) in self.previous.iter_mut().enumerate() {
            let next = read(i);
            for (j, &value) in next.iter().enumerate() {
                if value != row[j] {
                    assert_ne!(i, j);
                    delta += u64::from(value.checked_sub(row[j]).unwrap());
                    // Keep all counter changes in the audit, including those after the finish.
                    let pair = (i.min(j), i.max(j));
                    let (contact, step) = if let Some(green) = self.green {
                        if self.finished[i] || self.finished[j] {
                            continue;
                        }
                        (self.race_pairs.entry(pair).or_default(), tick - green + 1)
                    } else {
                        (self.pairs.entry(pair).or_default(), tick)
                    };
                    if contact.steps == 0 {
                        first.push((pair.0, pair.1, step));
                    }
                    contact.step(step);
                }
            }
            *row = next;
        }
        assert_eq!(
            delta, changes,
            "Contact count does not match the local field"
        );
        first
    }

    fn describe(&self, world: &Simulator, i: usize) -> String {
        let id = self.ids[i];
        format!(
            "#{} (ID {id}, slot {})",
            world.models[&id]["raceNumber"], world.grid_slots[&id]
        )
    }

    pub(super) fn stop(&self, world: &Simulator) {
        let g = &world.g;
        let adapter = world.adapters.as_ref().unwrap();
        let graph = adapter.contact_graph();
        let base = self.base;
        assert_eq!(adapter.roster_counts(g).unwrap(), [FIELD as u32; 2]);
        assert_eq!(g.read::<[u64; FIELD]>(graph + OTHER).unwrap(), self.bodies);
        assert_eq!(g.read::<[u64; FIELD]>(graph + OWN).unwrap(), self.bodies);
        assert_eq!(g.read::<u32>(base + 16).unwrap(), 0);
        g.write(graph + OTHER_COUNT, 0u32).unwrap();
        g.write(graph + OTHER, [0u64; FIELD]).unwrap();
        g.write(base, [0u64; 2]).unwrap();
        g.write(base + 20, [0u32; 4096]).unwrap();
        let describe = |i| self.describe(world, i);
        for (&(i, j), c) in &self.pairs {
            eprintln!(
                "Formation contact: {} and {}, steps {} to {}, {} steps with contact",
                describe(i),
                describe(j),
                c.first,
                c.last,
                c.steps
            );
            c.report_intervals();
        }
        eprintln!("Before green: {} pairs with contact", self.pairs.len());
        if self.green.is_some() {
            for (&(i, j), c) in &self.race_pairs {
                eprintln!(
                    "Race contact: {} and {}, steps {} to {} after green, {} steps with contact",
                    describe(i),
                    describe(j),
                    c.first,
                    c.last,
                    c.steps
                );
                c.report_intervals();
            }
            eprintln!("After green: {} pairs with contact", self.race_pairs.len());
        }
    }

    pub(super) fn check(&self) {
        assert!(self.pairs.is_empty(), "Check the contacts before green");
        if self.green.is_some() {
            assert!(self.finished.iter().all(|&done| done));
            assert!(self.race_pairs.is_empty(), "Check the contacts after green");
        }
    }
}

#[test]
fn report_each_pair_once_per_phase_before_the_final_summary() {
    let mut c = Check {
        ids: std::array::from_fn(|i| i as i32 + 1),
        ..Check::default()
    };
    let mut counts = [[0; FIELD]; FIELD];
    counts[2][1] = 2;
    counts[1][2] = 2;
    counts[4][0] = 1;
    assert_eq!(c.update(0, 5, |i| counts[i]), [(1, 2, 0), (0, 4, 0)]);
    counts[2][1] += 1;
    assert!(c.update(7, 1, |i| counts[i]).is_empty());
    c.start_race(8);
    counts[2][1] += 1;
    assert_eq!(c.update(8, 1, |i| counts[i]), [(1, 2, 1)]);
    c.finish(c.ids[4]);
    counts[4][0] += 1;
    counts[1][2] += 1;
    counts[3][0] = 1;
    assert_eq!(c.update(12, 3, |i| counts[i]), [(0, 3, 5)]);
}

#[test]
fn count_one_step_per_pair_even_with_multiple_joints() {
    let mut c = Check::default();
    let mut counts = [[0; FIELD]; FIELD];
    for tick in [0, 1, 8] {
        counts[2][6] += 3;
        counts[6][2] += 3;
        c.update(tick, 6, |i| counts[i]);
    }
    counts[23][0] = 1;
    c.update(10, 1, |i| counts[i]);
    assert_eq!(c.pairs.len(), 2);
    assert_eq!(
        c.pairs[&(2, 6)],
        Contact {
            first: 0,
            last: 8,
            steps: 3,
            intervals: 2,
            current: 1,
            longest: 2,
            longest_start: 0,
        }
    );
    assert_eq!(
        c.pairs[&(0, 23)],
        Contact {
            first: 10,
            last: 10,
            steps: 1,
            intervals: 1,
            current: 1,
            longest: 1,
            longest_start: 10,
        }
    );
}

#[test]
fn split_contact_at_green_and_ignore_only_finished_pairs() {
    let mut c = Check {
        ids: std::array::from_fn(|i| (FIELD - i) as i32),
        ..Check::default()
    };
    let mut counts = [[0; FIELD]; FIELD];
    counts[2][6] = 1;
    c.update(9, 1, |i| counts[i]);
    c.start_race(10);
    counts[2][6] += 1;
    counts[6][2] = 1;
    c.update(10, 2, |i| counts[i]);
    counts[6][2] += 2;
    c.update(12, 2, |i| counts[i]);
    c.finish(c.ids[6]);
    counts[6][2] += 1;
    counts[2][6] += 1;
    counts[3][2] = 1;
    c.update(13, 3, |i| counts[i]);
    counts[6][2] += 1;
    c.update(14, 1, |i| counts[i]);
    assert_eq!(c.pairs.len(), 1);
    assert_eq!(c.pairs[&(2, 6)].last, 9);
    assert_eq!(c.race_pairs.len(), 2);
    assert_eq!(
        c.race_pairs[&(2, 6)],
        Contact {
            first: 1,
            last: 3,
            steps: 2,
            intervals: 2,
            current: 1,
            longest: 1,
            longest_start: 1,
        }
    );
    assert_eq!(
        c.race_pairs[&(2, 3)],
        Contact {
            first: 4,
            last: 4,
            steps: 1,
            intervals: 1,
            current: 1,
            longest: 1,
            longest_start: 4,
        }
    );
}

#[test]
fn keep_the_first_longest_interval_when_contact_resumes() {
    let mut c = Contact::default();
    for tick in [0, 0, 3, 4, 4, 5, 8, 9, 10, 12] {
        c.step(tick);
    }
    assert_eq!((c.first, c.last, c.steps), (0, 12, 8));
    assert_eq!((c.intervals, c.current), (4, 1));
    assert_eq!((c.longest_start, c.longest), (3, 3));
}

#[test]
#[should_panic(expected = "Check the contacts after green")]
fn reject_a_contact_on_the_first_race_step() {
    let mut c = Check::default();
    c.start_race(30);
    let mut counts = [[0; FIELD]; FIELD];
    counts[0][1] = 1;
    c.update(30, 1, |i| counts[i]);
    c.finished.fill(true);
    c.check();
}

#[test]
#[should_panic(expected = "Check the contacts before green")]
fn keep_a_formation_contact_when_the_race_starts() {
    let mut c = Check::default();
    let mut counts = [[0; FIELD]; FIELD];
    counts[0][1] = 1;
    c.update(29, 1, |i| counts[i]);
    c.start_race(30);
    c.finished.fill(true);
    c.check();
}

#[test]
#[should_panic(expected = "Contact count does not match the local field")]
fn reject_incomplete_contact_data() {
    Check::default().update(5, 1, |_| [0; FIELD]);
}
