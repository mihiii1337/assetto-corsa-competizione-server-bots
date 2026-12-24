//! Check each driver's time from the first release until all drivers have a valid lap.
use super::*;

#[test]
#[ignore = "Requires ACC_BOT_TEST_GAME, a local profile or pack and Windows Hypervisor Platform"]
fn full_field_qualifying() {
    qualifying_field(Goal::Qualifying);
}

#[test]
#[ignore = "Requires ACC_BOT_TEST_GAME, a local profile or pack and Windows Hypervisor Platform"]
fn repeated_qualifying_laps() {
    qualifying_field(Goal::RepeatedLaps);
}

fn qualifying_field(goal: Goal) {
    let _guard = OFFLINE_WORLD.lock().unwrap_or_else(|e| e.into_inner());
    let (root, track) = measured_profile();
    let mut world = cold_world(&root, track);
    let ids: Vec<_> = world.drivers.keys().copied().collect();
    assert_eq!(ids.len(), FIELD);
    let mut cars: Vec<_> = ids
        .into_iter()
        .enumerate()
        .map(|(i, id)| Departure::prepare(&mut world, id, i + 1))
        .collect();
    run(&mut world, &mut cars, goal);
    print_times(&cars);
    let mut times = Vec::with_capacity(FIELD);
    for car in &cars {
        let ms = car.laps.best_ms.expect("Each car must have a valid time");
        times.push((car.id, ms));
    }
    eprintln!("ACC_BOT_TEST_RACE_GRID={}", grid_by_time(times));
}

pub(super) fn print_times(cars: &[Departure]) {
    for car in cars {
        eprintln!("{}", car.laps.result_line(car.id, car.number));
    }
}

// For equal times, use the lower local ID first. Online, the server assigns the slots.
fn grid_by_time(mut times: Vec<(i32, i64)>) -> String {
    times.sort_unstable_by_key(|&(id, ms)| (ms, id));
    let mut slots: Vec<_> = times
        .into_iter()
        .enumerate()
        .map(|(i, (id, _))| (id, i + 1))
        .collect();
    slots.sort_unstable();
    slots
        .into_iter()
        .map(|(_, slot)| slot.to_string())
        .collect::<Vec<_>>()
        .join(",")
}

#[derive(Default)]
pub(super) struct Laps {
    sectors: [Option<Crossing>; 2],
    start: Option<i64>,
    pub(super) completed: usize,
    pub(super) best_ms: Option<i64>,
}

impl Laps {
    fn result_line(&self, id: i32, number: u16) -> String {
        let driver = format!("Driver ID {id} (car #{number})");
        match self.best_ms {
            Some(ms) => format!("{driver}: best qualifying time {ms} ms"),
            None => format!(
                "{driver}: no valid time, completed laps = {}",
                self.completed
            ),
        }
    }

    pub(super) fn sample(
        &mut self,
        number: u16,
        on_track: bool,
        start: Option<i64>,
        events: &[Crossing],
    ) {
        // A reverse crossing can reset the clock without a finish report.
        // Check a reported finish against the previous start before using the new one.
        if events.iter().all(|event| event.sector != 2) && self.start != start {
            self.sectors = [None; 2];
            self.start = start;
        }
        for &event in events {
            self.observe(number, on_track, event);
        }
        assert_eq!(self.start, start, "Car #{number}: incorrect lap start");
    }

    fn observe(&mut self, number: u16, on_track: bool, event: Crossing) {
        match event.sector {
            0 => self.sectors = [Some(event), None],
            1 => self.sectors[1] = Some(event),
            2 => {
                self.completed += 1;
                if event.reason == 1 {
                    assert!(on_track, "Car #{number} did not leave the pits");
                    self.check_time(number, event);
                    let ms = event.splits.iter().sum::<i64>();
                    if self.best_ms.is_none() {
                        eprintln!(
                            "Car #{number}: valid lap {} in {} ms, sectors {:?}",
                            self.completed, ms, event.splits
                        );
                    }
                    self.best_ms = Some(self.best_ms.map_or(ms, |best| best.min(ms)));
                }
                // An invalid lap also gives the start time of the next lap.
                self.start = Some(event.stamp);
                self.sectors = [None; 2];
            }
            sector => panic!("Car #{number}: unknown sector {sector}"),
        }
    }

    fn check_time(&self, number: u16, end: Crossing) {
        let [Some(first), Some(second)] = self.sectors else {
            panic!("Car #{number}: missing or out-of-order sectors");
        };
        let start = self
            .start
            .unwrap_or_else(|| panic!("Car #{number}: no start time"));
        let times = [
            first.stamp - start,
            second.stamp - first.stamp,
            end.stamp - second.stamp,
        ];
        assert_eq!([first.reason, second.reason], [1, 1], "Car #{number}");
        assert!(times.iter().all(|&t| t > 0), "Car #{number}: {times:?}");
        assert_eq!(first.splits[0], times[0], "Car #{number}");
        assert_eq!(second.splits[..2], times[..2], "Car #{number}");
        assert_eq!(end.splits, times, "Car #{number}");
    }
}

fn report(sector: u32, stamp: i64, splits: [i64; 3]) -> Crossing {
    Crossing {
        sector,
        stamp,
        splits,
        reason: 1,
    }
}

#[test]
fn report_slots_in_driver_id_order_and_break_ties_by_id() {
    let times = (1..=24)
        .rev()
        .map(|id| (id, if id == 4 { 85 } else { 90 }))
        .collect();
    let grid = grid_by_time(times);
    let Ok(Order::Slots(slots)) = race_order(Some(grid.as_ref())) else {
        panic!("The race test must accept the qualifying grid");
    };
    assert_eq!(&slots[..5], &[2, 3, 4, 1, 5]);
    assert!(slots[5..].iter().copied().eq(6..=24));
}

#[test]
fn use_the_fastest_valid_time_in_the_complete_run() {
    let mut laps = Laps::default();
    let mut start = 0;
    laps.sample(7, true, Some(start), &[]);
    for (split, reason, best) in [(32, 1, 96), (30, 1, 90), (25, 4, 90), (33, 1, 90)] {
        let finish = start + 3 * split;
        let mut end = report(2, finish, [split; 3]);
        end.reason = reason;
        laps.sample(
            7,
            true,
            Some(finish),
            &[
                report(0, start + split, [split, 0, 0]),
                report(1, start + 2 * split, [split, split, 0]),
                end,
            ],
        );
        assert_eq!(laps.best_ms, Some(best));
        assert_eq!(
            laps.result_line(3, 7),
            format!("Driver ID 3 (car #7): best qualifying time {best} ms")
        );
        start = finish;
    }
}

#[test]
fn report_missing_times_without_assigning_a_lap_time() {
    let mut laps = Laps::default();
    assert_eq!(
        laps.result_line(12, 35),
        "Driver ID 12 (car #35): no valid time, completed laps = 0"
    );
    let mut finish = report(2, 90, [30; 3]);
    finish.reason = 4;
    laps.observe(35, true, finish);
    assert_eq!(
        laps.result_line(12, 35),
        "Driver ID 12 (car #35): no valid time, completed laps = 1"
    );
    assert!(!Goal::Qualifying.reached(&laps));
}

#[test]
fn keep_measuring_after_the_first_valid_lap() {
    let mut laps = Laps::default();
    laps.sample(7, true, Some(0), &[]);
    for lap in 1..=3 {
        let finish = lap * 90;
        let mut end = report(2, finish, [30; 3]);
        if lap == 3 {
            end.reason = 4;
        }
        laps.sample(
            7,
            true,
            Some(finish),
            &[
                report(0, finish - 60, [30, 0, 0]),
                report(1, finish - 30, [30, 30, 0]),
                end,
            ],
        );
        assert!(Goal::Qualifying.reached(&laps));
        assert_eq!(Goal::RepeatedLaps.reached(&laps), lap == 3);
    }
}

#[test]
fn require_a_valid_time_even_after_three_invalid_laps() {
    let mut laps = Laps::default();
    assert!(Goal::Departure.reached(&laps));
    for lap in 1..=3 {
        let mut end = report(2, lap * 90, [30; 3]);
        end.reason = 4;
        laps.observe(7, true, end);
    }
    assert!(!Goal::Qualifying.reached(&laps));
    assert!(!Goal::RepeatedLaps.reached(&laps));
    laps.observe(7, true, report(0, 300, [30, 0, 0]));
    laps.observe(7, true, report(1, 330, [30, 30, 0]));
    laps.observe(7, true, report(2, 360, [30; 3]));
    assert!(Goal::RepeatedLaps.reached(&laps));
}

#[test]
fn accept_a_valid_lap_after_an_invalid_lap() {
    let mut laps = Laps::default();
    laps.observe(
        7,
        false,
        Crossing {
            reason: 5,
            ..report(2, 90, [30; 3])
        },
    );
    assert_eq!(laps.best_ms, None);
    laps.observe(7, true, report(0, 110, [20, 0, 0]));
    laps.observe(7, true, report(1, 135, [20, 25, 0]));
    laps.observe(7, true, report(2, 165, [20, 25, 30]));
    assert_eq!(laps.best_ms, Some(75));
    assert_eq!(laps.completed, 2);
}

#[test]
#[should_panic(expected = "Car #8: missing or out-of-order sectors")]
fn reject_a_second_sector_from_the_previous_lap() {
    let mut laps = Laps::default();
    laps.observe(8, true, report(0, 20, [20, 0, 0]));
    laps.observe(8, true, report(1, 45, [20, 25, 0]));
    laps.observe(
        8,
        true,
        Crossing {
            reason: 4,
            ..report(2, 75, [20, 25, 30])
        },
    );
    laps.observe(8, true, report(0, 95, [20, 0, 0]));
    laps.observe(8, true, report(2, 150, [20, 25, 30]));
}

#[test]
#[should_panic(expected = "Car #9")]
fn reject_a_finish_that_disagrees_with_the_sector_times() {
    let mut laps = Laps::default();
    laps.sample(9, true, Some(0), &[]);
    laps.observe(9, true, report(0, 20, [20, 0, 0]));
    laps.observe(9, true, report(1, 45, [20, 25, 0]));
    laps.observe(9, true, report(2, 76, [20, 25, 30]));
}

#[test]
fn use_the_new_start_after_a_reverse_crossing() {
    use crate::clock::{bridge_clock_observe, Clock, Sample};
    let mut clock = Clock::new([0.33, 0.71, 0.99], 100.).unwrap();
    let mut laps = Laps::default();
    let mut events = [Crossing::default(); 3];
    let path = (0..=199).chain([198, 199]).chain(200..=399);
    for (index, distance) in path.enumerate() {
        let sample = Sample {
            position: (distance % 100) as f64 / 100.,
            time: index as f64 * 10.,
            reason: 1,
            ..Sample::default()
        };
        let count = unsafe { bridge_clock_observe(&mut clock, &sample, &mut events) };
        laps.sample(42, true, clock.lap_start(), &events[..count as usize]);
        match index {
            199 => assert_eq!(laps.start, Some(1990)),
            200 => assert_eq!(laps.start, None),
            201 => assert_eq!(laps.start, Some(2010)),
            _ => (),
        }
    }
    assert_eq!(laps.completed, 3);
    assert_eq!(laps.start, Some(4010));
    assert!(laps.best_ms.is_some());
}

#[test]
#[should_panic(expected = "Car #10")]
fn reject_an_incorrect_first_sector_after_a_finish() {
    let mut laps = Laps::default();
    laps.sample(10, true, Some(0), &[]);
    for (i, stamp) in [10, 20, 30].into_iter().enumerate() {
        laps.observe(10, true, report(i as u32, stamp, [10; 3]));
    }
    laps.observe(10, true, report(0, 41, [10, 0, 0]));
    laps.observe(10, true, report(1, 51, [10, 10, 0]));
    laps.observe(10, true, report(2, 61, [10; 3]));
}
