//! Check each driver's time from the first release until all drivers have a valid lap.
use super::*;

#[test]
#[ignore = "Requires ACC_BOT_TEST_GAME, ACC_BOT_TEST_PROFILE and Windows Hypervisor Platform"]
fn full_field_qualifying() {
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
    run(&mut world, &mut cars, Goal::Qualifying);
}

#[derive(Default)]
pub(super) struct Laps {
    sectors: [Option<Crossing>; 2],
    finish: Option<i64>,
    pub(super) completed: usize,
    pub(super) valid: bool,
}

impl Laps {
    pub(super) fn observe(&mut self, number: u16, on_track: bool, event: Crossing) {
        match event.sector {
            0 => self.sectors = [Some(event), None],
            1 => self.sectors[1] = Some(event),
            2 => {
                self.completed += 1;
                if event.reason == 1 {
                    assert!(on_track, "Car #{number} did not leave the pits");
                    self.check_time(number, event);
                    if !self.valid {
                        eprintln!(
                            "Car #{number}: valid lap {} in {} ms, sectors {:?}",
                            self.completed,
                            event.splits.iter().sum::<i64>(),
                            event.splits
                        );
                        self.valid = true;
                    }
                }
                // An invalid lap also gives the start time of the next lap.
                self.finish = Some(event.stamp);
                self.sectors = [None; 2];
            }
            sector => panic!("Car #{number}: unknown sector {sector}"),
        }
    }

    fn check_time(&self, number: u16, end: Crossing) {
        let [Some(first), Some(second)] = self.sectors else {
            panic!("Car #{number}: missing or out-of-order sectors");
        };
        // The first start-line crossing does not produce a finish report.
        let start = self.finish.unwrap_or(first.stamp - first.splits[0]);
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
    assert!(!laps.valid);
    laps.observe(7, true, report(0, 110, [20, 0, 0]));
    laps.observe(7, true, report(1, 135, [20, 25, 0]));
    laps.observe(7, true, report(2, 165, [20, 25, 30]));
    assert!(laps.valid);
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
    laps.observe(9, true, report(0, 20, [20, 0, 0]));
    laps.observe(9, true, report(1, 45, [20, 25, 0]));
    laps.observe(9, true, report(2, 76, [20, 25, 30]));
}
