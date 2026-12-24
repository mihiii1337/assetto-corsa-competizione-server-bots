//! Check complete timed laps with all three sectors at or after green.
use super::{Crossing, Simulator};
use crate::{schedule::Session, submission::Times};

#[derive(Default, Clone, Copy)]
pub(super) struct Lap {
    start: Option<i64>,
    sectors: [Option<Crossing>; 2],
    pub(super) finish: Option<Crossing>,
    pub(super) first: Option<Crossing>,
    pub(super) completed: u32,
    partial: bool,
    opening_counted: bool,
    valid: u32,
    exit: Exit,
}

#[derive(Default, Clone, Copy)]
struct Exit {
    span: Option<(u64, u64)>,
    longest: Option<(u64, u64)>,
}

impl Exit {
    // The race clock samples the 400 Hz simulation every fourth step.
    fn prolonged(&mut self, step: u64, outside: bool) -> bool {
        if !outside {
            self.span = None;
            return false;
        }
        let start = match self.span {
            Some((start, last)) if step.checked_sub(last) == Some(4) => start,
            _ => step,
        };
        self.span = Some((start, step));
        // Keep the first interval on a tie. One sample alone has no duration.
        if step - start > self.longest.map_or(0, |(a, b)| b - a) {
            self.longest = self.span;
        }
        step - start >= 20 * 400
    }
}

impl Lap {
    pub(super) fn measure(
        &mut self,
        world: &mut Simulator,
        id: i32,
        session: &Session,
        times: &mut Times,
        target: u32,
        green_shown: bool,
    ) {
        if self.finish.is_some() {
            return;
        }
        let green = session.schedule.bounds[3].ceil() as i64;
        let mut events = [Crossing::default(); 3];
        let mut location = 0;
        let n = world
            .session_sample(id, &mut events, &mut location, Some(session))
            .expect("Read the race clock");
        assert!(location <= 2);
        let outside = green_shown && world.outside_race_width(id);
        if self.exit.prolonged(world.tick, outside) {
            let number = &world.models[&id]["raceNumber"];
            panic!(
                "Car #{number} (ID {id}) stayed outside the measured track width for 20 s. Step {}.",
                world.tick
            );
        }
        let start = world.lap_start(id);
        let mut frames = Vec::new();
        for &event in &events[..n] {
            times.clock_crossing(session, event, start, &mut frames);
            if event.stamp < green {
                assert!(frames.is_empty());
            }
        }
        let partial = world.partial_lap(id);
        if partial {
            assert_eq!(start, Some(green));
            self.partial = true;
        }
        self.observe(start, green, &events[..n]);
        if let Some(finish) = self.finish {
            if self.partial && !self.opening_counted {
                assert_eq!((self.completed, times.laps), (0, 1));
                self.opening_counted = true;
                assert_ne!(finish.reason, 1, "A partial lap cannot set a best time");
                assert_eq!(times.eligible, 0);
                assert_eq!(times.sectors, 3);
                assert_eq!(finish.splits.iter().sum::<i64>(), finish.stamp - green);
                eprintln!(
                    "Car {id}: opening lap {:?} ms, reason {}, finish {} ms after green",
                    finish.splits,
                    finish.reason,
                    finish.stamp - green
                );
                self.finish = None;
                return;
            }
            self.record(target);
            if self.completed == target {
                if let Some((start, end)) = self.exit.longest {
                    let number = &world.models[&id]["raceNumber"];
                    let ms = (end - start) / 4 * 10;
                    eprintln!(
                        "Car #{number} (ID {id}): longest interval outside the measured track width: {ms} ms, steps {start} to {end}"
                    );
                }
            }
            let reported = self.completed + u32::from(self.opening_counted);
            assert_eq!(
                (times.sectors, times.laps),
                (3 * reported, reported),
                "Car {id}"
            );
            assert_eq!(times.eligible, self.valid, "Car {id}");
            if target > 1 {
                eprintln!(
                    "Car {id}: race lap {} {:?} ms, reason {}, finish {}",
                    self.completed, finish.splits, finish.reason, finish.stamp
                );
            }
            assert_eq!(times.last.map(i64::from), Some(finish.splits.iter().sum()));
            if let Some(issue) = world.lap_issue(id, finish) {
                eprintln!(
                    "Car {id}: {} at {:.6}, step {}",
                    issue.limit_check.unwrap_or(issue.reason),
                    issue.track_fraction,
                    issue.tick
                );
                if let Some(sample) = issue.limit_sample {
                    eprintln!(
                        "First limit sample for car {id} at step {}: {}",
                        issue.tick,
                        serde_json::to_string(&sample).unwrap()
                    );
                }
                if let Some(sample) = issue.missing_surface {
                    eprintln!(
                        "Missing surface for car {id} at step {}: {}",
                        issue.tick,
                        serde_json::to_string(&sample).unwrap()
                    );
                }
            }
        }
    }

    // Keep the measured finish as the start of the next lap. Leave the
    // finish flag set only when the driver has completed the required laps.
    fn record(&mut self, target: u32) {
        let finish = self.finish.expect("Missing finish");
        self.first.get_or_insert(finish);
        self.completed += 1;
        self.valid += u32::from(finish.reason == 1);
        if self.completed < target {
            assert_eq!(
                self.start,
                Some(finish.stamp),
                "Missing start after the finish"
            );
            self.finish = None;
        }
    }

    fn observe(&mut self, current: Option<i64>, green: i64, events: &[Crossing]) {
        for &event in events {
            if event.sector < 2 {
                if self.start.is_some_and(|s| {
                    s >= green
                        || (event.sector == 0 && event.stamp >= green)
                        || self.sectors[0].is_some()
                }) && self.finish.is_none()
                {
                    assert_eq!(
                        self.sectors.iter().flatten().count(),
                        event.sector as usize,
                        "Incorrect race sector order"
                    );
                    self.sectors[event.sector as usize] = Some(event);
                }
                continue;
            }
            assert_eq!(event.sector, 2);
            if let Some(start) = self
                .start
                .filter(|&s| (s >= green || self.sectors[0].is_some()) && self.finish.is_none())
            {
                let [a, b] = self.sectors.map(|v| v.expect("Missing race sector"));
                let parts = [a.stamp - start, b.stamp - a.stamp, event.stamp - b.stamp];
                assert!(parts.iter().all(|&v| v > 0));
                assert_eq!(a.splits[0], parts[0]);
                assert_eq!(b.splits[..2], parts[..2]);
                assert_eq!(event.splits, parts);
                if event.reason == 1 {
                    assert_eq!([a.reason, b.reason], [1, 1]);
                }
                self.finish = Some(event);
            }
            self.sectors = [None; 2];
            self.start = Some(event.stamp);
        }
        if self.partial && !self.opening_counted && self.finish.is_none() {
            assert_eq!(
                current,
                Some(green),
                "Opening lap clock reset before the first finish"
            );
        }
        // A reset before the first complete lap can start a new attempt.
        // After that lap, only a finish can change the start time.
        if self.completed > 0 || self.opening_counted {
            assert_eq!(current, self.start, "Race clock reset between timed laps");
        }
        if self.start != current {
            self.sectors = [None; 2];
            self.start = current;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn detect_a_moving_car_outside_the_track_for_twenty_seconds() {
        let mut exit = Exit::default();
        for step in (400..8400).step_by(4) {
            assert!(!exit.prolonged(step, true));
        }
        assert!(exit.prolonged(8400, true));
        assert_eq!(exit.longest, Some((400, 8400)));
    }

    #[test]
    fn keep_the_longest_continuous_interval_until_the_last_finish() {
        let mut exit = Exit::default();
        assert!(!exit.prolonged(4, true));
        assert_eq!(exit.longest, None);
        for step in [8, 12, 20, 24, 28] {
            assert!(!exit.prolonged(step, true));
        }
        assert_eq!(exit.longest, Some((4, 12)));
        assert!(!exit.prolonged(32, false));
        for step in (36..8036).step_by(4) {
            assert!(!exit.prolonged(step, true));
        }
        assert!(!exit.prolonged(8036, false));
        assert!(!exit.prolonged(8040, true));
        assert_eq!(exit.longest, Some((36, 8032)));
    }

    #[test]
    fn require_consecutive_outside_samples() {
        let mut exit = Exit::default();
        for step in (400..8400).step_by(4) {
            assert!(!exit.prolonged(step, true));
        }
        assert!(!exit.prolonged(8404, true)); // No sample at step 8400.
        for step in (8408..16404).step_by(4) {
            assert!(!exit.prolonged(step, true));
        }
        assert!(!exit.prolonged(16404, false));
        assert!(!exit.prolonged(16408, true));
    }

    fn reports(reason: u32) -> [Crossing; 3] {
        [0, 1, 2].map(|sector| {
            let mut splits = [0; 3];
            splits[..=sector as usize].fill(10);
            Crossing {
                sector,
                stamp: 110 + i64::from(sector) * 10,
                reason,
                splits,
            }
        })
    }

    #[test]
    fn keep_a_start_before_green_only_if_sector_one_ends_at_or_after_green() {
        for green in [105, 110, 115] {
            let mut lap = Lap::default();
            lap.observe(Some(100), green, &[]);
            lap.observe(Some(130), green, &reports(1));
            assert_eq!(lap.finish.is_some(), green <= 110);
        }
    }

    #[test]
    fn exclude_the_formation_and_keep_an_invalid_first_lap() {
        let mut lap = Lap::default();
        lap.observe(Some(70), 100, &[]);
        lap.observe(
            Some(100),
            100,
            &[Crossing {
                sector: 2,
                stamp: 100,
                reason: 1,
                ..Crossing::default()
            }],
        );
        assert!(lap.finish.is_none());
        lap.observe(Some(130), 100, &reports(4));
        assert_eq!(lap.finish.unwrap().reason, 4);
        let mut later = reports(1);
        for e in &mut later {
            e.stamp += 30;
        }
        lap.observe(Some(160), 100, &later);
        assert_eq!(lap.finish.unwrap().reason, 4);
    }

    #[test]
    fn keep_each_lap_result_and_the_first_finish() {
        let mut lap = Lap::default();
        lap.observe(Some(100), 105, &[]);
        for (index, reason) in [4, 1, 2].into_iter().enumerate() {
            let mut next = reports(reason);
            for event in &mut next {
                event.stamp += 30 * index as i64;
            }
            lap.observe(Some(next[2].stamp), 105, &next);
            lap.record(3);
            assert_eq!(lap.completed, index as u32 + 1);
            assert_eq!(lap.valid, u32::from(index >= 1));
            assert_eq!(lap.first.unwrap().stamp, 130);
            assert_eq!(lap.first.unwrap().reason, 4);
            assert_eq!(lap.finish.is_some(), index == 2);
        }
        assert_eq!(lap.finish.unwrap().stamp, 190);
    }

    #[test]
    #[should_panic(expected = "Race clock reset between timed laps")]
    fn reject_a_reset_before_sector_one_of_the_second_lap() {
        let mut lap = Lap::default();
        lap.observe(Some(100), 0, &[]);
        lap.observe(Some(130), 0, &reports(1));
        lap.record(3);
        lap.observe(None, 0, &[]);
    }

    #[test]
    #[should_panic(expected = "Race clock reset between timed laps")]
    fn reject_a_different_start_before_sector_one_of_the_third_lap() {
        let mut lap = Lap::default();
        lap.observe(Some(100), 0, &[]);
        lap.observe(Some(130), 0, &reports(4));
        lap.record(3);
        let mut next = reports(1);
        for event in &mut next {
            event.stamp += 30;
        }
        lap.observe(Some(160), 0, &next);
        lap.record(3);
        lap.observe(Some(161), 0, &[]);
    }

    #[test]
    #[should_panic(expected = "Opening lap clock reset before the first finish")]
    fn report_a_reset_during_the_opening_lap() {
        let mut lap = Lap {
            partial: true,
            ..Default::default()
        };
        lap.observe(Some(100), 100, &[]);
        lap.observe(None, 100, &[]);
    }

    #[test]
    fn accept_a_complete_lap_after_a_clock_reset() {
        let mut lap = Lap::default();
        lap.observe(Some(10), 0, &[]);
        lap.observe(Some(10), 0, &reports(4)[..2]);
        lap.observe(None, 0, &[]);
        assert!(lap.sectors.iter().all(Option::is_none));
        lap.observe(Some(100), 0, &[]);
        lap.observe(Some(100), 0, &reports(1)[..2]);
        lap.observe(Some(130), 0, &reports(1)[2..]);
        assert_eq!(lap.finish.unwrap().splits, [10; 3]);
    }

    #[test]
    #[should_panic(expected = "Missing race sector")]
    fn reject_a_finish_without_two_sector_reports() {
        let mut lap = Lap::default();
        lap.observe(Some(100), 0, &[]);
        lap.observe(Some(130), 0, &reports(1)[2..]);
    }

    #[test]
    #[should_panic(expected = "Incorrect race sector order")]
    fn reject_a_reversed_sector_pair() {
        let mut lap = Lap::default();
        lap.observe(Some(100), 0, &[]);
        let [a, b, c] = reports(1);
        lap.observe(Some(130), 0, &[b, a, c]);
    }

    #[test]
    #[should_panic(expected = "Incorrect race sector order")]
    fn reject_a_repeated_sector() {
        let mut lap = Lap::default();
        lap.observe(Some(100), 0, &[]);
        let [a, b, c] = reports(1);
        lap.observe(Some(130), 0, &[a, a, b, c]);
    }
}
