//! Check the first complete timed lap with all three sectors at or after green.
use super::{Crossing, Simulator};
use crate::{schedule::Session, submission::Times};

#[derive(Default, Clone, Copy)]
pub(super) struct Lap {
    start: Option<i64>,
    sectors: [Option<Crossing>; 2],
    pub(super) finish: Option<Crossing>,
}

impl Lap {
    pub(super) fn measure(
        &mut self,
        world: &mut Simulator,
        id: i32,
        session: &Session,
        times: &mut Times,
    ) {
        if self.finish.is_some() {
            return;
        }
        let green = session.schedule.bounds[3].ceil() as i64;
        let mut events = [Crossing::default(); 3];
        let mut location = 0;
        let n = world
            .timing_sample(id, &mut events, &mut location)
            .expect("Read the race clock");
        assert!(location <= 2);
        let start = world.lap_start(id);
        let mut frames = Vec::new();
        for &event in &events[..n] {
            times.clock_crossing(session, event, start, &mut frames);
            if event.stamp < green {
                assert!(frames.is_empty());
            }
        }
        self.observe(start, green, &events[..n]);
        if let Some(finish) = self.finish {
            assert_eq!((times.sectors, times.laps), (3, 1), "Car {id}");
            assert_eq!(times.eligible, u32::from(finish.reason == 1));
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
            }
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
        // A reverse crossing can clear the start without a finish report.
        if self.start != current {
            self.sectors = [None; 2];
            self.start = current;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
