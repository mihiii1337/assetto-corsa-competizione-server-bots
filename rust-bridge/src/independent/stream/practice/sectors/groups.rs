//! Some practice sessions log a split time without a car ID. Estimate
//! each line from several cars that pass the same place at these times.
use super::{at, fit, project, timestamp, Point, Practice};
use std::collections::{BTreeMap, BTreeSet};

// Limit the position search even if a long session has many split events.
const MAX_EVENTS: usize = 128;
const WINDOW_M: f64 = 4.;

struct Sample {
    car: i32,
    time: u64,
    point: Point,
    distance: f64,
}

fn group(mut samples: Vec<Sample>, minimum: usize) -> Option<BTreeMap<i32, Sample>> {
    samples.sort_by(|a, b| a.distance.total_cmp(&b.distance));
    let mut best = 0;
    let mut centre = 0.;
    let mut scores = Vec::new();
    // Each timestamp can give one vote. A car can give only one vote
    // even if the driver completes several laps.
    for s in &samples {
        let first = samples.partition_point(|p| p.distance < s.distance - WINDOW_M);
        let mut cars = BTreeSet::new();
        let mut times = BTreeSet::new();
        for p in samples[first..]
            .iter()
            .take_while(|p| p.distance <= s.distance + WINDOW_M)
        {
            if !cars.contains(&p.car) && times.insert(p.time) {
                cars.insert(p.car);
            }
        }
        let votes = cars.len();
        scores.push((s.distance, votes));
        if votes > best {
            best = votes;
            centre = s.distance;
        }
    }
    // Do not select a line if a different location has similar support.
    if best < minimum
        || scores
            .iter()
            .any(|(x, n)| (x - centre).abs() > 3. * WINDOW_M && n + 2 >= best)
    {
        return None;
    }
    let mut cars = BTreeMap::new();
    let mut times = BTreeSet::new();
    for p in samples {
        if (p.distance - centre).abs() <= WINDOW_M
            && !cars.contains_key(&p.car)
            && times.insert(p.time)
        {
            cars.insert(p.car, p);
        }
    }
    Some(cars)
}

pub(super) fn estimate(
    practice: &Practice,
    log: &str,
    id: &str,
    lap: &[Point],
) -> Option<([f64; 2], usize)> {
    let start = *practice.utc_ms.first()?;
    let end = *practice.utc_ms.last()?;
    let mut events: [BTreeSet<u64>; 3] = Default::default();
    let mut active = false;
    for row in log.lines() {
        if let Some((_, name)) = row.split_once("]LogKsPhysics: Selected Track : ") {
            active = name.trim() == id;
            events = Default::default();
            continue;
        }
        if !active {
            continue;
        }
        let Some((_, msg)) = row.split_once("]LogKsTiming: Processing split: ") else {
            continue;
        };
        let Some((k, clock)) = msg.split_once(" ts: ") else {
            continue;
        };
        let (Ok(k), Ok(_), Some(t)) = (
            k.parse::<usize>(),
            clock.trim().parse::<u64>(),
            timestamp(row),
        ) else {
            continue;
        };
        if k < 3 && (start..=end).contains(&t) && events[k].len() < MAX_EVENTS {
            events[k].insert(t);
        }
    }
    if events.iter().any(|e| e.len() < 5) {
        return None;
    }
    let mut groups = Vec::new();
    for (k, times) in events.into_iter().enumerate() {
        // Some drivers do not reach the finish before the clock stops.
        // Limit the possible votes by the car count and the split count.
        let minimum = 5.max(times.len().min(practice.drives.len()).div_ceil(3));
        let mut samples = Vec::new();
        for time in times {
            for &car in practice.drives.keys() {
                let Some(point) = at(practice, car, time) else {
                    continue;
                };
                let Some((mut distance, len)) = project(lap, point) else {
                    continue;
                };
                if k == 2 && distance > len / 2. {
                    distance -= len;
                }
                samples.push(Sample {
                    car,
                    time,
                    point,
                    distance,
                });
            }
        }
        groups.push(group(samples, minimum)?);
    }
    let mut rows = Vec::new();
    for (car, a) in &groups[0] {
        if let (Some(b), Some(c)) = (groups[1].get(car), groups[2].get(car)) {
            if a.time < b.time && b.time < c.time {
                rows.push([a.point, b.point, c.point]);
            }
        }
    }
    fit(lap, &rows).ok().filter(|(_, n)| *n >= 5)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fmt::Write;

    const LAP: [Point; 4] = [[0., 0.], [100., 0.], [100., 100.], [0., 100.]];

    fn session() -> (Practice, String) {
        let mut practice = Practice::default();
        let mut log = String::from("[0]LogKsPhysics: Selected Track : test\n");
        for (k, [x, z]) in [[80., 0.], [80., 100.], [0., 0.]].into_iter().enumerate() {
            for car in 0..6 {
                let t = 1 + k as u64 * 10 + car as u64;
                practice.utc_ms.extend([t * 1000 - 20, t * 1000 + 20]);
                for id in 0..6 {
                    let offset = if car == id { 0. } else { 200. };
                    for dt in [-0.02, 0.02] {
                        practice
                            .drives
                            .entry(id)
                            .or_default()
                            .push((t as f64 + dt, [x + dt * 25., 0., z + offset]));
                    }
                }
                writeln!(
                    log,
                    "[1970.01.01-00.00.{t:02}:000][44]LogKsTiming: Processing split: {k} ts: {t}"
                )
                .unwrap();
            }
        }
        (practice, log)
    }

    #[test]
    fn use_times_without_ids_only_in_the_current_session() {
        let (p, log) = session();
        assert_eq!(
            super::super::measure(&p, &log, "test", &LAP).unwrap(),
            ([0.2, 0.55], 6)
        );
        assert!(estimate(&p, &log, "other", &LAP).is_none());
        assert!(estimate(&p, &log.replace("1970", "2010"), "test", &LAP).is_none());
        let mut incomplete = log.clone();
        incomplete.push_str("[0]LogKsPhysics: Selected Track : test\n");
        assert!(estimate(&p, &incomplete, "test", &LAP).is_none());
        let short = log.replace("split: 2", "split: 1");
        assert!(estimate(&p, &short, "test", &LAP).is_none());
    }

    #[test]
    fn reject_repeated_votes_and_two_possible_lines() {
        let make = |car, time, distance| Sample {
            car,
            time,
            distance,
            point: [0., 0.],
        };
        assert!(group((0..10).map(|t| make(1, t, 2.)).collect(), 5).is_none());
        assert!(group((0..10).map(|car| make(car, 1, 2.)).collect(), 5).is_none());
        let tie = (0..12).map(|car| make(car, car as u64, if car < 6 { 15. } else { 90. }));
        assert!(group(tie.collect(), 5).is_none());
    }
}
