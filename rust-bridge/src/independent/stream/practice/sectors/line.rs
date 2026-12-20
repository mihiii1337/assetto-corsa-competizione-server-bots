//! Estimate a line from a complete drive. Use the game clock to check
//! continuity. Use UTC only to find the finish in the practice log.
use super::{groups, moving_at, Point, Practice};
use std::{
    collections::{BTreeMap, BTreeSet},
    io::{self, Write},
};

type Sample = (f64, [f64; 3]);

fn xy(p: [f64; 3]) -> Point {
    [p[0], p[2]]
}

fn distance(a: Point, b: Point) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

fn finish(points: &[(Point, i32, u64)]) -> Option<Point> {
    // An event without a car ID gives one possible position per car.
    // Each car and each time can vote only once in a group.
    let mut votes = Vec::new();
    for &(centre, _, _) in points {
        let mut cars = BTreeSet::new();
        let mut times = BTreeSet::new();
        let mut error = 0.;
        for &(p, id, time) in points {
            let d = distance(centre, p);
            if d < 5. && !cars.contains(&id) && times.insert(time) {
                cars.insert(id);
                error += d;
            }
        }
        votes.push((cars.len(), error, centre));
    }
    votes.sort_by(|a, b| b.0.cmp(&a.0).then(a.1.total_cmp(&b.1)));
    let &(count, _, winner) = votes.first()?;
    if count < 5
        || votes
            .iter()
            .any(|&(n, _, q)| n + 2 >= count && distance(q, winner) > 12.)
    {
        return None;
    }
    Some(winner)
}

struct Pass {
    start: usize,
    end: usize,
    length: f64,
    error: f64,
}

fn heading(drive: &[Sample], i: usize) -> Option<f64> {
    let a = xy(drive[i - 3].1);
    let b = xy(drive[i].1);
    (distance(a, b) > 0.1).then(|| (b[1] - a[1]).atan2(b[0] - a[0]))
}

fn closed_pass(drive: &[Sample], long: bool) -> Option<Pass> {
    // The 24-hour out lap can first return to the GP circuit. Do not
    // use this short loop or the sum of the two loops as one lap.
    let range = if long {
        20000.0..27000.0
    } else {
        1800.0..8000.0
    };
    let mut cells = BTreeMap::<(i32, i32), Vec<usize>>::new();
    let mut lengths = Vec::with_capacity(drive.len());
    let mut first = 0;
    let mut s = 0.;
    let mut best: Option<Pass> = None;
    for (end, &(time, p)) in drive.iter().enumerate() {
        if end > 0 {
            let (before, q) = drive[end - 1];
            let d = distance(xy(p), xy(q));
            let dt = time - before;
            if dt <= 0. || dt > 0.25 || d.hypot(p[1] - q[1]) > 119. * dt {
                if best.is_some() {
                    break;
                }
                cells.clear();
                first = end;
                s = 0.;
            } else {
                s += d;
            }
        }
        lengths.push(s);
        if end < first + 3 || distance(xy(p), xy(drive[end - 1].1)) < 0.01 {
            continue;
        }
        let Some(angle) = heading(drive, end) else {
            continue;
        };
        let x = (p[0] / 4.).floor() as i32;
        let z = (p[2] / 4.).floor() as i32;
        if s >= range.start {
            for i in x - 1..=x + 1 {
                for j in z - 1..=z + 1 {
                    let Some(indices) = cells.get(&(i, j)) else {
                        continue;
                    };
                    for &start in indices {
                        let length = s - lengths[start];
                        let q = drive[start].1;
                        if !range.contains(&length) || (p[1] - q[1]).abs() > 1. {
                            continue;
                        }
                        let d = distance(xy(p), xy(q));
                        let cos = (angle - heading(drive, start)?).cos();
                        if d > 4. || cos < 0.992 {
                            continue;
                        }
                        let error = d + 100. * (1. - cos);
                        if best.as_ref().is_none_or(|b| error < b.error) {
                            best = Some(Pass {
                                start,
                                end,
                                length,
                                error,
                            });
                        }
                    }
                }
            }
        }
        if best.as_ref().is_some_and(|b| s - lengths[b.end] > 500.) {
            break;
        }
        let bucket = cells.entry((x, z)).or_default();
        // Bound the search if a car stays in one cell.
        if bucket.len() < 32 {
            bucket.push(end);
        }
    }
    best
}

fn locate(practice: &Practice, log: &str, id: &str) -> Option<Point> {
    // Use an event with a car ID first. Some logs have times only.
    let mut points = Vec::new();
    let mut active = false;
    for row in log.lines() {
        let Some((_, msg)) = row.split_once("]LogKsPhysics: ") else {
            continue;
        };
        if let Some(name) = msg.strip_prefix("Selected Track : ") {
            active = name.trim() == id;
            points.clear();
        }
        if !active || points.len() >= 128 {
            continue;
        }
        if let Some((car, t, 2)) = super::split(row, msg) {
            if let Some(p) = moving_at(practice, car, t, 18.) {
                points.push((p, car, t));
            }
        }
    }
    let cars = points.iter().map(|p| p.1).collect::<BTreeSet<_>>();
    let times = points.iter().map(|p| p.2).collect::<BTreeSet<_>>();
    if cars.len() >= 5 && times.len() >= 5 {
        // Keep a rejection if the named events indicate two locations.
        return finish(&points);
    }
    let [_, _, times] = groups::events(practice, log, id)?;
    points.clear();
    for time in times {
        for &car in practice.drives.keys() {
            // A parallel pit lane can also give a cluster of votes.
            // Exclude cars near or below the 50 km/h pit limit.
            if let Some(pt) = moving_at(practice, car, time, 18.) {
                points.push((pt, car, time));
            }
        }
    }
    finish(&points)
}

pub(in super::super) fn estimate(
    practice: &Practice,
    log: &str,
    id: &str,
) -> io::Result<Vec<Vec<u8>>> {
    let no_finish = || {
        io::Error::other(
            "Cannot locate the finish. Use 24 opponents in timed practice or supply a racing line.",
        )
    };
    if practice.utc_ms.windows(2).any(|p| p[1] <= p[0]) {
        return Err(io::Error::other("The system clock changed. Record again."));
    }
    let origin = locate(practice, log, id).ok_or_else(no_finish)?;
    let mut choices = Vec::new();
    for drive in practice.drives.values() {
        if let Some(pass) = closed_pass(drive, id == "nurburgring_24h") {
            choices.push((pass, drive));
        }
    }
    let no_loop = || {
        io::Error::other("Record a complete lap after the pit exit. Use a longer practice or supply a racing line.")
    };
    choices.sort_by(|a, b| a.0.length.total_cmp(&b.0.length));
    let median = choices.get(choices.len() / 2).ok_or_else(no_loop)?.0.length;
    let count = choices.len();
    choices.retain(|(p, _)| (p.length - median).abs() <= median * 0.015);
    if choices.len() < 3 || choices.len() * 2 <= count {
        return Err(no_loop());
    }
    choices.sort_by(|a, b| a.0.error.total_cmp(&b.0.error));
    // The first return to the same place can be after the pit exit,
    // away from the finish. Rotate the drive to start at the finish.
    let mut lines = Vec::new();
    for (pass, drive) in choices {
        let pts = &drive[pass.start..pass.end];
        let Some((i, d)) = pts
            .iter()
            .enumerate()
            .map(|(i, s)| (i, distance(xy(s.1), origin)))
            .min_by(|a, b| a.1.total_cmp(&b.1))
        else {
            continue;
        };
        if d > 6. {
            continue;
        }
        let mut csv = b"x,z\n".to_vec();
        for &(_, p) in pts[i..].iter().chain(&pts[..i]) {
            writeln!(csv, "{:.4},{:.4}", p[0], p[2])?;
        }
        lines.push(csv);
        // A narrow pit straight can require a different approach.
        // Bound the number of complete laps for both passes.
        if lines.len() == 2 * super::LINE_BATCH {
            break;
        }
    }
    if lines.is_empty() {
        return Err(no_loop());
    }
    Ok(lines)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn repeated_events_from_one_car_do_not_hide_the_times_without_ids() {
        let mut p = Practice::default();
        let mut log = String::from("[0]LogKsPhysics: Selected Track : misano\n");
        for index in 0..5 {
            let t = 100 + index * 120;
            p.utc_ms.extend([t - 40, t]);
            for car in 0..5 {
                let moving = car == index as i32;
                let drive = p.drives.entry(car).or_default();
                drive.push((
                    (t - 40) as f64 / 1000.,
                    [if moving { -1. } else { 0. }, 0., 0.],
                ));
                drive.push((t as f64 / 1000., [0.; 3]));
            }
            log.push_str(
                "[1970.01.01-00.00.00:100][ 12]LogKsPhysics: CarID 0 : new split on sector 2 (0)\n",
            );
            log.push_str(&format!(
                "[1970.01.01-00.00.00:{t:03}][ 12]LogKsTiming: Processing split: 2 ts: {t}\n"
            ));
        }
        assert_eq!(locate(&p, &log, "misano"), Some([0., 0.]));
    }

    #[test]
    fn require_independent_votes_for_one_finish() {
        let points: Vec<_> = (0..6)
            .map(|i| ([0.2 * i as f64, 2.], i, i as u64))
            .collect();
        assert!(finish(&points).is_some());
        for (n, t) in [(true, false), (false, true)] {
            let same: Vec<_> = points
                .iter()
                .map(|&(p, i, time)| (p, if n { 1 } else { i }, if t { 1 } else { time }))
                .collect();
            assert!(finish(&same).is_none());
        }
        let mut ambiguous = points.clone();
        ambiguous.extend(points.iter().map(|&(p, i, t)| ([p[0] + 40., p[1]], i, t)));
        assert!(finish(&ambiguous).is_none());
    }

    #[test]
    fn keep_the_long_layout_separate_and_reject_gaps() {
        let circle = |length: usize| -> Vec<Sample> {
            let scale = length as f64 / std::f64::consts::TAU;
            (0..length + 50)
                .map(|i| {
                    let angle = i as f64 / scale;
                    (
                        i as f64 * 0.04,
                        [scale * angle.cos(), 5., scale * angle.sin()],
                    )
                })
                .collect()
        };
        let mut short = circle(4500);
        assert!(closed_pass(&short, false).is_some());
        assert!(closed_pass(&short, true).is_none());
        assert!(closed_pass(&circle(25000), true).is_some());
        short.drain(1100..1200);
        assert!(closed_pass(&short, false).is_none());
    }

    #[test]
    fn exclude_pit_traffic_and_events_from_a_different_session() {
        let mut p = Practice::default();
        let mut log = String::from("[0]LogKsPhysics: Selected Track : misano\n");
        p.utc_ms = (0..=50).map(|i| i * 40).collect();
        for car in 1..=11 {
            let time = car * 120;
            let speed = if car <= 5 { 28. } else { 13. };
            let z = if car <= 5 { 0. } else { 20. };
            p.drives.insert(
                car,
                p.utc_ms
                    .iter()
                    .map(|&ms| {
                        let x = (ms as f64 - f64::from(time)) * speed / 1000.;
                        (ms as f64 / 1000., [x, 0., z])
                    })
                    .collect(),
            );
            log.push_str(&format!("[1970.01.01-00.00.{:02}:{:03}][ 12]LogKsPhysics: CarID {car} : new split on sector 2 (0)\n",time/1000,time%1000));
        }
        assert_eq!(locate(&p, &log, "misano"), Some([0., 0.]));
        assert!(locate(&p, &log, "spa").is_none());
        log.push_str("[0]LogKsPhysics: Selected Track : misano\n");
        assert!(locate(&p, &log, "misano").is_none());
    }
}
