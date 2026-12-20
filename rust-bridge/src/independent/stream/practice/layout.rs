//! Estimate local slot order and pit markers from one timed practice.
//! No registration, player or car identifiers go into the layout.
use super::super::{pits, track_outline};
use super::{options, record, replay, Frame, Point, Practice};

use serde_json::json;
use std::{
    ffi::OsString,
    fs::File,
    io::{self, Write},
    path::Path,
    time::Duration,
};

#[derive(Default)]
pub(super) struct Garage {
    parked: Option<(Duration, Frame)>,
    started: bool,
}

fn distance(a: Point, b: Point) -> f64 {
    (a[0] - b[0]).hypot(a[2] - b[2])
}
fn blend(a: Point, b: Point, u: f64) -> Point {
    std::array::from_fn(|i| a[i] + (b[i] - a[i]) * u)
}

impl Garage {
    pub(super) fn first(&self) -> io::Result<&Frame> {
        self.parked
            .as_ref()
            .filter(|_| self.started)
            .map(|(_, frame)| frame)
            .ok_or_else(|| io::Error::other("The practice clock did not start."))
    }

    pub(super) fn check(&mut self, frame: &Frame, now: Duration) -> io::Result<()> {
        if !(2..=25).contains(&frame.cars.len()) || !frame.cars.contains_key(&frame.player) {
            return Err(io::Error::other(
                "Use one player and 1 to 24 opponents in local practice.",
            ));
        }
        if let Some((since, first)) = &self.parked {
            if first.player != frame.player || first.cars.keys().ne(frame.cars.keys()) {
                return Err(io::Error::other(
                    "The cars changed. Start a new practice session.",
                ));
            }
            if self.started {
                return Ok(());
            }
            if frame.remaining_ms != first.remaining_ms {
                if frame.remaining_ms > first.remaining_ms
                    || now.saturating_sub(*since) < Duration::from_millis(500)
                {
                    return Err(io::Error::other("Start the recorder in the garage. Wait two seconds before you select Drive."));
                }
                self.started = true;
                return Ok(());
            }
            if frame.cars.iter().all(|(id, &p)| {
                distance(p, first.cars[id]) < 0.15 && (p[1] - first.cars[id][1]).abs() < 0.15
            }) {
                return Ok(());
            }
        }
        self.parked = Some((now, frame.clone()));
        Ok(())
    }
}

pub fn record_layout(args: &[OsString]) -> io::Result<()> {
    let (map, seconds) = options(args, "--record-layout")?;
    let prefix = track_outline::line_name(map)
        .ok_or_else(|| io::Error::other("Use a file with the suffix -raceline.csv."))?;
    let path = map.with_file_name(format!("{prefix}.private.lane.json"));
    if path.try_exists()? {
        return Err(io::Error::other("The pit layout exists. Use a new folder."));
    }
    let course = track_outline::open(map, None).map_err(io::Error::other)?;
    let mut garage = Garage::default();
    eprintln!("Keep the cars in the garage for two seconds. Then select Drive.");
    let practice = record(seconds, Some(&mut garage))?;
    let first = garage.first()?;
    // Require one complete matching lap even when a height file exists.
    let positions = practice.select(&course)?;
    if !map
        .with_file_name(format!("{prefix}-positions.csv"))
        .try_exists()?
    {
        replay::write_height(map, |_| Ok(positions))?;
    }
    let layout = estimate(first, &practice, map)?;
    save_layout(&path, &layout)?;
    println!(
        "Saved {} local boxes in {prefix}.private.lane.json. Check the slot order and the estimated markers.",
        first.cars.len() - 1
    );
    Ok(())
}

pub(super) fn save_layout(path: &Path, layout: &[u8]) -> io::Result<()> {
    let mut file = File::create_new(path)?;
    if let Err(e) = file.write_all(layout).and_then(|_| file.sync_all()) {
        drop(file);
        let _ = std::fs::remove_file(path);
        return Err(e);
    }
    Ok(())
}

// Measure from the initial box. Discard the rest of a drive after a
// missing sample or a jump. Do not infer an exit after a return to pits.
struct Drive(Vec<(f64, Point, f64)>);
impl Drive {
    fn new(start: Point, samples: &[(f64, Point)]) -> Self {
        let mut trace = vec![(0., start, 0.)];
        for &(t, p) in samples {
            if t == 0. {
                continue;
            }
            let &(prev, q, s) = trace.last().unwrap();
            let ds = distance(p, q).hypot(p[1] - q[1]);
            if t - prev > 0.25 || ds > 119. * (t - prev) {
                break;
            }
            trace.push((t, p, s + ds));
            if s + ds >= 1200. {
                break;
            }
        }
        Drive(trace)
    }
    fn at(&self, s: f64) -> Point {
        let j = self.0.partition_point(|v| v.2 <= s);
        let (_, a, x) = self.0[j - 1];
        let (_, b, y) = self.0[j];
        blend(a, b, (s - x) / (y - x))
    }
    fn speed(&self, s: f64) -> f64 {
        let idx = |d| self.0.partition_point(|v| v.2 <= d);
        let (a, _, x) = self.0[idx(s - 3.)];
        let (b, _, y) = self.0[idx(s + 3.)];
        3.6 * (y - x) / (b - a)
    }
}

fn nearest(line: &[[f64; 2]], p: Point) -> Point {
    let mut best = f64::INFINITY;
    let mut hit = p;
    for w in line.windows(2) {
        let [x, z] = w[0];
        let dx = w[1][0] - x;
        let dz = w[1][1] - z;
        let sq = dx * dx + dz * dz;
        if sq < 1e-12 {
            continue;
        }
        let t = (((p[0] - x) * dx + (p[2] - z) * dz) / sq).clamp(0., 1.);
        let q = [x + t * dx, p[1], z + t * dz];
        let error = (q[0] - p[0]).powi(2) + (q[2] - p[2]).powi(2);
        if error < best {
            best = error;
            hit = q;
        }
    }
    hit
}

// Use an exit with a sustained speed near 50 km/h. Find the first
// acceleration and then the point where the driver approaches the track.
fn candidate(d: &Drive, line: &[[f64; 2]], boxes: &[Point]) -> Option<(usize, usize, Vec<u8>)> {
    let end = (d.0.last()?.2 as usize).saturating_sub(7).min(1100);
    if end < 100 {
        return None;
    }
    let fast = |s: usize| d.speed(s as f64) > 54.;
    let limit = (36..end).find(|&s| fast(s) && fast(s + 2))?;
    if (35..limit)
        .step_by(4)
        .filter(|&s| (40.0..54.0).contains(&d.speed(s as f64)))
        .count()
        < 8
    {
        return None;
    }
    let gap = |s: usize| {
        let p = d.at(s as f64);
        distance(p, nearest(line, p))
    };
    let close = (limit..end).step_by(2).find(|&s| gap(s) < 8.35)?;
    if close < limit + 32 {
        return None;
    }
    let join = (close + 60..end - 12)
        .step_by(4)
        .find(|&s| [0, 4, 8, 12].into_iter().all(|i| gap(s + i) < 1.8))?;
    let wait = (close - 7).max(limit + 33);
    if join < wait + 50 {
        return None;
    }
    let fade = (join - close - 1).min(70);
    // Use a straight part of the lane to extend the path behind the last box.
    let start = 40;
    if start + 24 >= limit {
        return None;
    }
    let start = start as f64;
    let a = d.at(start);
    let b = d.at(start + 24.);
    let span = distance(a, b);
    if span < 20. {
        return None;
    }
    let back = boxes
        .iter()
        .map(|p| {
            (((p[0] - a[0]) * (a[0] - b[0]) + (p[2] - a[2]) * (a[2] - b[2])) / span).ceil() as usize
                + 8
        })
        .max()?
        .max(65);
    if back > 500 {
        return None;
    }
    let at = |s: f64| {
        if s < start {
            return blend(a, b, (s - start) / span);
        }
        let p = d.at(s);
        let u = (s - (join - fade) as f64) / fade as f64;
        if u <= 0. {
            p
        } else {
            blend(p, nearest(line, p), u * u * (3. - 2. * u))
        }
    };
    let mut lane = vec![];
    let segment = |lane: &mut Vec<Point>, start: f64, stop: usize| {
        let len = stop as f64 - start;
        let n = (len / 1.7).ceil() as usize;
        for j in 0..n {
            lane.push(at(start + len * j as f64 / n as f64));
        }
        lane.len()
    };
    let limit_end = segment(&mut lane, start - back as f64, limit + 2);
    let yield_at = segment(&mut lane, (limit + 2) as f64, wait);
    segment(&mut lane, wait as f64, join);
    lane.push(at(join as f64));
    let mut ordered = boxes.to_vec();
    ordered.sort_by_cached_key(|&p| {
        std::cmp::Reverse(
            lane.iter()
                .enumerate()
                .min_by(|(_, a), (_, b)| distance(**a, p).total_cmp(&distance(**b, p)))
                .unwrap()
                .0,
        )
    });
    let slots: Vec<_> = ordered
        .iter()
        .enumerate()
        .map(|(i, p)| json!({"slot":i+1,"position":p}))
        .collect();
    let data = json!({"boxes":slots,"lane":lane,"limitEnd":limit_end,"yieldAt":yield_at,"speedLimitKmh":50});
    Some((back, limit, serde_json::to_vec(&data).ok()?))
}

pub(super) fn estimate(first: &Frame, practice: &Practice, map: &Path) -> io::Result<Vec<u8>> {
    let course = track_outline::open(map, None).map_err(io::Error::other)?;
    let boxes: Vec<_> = first
        .cars
        .iter()
        .filter(|(&id, _)| id != first.player)
        .map(|(_, p)| *p)
        .collect();
    let mut choices = vec![];
    for (&id, &p) in &first.cars {
        if id == first.player {
            continue;
        }
        let d = Drive::new(p, &practice.drives[&id]);
        if let Some(c) = candidate(&d, course.outline(), &boxes) {
            choices.push(c);
        }
    }
    choices.sort_by_key(|c| (c.0, std::cmp::Reverse(c.1)));
    for (_, _, data) in choices {
        let lane = pits::lane(&data[..])?;
        if track_outline::open(map, None)
            .map_err(io::Error::other)?
            .with_pit_lane(lane)
            .is_ok()
        {
            return Ok(data);
        }
    }
    Err(io::Error::other("No measured pit exit passed all checks. Check the height file and supply a pit lane manually."))
}

#[cfg(test)]
mod tests;
