//! Estimate local slot order and pit markers from one timed practice.
//! No registration, player or car identifiers go into the layout.
use super::super::{pits, track_outline};
#[cfg(windows)]
use super::{options, record, replay};
use super::{Frame, Point, Practice};

use serde_json::json;
#[cfg(windows)]
use std::ffi::OsString;
use std::{
    fs::File,
    io::{self, Write},
    path::Path,
    time::Duration,
};

#[derive(Default)]
pub(super) struct Garage {
    // Keep the reference fixed to detect slow drift. Save the latest
    // stable frame for both the box centres and the start of each drive.
    parked: Option<(Duration, Frame)>,
    latest: Option<Frame>,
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
        self.latest
            .as_ref()
            .filter(|_| self.started)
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
                self.latest = Some(frame.clone());
                return Ok(());
            }
        }
        self.latest = Some(frame.clone());
        self.parked = Some((now, frame.clone()));
        Ok(())
    }
}

pub(super) const ADJUSTED: &str =
    "The app adjusted the pit path. Check the clearance to the walls before use.";

#[cfg(windows)]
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
    let (layout, mode) = estimate(first, &practice, map)?;
    if mode != Estimate::Standard {
        eprintln!("{ADJUSTED}");
    }
    save_layout(&path, &layout)?;
    println!(
        "Saved {} local boxes in {prefix}.private.lane.json. Check the slot order and the estimated markers.",
        first.cars.len() - 1
    );
    Ok(())
}

pub(super) fn save_layout(path: &Path, layout: &[u8]) -> io::Result<()> {
    let mut options = File::options();
    options.write(true).create_new(true);
    #[cfg(unix)]
    std::os::unix::fs::OpenOptionsExt::mode(&mut options, 0o600);
    let mut file = options.open(path)?;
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
        let mut parked = true;
        for &(t, p) in samples {
            if t == 0. {
                continue;
            }
            let &(prev, q, s) = trace.last().unwrap();
            let ds = distance(p, q).hypot(p[1] - q[1]);
            // A gap at rest can occur while the game loads the field.
            // Never restart the trace after a departure or a return.
            parked &= distance(start, p) < 0.15 && (start[1] - p[1]).abs() < 0.15;
            if parked && t - prev > 0.25 {
                trace.clear();
                trace.push((t, p, 0.));
                continue;
            }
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

// Use the first layout that passes the checks for all boxes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Estimate {
    Standard,
    Measured,
    OffsetWithMeasuredMerge,
    Offset,
}

// A measured drive can run beside the circuit before it merges. Estimate
// a separate path only if all original exits fail. Keep the boxes fixed.
// The simulator must still validate every departure and the full lane.
fn adjust_lane(
    lane: &mut [Point],
    boxes: &[Point],
    line: &[[f64; 2]],
    mut limit: usize,
    wait: usize,
    mode: Estimate,
) -> Option<usize> {
    if mode == Estimate::Standard {
        return Some(limit);
    }
    // End the box adjustment at the limiter for a measured exit.
    let end = if mode == Estimate::Measured {
        limit
    } else {
        limit + 24
    };
    // A driver can cut across the front of a parked car. Move the shared
    // path away from the row of boxes. End the offset after about 40 m.
    if boxes
        .iter()
        .any(|&p| lane[..limit].iter().any(|&q| distance(p, q) < 3.6))
    {
        for (i, p) in lane.iter_mut().take(end).enumerate() {
            let q = nearest(line, *p);
            let fade = 1. - (24 + i).saturating_sub(end) as f64 / 24.;
            *p = blend(*p, q, 1.2 * fade / distance(*p, q).max(1.2));
        }
    }
    // Keep the speed limit until the front car has room to turn.
    if wait > limit + 22 && boxes.iter().any(|&p| distance(p, lane[limit]) < 19.) {
        limit += 3;
    }
    if mode == Estimate::Measured {
        return Some(limit);
    }
    // Keep a small margin above the 8 m clearance test. Do not move
    // paths through the centre line. Bound each change to 4.3 m and
    // taper the offset by at most 12 cm per sample on both sides.
    let mut offsets = vec![0_f64; lane.len()];
    for (i, &p) in lane[..=wait].iter().enumerate() {
        let gap = distance(p, nearest(line, p));
        if gap < 3.9 {
            return None;
        }
        if gap < 8.12 {
            offsets[i] = 8.2 - gap;
        }
    }
    for i in 1..offsets.len() {
        offsets[i] = offsets[i].max(offsets[i - 1] - 0.12);
    }
    for i in (1..offsets.len()).rev() {
        offsets[i - 1] = offsets[i - 1].max(offsets[i] - 0.12);
    }
    if *offsets.last()? > 0. {
        return None;
    }
    // If a segment crosses the line, its length is at least the sum
    // of the two nearest distances. Test both paths during the taper.
    let stays_clear = |lane: &[Point]| {
        lane[wait..]
            .windows(2)
            .zip(&offsets[wait..])
            .take_while(|(_, c)| **c > 0.)
            .all(|(pair, _)| {
                let (a, b) = (pair[0], pair[1]);
                distance(a, nearest(line, a)) + distance(b, nearest(line, b)) > distance(a, b)
            })
    };
    if !stays_clear(lane) {
        return None;
    }
    for (p, &offset) in lane.iter_mut().zip(&offsets) {
        if offset > 0. {
            let q = nearest(line, *p);
            let gap = distance(*p, q);
            // Past the yield marker the drive approaches the racing line.
            // Reject a change of side before the taper ends.
            if gap < 0.5 {
                return None;
            }
            *p = blend(*p, q, -offset / gap);
        }
    }
    stays_clear(lane).then_some(limit)
}

// Keep the recorded path if the car reaches the racing line soon after
// the first possible merge. Do not follow the car into a separate turn.
// Check each metre up to the join and another 12 m beyond it.
fn measured_merge(first: usize, end: usize, gap: impl Fn(usize) -> f64) -> Option<usize> {
    const SEARCH_M: usize = 50;
    const CHECK_M: usize = 12;
    let mut join = None;
    for s in (first..end).take(SEARCH_M + CHECK_M + 1) {
        let distance = gap(s);
        if distance >= 1.8 {
            return None;
        }
        if distance < 0.10 && join.is_none() {
            join = Some(s);
        }
        if join.is_some_and(|at| s == at + CHECK_M) {
            return join;
        }
    }
    None
}

// Use an exit with a sustained speed near 50 km/h. Find the first
// acceleration and then the point where the driver approaches the track.
fn candidate(
    d: &Drive,
    line: &[[f64; 2]],
    boxes: &[Point],
    mode: Estimate,
) -> Option<(usize, usize, Vec<u8>)> {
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
    if close < limit + 32 && (mode == Estimate::Standard || gap(limit) < 8.35) {
        return None;
    }
    let earliest = if mode != Estimate::Standard {
        (close + 60).max(limit + 87)
    } else {
        close + 60
    };
    let join = (earliest..end - 12).step_by(4).find(|&s| {
        [0, 4, 8, 12].into_iter().all(|i| gap(s + i) < 1.8)
            && (mode != Estimate::Measured || gap(s) < 0.10)
    })?;
    // For a short exit the driver can start to brake before the
    // limiter ends. Keep the hold point after the limiter.
    let wait = if mode == Estimate::Measured && close < limit + 40 {
        if close < limit + 10 {
            return None;
        }
        close - 7
    } else if mode != Estimate::Standard {
        // A long exit can pass near the road twice. Wait before the
        // last approach and keep at least 50 m for the merge.
        let near = (close..join)
            .rev()
            .find(|&s| gap(s) > 8.35)
            .unwrap_or(close);
        (near - 7).min(join - 52).max(limit + 33)
    } else {
        (close - 7).max(limit + 33)
    };
    if join < wait + 50 {
        return None;
    }
    // Keep the same yield point. If this longer exit fails a check,
    // retry the original merge in the final pass.
    let join = if mode == Estimate::OffsetWithMeasuredMerge {
        measured_merge(join, end, gap)?
    } else {
        join
    };
    let fade = match mode {
        Estimate::Standard => (join - close - 1).min(70),
        Estimate::Measured | Estimate::OffsetWithMeasuredMerge => 0,
        Estimate::Offset => (join - wait - 1).min(84),
    };
    // Use a straight part of the lane to extend the path behind the last box.
    let start = if mode != Estimate::Standard { 35 } else { 40 };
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
        if fade == 0 {
            return p;
        }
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
    let limit_end = adjust_lane(&mut lane, boxes, line, limit_end, yield_at, mode)?;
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

pub(super) fn estimate(
    first: &Frame,
    practice: &Practice,
    map: &Path,
) -> io::Result<(Vec<u8>, Estimate)> {
    let course = track_outline::open(map, None).map_err(io::Error::other)?;
    let boxes: Vec<_> = first
        .cars
        .iter()
        .filter(|(&id, _)| id != first.player)
        .map(|(_, p)| *p)
        .collect();
    let mut last_error = "No continuous drive includes a full pit exit.".to_owned();
    for mode in [
        Estimate::Standard,
        Estimate::Measured,
        Estimate::OffsetWithMeasuredMerge,
        Estimate::Offset,
    ] {
        let mut choices = vec![];
        for (&id, &p) in &first.cars {
            if id == first.player {
                continue;
            }
            let d = Drive::new(p, &practice.drives[&id]);
            if let Some(c) = candidate(&d, course.outline(), &boxes, mode) {
                choices.push(c);
            }
        }
        choices.sort_by_key(|c| (c.0, std::cmp::Reverse(c.1)));
        for (_, _, data) in choices {
            let lane = pits::lane(&data[..])?;
            match track_outline::open(map, None)
                .map_err(io::Error::other)?
                .with_pit_lane(lane)
            {
                Ok(_) => return Ok((data, mode)),
                Err(reason) => last_error = reason,
            }
        }
    }
    Err(io::Error::other(format!(
        "No pit exit passed all checks. {last_error} Check the pit lane manually."
    )))
}

#[cfg(test)]
mod tests;
