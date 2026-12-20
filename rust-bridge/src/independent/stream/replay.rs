//! Read position samples from a local replay. Only a continuous pass
//! through every gate in the map can supply the height of the road.
mod grade;
use super::track_outline;
pub(super) use grade::GradeRetry;
use server_bots_sim::{dynamics::HZ, race::ClosedCourse, trajectory};
use std::{
    ffi::OsString,
    fmt::Write as _,
    fs::File,
    io::{self, Read, Write},
    path::Path,
};

const POSE: usize = 104;
const CONTROL: usize = 48;
const MAX_BYTES: usize = 256 * 1024 * 1024;
const MAX_SAMPLES: usize = 400_000;
const MAX_TRIALS: usize = 48;
// Search two output lengths at a time. Leave one second of margin
// for the input intervals (at most 0.25 s) on each section boundary.
const SEARCH_SAMPLES: usize = 2 * MAX_SAMPLES;
type Point = [f64; 3];

// All offsets below are relative to a candidate array, not the file.
// Each array has a count followed by records with a final timestamp.
fn count(b: &[u8]) -> usize {
    u32::from_le_bytes(b[..4].try_into().unwrap()) as usize
}

fn time(record: &[u8]) -> f64 {
    f64::from_le_bytes(record[record.len() - 8..].try_into().unwrap())
}

fn point(record: &[u8]) -> Point {
    std::array::from_fn(|i| {
        let a = 4 * i;
        f32::from_le_bytes(record[a..a + 4].try_into().unwrap()).into()
    })
}

fn arrays(b: &[u8]) -> Option<(&[u8], usize)> {
    let n = count(b);
    if n < 64 || n > (b.len() - 8) / POSE {
        return None;
    }
    let (positions, tail) = b[4..].split_at(n * POSE);
    let m = count(tail);
    if m < 2 || m > (tail.len() - 4) / CONTROL {
        return None;
    }
    let controls = &tail[4..4 + m * CONTROL];
    let first = time(&positions[..POSE]);
    let last = time(positions);
    if !(first >= 0.
        && last <= 1e8
        && last - first >= 1.
        && (time(&controls[..CONTROL]) - first).abs() <= 0.5
        && (time(controls) - last).abs() <= 0.5)
    {
        return None;
    }
    // Use the same gap check for every sample in select(). An early
    // pause can precede a complete pass in the same array.
    Some((positions, 8 + positions.len() + controls.len()))
}

fn span(a: Point, b: Point) -> f64 {
    (b[0] - a[0]).hypot(b[2] - a[2])
}

// Interpolation supplies the 400 Hz input format. Never infer car speed
// or timing results from these samples. Test the rounded values as read.
fn samples(part: &[(f64, Point)]) -> Vec<Point> {
    let mut out = Vec::new();
    let start = part[0].0;
    for pair in part.windows(2) {
        let [(t, a), (u, b)] = [pair[0], pair[1]];
        while out.len() < SEARCH_SAMPLES {
            let at = start + out.len() as f64 / f64::from(HZ);
            if at > u {
                break;
            }
            let f = (at - t) / (u - t);
            out.push(std::array::from_fn(|k| {
                ((a[k] + (b[k] - a[k]) * f) * 1e7).round() / 1e7
            }));
        }
    }
    out
}

pub(super) fn check(
    course: &ClosedCourse,
    mut part: &[(f64, Point)],
    trials: &mut usize,
    mut retry: Option<&mut GradeRetry>,
) -> Result<Option<Vec<Point>>, String> {
    while part.len() > 1 {
        let t = part[0].0;
        let window = (SEARCH_SAMPLES - 1) as f64 / f64::from(HZ);
        let end = part.partition_point(|p| p.0 - t <= window);
        let distance: f64 = part[..end].windows(2).map(|p| span(p[0].1, p[1].1)).sum();
        if distance > 0.8 * course.length_m() {
            if *trials == MAX_TRIALS {
                if let Some(pass) = retry.and_then(GradeRetry::take_pass) {
                    return Ok(Some(pass));
                }
                return Err(
                    "Too many candidate drives. Use fewer cars or a shorter session.".into(),
                );
            }
            *trials += 1;
            let positions = samples(&part[..end]);
            let mut remaining = positions.as_slice();
            loop {
                let range = match course.recorded_height_span(remaining) {
                    Ok(range) => range,
                    Err(error) => {
                        if let Some(retry) = retry.as_deref_mut() {
                            retry.consider(course, remaining, &error);
                        }
                        break;
                    }
                };
                if range.len() <= MAX_SAMPLES {
                    return Ok(Some(remaining[range].to_vec()));
                }
                // The pass includes a long stop. Try the next lap.
                remaining = &remaining[range.start + MAX_SAMPLES..];
            }
        }
        if end == part.len() {
            break;
        }
        // An entire exportable pass fits inside the overlap.
        let stride = MAX_SAMPLES as f64 / f64::from(HZ) - 1.;
        let next = part.partition_point(|p| p.0 - t < stride);
        part = &part[next..];
    }
    Ok(None)
}

fn select(course: &ClosedCourse, mut data: &[u8]) -> Result<Vec<Point>, String> {
    if !data.starts_with(&[25, 0]) {
        return Err("Use a replay with the supported position format.".into());
    }
    let mut trials = 0;
    while data.len() >= 8 + 64 * POSE {
        let Some((positions, used)) = arrays(data) else {
            data = &data[1..];
            continue;
        };
        data = &data[used..];
        let mut part: Vec<(f64, Point)> = Vec::new();
        for row in positions.as_chunks::<POSE>().0 {
            let t = time(row);
            let p = point(row);
            let valid = (0.0..=1e8).contains(&t) && p.iter().all(|v| v.abs() <= 1e5);
            if let Some(&(a, q)) = part.last() {
                let dt = t - a;
                // Split at a reset, a gap or a discontinuity. Never join
                // separate cars or connect a trip back to the garage.
                if !valid || dt <= 0. || dt > 0.25 || span(q, p).hypot(p[1] - q[1]) > 119. * dt {
                    if let Some(points) = check(course, &part, &mut trials, None)? {
                        return Ok(points);
                    }
                    part.clear();
                }
            }
            if valid {
                part.push((t, p));
            }
        }
        if let Some(points) = check(course, &part, &mut trials, None)? {
            return Ok(points);
        }
    }
    Err("No continuous lap matched this map. Supply a complete lap and at least 30 m more.".into())
}

fn save(path: &Path, positions: &[Point]) -> io::Result<()> {
    let mut csv = String::from(trajectory::HEADER);
    csv.push('\n');
    for (tick, [x, y, z]) in positions.iter().enumerate() {
        writeln!(csv, "{tick},{x:.7},{y:.7},{z:.7}").unwrap();
    }
    if csv.len() > 24 * 1024 * 1024 {
        return Err(io::Error::other("The position file exceeds 24 MiB."));
    }
    let mut file = File::create_new(path)?;
    if let Err(err) = file.write_all(csv.as_bytes()).and_then(|_| file.sync_all()) {
        drop(file);
        let _ = std::fs::remove_file(path);
        return Err(err);
    }
    Ok(())
}

pub fn import_height(args: &[OsString]) -> io::Result<()> {
    let usage = || io::Error::other("Use driver --import-height track-raceline.csv session.rpy.");
    let [map, replay] = args else {
        return Err(usage());
    };
    write_height(Path::new(map), |course| {
        read_replay(course, Path::new(replay))
    })
}

pub(super) fn write_height(
    map: &Path,
    read: impl FnOnce(&ClosedCourse) -> io::Result<Vec<Point>>,
) -> io::Result<()> {
    let (count, prefix) = save_height(map, read)?;
    println!("Saved {count} positions in {prefix}-positions.csv.");
    Ok(())
}

pub(super) fn save_height(
    map: &Path,
    read: impl FnOnce(&ClosedCourse) -> io::Result<Vec<Point>>,
) -> io::Result<(usize, &str)> {
    let prefix = track_outline::line_name(map)
        .ok_or_else(|| io::Error::other("Use a file with the suffix -raceline.csv."))?;
    let path = map.with_file_name(format!("{prefix}-positions.csv"));
    if path.try_exists()? {
        return Err(io::Error::other(
            "The position file exists. Use a new folder.",
        ));
    }
    let course = track_outline::open(map, None).map_err(io::Error::other)?;
    let positions = read(&course)?;
    course
        .with_recorded_heights(&positions)
        .map_err(io::Error::other)?;
    save(&path, &positions)?;
    Ok((positions.len(), prefix))
}

fn read_replay(course: &ClosedCourse, replay: &Path) -> io::Result<Vec<Point>> {
    let file = File::open(replay)?;
    if file.metadata()?.len() > MAX_BYTES as u64 {
        return Err(io::Error::other("Use a replay of at most 256 MiB."));
    }
    let mut data = Vec::new();
    file.take(MAX_BYTES as u64 + 1).read_to_end(&mut data)?;
    if data.len() > MAX_BYTES {
        return Err(io::Error::other("Use a replay of at most 256 MiB."));
    }
    select(course, &data).map_err(io::Error::other)
}
