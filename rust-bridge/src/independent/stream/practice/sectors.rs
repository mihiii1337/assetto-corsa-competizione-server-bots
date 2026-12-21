//! Match local split events to measured positions. Keep one
//! complete set per car. Only two fractions go into the sector file.
mod groups;
mod line;
use super::super::track_outline;
#[cfg(windows)]
use super::{super::server_track::CIRCUITS, options, record};
use super::{layout, Practice};
pub(super) use line::estimate as estimate_lines;
use std::{collections::BTreeMap, io};
#[cfg(windows)]
use std::{ffi::OsString, fs::File, io::Read, path::PathBuf};

pub(super) const LINE_BATCH: usize = 6;
#[cfg(windows)]
const LOG_LIMIT: u64 = 64 * 1024 * 1024;
type Point = [f64; 2];

#[cfg(windows)]
pub fn record_sectors(args: &[OsString]) -> io::Result<()> {
    let (map, seconds) = options(args, "--record-sectors")?;
    let (id, stem) = CIRCUITS
        .iter()
        .find(|(_, name)| track_outline::line_name(map) == Some(*name))
        .ok_or_else(|| io::Error::other("Select the racing line for a known circuit."))?;
    let output = map.with_file_name(format!("{stem}-segments.json"));
    if output.try_exists()? {
        return Err(io::Error::other(
            "The sector file exists. Use a new folder.",
        ));
    }
    let points = track_outline::line_points(File::open(map)?).map_err(io::Error::other)?;
    let lap = track_outline::smooth(points).map_err(io::Error::other)?;
    let log = open_log()?;
    let practice = record(seconds, None)?;
    let data = read_log(log)?;
    let count = save(
        &practice,
        Events::Log(&String::from_utf8_lossy(&data)),
        id,
        lap,
        &output,
    )?;
    println!("Saved {stem}-segments.json. {count} cars agreed on all three lines.");
    Ok(())
}

#[cfg(windows)]
pub(super) fn open_log() -> io::Result<File> {
    // This is the game's read-only input for a manual recording. Do not
    // store application files or measurement results in the game folder.
    let path = PathBuf::from(
        std::env::var_os("LOCALAPPDATA")
            .filter(|path| !path.is_empty())
            .ok_or_else(|| io::Error::other("Cannot find the game log folder."))?,
    )
    .join("AC2/Saved/Logs/AC2.log");
    File::open(path).map_err(|err| {
        io::Error::new(
            err.kind(),
            format!("Cannot open AC2.log. Start the game. {err}"),
        )
    })
}

#[cfg(windows)]
pub(super) fn read_log(mut log: File) -> io::Result<Vec<u8>> {
    let mut data = Vec::new();
    log.by_ref().take(LOG_LIMIT + 1).read_to_end(&mut data)?;
    if data.len() as u64 > LOG_LIMIT {
        return Err(io::Error::other(
            "The game log exceeds 64 MiB. Use a new game session.",
        ));
    }
    Ok(data)
}

pub(super) fn save(
    practice: &Practice,
    events: Events<'_>,
    id: &str,
    lap: Vec<Point>,
    output: &std::path::Path,
) -> io::Result<usize> {
    let (ends, count) = measure(practice, events, id, &lap)?;
    // Reject lines that cross the course more than once.
    track_outline::prepare_lap(lap, Some(ends), None).map_err(io::Error::other)?;
    let data = serde_json::to_vec(&serde_json::json!({
        "sectors": {"s1End":ends[0], "s2End":ends[1]}
    }))?;
    layout::save_layout(output, &data)?;
    Ok(count)
}

// Game log times are UTC. A date check also excludes older drives in
// the same log, including drives at the same time on a different day.
fn timestamp(s: &str) -> Option<u64> {
    let stamp = s.strip_prefix('[')?.split_once(']')?.0;
    if stamp.len() != 23 {
        return None;
    }
    let [y, m, d, h, min, sec, ms]: [u64; 7] = stamp
        .split(['.', '-', ':'])
        .map(str::parse)
        .collect::<Result<Vec<_>, _>>()
        .ok()?
        .try_into()
        .ok()?;
    if !(1970..=2099).contains(&y)
        || !(1..=12).contains(&m)
        || h >= 24
        || min >= 60
        || sec >= 60
        || ms >= 1000
    {
        return None;
    }
    let months = [
        31,
        28 + u64::from(y % 4 == 0),
        31,
        30,
        31,
        30,
        31,
        31,
        30,
        31,
        30,
        31,
    ];
    let i = m as usize - 1;
    if !(1..=months[i]).contains(&d) {
        return None;
    }
    let days = (y - 1970) * 365 + (y - 1969) / 4 + months[..i].iter().sum::<u64>() + d - 1;
    Some((((days * 24 + h) * 60 + min) * 60 + sec) * 1000 + ms)
}

fn at(practice: &Practice, car: i32, time: u64) -> Option<Point> {
    moving_at(practice, car, time, 1.)
}

fn moving_at(practice: &Practice, car: i32, time: u64, minimum: f64) -> Option<Point> {
    let clock = &practice.utc_ms;
    let j = clock.partition_point(|t| *t < time);
    let i = j.checked_sub(1)?;
    let dt = clock.get(j)? - clock[i];
    if !(1..=100).contains(&dt) {
        return None;
    }
    let samples = practice.drives.get(&car)?;
    let (t0, a) = samples[i];
    let (t1, b) = samples[j];
    let distance = (b[0] - a[0]).hypot(b[2] - a[2]);
    // A 100 ms interval can round up when we subtract two sample times.
    if !(0.0..=0.10 + 1e-9).contains(&(t1 - t0))
        || !(minimum..=119.).contains(&(distance / (t1 - t0)))
    {
        return None;
    }
    let f = (time - clock[i]) as f64 / dt as f64;
    Some([0, 2].map(|k| a[k] + f * (b[k] - a[k])))
}

fn split(row: &str, msg: &str) -> Option<(i32, u64, usize)> {
    let (car, sector) = msg
        .strip_prefix("CarID ")?
        .split_once(" : new split on sector ")?;
    Some((
        car.trim().parse().ok()?,
        timestamp(row)?,
        sector.split_once(' ')?.0.parse().ok()?,
    ))
}

// The clock for each split must match the clock for the positions.
// Convert sector numbers to zero-based indices at the input boundary.
pub(super) type Split = (i32, u64, usize);

#[derive(Clone, Copy)]
pub(super) enum Events<'a> {
    #[cfg_attr(not(any(windows, test)), allow(dead_code))]
    Log(&'a str),
    Measured(&'a [Split]),
}

impl<'a> Events<'a> {
    fn named(self, id: &str) -> io::Result<impl Iterator<Item = Split> + 'a> {
        let (rows, measured): (&str, &[Split]) = match self {
            Self::Measured(events) => ("", events),
            Self::Log(log) => {
                // Only the final track selection belongs to the capture.
                let (_, tail) = log
                    .rsplit_once("]LogKsPhysics: Selected Track : ")
                    .unwrap_or_default();
                let (track, rows) = tail.split_once('\n').unwrap_or((tail, ""));
                if track.trim() != id {
                    return Err(io::Error::other("Check the circuit ID in the game log."));
                }
                (rows, &[])
            }
        };
        let named = rows.lines().filter_map(|row| {
            let (_, msg) = row.split_once("]LogKsPhysics: ")?;
            split(row, msg)
        });
        Ok(named.chain(measured.iter().copied()))
    }
}

fn measure(
    practice: &Practice,
    events: Events<'_>,
    id: &str,
    lap: &[Point],
) -> io::Result<([f64; 2], usize)> {
    if practice.utc_ms.windows(2).any(|p| p[1] <= p[0]) {
        return Err(io::Error::other("The system clock changed. Record again."));
    }
    let mut cars = BTreeMap::<i32, Vec<Point>>::new();
    for (car, t, k) in events.named(id)? {
        if k > 2 || !practice.drives.contains_key(&car) {
            continue;
        }
        let v = cars.entry(car).or_default();
        if v.len() == 3 {
            continue;
        }
        if v.len() != k {
            v.clear();
        }
        if v.len() == k {
            if let Some(p) = at(practice, car, t) {
                v.push(p);
            }
        }
    }
    let observations: Vec<[Point; 3]> = cars
        .into_values()
        .filter_map(|v| v.try_into().ok())
        .collect();
    if observations.len() < 3 {
        if let Events::Log(log) = events {
            if let Some(lines) = groups::estimate(practice, log, id, lap) {
                return Ok(lines);
            }
        }
    }
    fit(lap, &observations)
}

fn project(lap: &[Point], p: Point) -> Option<(f64, f64)> {
    let mut s = 0.;
    let mut best = (f64::INFINITY, 0.);
    for (&[x, z], &[u, v]) in lap.iter().zip(lap.iter().cycle().skip(1)) {
        let dx = u - x;
        let dz = v - z;
        let len = dx.hypot(dz);
        if len == 0. {
            continue;
        }
        let f = (((p[0] - x) * dx + (p[1] - z) * dz) / (dx * dx + dz * dz)).clamp(0., 1.);
        let error = (p[0] - x - f * dx).hypot(p[1] - z - f * dz);
        if error < best.0 {
            best = (error, s + len * f);
        }
        s += len;
    }
    (best.0 <= 7.).then_some((best.1, s))
}

fn median(rows: &[[f64; 3]]) -> [f64; 3] {
    std::array::from_fn(|i| {
        let mut values: Vec<_> = rows.iter().map(|v| v[i]).collect();
        values.sort_by(f64::total_cmp);
        (values[(values.len() - 1) / 2] + values[values.len() / 2]) / 2.
    })
}

fn fit(lap: &[Point], observations: &[[Point; 3]]) -> io::Result<([f64; 2], usize)> {
    let mut rows = Vec::new();
    let mut length = 0.;
    for &[a, b, c] in observations {
        let (Some((first, _)), Some((second, _)), Some((finish, len))) =
            (project(lap, a), project(lap, b), project(lap, c))
        else {
            continue;
        };
        let offset = if finish > len / 2. {
            finish - len
        } else {
            finish
        };
        if offset.abs() <= 5. && first < second {
            length = len;
            rows.push([first, second, offset]);
        }
    }
    // A rejected outlier can move the median. Recheck all retained
    // crossings until the same cars support the lines we will save.
    while rows.len() >= 3 && rows.len() * 2 > observations.len() {
        let before = rows.len();
        let centre = median(&rows);
        rows.retain(|v| (0..3).all(|i| (v[i] - centre[i]).abs() <= 4.));
        if rows.len() == before {
            let [a, b, _] = centre;
            return Ok(([a / length, b / length], rows.len()));
        }
    }
    Err(io::Error::other(
        "No agreement on three lines. Check the first point of the map. \
         Record at least three cars to the finish if the split times include car IDs. \
         Without IDs, record at least five cars to the finish.",
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    const SQUARE: [Point; 4] = [[0., 0.], [100., 0.], [100., 100.], [0., 100.]];

    #[test]
    fn utc_includes_the_date_and_milliseconds() {
        assert_eq!(timestamp("[1970.01.01-00.00.00:001]"), Some(1));
        assert_eq!(timestamp("[2000.03.01-00.00.00:000]"), Some(951868800000));
        assert_eq!(timestamp("[2025.02.29-00.00.00:000]"), None);
        assert_eq!(timestamp("[2025.12.01-24.00.00:000]"), None);
        assert_eq!(timestamp("[2025.12.01-23.59.59:999]"), Some(1764633599999));
    }

    fn drive(ids: &[i32]) -> (Practice, String) {
        let mut practice = Practice::default();
        let mut log = String::from("[0]LogKsPhysics: Selected Track : example\n");
        for (k, [x, z]) in [[80., 0.], [80., 100.], [0., 0.]].into_iter().enumerate() {
            let t = 5 * (k as u64 + 1);
            practice.utc_ms.extend([t * 1000 - 20, t * 1000 + 20]);
            for &id in ids {
                log.push_str(&format!("[1970.01.01-00.00.{t:02}:000][ 12]LogKsPhysics: CarID {id} : new split on sector {k} (5000)\n"));
                for delta in [-0.02, 0.02] {
                    practice
                        .drives
                        .entry(id)
                        .or_default()
                        .push((t as f64 + delta, [x + delta * 25., 0., z]));
                }
            }
        }
        (practice, log)
    }

    #[test]
    fn interpolate_events_and_match_the_selected_track() {
        let (p, log) = drive(&[3, 17, 8]);
        assert_eq!(
            measure(&p, Events::Log(&log), "example", &SQUARE).unwrap(),
            ([0.2, 0.55], 3)
        );
        assert!(measure(&p, Events::Log(&log), "other", &SQUARE).is_err());
        let reset = log + "[0]LogKsPhysics: Selected Track : example\n";
        assert!(measure(&p, Events::Log(&reset), "example", &SQUARE).is_err());
    }

    #[test]
    fn reject_stale_events_duplicates_and_missing_samples() {
        let (mut p, log) = drive(&[1, 2, 3]);
        let stale = log.replace("1970.01.01", "1970.01.02");
        assert!(measure(&p, Events::Log(&stale), "example", &SQUARE).is_err());
        assert!(measure(
            &p,
            Events::Log(&log.replace("CarID 3", "CarID 1")),
            "example",
            &SQUARE
        )
        .is_err());
        p.utc_ms[1] += 150;
        assert!(measure(&p, Events::Log(&log), "example", &SQUARE).is_err());
        p.utc_ms[1] = 100;
        assert!(measure(&p, Events::Log(&log), "example", &SQUARE).is_err());
    }

    #[test]
    fn check_the_majority_again_when_the_median_moves() {
        let a = [[80., 0.], [80., 100.], [0., 0.]];
        let b = [[87., 0.], [80., 100.], [0., 0.]];
        let c = [[84., 0.], [74., 100.], [0., 0.]];
        let d = [[88., 0.], [74., 100.], [0., 0.]];
        // The first median at (84, 220) admits a, a, b. The next
        // median at (80, 220) excludes b. Two cars are insufficient.
        assert!(fit(&SQUARE, &[a, a, b, c, d]).is_err());
    }

    #[test]
    fn require_a_majority_and_a_finish_near_the_origin() {
        let a = [[80., 0.], [80., 100.], [0., 2.]];
        let b = [[80., 0.], [80., 100.], [1., 0.]];
        let far = [[80., 0.], [80., 100.], [10., 0.]];
        let other = [[30., 0.], [20., 100.], [0., 0.]];
        assert_eq!(
            fit(&SQUARE, &[a, b, b, other, far]).unwrap(),
            ([0.2, 0.55], 3)
        );
        assert!(fit(&SQUARE, &[a, b, b, other, other, other]).is_err());
        assert!(fit(&SQUARE, &[far; 4]).is_err());
        assert!(fit(&SQUARE, &[a, b]).is_err());
    }
}
