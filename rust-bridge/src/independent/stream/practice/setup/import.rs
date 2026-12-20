//! Import one session from a local file. Use the same checks and output
//! files as the recorder, without a live clock or a game log.
use super::super::{layout::Garage, sectors::Split, Update};
use super::{AtomicBool, Events, File, Frame, Path, Practice, Setup, LANE, LINE};
use serde::{de::DeserializeOwned, Deserialize};
use std::{
    collections::{BTreeMap, BTreeSet},
    ffi::OsString,
    io::{self, BufRead, BufReader, Read},
    time::Duration,
};

const MAX_MS: u32 = 1_200_000;
const MAX_LINE: u64 = 16 * 1024;
const MAX_BYTES: u64 = 128 * 1024 * 1024;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Header {
    track: String,
    player: i32,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Sample {
    ms: u32,
    cars: Vec<(i32, f64, f64, f64)>,
    #[serde(default)]
    splits: Vec<(i32, u8, u32)>,
}

struct Session {
    practice: Practice,
    garage: Option<Garage>,
    splits: Vec<Split>,
}

impl Session {
    fn add(&mut self, sample: Sample, player: i32) -> io::Result<()> {
        let Sample { ms, cars, splits } = sample;
        let previous = self.practice.utc_ms.last().copied();
        let time = u64::from(ms);
        let valid = match previous {
            None => ms == 0,
            Some(t) => (32..=100).contains(&time.saturating_sub(t)),
        };
        if !valid || ms > MAX_MS {
            return Err(io::Error::other(
                "Start at 0 ms. Use 32 to 100 ms between frames and at most 1200 s.",
            ));
        }
        let mut frame = Frame {
            player,
            remaining_ms: f64::from(MAX_MS - ms),
            cars: BTreeMap::new(),
        };
        for (id, x, y, z) in cars {
            let point = [x, y, z];
            if id < 0
                || !point.iter().all(|v| v.abs() <= 1e5)
                || frame.cars.insert(id, point).is_some()
            {
                return Err(io::Error::other(
                    "Use distinct nonnegative car IDs and positions within 100 km of the origin.",
                ));
            }
        }
        if !(2..=25).contains(&frame.cars.len()) || !frame.cars.contains_key(&player) {
            return Err(io::Error::other(
                "Include the player and 1 to 24 other cars.",
            ));
        }
        let mut seen = BTreeSet::new();
        for (id, sector, at) in splits {
            let at = u64::from(at);
            if !frame.cars.contains_key(&id)
                || !seen.insert(id)
                || !(1..=3).contains(&sector)
                || at <= previous.unwrap_or(0)
                || at > time
            {
                return Err(io::Error::other(
                    "Use at most one split per car, sector 1 to 3, after the previous frame and through this frame.",
                ));
            }
            self.splits.push((id, at, usize::from(sector - 1)));
        }
        if let Some(garage) = self.garage.as_mut() {
            // The first half second corresponds to the stationary garage
            // clock. Keep the original sample and event times for the lap.
            let remaining = frame.remaining_ms;
            if ms <= 500 {
                frame.remaining_ms = f64::from(MAX_MS);
            }
            garage.check(&frame, Duration::from_millis(time)).map_err(|_| {
                io::Error::other("Check whether the cars changed. Keep all cars parked for the first 500 ms.")
            })?;
            frame.remaining_ms = remaining;
        }
        if !matches!(self.practice.observe(frame), Update::Added) {
            return Err(io::Error::other("Keep the same car IDs in all frames."));
        }
        self.practice.utc_ms.push(time);
        Ok(())
    }
}

fn parse<T: DeserializeOwned>(row: &[u8]) -> io::Result<T> {
    if row.iter().find(|b| !b.is_ascii_whitespace()) != Some(&b'{') {
        return Err(io::Error::other("Use a JSON object on each line."));
    }
    serde_json::from_slice(row).map_err(io::Error::other)
}

fn read(
    mut input: impl BufRead,
    track: &str,
    need_lane: bool,
    stop: &AtomicBool,
) -> io::Result<Session> {
    let mut session = Session {
        practice: Practice::default(),
        garage: need_lane.then(Garage::default),
        splits: Vec::new(),
    };
    let mut row = Vec::new();
    let mut bytes = 0;
    let mut player = None;
    for n in 1.. {
        super::check_stop(stop)?;
        row.clear();
        let size = input
            .by_ref()
            .take(MAX_LINE + 1)
            .read_until(b'\n', &mut row)? as u64;
        if size == 0 {
            break;
        }
        bytes += size;
        if size > MAX_LINE || bytes > MAX_BYTES {
            return Err(io::Error::other(format!(
                "Line {n}. Use at most 16 KiB per line and 128 MiB per file."
            )));
        }
        if let Some(id) = player {
            parse(&row)
                .and_then(|sample| session.add(sample, id))
                .map_err(|e| io::Error::other(format!("Line {n}. {e}")))?;
        } else {
            let header: Header =
                parse(&row).map_err(|e| io::Error::other(format!("Header. {e}")))?;
            if header.track != track {
                return Err(io::Error::other(
                    "The circuit ID does not match the racing line name.",
                ));
            }
            player = Some(header.player);
        }
    }
    if session.practice.utc_ms.len() < 2 {
        return Err(io::Error::other(
            "Supply a header and a timed practice session.",
        ));
    }
    Ok(session)
}

pub fn import_practice(args: &[OsString]) -> io::Result<()> {
    let [map, input] = args else {
        return Err(io::Error::other(
            "Use driver --import-practice track-raceline.csv session.private.jsonl.",
        ));
    };
    println!(
        "{}",
        import_measurements(Path::new(map), Path::new(input), &AtomicBool::new(false))?
    );
    Ok(())
}

pub fn import_measurements(map: &Path, input: &Path, stop: &AtomicBool) -> io::Result<String> {
    super::check_stop(stop)?;
    if !map
        .parent()
        .is_some_and(|folder| folder.as_os_str().is_empty() || folder.is_dir())
    {
        return Err(io::Error::other("Select an existing circuit folder."));
    }
    let mut job = Setup::new(map)?;
    if map.file_name().and_then(|v| v.to_str()) != Some(&format!("{}{LINE}", job.stem)) {
        return Err(io::Error::other(
            "Use the exact circuit file name in lowercase.",
        ));
    }
    let session = read(
        BufReader::new(File::open(input)?),
        job.id,
        job.outputs.contains(&LANE),
        stop,
    )?;
    let parked = session.garage.as_ref().map(Garage::first).transpose()?;
    super::check_stop(stop)?;
    job.measure(
        &session.practice,
        parked,
        Some(Events::Measured(&session.splits)),
        stop,
    )?;
    job.publish(map, stop)
}
