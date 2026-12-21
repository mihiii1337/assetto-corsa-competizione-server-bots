//! Collect the missing circuit files in one practice session.
//! Use the same loader as a private session before we save any result.
mod import;
pub use import::{import_measurements, import_practice};
mod straight;
use super::super::{server_track, track_outline};
#[cfg(windows)]
use super::capture;
use super::{layout, replay, sectors, sectors::Events, Frame, Practice};
use std::{
    fs::{self, File},
    io::{self, Read},
    path::{Path, PathBuf},
    sync::atomic::{AtomicBool, AtomicU64, Ordering},
};

const LINE: &str = "-raceline.csv";
const HEIGHT: &str = "-positions.csv";
const SECTORS: &str = "-segments.json";
const LANE: &str = ".private.lane.json";
const DRIVE: &str = "-drive.csv";
const MARKERS: &str = "-markers.json";
const FILES: [&str; 6] = [LINE, SECTORS, HEIGHT, LANE, DRIVE, MARKERS];

pub(super) fn check_stop(stop: &AtomicBool) -> io::Result<()> {
    if stop.load(Ordering::Relaxed) {
        return Err(io::Error::new(
            io::ErrorKind::Interrupted,
            "Recording stopped.",
        ));
    }
    Ok(())
}

fn read(path: &Path) -> io::Result<Option<Vec<u8>>> {
    const LIMIT: u64 = 24 * 1024 * 1024;
    let mut bytes = Vec::new();
    match File::open(path) {
        Ok(file) => file.take(LIMIT + 1).read_to_end(&mut bytes)?,
        Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(None),
        Err(e) => return Err(e),
    };
    if bytes.len() as u64 > LIMIT {
        return Err(io::Error::other(
            "Use circuit files of at most 24 MiB each.",
        ));
    }
    Ok(Some(bytes))
}

struct Setup {
    id: &'static str,
    stem: &'static str,
    folder: PathBuf,
    inputs: Vec<&'static str>,
    exit: layout::Estimate,
    straightened: bool,
    outputs: Vec<&'static str>,
}

impl Drop for Setup {
    fn drop(&mut self) {
        for suffix in FILES {
            let _ = fs::remove_file(self.path(suffix));
        }
        let _ = fs::remove_dir(&self.folder);
    }
}

impl Setup {
    fn path(&self, suffix: &str) -> PathBuf {
        self.folder.join(format!("{}{suffix}", self.stem))
    }

    fn new(map: &Path) -> io::Result<Self> {
        // The launcher restricts the output to its data tree. The standalone
        // importer can use its selected output even if its executable is read-only.
        let output = std::path::absolute(map)?;
        let data = output
            .parent()
            .ok_or_else(|| io::Error::other("Select an existing circuit folder."))?;
        Self::stage(map, data)
    }

    // A trial can replace its parent. Keep the two folders at the same level
    // so that either one can be dropped first.
    fn trial(&self) -> io::Result<Self> {
        let root = self
            .folder
            .parent()
            .ok_or_else(|| io::Error::other("No circuit folder."))?;
        Self::stage(&self.path(LINE), root)
    }

    fn stage(map: &Path, data: &Path) -> io::Result<Self> {
        let &(id, stem) = server_track::CIRCUITS
            .iter()
            .find(|(_, name)| track_outline::line_name(map) == Some(*name))
            .ok_or_else(|| io::Error::other("Select the racing line for a known circuit."))?;
        static NEXT: AtomicU64 = AtomicU64::new(0);
        let folder = data.join(format!(
            "circuit-{}-{}-{}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map_err(io::Error::other)?
                .as_nanos()
        ));
        // Create the directory with restricted access before we copy any measurements.
        #[cfg(unix)]
        {
            use std::os::unix::fs::DirBuilderExt;
            fs::DirBuilder::new().mode(0o700).create(&folder)?;
        }
        #[cfg(not(unix))]
        fs::create_dir(&folder)?;
        let mut job = Self {
            id,
            stem,
            folder,
            inputs: Vec::new(),
            exit: layout::Estimate::Standard,
            straightened: false,
            outputs: Vec::new(),
        };
        for suffix in FILES {
            let name = map.with_file_name(format!("{stem}{suffix}"));
            if let Some(bytes) = read(&name)? {
                layout::save_layout(&job.path(suffix), &bytes)?;
                job.inputs.push(suffix);
            }
        }
        let has = |suffix| job.inputs.contains(&suffix);
        if !has(LINE) {
            if !job.inputs.is_empty() {
                return Err(io::Error::other(format!(
                    "Add {stem}{LINE} to the circuit folder or use an empty folder."
                )));
            }
            job.outputs.push(LINE);
        }
        if has(SECTORS) {
            if track_outline::read_sectors(&job.path(SECTORS))
                .map_err(io::Error::other)?
                .is_none()
            {
                return Err(io::Error::other(format!(
                    "Check {stem}{SECTORS}. The file has no sector positions."
                )));
            }
        } else {
            job.outputs.push(SECTORS);
        }
        if !has(HEIGHT) {
            job.outputs.push(HEIGHT);
        }
        match (has(LANE), has(DRIVE), has(MARKERS)) {
            (false, false, false) => job.outputs.push(LANE),
            (true, false, false) | (false, true, true) => (),
            _ => return Err(io::Error::other(
                "Supply one pit lane file or a drive and its markers. Do not mix the two sources.",
            )),
        }
        if job.outputs.is_empty() {
            return Err(io::Error::other(
                "All circuit files exist. Use a new folder to record again.",
            ));
        }
        if !job.outputs.contains(&LINE) {
            track_outline::open(&job.path(LINE), None).map_err(io::Error::other)?;
        }
        Ok(job)
    }

    fn measure(
        &mut self,
        practice: &Practice,
        first: Option<&Frame>,
        events: Option<Events<'_>>,
        stop: &AtomicBool,
    ) -> io::Result<()> {
        if !self.outputs.contains(&LINE) {
            self.measure_lap(practice, events)?;
            return self.finish(practice, first);
        }
        let events = events.ok_or_else(|| io::Error::other("Cannot read AC2.log."))?;
        let lines = sectors::estimate_lines(practice, events, self.id)?;
        self.measure_lines(practice, first, events, &lines, stop)
    }

    fn measure_lines(
        &mut self,
        practice: &Practice,
        first: Option<&Frame>,
        events: Events<'_>,
        lines: &[Vec<u8>],
        stop: &AtomicBool,
    ) -> io::Result<()> {
        let mut reason = String::new();
        let mut retry = String::new();
        let mut fallback = None;
        for batch in lines.chunks(sectors::LINE_BATCH) {
            let mut alternatives = Vec::new();
            for bytes in batch {
                check_stop(stop)?;
                // Each attempt owns its line, sectors, heights and lane.
                let mut trial = self.trial()?;
                layout::save_layout(&trial.path(LINE), bytes)?;
                if let Err(e) = trial.measure_lap(practice, Some(events)) {
                    reason = e.to_string();
                    continue;
                }
                match trial.finish(practice, first) {
                    Ok(()) => {
                        if let Some(selected) = trial.select(&mut fallback) {
                            *self = selected;
                            return Ok(());
                        }
                    }
                    Err(e) => {
                        if let Some(line) = first.and_then(|f| straight::estimate(bytes, f)) {
                            alternatives.push(line);
                        }
                        reason = e.to_string();
                    }
                }
            }
            // Do not try a different straight if the fallback uses an original line.
            if fallback.as_ref().is_some_and(|t| !t.straightened) {
                continue;
            }
            for bytes in alternatives {
                check_stop(stop)?;
                let mut trial = self.trial()?;
                layout::save_layout(&trial.path(LINE), &bytes)?;
                match trial
                    .measure_lap(practice, Some(events))
                    .and_then(|_| trial.finish(practice, first))
                {
                    Ok(()) => {
                        trial.straightened = true;
                        if let Some(selected) = trial.select(&mut fallback) {
                            *self = selected;
                            return Ok(());
                        }
                    }
                    Err(e) => retry = format!(" Last attempt with a straight section. {e}"),
                }
            }
        }
        if let Some(selected) = fallback {
            *self = selected;
            return Ok(());
        }
        Err(io::Error::other(format!(
            "No recorded line passed all checks. {reason}{retry} Supply a racing line or record again."
        )))
    }

    // Keep the first complete set with an estimated transition. Use it
    // only if no later trial can keep the measured merge on an adjusted lane.
    fn select(self, fallback: &mut Option<Self>) -> Option<Self> {
        if self.exit != layout::Estimate::Offset {
            return Some(self);
        }
        fallback.get_or_insert(self);
        None
    }

    fn measure_lap(&self, practice: &Practice, events: Option<Events<'_>>) -> io::Result<()> {
        let line = self.path(LINE);
        // The finish can change the start of the course. Set the timing
        // lines before we match the recorded heights to the course.
        if self.outputs.contains(&SECTORS) {
            let points =
                track_outline::line_points(File::open(&line)?).map_err(io::Error::other)?;
            let lap = track_outline::smooth(points).map_err(io::Error::other)?;
            let events = events.ok_or_else(|| io::Error::other("Cannot read AC2.log."))?;
            sectors::save(practice, events, self.id, lap, &self.path(SECTORS))?;
        }
        if self.outputs.contains(&HEIGHT) {
            replay::save_height(&line, |course| practice.select(course))?;
        }
        Ok(())
    }

    fn finish(&mut self, practice: &Practice, first: Option<&Frame>) -> io::Result<()> {
        let line = self.path(LINE);
        if self.outputs.contains(&LANE) {
            if !self.outputs.contains(&HEIGHT) {
                let course = track_outline::open(&line, None).map_err(io::Error::other)?;
                practice.select(&course)?;
            }
            let parked =
                first.ok_or_else(|| io::Error::other("Start the recorder in the garage."))?;
            let (bytes, mode) = layout::estimate(parked, practice, &line)?;
            self.exit = mode;
            layout::save_layout(&self.path(LANE), &bytes)?;
        }
        server_track::load(self.id.as_ref(), &self.folder, None)?;
        Ok(())
    }

    fn publish(&self, map: &Path, stop: &AtomicBool) -> io::Result<String> {
        let target = |suffix| map.with_file_name(format!("{}{suffix}", self.stem));
        // A practice session can take 20 minutes. Check for changes
        // before we add files to the original folder.
        for suffix in FILES {
            let original = if self.inputs.contains(&suffix) {
                read(&self.path(suffix))?
            } else {
                None
            };
            if read(&target(suffix))? != original {
                return Err(io::Error::other(
                    "The circuit files changed. Refresh the folder and try again.",
                ));
            }
        }
        check_stop(stop)?;
        let mut saved = Vec::new();
        for &suffix in &self.outputs {
            let data = fs::read(self.path(suffix))?;
            layout::save_layout(&target(suffix), &data).map_err(|e| {
                io::Error::other(format!(
                    "Saved {} files. Cannot save {}{suffix}. {e}",
                    saved.len(),
                    self.stem
                ))
            })?;
            saved.push(format!("{}{suffix}", self.stem));
        }
        let adjusted = self.exit != layout::Estimate::Standard;
        let check = if self.straightened && adjusted {
            "The app straightened the estimated line and adjusted the pit path. Check the track limits, walls, merge point and timing lines in the game."
        } else if self.straightened {
            "The app straightened the estimated line near the boxes. Check the track limits, pit path, walls and timing lines in the game."
        } else if self.outputs.contains(&LINE) && adjusted {
            "Estimated racing line and adjusted pit path. Check the walls and timing lines."
        } else if self.outputs.contains(&LINE) {
            "Estimated racing line. Check the track limits, pit boxes and timing lines."
        } else if adjusted {
            layout::ADJUSTED
        } else {
            "Check the pit boxes and timing lines."
        };
        Ok(format!("Saved {}. {check}", saved.join(", ")))
    }
}

/// Record one timed practice. Keep all existing files. The callback
/// receives elapsed practice seconds and the number of cars.
#[cfg(windows)]
pub fn record_missing(
    map: &Path,
    seconds: u32,
    stop: &AtomicBool,
    progress: impl FnMut(u32, usize),
) -> io::Result<String> {
    if !(60..=1200).contains(&seconds) {
        return Err(io::Error::other("Use 60 to 1200 seconds of practice."));
    }
    check_stop(stop)?;
    let mut job = Setup::new(map)?;
    let mut garage = job.outputs.contains(&LANE).then(layout::Garage::default);
    let log = job
        .outputs
        .contains(&SECTORS)
        .then(sectors::open_log)
        .transpose()?;
    let practice = capture(seconds, garage.as_mut(), progress, stop)?;
    check_stop(stop)?;
    let first = garage.as_ref().map(layout::Garage::first).transpose()?;
    let bytes = log.map(sectors::read_log).transpose()?;
    let text = bytes.as_deref().map(String::from_utf8_lossy);
    job.measure(&practice, first, text.as_deref().map(Events::Log), stop)?;
    job.publish(map, stop)
}

#[cfg(test)]
fn save(
    map: &Path,
    practice: &Practice,
    first: Option<&Frame>,
    log: Option<&str>,
) -> io::Result<String> {
    let mut job = Setup::new(map)?;
    job.measure(
        practice,
        first,
        log.map(Events::Log),
        &AtomicBool::new(false),
    )?;
    job.publish(map, &AtomicBool::new(false))
}

#[cfg(test)]
mod tests;
