//! Save one local summary after the worker releases its sockets.
use super::{data_dir, storage};
use misano_bridge::independent::SessionRecord;
use std::{
    fs,
    io::{self, Write},
    path::Path,
    time::{Instant, SystemTime, UNIX_EPOCH},
};

const SLOTS: usize = 8;
const MAX_BYTES: usize = 1024;

pub(super) struct Run {
    pub record: SessionRecord,
    start: Instant,
    utc: SystemTime,
}

impl Run {
    pub fn new() -> Self {
        Self {
            record: SessionRecord::default(),
            start: Instant::now(),
            utc: SystemTime::now(),
        }
    }

    fn save(&self, root: &Path) -> io::Result<()> {
        let snapshot = serde_json::json!({
            "startedUnixMs": self.utc.duration_since(UNIX_EPOCH).unwrap_or_default().as_millis(),
            "elapsedMs": self.start.elapsed().as_millis(),
            "serverResults": self.record.confirmed(),
            "last": self.record,
        });
        let bytes = serde_json::to_vec_pretty(&snapshot)?;
        if bytes.len() > MAX_BYTES {
            return Err(io::Error::other("The stop record is too large."));
        }
        let dir = storage::child(root, "native-stops")?;
        fs::create_dir_all(&dir)?;
        // Use an empty slot first. If all slots are full, replace the oldest file.
        let mut slots = Vec::with_capacity(SLOTS);
        for index in 1..=SLOTS {
            let path = storage::child(&dir, &format!("stop-{index}.json"))?;
            let modified = match fs::metadata(&path) {
                Ok(m) => Some(m.modified()?),
                Err(e) if e.kind() == io::ErrorKind::NotFound => None,
                Err(e) => return Err(e),
            };
            slots.push((modified, path));
        }
        slots.sort_unstable();
        for (_, path) in slots {
            let temp = path.with_extension("tmp");
            let mut file = match fs::File::create_new(&temp) {
                Ok(file) => file,
                Err(e) if e.kind() == io::ErrorKind::AlreadyExists => continue,
                Err(e) => return Err(e),
            };
            let result = file.write_all(&bytes);
            drop(file);
            return result
                .and_then(|_| fs::rename(&temp, path))
                .inspect_err(|_| {
                    let _ = fs::remove_file(&temp);
                });
        }
        Err(io::Error::other("No stop record slot is available."))
    }
}

// Keep write errors separate from the worker result. This also records
// a worker failure if Rust unwinds the session thread.
impl Drop for Run {
    fn drop(&mut self) {
        let _ = data_dir().and_then(|root| self.save(&root));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::mem::ManuallyDrop;

    #[test]
    fn keep_eight_small_records_in_the_app_folder() {
        let root = std::env::temp_dir().join(format!("native-stops-{}", std::process::id()));
        fs::create_dir(&root).unwrap();
        let mut run = ManuallyDrop::new(Run::new());
        let dir = root.join("native-stops");
        fs::write(&dir, "existing file").unwrap();
        assert!(run.save(&root).is_err());
        assert_eq!(fs::read_to_string(&dir).unwrap(), "existing file");
        fs::remove_file(&dir).unwrap();
        for i in 1..=SLOTS + 1 {
            run.utc = UNIX_EPOCH + std::time::Duration::from_millis(i as u64);
            run.save(&root).unwrap();
            if i == 1 {
                let first = fs::File::options()
                    .write(true)
                    .open(dir.join("stop-1.json"))
                    .unwrap();
                first
                    .set_modified(UNIX_EPOCH + std::time::Duration::from_secs(1))
                    .unwrap();
            }
        }
        let mut starts = vec![];
        for entry in fs::read_dir(&dir).unwrap() {
            let path = entry.unwrap().path();
            let bytes = fs::read(&path).unwrap();
            assert!(bytes.len() <= MAX_BYTES);
            let row: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
            starts.push(row["startedUnixMs"].as_u64().unwrap());
            assert_eq!(row["serverResults"], false);
            assert_eq!(row["last"]["reason"], "worker-failure");
            fs::remove_file(path).unwrap();
        }
        starts.sort_unstable();
        assert_eq!(starts, (2..=9).collect::<Vec<_>>());
        fs::remove_dir(dir).unwrap();
        fs::remove_dir(root).unwrap();
    }
}
