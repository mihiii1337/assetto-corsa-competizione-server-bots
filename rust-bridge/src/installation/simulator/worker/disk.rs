//! Bounded background I/O. A slow volume must not pause the 400 Hz clock.
use super::*;
use std::{
    io::Write,
    sync::{
        mpsc::{sync_channel, RecvTimeoutError, SyncSender, TrySendError},
        Arc, Mutex,
    },
};

// A driving report is replaceable. If a reader holds the file past the
// atomic replacement retries, use the next report. Do not delay the
// physics loop or add a second retry loop to the command reader.
#[derive(Default)]
struct Snapshots {
    missed: u8,
}

impl Snapshots {
    const MAX_MISSED: u8 = 8;

    fn publish(&mut self, result: io::Result<()>) -> io::Result<()> {
        match result {
            Ok(()) => self.missed = 0,
            Err(e)
                if cfg!(windows)
                    && matches!(e.raw_os_error(), Some(5 | 32 | 33))
                    && self.missed < Self::MAX_MISSED =>
            {
                if self.missed == 0 {
                    eprintln!("Cannot replace status.json. Use the next driving report. {e}");
                }
                self.missed += 1;
            }
            Err(e) => {
                eprintln!("Cannot write status.json. {e}");
                return Err(e);
            }
        }
        Ok(())
    }
}

enum Output {
    State(Value),
    Snapshot(Value),
    Trace(Vec<Value>),
}
#[derive(Default)]
struct Input {
    stop: bool,
    command: Option<Command>,
}
pub(super) struct Disk {
    tx: Option<SyncSender<Output>>,
    input: Arc<Mutex<Input>>,
    handle: Option<thread::JoinHandle<io::Result<()>>>,
}
impl Disk {
    pub fn start(circuit: Circuit) -> io::Result<Self> {
        let (tx, rx) = sync_channel(32);
        let input = Arc::new(Mutex::new(Input::default()));
        let shared = input.clone();
        let handle = thread::Builder::new()
            .name("session-files".into())
            .spawn(move || {
                let mut last = 0;
                let mut snapshots = Snapshots::default();
                loop {
                    match rx.recv_timeout(Duration::from_millis(40)) {
                        Ok(Output::State(v)) => write("original-ai-state.json", v)?,
                        Ok(Output::Snapshot(v)) => snapshots.publish(status(Some(circuit), v))?,
                        Ok(Output::Trace(rows)) => {
                            let mut out = io::BufWriter::new(
                                fs::OpenOptions::new()
                                    .append(true)
                                    .create(true)
                                    .open("bmw-28.jsonl")?,
                            );
                            for r in rows {
                                writeln!(out, "{r}")?;
                            }
                            out.flush()?;
                        }
                        Err(RecvTimeoutError::Disconnected) => return Ok(()),
                        Err(RecvTimeoutError::Timeout) => (),
                    }
                    let stop = stop();
                    let command = fs::read("original-ai-command.json")
                        .ok()
                        .and_then(|b| serde_json::from_slice::<Command>(&b).ok());
                    let mut input = shared.lock().map_err(|_| err("Session command error"))?;
                    input.stop |= stop;
                    if let Some(c) = command.filter(|c| {
                        c.worker == std::process::id()
                            && c.id == last + 1
                            && input.command.is_none()
                    }) {
                        last = c.id;
                        input.command = Some(c);
                    }
                }
            })?;
        Ok(Self {
            tx: Some(tx),
            input,
            handle: Some(handle),
        })
    }
    fn push(&self, item: Output) -> io::Result<()> {
        match self.tx.as_ref().unwrap().try_send(item) {
            Ok(()) => Ok(()),
            Err(TrySendError::Full(Output::Snapshot(_) | Output::Trace(_))) => Ok(()),
            Err(_) => Err(err("Session file writer unavailable")),
        }
    }
    pub fn state(&self, data: Value) -> io::Result<()> {
        self.push(Output::State(data))
    }
    pub fn snapshot(&self, data: Value) -> io::Result<()> {
        self.push(Output::Snapshot(data))
    }
    pub fn rows(&self, rows: Vec<Value>) -> io::Result<()> {
        self.push(Output::Trace(rows))
    }
    pub fn stopping(&self) -> io::Result<bool> {
        if self.handle.as_ref().is_none_or(|h| h.is_finished()) {
            return Err(err("Cannot write session files"));
        }
        Ok(self
            .input
            .lock()
            .map_err(|_| err("Session command error"))?
            .stop)
    }
    pub fn command(&self) -> Option<Command> {
        self.input.lock().ok()?.command.take()
    }
    pub fn close(&mut self) -> io::Result<()> {
        self.tx.take();
        if let Some(h) = self.handle.take() {
            h.join()
                .map_err(|_| err("File writer stopped unexpectedly"))??;
        }
        Ok(())
    }
}
impl Drop for Disk {
    fn drop(&mut self) {
        let _ = self.close();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keep_other_output_errors() {
        let mut reports = Snapshots::default();
        let error = reports
            .publish(Err(io::Error::from_raw_os_error(112)))
            .unwrap_err();
        assert_eq!(error.raw_os_error(), Some(112));
        assert_eq!(reports.missed, 0);
    }

    #[cfg(windows)]
    #[test]
    fn limit_consecutive_missed_reports() -> io::Result<()> {
        let mut reports = Snapshots::default();
        for code in [5, 32, 33] {
            for _ in 0..Snapshots::MAX_MISSED {
                reports.publish(Err(io::Error::from_raw_os_error(code)))?;
            }
            let error = reports
                .publish(Err(io::Error::from_raw_os_error(code)))
                .unwrap_err();
            assert_eq!(error.raw_os_error(), Some(code));
            reports.publish(Ok(()))?;
            assert_eq!(reports.missed, 0);
        }
        Ok(())
    }

    #[cfg(windows)]
    #[test]
    fn publish_the_current_report_when_a_reader_releases_the_file() -> io::Result<()> {
        use std::os::windows::fs::OpenOptionsExt;
        let dir = std::env::temp_dir().join(format!("driving-report-{}", std::process::id()));
        fs::create_dir(&dir)?;
        let path = dir.join("status.json");
        let name = path.to_str().unwrap();
        let mut reports = Snapshots::default();
        let send = |sequence: u8| write(name, json!({"sequence":sequence}));
        let read = || -> io::Result<Value> { Ok(serde_json::from_slice(&fs::read(&path)?)?) };
        reports.publish(send(1))?;
        let reader = fs::OpenOptions::new()
            .read(true)
            .share_mode(3)
            .open(&path)?;
        reports.publish(send(2))?;
        assert_eq!(reports.missed, 1);
        assert_eq!(read()?["sequence"], 1);
        drop(reader);
        reports.publish(send(3))?;
        assert_eq!(read()?["sequence"], 3);
        assert_eq!(reports.missed, 0);
        fs::remove_file(path)?;
        fs::remove_dir(dir)
    }
}
