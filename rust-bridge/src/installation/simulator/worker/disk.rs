//! Bounded background I/O. A slow volume must not pause the 400 Hz clock.
use super::*;
use std::{
    io::Write,
    sync::{
        mpsc::{sync_channel, RecvTimeoutError, SyncSender, TrySendError},
        Arc, Mutex,
    },
};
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
                loop {
                    match rx.recv_timeout(Duration::from_millis(40)) {
                        Ok(Output::State(v)) => write("original-ai-state.json", v)?,
                        Ok(Output::Snapshot(v)) => status(Some(circuit), v)?,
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
