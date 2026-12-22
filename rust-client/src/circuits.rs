//! Separate controls for the independent driver. Do not mix its layout
//! files or passwords with a game profile.
use super::*;
use misano_bridge::independent::{circuit_files, PrivateSession, RosterChange};
use serde_json::Value;
use server_bots_sim::gearing::Calibration;
use std::sync::{
    atomic::{AtomicBool, Ordering},
    mpsc::{self, SyncSender},
    Arc, Mutex,
};
use std::thread;

pub(super) mod gearing;
mod stops;
mod walls;

pub(super) use offline::layout_name as label;

struct Circuit {
    id: &'static str,
    name: String,
    missing: Option<String>,
    estimated: bool,
    record_map: Option<PathBuf>,
    create_line: bool,
}

fn recording_seconds(id: &str) -> u32 {
    if id == "nurburgring_24h" {
        900
    } else {
        300
    }
}

fn layouts(folder: &Path) -> Vec<Circuit> {
    let available = !folder.as_os_str().is_empty() && folder.is_dir();
    let mut list: Vec<_> = circuit_files()
        .iter()
        .map(|&(id, stem)| {
            let mut blocked = false;
            let mut has = |tail: &str| {
                if !available {
                    return false;
                }
                match fs::metadata(folder.join(format!("{stem}{tail}"))) {
                    Ok(meta) if meta.is_file() => true,
                    Err(e) if e.kind() == io::ErrorKind::NotFound => false,
                    _ => {
                        blocked = true;
                        false
                    }
                }
            };
            let lane = has(".private.lane.json");
            let drive = has("-drive.csv");
            let markers = has("-markers.json");
            let positions = has("-positions.csv");
            let segments = has("-segments.json");
            let line = has("-raceline.csv");
            let pit_missing = !lane && !drive && !markers;
            let create_line = available && !blocked && !line && !positions && !segments && pit_missing;
            let mut record_map = None;
            let missing = if blocked {
                Some("Check the circuit file names and access permissions.".into())
            } else if create_line {
                record_map = Some(folder.join(format!("{stem}-raceline.csv")));
                Some("No files for this circuit. Import a practice file or select Record to estimate the racing line (experimental).".into())
            } else if !available {
                Some(format!(
                    "Select Folder… and open an empty folder or one with {stem}-raceline.csv."
                ))
            } else if !line {
                Some(format!(
                    "Select Folder… and open the folder that contains {stem}-raceline.csv."
                ))
            } else if lane && (drive || markers) {
                Some("Keep only one source for the pit lane in this folder.".into())
            } else if drive != markers {
                Some(format!(
                    "Use {stem}-drive.csv and {stem}-markers.json together."
                ))
            } else {
                if !positions || pit_missing || !segments {
                    record_map = Some(folder.join(format!("{stem}-raceline.csv")));
                }
                if !positions {
                    Some(format!("Missing {stem}-positions.csv."))
                } else if pit_missing {
                    Some(format!("Missing pit lane for {stem}."))
                } else if !segments && id != "nurburgring_24h" {
                    Some(format!("Missing {stem}-segments.json."))
                } else {
                    None
                }
            };
            let estimated = id == "nurburgring_24h"
                && missing.is_none()
                && matches!(
                    misano_bridge::independent::read_sectors(
                        &folder.join(format!("{stem}-segments.json"))
                    ),
                    Ok(None)
                );
            Circuit {
                estimated,
                id,
                name: label(id),
                missing,
                record_map,
                create_line,
            }
        })
        .collect();
    list.sort_by(|a, b| a.name.cmp(&b.name));
    list
}
fn folder(p: &Preferences) -> PathBuf {
    if !p.circuit_folder.is_empty() {
        return PathBuf::from(&p.circuit_folder);
    }
    let Ok(root) = data_dir() else {
        return PathBuf::new();
    };
    let Ok(standard) = storage::child(&root, "circuits") else {
        return PathBuf::new();
    };
    let previous = root.join("offline-layouts/server-tracks-93");
    if !standard.is_dir() && previous.is_dir() {
        previous
    } else {
        standard
    }
}

#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Session,
    Recording,
    Import,
    Walls,
    Gearing,
}

enum Outcome {
    Message(String),
    RaceEnd,
    Walls(walls::Report),
    Gearing(Calibration),
}

struct DriverControls {
    send: SyncSender<RosterChange>,
    revision: u64,
}
impl DriverControls {
    fn available(&self, state: &Value) -> bool {
        state["phase"] == "open"
            && matches!(state["session"].as_str(), Some("practice" | "qualifying"))
            && state["rosterRevision"] == self.revision
            && state["epoch"].is_u64()
    }
}
struct Task {
    controls: Option<DriverControls>,
    kind: Kind,
    stop: Arc<AtomicBool>,
    state: Arc<Mutex<Value>>,
    thread: thread::JoinHandle<io::Result<Outcome>>,
}
impl Task {
    fn spawn(
        kind: Kind,
        run: impl FnOnce(&AtomicBool, &mut dyn FnMut(Value)) -> io::Result<Outcome> + Send + 'static,
    ) -> io::Result<Self> {
        let stop = Arc::new(AtomicBool::new(false));
        let state = Arc::new(Mutex::new(Value::Null));
        let cancel = stop.clone();
        let output = state.clone();
        let thread = thread::Builder::new()
            .name(match kind {
                Kind::Session => "circuit-session".into(),
                Kind::Recording => "circuit-recording".into(),
                Kind::Import => "circuit-import".into(),
                Kind::Walls => "circuit-pit-walls".into(),
                Kind::Gearing => "circuit-gearing".into(),
            })
            .spawn(move || {
                run(&cancel, &mut |row| {
                    if let Ok(mut state) = output.lock() {
                        *state = row;
                    }
                })
            })?;
        Ok(Self {
            controls: None,
            kind,
            stop,
            state,
            thread,
        })
    }
}
pub(super) struct Panel {
    folder: PathBuf,
    layouts: Vec<Circuit>,
    pub(super) track: String,
    seconds: u32,
    gearing: Option<Calibration>,
    walls: Option<walls::Report>,
    task: Option<Task>,
    pub(super) state: Value,
    pub(super) message: String,
    pub(super) error: bool,
}
impl Drop for Panel {
    fn drop(&mut self) {
        self.stop();
    }
}
impl Panel {
    pub fn new(p: &Preferences) -> Self {
        Self::with_folder(p, folder(p))
    }
    pub(super) fn with_folder(p: &Preferences, folder: PathBuf) -> Self {
        Self {
            layouts: Vec::new(),
            folder,
            track: p.circuit_id.clone(),
            seconds: recording_seconds(&p.circuit_id),
            gearing: None,
            walls: None,
            task: None,
            state: Value::Null,
            message: String::new(),
            error: false,
        }
    }
    pub fn gearing(&self) -> Option<Calibration> {
        self.gearing
    }

    pub fn running(&self) -> bool {
        self.task.is_some()
    }
    fn importing(&self) -> bool {
        self.task.as_ref().is_some_and(|t| t.kind == Kind::Import)
    }

    fn import(&mut self, map: PathBuf, input: PathBuf) -> io::Result<()> {
        storage::require_data_folder(
            map.parent()
                .ok_or_else(|| io::Error::other("Select the circuit folder."))?,
        )?;
        self.task = Some(Task::spawn(Kind::Import, move |stop, _| {
            misano_bridge::independent::import_measurements(&map, &input, stop)
                .map(Outcome::Message)
        })?);
        self.state = Value::Null;
        self.message.clear();
        self.error = false;
        Ok(())
    }

    fn recording(&self) -> bool {
        self.task
            .as_ref()
            .is_some_and(|t| t.kind == Kind::Recording)
    }
    pub fn stop(&self) {
        if let Some(task) = &self.task {
            task.stop.store(true, Ordering::Relaxed);
        }
    }
    pub fn poll(&mut self) {
        let Some(task) = &self.task else { return };
        let done = task.thread.is_finished();
        if let Ok(mut state) = task.state.lock() {
            if !state.is_null() {
                self.state = state.take();
            }
        }
        if done {
            let task = self.task.take().unwrap();
            let stopped = task.stop.load(Ordering::Relaxed);
            let result = task.thread.join().unwrap_or_else(|_| {
                Err(io::Error::other("The circuit worker stopped unexpectedly."))
            });
            if matches!(task.kind, Kind::Import | Kind::Recording) {
                self.refresh();
            }
            if task.kind == Kind::Session && self.state.is_object() {
                self.state["connected"] = 0.into();
            }
            (self.error, self.message) = match result {
                _ if stopped && task.kind == Kind::Walls => {
                    (false, "Pit wall check stopped.".into())
                }
                Ok(Outcome::Walls(report)) => {
                    self.walls = Some(report);
                    (false, String::new())
                }
                _ if stopped && task.kind == Kind::Gearing => {
                    (false, "Gearing load stopped.".into())
                }
                Ok(_) if stopped && task.kind == Kind::Session => {
                    (false, "Session stopped.".into())
                }
                // A local deadline also returns Ok. Only a matching order from
                // the server confirms the race result.
                Ok(Outcome::RaceEnd) if self.state["serverResults"] == true => (
                    false,
                    "The server sent the race results. All bots disconnected.".into(),
                ),
                Ok(Outcome::RaceEnd) => (
                    true,
                    "The local race clock expired. All bots disconnected without a confirmed result. Check the server results.".into(),
                ),
                Ok(Outcome::Message(message)) => (false, message),
                Ok(Outcome::Gearing(calibration)) => {
                    self.gearing = Some(calibration);
                    (false, String::new())
                }
                Err(e)
                    if task.kind == Kind::Import
                        && stopped
                        && e.kind() == io::ErrorKind::Interrupted =>
                {
                    (false, "Import stopped.".into())
                }
                Err(e)
                    if task.kind == Kind::Recording
                        && stopped
                        && e.kind() == io::ErrorKind::Interrupted =>
                {
                    (false, "Recording stopped.".into())
                }
                Err(e) => (true, e.to_string()),
            };
        }
    }
    pub(super) fn select(&mut self, id: String) {
        if id != self.track {
            self.track = id;
            self.walls = None;
            self.seconds = recording_seconds(&self.track);
            self.state = Value::Null;
            self.message.clear();
            self.error = false;
        }
    }
    fn refresh(&mut self) {
        self.walls = None;
        self.layouts = layouts(&self.folder);
        self.state = Value::Null;
        self.message.clear();
        self.error = false;
    }
    fn estimate_timing(&self) -> bool {
        self.layouts
            .iter()
            .any(|r| r.id == self.track && r.estimated)
    }
    fn launch(
        &mut self,
        p: &mut Preferences,
        passwords: &mut Passwords,
        built_in: bool,
    ) -> io::Result<()> {
        let config = PrivateSession {
            track: self.track.clone(),
            folder: self.folder.clone(),
            timing: (!built_in && self.estimate_timing()).then_some([100., 8392., 16784.]),
            host: p
                .host
                .trim()
                .parse()
                .map_err(|_| io::Error::other("Enter a server IPv4 address."))?,
            tcp: p
                .tcp
                .trim()
                .parse()
                .map_err(|_| io::Error::other("Check the TCP port."))?,
            udp: p
                .udp
                .trim()
                .parse()
                .map_err(|_| io::Error::other("Check the UDP port."))?,
            count: p.count,
            password: std::mem::take(&mut passwords.circuit),
        };
        self.walls = None;
        p.circuit_id = self.track.clone();
        if !built_in && self.folder == data_dir()?.join("circuits") {
            p.circuit_folder.clear();
        } else if !built_in {
            p.circuit_folder = self
                .folder
                .to_str()
                .ok_or_else(|| io::Error::other("Check the folder name."))?
                .to_owned();
        }
        save_config(p)?;
        let (send, changes) = mpsc::sync_channel(1);
        let gearing = self.gearing;
        let mut task = Task::spawn(Kind::Session, move |cancel, report| {
            let mut run = stops::Run::new();
            let data = built_in
                .then(|| assetto_corsa_competizione_server_bots::catalog::layout(&config.track))
                .transpose()?;
            config.run_recorded(
                data.as_deref(),
                cancel,
                &changes,
                gearing,
                report,
                &mut run.record,
            )?;
            Ok(Outcome::RaceEnd)
        })?;
        task.controls = Some(DriverControls { send, revision: 0 });
        self.task = Some(task);
        Ok(())
    }
    pub fn show(
        &mut self,
        ctx: &egui::Context,
        p: &mut Preferences,
        passwords: &mut Passwords,
        blocked: bool,
    ) {
        if self.layouts.is_empty() {
            let create = data_dir()
                .and_then(|d| storage::child(&d, "circuits"))
                .and_then(|default| {
                    if self.folder == default {
                        std::fs::create_dir_all(default)?;
                    }
                    Ok(())
                });
            self.refresh();
            if let Err(e) = create {
                self.message = format!("Cannot create the local circuits folder. {e}");
                self.error = true;
            }
        }
        egui::CentralPanel::default()
            .frame(egui::Frame::new().fill(PAPER).inner_margin(22))
            .show(ctx, |ui| {
                egui::ScrollArea::vertical()
                    .auto_shrink([false, false])
                    .show(ui, |ui| self.body(ui, p, passwords, blocked));
            });
    }
    fn body(
        &mut self,
        ui: &mut egui::Ui,
        p: &mut Preferences,
        passwords: &mut Passwords,
        blocked: bool,
    ) {
        ui.horizontal(|ui| {
            ui.label(RichText::new("Circuit sessions").size(29.).strong());
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                let status = if self.importing() {
                    "Importing"
                } else if self.recording() {
                    "Recording"
                } else if self.checking_walls() {
                    "Checking pit walls"
                } else if self.loading_gearing() {
                    "Loading gearing"
                } else if self.running() {
                    self.state["phase"].as_str().unwrap_or("Starting")
                } else {
                    "Offline"
                };
                ui.label(
                    RichText::new(status)
                        .color(if self.running() { GREEN } else { MUTED })
                        .strong(),
                );
            });
        });
        caption(
            ui,
            "Independent Rust driver   /   Private server   /   Experimental",
        );
        ui.add_space(6.);
        if blocked {
            ui.colored_label(
                ALERT,
                "Wait for the active task to stop before you start a new session.",
            );
            return;
        }
        let busy = self.running();
        let mut selected = self.track.clone();
        let have = self.layouts.iter().filter(|r| r.missing.is_none()).count();
        frame(INK, 14).show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.horizontal(|ui| {
                ui.add_enabled_ui(!busy, |ui| {
                    egui::ComboBox::from_id_salt("private-circuit")
                        .width(255.)
                        .height(300.)
                        .selected_text(
                            RichText::new(label(&selected))
                                .size(18.)
                                .strong()
                                .color(INK),
                        )
                        .show_ui(ui, |ui| {
                            for r in &self.layouts {
                                let text = if r.missing.is_some() {
                                    format!("{}   ·   Files missing", r.name)
                                } else {
                                    r.name.clone()
                                };
                                ui.selectable_value(&mut selected, r.id.to_owned(), text);
                            }
                        });
                });
                ui.label(
                    RichText::new(format!("{have} / {} layouts found", self.layouts.len()))
                        .color(MINT)
                        .size(14.),
                );
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    ui.add_enabled_ui(!busy, |ui| {
                        if smallbtn(ui, "Folder…") {
                            if let Some(folder) = rfd::FileDialog::new().pick_folder() {
                                self.folder = folder;
                                self.refresh();
                            }
                        }
                        if smallbtn(ui, "Refresh") {
                            self.refresh();
                        }
                    });
                });
            });
            ui.add(
                egui::Label::new(
                    RichText::new(self.folder.display().to_string())
                        .size(12.)
                        .color(Color32::LIGHT_GRAY),
                )
                .truncate(),
            )
            .on_hover_text(self.folder.display().to_string());
        });
        self.select(selected);
        let Some(layout) = self.layouts.iter().find(|r| r.id == self.track) else {
            ui.colored_label(ALERT, "Select a circuit.");
            return;
        };
        let ready = layout.missing.is_none();
        if let Some(text) = &layout.missing {
            ui.colored_label(ALERT, text);
        }
        if layout.estimated {
            ui.colored_label(ALERT,"The 24h layout uses estimated timing distances. Check the sector positions in the game.");
        }
        if self.importing() {
            ui.horizontal_wrapped(|ui| {
                if self
                    .task
                    .as_ref()
                    .is_some_and(|t| t.stop.load(Ordering::Relaxed))
                {
                    caption(ui, "Stopping…");
                } else {
                    if primary(ui, "Stop import") {
                        self.stop();
                    }
                    caption(
                        ui,
                        "Checking local measurements. Existing files stay unchanged.",
                    );
                }
            });
            return;
        }
        if let Some(map) = layout.record_map.clone() {
            let create_line = layout.create_line;
            if !busy {
                ui.horizontal_wrapped(|ui| {
                    if smallbtn(ui, "Import practice…") {
                        if let Some(input) = rfd::FileDialog::new()
                            .add_filter("Practice measurements", &["jsonl"])
                            .pick_file()
                        {
                            if let Err(e) = self.import(map.clone(), input) {
                                self.message = e.to_string();
                                self.error = true;
                            }
                        }
                    }
                    caption(ui, "Use a local JSONL file. No game or server required.");
                });
            }
            if !self.running() || self.recording() {
                self.recorder(ui, map, create_line);
            }
        }
        if self.recording() || self.importing() {
            return;
        }
        if self.wall_controls(ui, ready) {
            return;
        }
        if !self.message.is_empty() {
            ui.colored_label(if self.error { ALERT } else { GREEN }, &self.message);
        }
        self.connection(ui, p, passwords, busy, ready);
        if self.loading_gearing() {
            return;
        }
        title(
            ui,
            if busy {
                "Drivers"
            } else if self.state.is_null() {
                "Driver roster"
            } else {
                "Last session"
            },
        );

        self.roster(ui);
    }
    #[cfg(not(windows))]
    fn recorder(&mut self, ui: &mut egui::Ui, _: PathBuf, _: bool) {
        caption(ui, "Use Windows to record circuit files.");
    }
    #[cfg(windows)]
    fn recorder(&mut self, ui: &mut egui::Ui, map: PathBuf, create_line: bool) {
        frame(Color32::WHITE, 14)
            .stroke(Stroke::new(1_f32, LINE))
            .show(ui, |ui| {
                ui.set_min_width(ui.available_width());
                ui.strong("Record missing circuit files locally");
                if !self.running() {
                    if create_line {
                        caption(ui, "Start a timed single-player practice on this circuit with 24 opponents.");
                        caption(ui, "Allow at least one full lap after the out lap. Allow more time for Nürburgring 24h.");
                    } else {
                        caption(ui, "Start a timed single-player practice in Assetto Corsa Competizione on this circuit with 3 to 24 opponents.");
                    }
                    caption(ui, "Select Record here. Stay in the garage for 2 seconds. Then select Drive and stay in your pit box.");
                } else if self.state.is_null() {
                    caption(ui, "Waiting for practice data from the game. Keep your car in the garage.");
                } else if self.state["elapsed"] == 0 {
                    caption(ui, "Wait 2 seconds in the garage. Then select Drive and stay in your pit box.");
                } else {
                    caption(ui, "Stay in your pit box until the recording stops.");
                }
                ui.horizontal_wrapped(|ui| {
                    if let Some(task) = &self.task {
                        if task.stop.load(Ordering::Relaxed) {
                            caption(ui, "Stopping…");
                        } else if primary(ui, "Stop recording") {
                            self.stop();
                        }
                        if !self.state.is_null() {
                            let elapsed = &self.state["elapsed"];
                            let cars = &self.state["carCount"];
                            caption(ui, &format!("{elapsed} / {} s   /   {cars} cars", self.seconds));
                        }
                    } else {
                        caption(ui, "Duration");
                        ui.add(egui::DragValue::new(&mut self.seconds).range(60..=1200).suffix(" s"));
                        if primary(ui, "Record") {
                            self.state = Value::Null;
                            self.message.clear();
                            self.error = false;
                            if let Err(e) = self.record(map, create_line) {
                                self.message = e.to_string();
                                self.error = true;
                            }
                        }
                        caption(ui, "No server connection. Existing files stay unchanged.");
                    }
                });
            });
    }
    #[cfg(windows)]
    fn record(&mut self, map: PathBuf, create_line: bool) -> io::Result<()> {
        storage::require_data_folder(
            map.parent()
                .ok_or_else(|| io::Error::other("Select the circuit folder."))?,
        )?;
        if !map.parent().is_some_and(Path::is_dir) {
            return Err(io::Error::other("Select an existing circuit folder."));
        }
        if map.try_exists()? == create_line {
            return Err(io::Error::other(
                "The circuit files changed. Select Refresh.",
            ));
        }
        let seconds = self.seconds;
        self.task = Some(Task::spawn(Kind::Recording, move |cancel, report| {
            misano_bridge::independent::record_missing(&map, seconds, cancel, |elapsed, cars| {
                report(serde_json::json!({"elapsed":elapsed, "carCount":cars}));
            })
            .map(Outcome::Message)
        })?);
        Ok(())
    }
    fn connection(
        &mut self,
        ui: &mut egui::Ui,
        p: &mut Preferences,
        passwords: &mut Passwords,
        busy: bool,
        ready: bool,
    ) {
        frame(Color32::WHITE, 14)
            .stroke(Stroke::new(1_f32, LINE))
            .show(ui, |ui| {
                ui.set_min_width(ui.available_width());
                ui.visuals_mut().extreme_bg_color = PAPER;
                let warning =
                    "Keep public lobby registration off. The server can report valid lap times.";
                ui.label(RichText::new(warning).color(ALERT).strong());
                caption(
                    ui,
                    "Join during practice or qualifying. Use short formation type 3.",
                );
                caption(ui, "The server can assign different race numbers.");
                ui.add_enabled_ui(!busy, |ui| {
                    ui.horizontal_wrapped(|ui| {
                        ui.vertical(|ui| {
                            passwords.endpoint_edit(edit(ui, "Server IPv4", &mut p.host, 126.));
                        });
                        ui.vertical(|ui| {
                            passwords.endpoint_edit(edit(ui, "TCP", &mut p.tcp, 53.));
                        });
                        ui.vertical(|ui| {
                            passwords.endpoint_edit(edit(ui, "UDP", &mut p.udp, 53.));
                        });
                        ui.vertical(|ui| {
                            caption(ui, "Bots");
                            ui.add_sized(
                                [52., 30.],
                                egui::DragValue::new(&mut p.count).range(1..=24),
                            );
                        });
                        ui.vertical(|ui| {
                            caption(ui, "Driver password");
                            ui.add(
                                egui::TextEdit::singleline(&mut passwords.circuit)
                                    .password(true)
                                    .desired_width(138.)
                                    .margin(egui::Margin::symmetric(8, 6)),
                            );
                        });
                    });
                });
                self.gearing_controls(ui);
                if !self.loading_gearing() {
                    self.buttons(ui, p, passwords, ready, false);
                }
            });
    }
    fn can_change(&self) -> bool {
        self.task.as_ref().is_some_and(|task| {
            !task.stop.load(Ordering::Relaxed)
                && task
                    .controls
                    .as_ref()
                    .is_some_and(|ctrl| ctrl.available(&self.state))
        })
    }

    fn change(&mut self, number: Option<u16>) {
        if !self.can_change() {
            return;
        }
        let Some(ctrl) = self.task.as_mut().and_then(|task| task.controls.as_mut()) else {
            return;
        };
        let epoch = self.state["epoch"].as_u64().unwrap();
        let request = match number {
            Some(number) => RosterChange::Remove { epoch, number },
            None => RosterChange::Add { epoch },
        };
        if ctrl.send.try_send(request).is_ok() {
            ctrl.revision += 1;
        }
    }

    pub(super) fn buttons(
        &mut self,
        ui: &mut egui::Ui,
        p: &mut Preferences,
        passwords: &mut Passwords,
        ready: bool,
        built_in: bool,
    ) {
        let busy = self.running();
        ui.horizontal_wrapped(|ui| {
            if busy {
                if primary(ui, "Stop bots") {
                    self.stop();
                }
                if self
                    .task
                    .as_ref()
                    .is_some_and(|t| t.stop.load(Ordering::Relaxed))
                {
                    caption(ui, "Stopping…");
                } else {
                    let connected = self.state["connected"].as_u64().unwrap_or(0);
                    if self.can_change() && connected < 24 && ui.button("Add bot").clicked() {
                        self.change(None);
                    }
                    let observed = self.state["observed"].as_u64().unwrap_or(0);
                    let session = self.state["session"].as_str().unwrap_or("Waiting");
                    caption(
                        ui,
                        &format!(
                            "{connected} connected   /   {observed} other cars   /   {session}"
                        ),
                    );
                }
            } else if ui
                .add_enabled_ui(ready, |ui| primary(ui, "Start bots"))
                .inner
            {
                self.state = Value::Null;
                self.message.clear();
                self.error = false;
                if let Err(e) = self.launch(p, passwords, built_in) {
                    self.message = e.to_string();
                    self.error = true;
                }
            }
        });
        if let Some(message) = self.state["lastDisconnect"].as_str() {
            ui.colored_label(ALERT, message);
        }
        if let Some(ctrl) = self.task.as_ref().and_then(|t| t.controls.as_ref()) {
            if self.state["rosterRevision"]
                .as_u64()
                .is_some_and(|id| id < ctrl.revision)
            {
                caption(ui, "Updating the driver list…");
            } else if let Some(msg) = self.state["rosterMessage"]
                .as_str()
                .filter(|s| !s.is_empty())
            {
                ui.colored_label(
                    if self.state["rosterError"] == true {
                        ALERT
                    } else {
                        GREEN
                    },
                    msg,
                );
            }
        }
    }
    pub(super) fn roster(&mut self, ui: &mut egui::Ui) {
        let mut remove = None;
        if let Some(cars) = self.state["cars"].as_array() {
            let editable = self.can_change() && cars.len() > 1;
            let final_order = self.state["serverResults"] == true;
            let last_local = !final_order && !self.running();
            if final_order {
                ui.strong("Server results");
            } else if last_local {
                ui.strong("Last local data");
            }
            frame(Color32::WHITE, 12)
                .stroke(Stroke::new(1_f32, LINE))
                .show(ui, |ui| {
                    let (width, gaps) = if editable { (430., 6.) } else { (345., 5.) };
                    let gap = ((ui.available_width() - width) / gaps).clamp(8., 76.);
                    egui::Grid::new("field-cars")
                        .striped(true)
                        .spacing([gap, 7.])
                        .show(ui, |ui| {
                            for c in [
                                "Car",
                                if self.state["session"] == "race" {
                                    "Grid"
                                } else {
                                    "Pit box"
                                },
                                if final_order { "Position" } else { "Stage" },
                                if final_order {
                                    "Change"
                                } else if last_local {
                                    "Last km/h"
                                } else {
                                    "km/h"
                                },
                                "Laps",
                                "Best lap",
                            ] {
                                ui.strong(c);
                            }
                            if editable {
                                ui.strong("Action");
                            }
                            ui.end_row();
                            for car in cars {
                                ui.label(format!("#{}", car["number"]));
                                ui.label(car["slot"].to_string());
                                if final_order {
                                    ui.strong(car["position"].to_string());
                                    ui.monospace(place_change(car));
                                } else {
                                    ui.label(
                                        car["stage"]
                                            .as_str()
                                            .or(self.state["phase"].as_str())
                                            .unwrap_or("–"),
                                    );
                                    ui.monospace(format!(
                                        "{:.1}",
                                        car["speedKmh"].as_f64().unwrap_or(0.)
                                    ));
                                }
                                ui.label(car["completed"].to_string());
                                ui.monospace(
                                    car["bestMs"]
                                        .as_i64()
                                        .map(lap_time)
                                        .unwrap_or_else(|| "–".into()),
                                );
                                if editable
                                    && ui
                                        .push_id(car["number"].as_u64(), |ui| {
                                            ui.small_button("Remove").clicked()
                                        })
                                        .inner
                                {
                                    remove =
                                        car["number"].as_u64().and_then(|n| u16::try_from(n).ok());
                                }
                                ui.end_row();
                            }
                        });
                });
            if remove.is_some() {
                self.change(remove);
            }
        } else {
            caption(
                ui,
                "The grid, speed and times appear here when the server sends the session clock.",
            );
        }
    }
}

fn place_change(car: &Value) -> String {
    match (car["slot"].as_i64(), car["position"].as_i64()) {
        (Some(grid), Some(place)) if grid != place => format!("{:+}", grid - place),
        (Some(_), Some(_)) => "0".into(),
        _ => "–".into(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn send_one_change_per_reply_and_only_when_the_pit_session_is_open() {
        let prefs: Preferences = serde_json::from_str("{}").unwrap();
        let mut panel = Panel::new(&prefs);
        let (send, rx) = mpsc::sync_channel(1);
        let mut task =
            Task::spawn(Kind::Session, |_, _| Ok(Outcome::Message(String::new()))).unwrap();
        task.controls = Some(DriverControls { send, revision: 0 });
        panel.task = Some(task);
        panel.state =
            serde_json::json!({"session":"practice","phase":"open","epoch":4,"rosterRevision":0});
        panel.change(None);
        assert!(matches!(rx.try_recv(), Ok(RosterChange::Add { epoch: 4 })));
        panel.change(Some(916));
        assert!(rx.try_recv().is_err());
        panel.state["rosterRevision"] = 1.into();
        panel.state["session"] = "qualifying".into();
        panel.state["epoch"] = 5.into();
        panel.change(Some(916));
        assert!(matches!(
            rx.try_recv(),
            Ok(RosterChange::Remove {
                epoch: 5,
                number: 916
            })
        ));
        panel.state["rosterRevision"] = 2.into();
        for (session, phase) in [
            ("race", "open"),
            ("race", "green"),
            ("practice", "hold"),
            ("qualifying", "flag"),
            ("qualifying", "ended"),
        ] {
            panel.state["session"] = session.into();
            panel.state["phase"] = phase.into();
            assert!(!panel.can_change());
        }
        panel.state["phase"] = "open".into();
        panel.stop();
        assert!(!panel.can_change());
    }

    #[test]
    fn show_all_layouts_in_order_even_if_the_folder_is_empty() {
        let list = layouts(Path::new(""));
        assert_eq!(list.len(), 25);
        assert!(list.windows(2).all(|items| items[0].name < items[1].name));
        assert!(list.iter().all(|item| item.missing.is_some()));
        assert!(list.iter().all(|item| item.record_map.is_none()));
        let text = list
            .iter()
            .find(|r| r.id == "cota")
            .unwrap()
            .missing
            .as_deref()
            .unwrap();
        assert!(text.contains("Folder") && text.contains("austin-raceline.csv"));
    }

    #[test]
    fn old_preferences_do_not_select_a_live_profile_as_a_layout() {
        let prefs: Preferences =
            serde_json::from_str(r#"{"runtime":"old-profile","host":"127.0.0.1"}"#).unwrap();
        let panel = Panel::new(&prefs);
        assert_eq!(panel.track, "misano");
        assert_eq!(panel.seconds, 300);
        assert_ne!(panel.folder, Path::new("old-profile"));
        assert!(!panel.running());
    }

    pub(super) fn temporary_folder(name: &str) -> PathBuf {
        let folder = data_dir().unwrap().join(format!(
            "layout-{name}-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir_all(&folder).unwrap();
        folder
    }

    #[test]
    fn record_a_line_only_if_the_selected_circuit_has_no_files() {
        let folder = temporary_folder("new-line");
        let layout = || {
            layouts(&folder)
                .into_iter()
                .find(|r| r.id == "cota")
                .unwrap()
        };
        let map = folder.join("austin-raceline.csv");
        let empty = layout();
        assert!(empty.create_line && empty.missing.is_some());
        assert_eq!(empty.record_map.as_ref(), Some(&map));
        fs::write(folder.join("misano-raceline.csv"), "").unwrap();
        assert_eq!(layout().record_map, Some(map));
        for suffix in [
            "-drive.csv",
            "-markers.json",
            "-positions.csv",
            "-segments.json",
            ".private.lane.json",
        ] {
            let file = folder.join(format!("austin{suffix}"));
            fs::write(&file, "").unwrap();
            let partial = layout();
            assert!(!partial.create_line && partial.record_map.is_none());
            assert!(partial.missing.unwrap().contains("austin-raceline.csv"));
            fs::remove_file(file).unwrap();
        }
        fs::create_dir(folder.join("austin-positions.csv")).unwrap();
        assert!(layout().record_map.is_none());
        fs::remove_dir_all(&folder).unwrap();
        let absent = layout();
        assert!(!absent.create_line && absent.record_map.is_none() && absent.missing.is_some());
    }

    #[test]
    fn offer_recording_only_for_missing_files_with_one_clear_pit_source() {
        let folder = temporary_folder("cota");
        let layout = || {
            layouts(&folder)
                .into_iter()
                .find(|r| r.id == "cota")
                .unwrap()
        };
        let map = folder.join("austin-raceline.csv");
        fs::write(&map, "").unwrap();
        assert_eq!(layout().record_map, Some(map));
        fs::write(folder.join("austin-drive.csv"), "").unwrap();
        assert!(layout().record_map.is_none());
        fs::write(folder.join("austin-markers.json"), "").unwrap();
        assert!(layout().record_map.is_some());
        fs::write(folder.join("austin-positions.csv"), "").unwrap();
        assert!(layout().record_map.is_some());
        fs::write(
            folder.join("austin-segments.json"),
            r#"{"sectors":{"s1End":0.3,"s2End":0.6}}"#,
        )
        .unwrap();
        assert!(layout().record_map.is_none() && layout().missing.is_none());
        fs::write(folder.join("austin.private.lane.json"), "").unwrap();
        assert!(layout().record_map.is_none() && layout().missing.is_some());
        fs::remove_dir_all(folder).unwrap();
    }

    #[test]
    fn estimate_only_if_the_24h_layout_has_no_sector_data() {
        let folder = temporary_folder("24h");
        assert_eq!(recording_seconds("nurburgring_24h"), 900);
        for tail in ["-raceline.csv", "-positions.csv", ".private.lane.json"] {
            std::fs::write(folder.join(format!("nordschleife{tail}")), "").unwrap();
        }
        let layout = || {
            layouts(&folder)
                .into_iter()
                .find(|r| r.id == "nurburgring_24h")
                .unwrap()
        };
        let path = folder.join("nordschleife-segments.json");
        assert!(layout().estimated && layout().record_map.is_some());
        std::fs::write(&path, "{}").unwrap();
        assert!(layout().estimated && layout().record_map.is_none());
        std::fs::write(&path, r#"{"sectors":{"s1End":0.3,"s2End":0.6}}"#).unwrap();
        assert!(!layout().estimated);
        std::fs::write(&path, "broken").unwrap();
        assert!(!layout().estimated);
        std::fs::remove_dir_all(folder).unwrap();
    }

    fn finish(panel: &mut Panel) {
        let start = std::time::Instant::now();
        while panel.running() {
            assert!(start.elapsed() < Duration::from_secs(5));
            thread::sleep(Duration::from_millis(1));
            panel.poll();
        }
    }

    #[test]
    fn distinguish_a_local_deadline_from_a_confirmed_result() {
        let prefs: Preferences = serde_json::from_str("{}").unwrap();
        for confirmed in [false, true] {
            let mut panel = Panel::new(&prefs);
            panel.task = Some(
                Task::spawn(Kind::Session, move |_, report| {
                    report(serde_json::json!({"session":"race","phase":"ended",
                    "connected":15,"cars":[{"completed":14}]}));
                    if confirmed {
                        report(serde_json::json!({"session":"race","phase":"ended",
                        "serverResults":true,"connected":0,"cars":[{"position":3}]}));
                    }
                    Ok(Outcome::RaceEnd)
                })
                .unwrap(),
            );
            finish(&mut panel);
            assert_eq!(panel.state["connected"], 0);
            assert_eq!(panel.error, !confirmed);
            if confirmed {
                assert!(panel.message.contains("server sent"));
                assert_eq!(panel.state["cars"][0]["position"], 3);
            } else {
                assert!(panel.message.contains("without a confirmed result"));
                assert_eq!(panel.state["cars"][0]["completed"], 14);
            }
        }
    }

    #[test]
    fn keep_stop_and_connection_errors_separate_from_the_race_deadline() {
        let prefs: Preferences = serde_json::from_str("{}").unwrap();
        for stopped in [false, true] {
            let mut panel = Panel::new(&prefs);
            panel.task = Some(
                Task::spawn(Kind::Session, move |_, report| {
                    report(serde_json::json!({"session":"race","connected":15}));
                    if stopped {
                        Ok(Outcome::RaceEnd)
                    } else {
                        Err(io::Error::other("Lost the server UDP heartbeat."))
                    }
                })
                .unwrap(),
            );
            if stopped {
                panel.stop();
            }
            finish(&mut panel);
            assert_eq!(panel.state["connected"], 0);
            assert_eq!(panel.error, !stopped);
            assert_eq!(
                panel.message,
                if stopped {
                    "Session stopped."
                } else {
                    "Lost the server UDP heartbeat."
                }
            );
        }
    }

    #[test]
    fn show_places_gained_from_the_race_grid() {
        for (position, change) in [(1, "+3"), (4, "0"), (9, "-5")] {
            assert_eq!(
                place_change(&serde_json::json!({"slot":4,"position":position})),
                change
            );
        }
        assert_eq!(place_change(&serde_json::json!({"slot":4})), "–");
    }

    #[test]
    fn a_failed_load_keeps_the_active_gearing_and_last_session() {
        let mut panel = Panel::with_folder(&Preferences::default(), temporary_folder("gearing"));
        assert!(panel.gearing.is_none());
        let last = serde_json::json!({"phase":"ended"});
        panel.state = last.clone();
        let speed_mps: Vec<_> = (0..720).map(|i| 18. + i as f64 * 0.04).collect();
        let rpm = speed_mps
            .iter()
            .enumerate()
            .map(|(i, speed)| speed * [270., 220., 190., 160., 140., 110.][i / 120])
            .collect();
        let calibration = Calibration::from_recording(&server_bots_sim::recording::Recording {
            speed_mps,
            rpm,
            gear: (0..240).map(|i| 1 + (i / 40) as i8).collect(),
            throttle: vec![0.6; 720],
            brake: vec![0.; 720],
            clutch: vec![0.; 720],
            steer_deg: vec![0.; 720],
            lateral_raw: vec![0.; 240],
            longitudinal_raw: vec![0.; 240],
            yaw_rate_rps: vec![0.; 240],
        })
        .unwrap();
        panel.task = Some(
            Task::spawn(Kind::Gearing, move |_, _| Ok(Outcome::Gearing(calibration))).unwrap(),
        );
        finish(&mut panel);
        assert_eq!(panel.gearing, Some(calibration));

        let input = panel.folder.join("private.LD");
        fs::write(&input, b"invalid recording").unwrap();
        panel.load_gearing(input).unwrap();
        assert!(panel.running() && panel.loading_gearing());
        finish(&mut panel);
        assert!(panel.error && panel.message.contains("truncated LD header"));
        assert!(!panel.message.contains("private"));
        assert_eq!(panel.gearing, Some(calibration));
        assert_eq!(panel.state, last);
        assert_eq!(fs::read_dir(&panel.folder).unwrap().count(), 1);
        fs::remove_dir_all(&panel.folder).unwrap();
    }

    #[test]
    fn a_wrong_circuit_in_the_import_leaves_the_folder_unchanged() {
        let mut panel = Panel::new(&Preferences::default());
        panel.folder = temporary_folder("import");
        panel.track = "misano".into();
        let input = panel.folder.join("test.private.jsonl");
        fs::write(&input, r#"{"track":"spa","player":1}"#).unwrap();
        panel
            .import(panel.folder.join("misano-raceline.csv"), input)
            .unwrap();
        assert!(panel.running() && panel.importing() && !panel.recording());
        finish(&mut panel);
        assert!(panel.error && panel.message.contains("circuit ID"));
        assert_eq!(fs::read_dir(&panel.folder).unwrap().count(), 1);
        assert!(panel
            .layouts
            .iter()
            .any(|c| c.id == "misano" && c.record_map.is_some()));
        fs::remove_dir_all(&panel.folder).unwrap();
    }

    #[test]
    fn recording_reports_progress_and_accepts_stop() {
        let mut panel = Panel::new(&Preferences::default());
        panel.folder.clear();
        let (send, receive) = std::sync::mpsc::channel();
        panel.task = Some(
            Task::spawn(Kind::Recording, move |stop, report| {
                report(serde_json::json!({"elapsed":7,"carCount":4}));
                send.send(()).unwrap();
                while !stop.load(Ordering::Relaxed) {
                    thread::sleep(Duration::from_millis(1));
                }
                Err(io::ErrorKind::Interrupted.into())
            })
            .unwrap(),
        );
        receive.recv_timeout(Duration::from_secs(5)).unwrap();
        panel.poll();
        assert!(panel.running() && panel.recording());
        assert_eq!(panel.state["elapsed"], 7);
        assert_eq!(panel.state["carCount"], 4);
        panel.stop();
        finish(&mut panel);
        assert!(!panel.error && panel.state.is_null());
        assert_eq!(panel.message, "Recording stopped.");
    }

    #[test]
    fn recording_refreshes_layouts_and_keeps_the_result() {
        let mut panel = Panel::new(&Preferences::default());
        panel.folder = temporary_folder("refresh");
        let map = panel.folder.join("misano-raceline.csv");
        // A partial layout still requires the matching racing line.
        fs::write(panel.folder.join("misano-positions.csv"), "").unwrap();
        panel.refresh();
        for failed in [false, true] {
            let path = map.clone();
            panel.task = Some(
                Task::spawn(Kind::Recording, move |_, _| {
                    if failed {
                        fs::remove_file(path)?;
                        Err(io::Error::other("Missing map."))
                    } else {
                        fs::write(path, "")?;
                        Ok(Outcome::Message("Saved.".into()))
                    }
                })
                .unwrap(),
            );
            finish(&mut panel);
            assert_eq!(panel.error, failed);
            assert_eq!(
                panel.message,
                if failed { "Missing map." } else { "Saved." }
            );
            let selected = panel.layouts.iter().find(|r| r.id == panel.track).unwrap();
            assert_eq!(selected.record_map.is_none(), failed);
        }
        fs::remove_dir_all(&panel.folder).unwrap();
    }
}
