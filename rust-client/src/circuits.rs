//! Separate controls for the independent driver. Do not mix its layout
//! files or passwords with a game profile.
use super::*;
use misano_bridge::independent::{circuit_files, PrivateSession};
use serde_json::Value;
use std::sync::{
    atomic::{AtomicBool, Ordering},
    Arc, Mutex,
};
use std::thread;

fn label(id: &str) -> String {
    match id {
        "nurburgring" => "Nürburgring GP".into(),
        "nurburgring_24h" => "Nürburgring 24h".into(),
        "cota" => "Circuit of the Americas".into(),
        "spa" => "Spa-Francorchamps".into(),
        _ => id
            .split('_')
            .map(|s| {
                let mut c = s.chars();
                c.next().map_or_else(String::new, |first| {
                    format!("{}{}", first.to_uppercase(), c.as_str())
                })
            })
            .collect::<Vec<_>>()
            .join(" "),
    }
}

struct Circuit {
    id: &'static str,
    name: String,
    missing: Option<String>,
    estimated: bool,
}

fn layouts(folder: &Path) -> Vec<Circuit> {
    let mut list: Vec<_> = circuit_files()
        .iter()
        .map(|&(id, stem)| {
            let has = |tail: &str| {
                !folder.as_os_str().is_empty() && folder.join(format!("{stem}{tail}")).is_file()
            };
            let lane = has(".private.lane.json");
            let drive = has("-drive.csv");
            let markers = has("-markers.json");
            let missing = if !has("-raceline.csv") {
                Some(format!("Missing {stem}-raceline.csv."))
            } else if !has("-positions.csv") {
                Some(format!("Missing {stem}-positions.csv."))
            } else if lane && (drive || markers) {
                Some("Keep only one source for the pit lane in this folder.".into())
            } else if !(lane || drive && markers) {
                Some(format!(
                    "Add a pit lane or a recorded drive and markers for {stem}."
                ))
            } else if !has("-segments.json") && id != "nurburgring_24h" {
                Some(format!("Missing {stem}-segments.json."))
            } else {
                None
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
    let standard = root.join("circuits");
    let previous = root.join("offline-layouts/server-tracks-93");
    if !standard.is_dir() && previous.is_dir() {
        previous
    } else {
        standard
    }
}

struct Task {
    stop: Arc<AtomicBool>,
    state: Arc<Mutex<Value>>,
    thread: thread::JoinHandle<io::Result<()>>,
}
impl Task {
    fn spawn(config: PrivateSession) -> io::Result<Self> {
        let stop = Arc::new(AtomicBool::new(false));
        let state = Arc::new(Mutex::new(Value::Null));
        let cancel = stop.clone();
        let output = state.clone();
        let thread = thread::Builder::new()
            .name("circuit-session".into())
            .spawn(move || {
                config.run(&cancel, |row| {
                    if let Ok(mut state) = output.lock() {
                        *state = row;
                    }
                })
            })?;
        Ok(Self {
            stop,
            state,
            thread,
        })
    }
}
pub(super) struct Panel {
    folder: PathBuf,
    layouts: Vec<Circuit>,
    track: String,
    task: Option<Task>,
    state: Value,
    message: String,
    error: bool,
}
impl Drop for Panel {
    fn drop(&mut self) {
        self.stop();
    }
}
impl Panel {
    pub fn new(p: &Preferences) -> Self {
        let folder = folder(p);
        Self {
            layouts: Vec::new(),
            folder,
            track: p.circuit_id.clone(),
            task: None,
            state: Value::Null,
            message: String::new(),
            error: false,
        }
    }
    pub fn running(&self) -> bool {
        self.task.is_some()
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
                Err(io::Error::other("The session worker stopped unexpectedly."))
            });
            self.error = result.is_err();
            self.message = match result {
                Ok(()) if stopped => "Session stopped.".into(),
                Ok(()) => "Race complete. All cars disconnected.".into(),
                Err(e) => e.to_string(),
            };
        }
    }
    fn refresh(&mut self) {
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
    fn launch(&mut self, p: &mut Preferences, passwords: &mut Passwords) -> io::Result<()> {
        let config = PrivateSession {
            track: self.track.clone(),
            folder: self.folder.clone(),
            timing: self.estimate_timing().then_some([100., 8392., 16784.]),
            host: p
                .host
                .trim()
                .parse()
                .map_err(|_| io::Error::other("Enter a private IPv4 address."))?,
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
        p.circuit_id = self.track.clone();
        p.circuit_folder = self
            .folder
            .to_str()
            .ok_or_else(|| io::Error::other("Check the folder name."))?
            .to_owned();
        save_config(p)?;
        self.task = Some(Task::spawn(config)?);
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
            self.refresh();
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
                let status = if self.running() {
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
            ui.colored_label(ALERT,"Wait for the current session to stop. Use Session garage to stop the game profiles.");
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
        if selected != self.track {
            self.track = selected;
            self.state = Value::Null;
            self.message.clear();
        }
        let missing = self
            .layouts
            .iter()
            .find(|r| r.id == self.track)
            .map_or(Some("Select a circuit.".to_string()), |r| r.missing.clone());
        if let Some(text) = &missing {
            ui.colored_label(ALERT, text);
        }
        if self.estimate_timing() {
            ui.colored_label(ALERT,"The 24h layout uses estimated timing distances. Check the sector positions in the game.");
        }
        self.connection(ui, p, passwords, busy, missing.is_none());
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
                caption(ui, "Reserve numbers 101 to 124 for the bots.");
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
                self.buttons(ui, p, passwords, busy, ready);
            });
        if !self.message.is_empty() {
            ui.colored_label(if self.error { ALERT } else { GREEN }, &self.message);
        }
    }
    fn buttons(
        &mut self,
        ui: &mut egui::Ui,
        p: &mut Preferences,
        passwords: &mut Passwords,
        busy: bool,
        ready: bool,
    ) {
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
                if let Err(e) = self.launch(p, passwords) {
                    self.message = e.to_string();
                    self.error = true;
                }
            }
        });
    }
    fn roster(&self, ui: &mut egui::Ui) {
        if let Some(cars) = self.state["cars"].as_array() {
            frame(Color32::WHITE, 12)
                .stroke(Stroke::new(1_f32, LINE))
                .show(ui, |ui| {
                    let gap = ((ui.available_width() - 345.) / 5.).clamp(10., 76.);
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
                                "Stage",
                                "km/h",
                                "Laps",
                                "Best lap",
                            ] {
                                ui.strong(c);
                            }
                            ui.end_row();
                            for car in cars {
                                ui.label(format!("#{}", car["number"]));
                                ui.label(car["slot"].to_string());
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
                                ui.label(car["completed"].to_string());
                                ui.monospace(
                                    car["bestMs"]
                                        .as_i64()
                                        .map(session::lap_time)
                                        .unwrap_or_else(|| "–".into()),
                                );
                                ui.end_row();
                            }
                        });
                });
        } else {
            caption(
                ui,
                "The grid, speed and times appear here when the server sends the session clock.",
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn show_all_layouts_in_order_even_if_the_folder_is_empty() {
        let list = layouts(Path::new(""));
        assert_eq!(list.len(), 25);
        assert!(list.windows(2).all(|items| items[0].name < items[1].name));
        assert!(list.iter().all(|item| item.missing.is_some()));
    }

    #[test]
    fn old_preferences_do_not_select_a_live_profile_as_a_layout() {
        let prefs: Preferences =
            serde_json::from_str(r#"{"runtime":"old-profile","host":"127.0.0.1"}"#).unwrap();
        let panel = Panel::new(&prefs);
        assert_eq!(panel.track, "misano");
        assert_ne!(panel.folder, Path::new("old-profile"));
        assert!(!panel.running());
    }

    #[test]
    fn estimate_only_if_the_24h_layout_has_no_sector_data() {
        let folder = std::env::temp_dir().join(format!(
            "layout-24h-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir(&folder).unwrap();
        for tail in ["-raceline.csv", "-positions.csv", ".private.lane.json"] {
            std::fs::write(folder.join(format!("nordschleife{tail}")), "").unwrap();
        }
        let estimate = || {
            layouts(&folder)
                .iter()
                .any(|r| r.id == "nurburgring_24h" && r.estimated)
        };
        let path = folder.join("nordschleife-segments.json");
        assert!(estimate());
        std::fs::write(&path, "{}").unwrap();
        assert!(estimate());
        std::fs::write(&path, r#"{"sectors":{"s1End":0.3,"s2End":0.6}}"#).unwrap();
        assert!(!estimate());
        std::fs::write(&path, "broken").unwrap();
        assert!(!estimate());
        std::fs::remove_dir_all(folder).unwrap();
    }
}
