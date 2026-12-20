#![windows_subsystem = "windows"]
use assetto_corsa_competizione_server_bots::{icon, native_options, offline, ICON};
mod circuits;
mod profile;
mod session;

use eframe::egui::{self, Align, Color32, FontId, Layout, Pos2, RichText, Stroke, Vec2};
use profile::Track;
use serde::{Deserialize, Serialize};
use session::{Settings, Worker};
use std::{
    env, fs, io,
    path::{Path, PathBuf},
    process::Command,
    time::Duration,
};

const INK: Color32 = Color32::from_rgb(20, 37, 44);
const PAPER: Color32 = Color32::from_rgb(244, 247, 245);
const MUTED: Color32 = Color32::from_rgb(79, 100, 101);
const LINE: Color32 = Color32::from_rgb(209, 221, 217);
const MINT: Color32 = Color32::from_rgb(113, 239, 186);
const GREEN: Color32 = Color32::from_rgb(20, 97, 74);
const ALERT: Color32 = Color32::from_rgb(148, 60, 28);
const TITLE: &str = "Assetto Corsa Competizione Server Bots";
const VERSION: &str = "0.1.0-dev";

fn lap_detail(car: &serde_json::Value) -> Option<String> {
    let issue = &car["lastMeasuredLap"]["issue"];
    let reason = issue["reason"].as_str()?;
    let fraction = issue["trackFraction"]
        .as_f64()
        .filter(|f| (0.0..=1.0).contains(f))?;
    let gap = issue["gapMs"]
        .as_f64()
        .map(|ms| format!(" ({ms:.0} ms)"))
        .unwrap_or_default();
    Some(format!("{reason}{gap} at {:.1}%", fraction * 100.))
}

fn roster(ui: &mut egui::Ui, state: &serde_json::Value, nums: &[serde_json::Value]) {
    egui::Grid::new("roster")
        .striped(true)
        .min_col_width(66.)
        .max_col_width(180.)
        .show(ui, |ui| {
            for h in [
                "Car",
                "Last lap",
                "Validity",
                "Laps",
                "Reason and lap position",
            ] {
                ui.strong(h);
            }
            ui.end_row();
            for n in nums {
                let car = &state["lapTimingDiagnostics"]["cars"][n.to_string()];
                let display = &state["displayNumberByRaceNumber"][n.to_string()];
                ui.label(if display.is_number() && display != n {
                    format!("#{display} (local #{n})")
                } else {
                    format!("#{n}")
                });
                ui.monospace(
                    car["lastMeasuredLap"]["lapMs"]
                        .as_i64()
                        .map(session::lap_time)
                        .unwrap_or_else(|| "—".into()),
                );
                ui.label(car["lastMeasuredVerdict"][0].as_str().unwrap_or("Pending"));
                ui.label(
                    car["completeMeasuredLaps"]
                        .as_u64()
                        .unwrap_or(0)
                        .to_string(),
                );
                ui.label(lap_detail(car).as_deref().unwrap_or("—"));
                ui.end_row();
            }
        });
}

fn data_dir() -> io::Result<PathBuf> {
    env::var_os("LOCALAPPDATA")
        .map(|p| PathBuf::from(p).join("ACCD Bot Client"))
        .ok_or_else(|| io::Error::other("Windows app data is unavailable."))
}
#[derive(Serialize, Deserialize)]
#[serde(default)]
struct Preferences {
    host: String,
    tcp: String,
    udp: String,
    count: u8,
    game: String,
    track: Track,
    // Keep the original settings key for existing Misano installations.
    runtime: String,
    nurburgring_runtime: String,
    trace_bmw: bool,
    circuit_id: String,
    circuit_folder: String,
}
impl Default for Preferences {
    fn default() -> Self {
        let game=env::var_os("ProgramFiles(x86)").map(PathBuf::from)
            .map(|p|p.join("Steam/steamapps/common/Assetto Corsa Competizione/AC2/Binaries/Win64/AC2-Win64-Shipping.exe"))
            .filter(|p|p.is_file()).unwrap_or_default();
        Self {
            host: "127.0.0.1".into(),
            tcp: "9232".into(),
            udp: "9231".into(),
            count: 1,
            game: game.to_string_lossy().into(),
            track: Track::default(),
            runtime: String::new(),
            nurburgring_runtime: String::new(),
            trace_bmw: false,
            circuit_id: "misano".into(),
            circuit_folder: String::new(),
        }
    }
}
impl Preferences {
    fn folder(&self) -> &str {
        match self.track {
            Track::Misano => &self.runtime,
            Track::Nurburgring => &self.nurburgring_runtime,
        }
    }
    fn folder_mut(&mut self) -> &mut String {
        match self.track {
            Track::Misano => &mut self.runtime,
            Track::Nurburgring => &mut self.nurburgring_runtime,
        }
    }
}
fn load_config() -> io::Result<Preferences> {
    load_from(&data_dir()?)
}

fn load_from(folder: &Path) -> io::Result<Preferences> {
    let mut prefs: Preferences = match fs::read(folder.join("settings.json")) {
        Ok(bytes) => serde_json::from_slice(&bytes).map_err(io::Error::other)?,
        Err(e) if e.kind() == io::ErrorKind::NotFound => Preferences::default(),
        Err(e) => return Err(e),
    };
    if prefs.nurburgring_runtime.is_empty() {
        let gp = folder.join("profiles").join(Track::Nurburgring.id());
        if gp.join("provenance.private.json").is_file()
            && gp.join(Track::Nurburgring.cache()).is_file()
        {
            prefs.nurburgring_runtime = gp.to_string_lossy().into_owned();
        }
    }
    Ok(prefs)
}
fn save_config(p: &Preferences) -> io::Result<()> {
    let dir = data_dir()?;
    fs::create_dir_all(&dir)?;
    let temp = dir.join(format!("settings-{}.tmp", std::process::id()));
    fs::write(&temp, serde_json::to_vec_pretty(p)?)?;
    if let Err(e) = fs::rename(&temp, dir.join("settings.json")) {
        let _ = fs::remove_file(temp);
        return Err(e);
    }
    Ok(())
}
fn game_ready(p: &Preferences) -> bool {
    let path = Path::new(&p.game);
    path.is_file()
        && path
            .file_name()
            .is_some_and(|n| n.eq_ignore_ascii_case("AC2-Win64-Shipping.exe"))
}
fn runtime_ready(p: &Preferences) -> bool {
    !p.folder().is_empty()
        && profile::directory(Path::new(p.folder()), p.track)
            .join("drivers.private.json")
            .is_file()
}
fn frame(fill: Color32, pad: i8) -> egui::Frame {
    egui::Frame::new()
        .fill(fill)
        .corner_radius(12)
        .inner_margin(pad)
}
fn title(ui: &mut egui::Ui, s: &str) {
    ui.label(RichText::new(s).size(22.).strong().color(INK));
}
fn profile_selector(ui: &mut egui::Ui, heading: &str, track: &mut Track, idle: bool) {
    ui.horizontal(|ui| {
        title(ui, heading);
        ui.add_space((ui.available_width() - 230.).max(0.));
        caption(ui, "Circuit");
        ui.add_enabled_ui(idle, |ui| {
            egui::ComboBox::from_id_salt("garage-track")
                .width(170.)
                .selected_text(track.label())
                .show_ui(ui, |ui| {
                    for choice in [Track::Misano, Track::Nurburgring] {
                        ui.selectable_value(track, choice, choice.label());
                    }
                });
        });
    });
}
fn caption(ui: &mut egui::Ui, s: &str) {
    ui.label(RichText::new(s).size(13.).color(MUTED));
}
fn primary(ui: &mut egui::Ui, s: &str) -> bool {
    ui.add(
        egui::Button::new(RichText::new(s).size(15.).strong().color(INK))
            .fill(MINT)
            .stroke(Stroke::NONE)
            .corner_radius(6)
            .min_size(Vec2::new(130., 37.)),
    )
    .clicked()
}
fn edit(ui: &mut egui::Ui, label: &str, value: &mut String, width: f32) -> bool {
    caption(ui, label);
    ui.add(
        egui::TextEdit::singleline(value)
            .desired_width(width)
            .margin(egui::Margin::symmetric(9, 6)),
    )
    .changed()
}
fn smallbtn(ui: &mut egui::Ui, s: &str) -> bool {
    ui.add(
        egui::Button::new(s)
            .min_size(Vec2::new(0., 30.))
            .corner_radius(5),
    )
    .clicked()
}

#[derive(PartialEq, Clone, Copy)]
enum Page {
    Session,
    Circuits,
    Offline,
    Setup,
}
#[derive(Default)]
struct Passwords {
    garage: String,
    circuit: String,
}
impl Passwords {
    fn endpoint_edit(&mut self, changed: bool) -> bool {
        if changed {
            self.garage.clear();
            self.circuit.clear();
        }
        changed
    }
}

struct Garage {
    page: Page,
    race: offline::Dashboard,
    circuits: circuits::Panel,
    prefs: Preferences,
    passwords: Passwords,
    worker: Option<Worker>,
    state: serde_json::Value,
    last_run: Option<PathBuf>,
    checking: bool,
    quitting: bool,
    note: String,
    issue: bool,
    logo: egui::TextureHandle,
}
impl Garage {
    fn new(cc: &eframe::CreationContext<'_>) -> Self {
        let ctx = &cc.egui_ctx;
        let mut style = (*ctx.style()).clone();
        style.visuals = egui::Visuals::light();
        style.visuals.override_text_color = Some(INK);
        style.visuals.panel_fill = PAPER;
        style.visuals.extreme_bg_color = Color32::from_rgb(240, 245, 242);
        style
            .text_styles
            .insert(egui::TextStyle::Body, FontId::proportional(14.5));
        style
            .text_styles
            .insert(egui::TextStyle::Button, FontId::proportional(14.5));
        style.visuals.widgets.inactive.weak_bg_fill = Color32::from_rgb(234, 241, 237);
        style.visuals.widgets.inactive.bg_stroke = Stroke::new(1.0_f32, LINE);
        style.visuals.selection.bg_fill = MINT;
        style.spacing.item_spacing = Vec2::new(9., 7.);
        style.spacing.button_padding = Vec2::new(11., 5.);
        ctx.set_style(style);
        let logo = ctx.load_texture(
            "Server Bots",
            egui::ColorImage::from_rgba_unmultiplied([64, 64], ICON),
            egui::TextureOptions::LINEAR,
        );
        let (prefs, note, issue) = match load_config() {
            Ok(p) => (p, String::new(), false),
            Err(e) => (
                Preferences::default(),
                format!("Could not read settings: {e}"),
                true,
            ),
        };
        Self {
            page: if env::args_os().nth(1).is_some_and(|arg| arg == "--circuits") {
                Page::Circuits
            } else {
                Page::Session
            },
            circuits: circuits::Panel::new(&prefs),
            race: offline::Dashboard::default(),
            prefs,
            passwords: Passwords::default(),
            worker: None,
            state: serde_json::Value::Null,
            last_run: None,
            checking: false,
            quitting: false,
            note,
            issue,
            logo,
        }
    }
    fn feedback(&mut self, msg: impl Into<String>, error: bool) {
        self.note = msg.into();
        self.issue = error;
    }
    fn save(&mut self) {
        match save_config(&self.prefs) {
            Ok(()) => self.feedback("Settings saved.", false),
            Err(e) => self.feedback(e.to_string(), true),
        }
    }
    fn launch(&mut self, check: bool) {
        if self.worker.is_some() || self.page == Page::Offline {
            return;
        }
        if !game_ready(&self.prefs) || !runtime_ready(&self.prefs) {
            self.page = Page::Setup;
            self.feedback(
                format!(
                    "Select the installed game and the {} profile, then check the profile.",
                    self.prefs.track.label()
                ),
                true,
            );
            return;
        }
        let p = &self.prefs;
        let settings = (|| -> io::Result<Settings> {
            Ok(Settings {
                host: p
                    .host
                    .trim()
                    .parse()
                    .map_err(|_| io::Error::other("Enter a private IPv4 address."))?,
                tcp: p
                    .tcp
                    .trim()
                    .parse()
                    .map_err(|_| io::Error::other("Enter a TCP port from 1 to 65535."))?,
                udp: p
                    .udp
                    .trim()
                    .parse()
                    .map_err(|_| io::Error::other("Enter a UDP port from 1 to 65535."))?,
                count: p.count,
                track: p.track,
                game: p.game.clone().into(),
                runtime: p.folder().into(),
                password: if check {
                    String::new()
                } else {
                    self.passwords.garage.clone()
                },
                trace_misano_bmw: p.track == Track::Misano && p.trace_bmw,
                check_profile_only: check,
            })
        })();
        match settings.and_then(|s| {
            save_config(&self.prefs)?;
            Worker::launch(s)
        }) {
            Ok(w) => {
                self.last_run = Some(w.folder.clone());
                self.worker = Some(w);
                self.state = serde_json::Value::Null;
                self.checking = check;
                self.feedback(
                    if check {
                        format!("Checking the {} profile…", self.prefs.track.label())
                    } else {
                        "Starting bots…".to_owned()
                    },
                    false,
                )
            }
            Err(e) => self.feedback(e.to_string(), true),
        }
    }
    fn poll(&mut self) {
        let Some(w) = self.worker.as_mut() else {
            return;
        };
        if let Some(s) = w.status() {
            self.state = s
        }
        let result = w.process.try_wait();
        match result {
            Ok(Some(s)) => {
                // Re-read after exit in case the last poll preceded the final status write.
                if let Some(last) = w.status() {
                    self.state = last;
                }
                let check = self.checking;
                self.worker.take();
                self.checking = false;
                if let Some(reason) = session::worker_failure(&self.state) {
                    self.feedback(reason, true)
                } else if s.success() {
                    self.feedback(
                        if check && self.state["phase"] == "profile-ready" {
                            format!("{} profile check passed.", self.prefs.track.label())
                        } else if check {
                            "Profile check stopped.".to_owned()
                        } else {
                            "Session stopped.".to_owned()
                        },
                        false,
                    )
                } else {
                    let msg = self.state["error"]
                        .as_str()
                        .unwrap_or("Open the session folder and check worker.log.");
                    self.feedback(format!("Worker stopped. {msg}"), true)
                }
            }
            Err(e) => self.feedback(e.to_string(), true),
            _ => {}
        }
    }
    fn stop(&mut self) {
        if let Some(w) = &self.worker {
            match w.stop() {
                Ok(()) => self.feedback("Stopping this bot session…", false),
                Err(e) => self.feedback(e.to_string(), true),
            }
        }
    }
    fn open_dir(&mut self, dir: io::Result<PathBuf>) {
        if let Err(e) = dir.and_then(|p| {
            fs::create_dir_all(&p)?;
            Command::new("explorer.exe").arg(p).spawn()?;
            Ok(())
        }) {
            self.feedback(e.to_string(), true)
        }
    }
    fn nav(&mut self, ctx: &egui::Context) {
        egui::SidePanel::left("navigation")
            .exact_width(182.)
            .resizable(false)
            .frame(egui::Frame::new().fill(INK).inner_margin(16))
            .show(ctx, |ui| {
                ui.add_space(15.);
                ui.horizontal(|ui| {
                    ui.image((self.logo.id(), Vec2::splat(36.)));
                    ui.label(
                        RichText::new("Server Bots")
                            .size(20.)
                            .strong()
                            .color(Color32::WHITE),
                    );
                });
                ui.add_space(38.);
                for (page, name) in [
                    (Page::Session, "Session garage"),
                    (Page::Circuits, "Circuit sessions"),
                    (Page::Offline, "Offline race"),
                    (Page::Setup, "Setup & files"),
                ] {
                    let active = self.page == page;
                    if self.circuits.running() && !active {
                        ui.add_enabled(
                            false,
                            egui::Button::new(
                                RichText::new(name).size(15.).color(Color32::LIGHT_GRAY),
                            )
                            .fill(INK)
                            .stroke(Stroke::NONE)
                            .min_size(Vec2::new(ui.available_width(), 39.)),
                        );
                        continue;
                    }
                    if ui
                        .add_sized(
                            [ui.available_width(), 39.],
                            egui::Button::new(RichText::new(name).size(15.).color(if active {
                                MINT
                            } else {
                                Color32::from_rgb(201, 215, 211)
                            }))
                            .fill(if active {
                                Color32::from_rgb(40, 63, 65)
                            } else {
                                INK
                            })
                            .stroke(Stroke::NONE)
                            .corner_radius(6),
                        )
                        .clicked()
                        && page != self.page
                    {
                        self.page = page;
                        if page == Page::Offline && self.worker.is_none() {
                            self.race.start();
                        } else {
                            self.race.stop();
                        }
                    }
                }
                ui.with_layout(Layout::bottom_up(Align::LEFT), |ui| {
                    ui.add_space(5.);
                    ui.label(
                        RichText::new(format!("v{VERSION}"))
                            .size(12.)
                            .color(Color32::from_rgb(158, 180, 176)),
                    );
                    ui.label(
                        RichText::new("Windows · Rust")
                            .size(13.)
                            .color(Color32::WHITE),
                    );
                });
            });
    }
    fn hero(&self, ui: &mut egui::Ui) {
        let (r, _) =
            ui.allocate_exact_size(Vec2::new(ui.available_width(), 109.), egui::Sense::hover());
        let p = ui.painter_at(r);
        p.rect_filled(r, 12, Color32::from_rgb(26, 53, 55));
        let origin = r.left_top();
        let right = r.right();
        let top = r.top();
        // Painted start boxes echo the double-file grid.
        for i in 0..6 {
            let x = right - 20. - i as f32 * 24.;
            p.line_segment(
                [Pos2::new(x + 30., top), Pos2::new(x - 45., r.bottom())],
                Stroke::new(1.0_f32, Color32::from_rgb(47, 79, 77)),
            );
        }
        for row in 0..2 {
            for col in 0..4 {
                let x = right - 160. + col as f32 * 33. + row as f32 * 8.;
                let y = top + 31. + row as f32 * 30. - col as f32 * 3.;
                let c = if row == 0 && col == 3 {
                    MINT
                } else {
                    Color32::from_rgb(104, 144, 133)
                };
                p.line(
                    vec![
                        Pos2::new(x, y),
                        Pos2::new(x + 17., y),
                        Pos2::new(x + 10., y + 12.),
                    ],
                    Stroke::new(2.0_f32, c),
                );
            }
        }
        p.text(
            origin + Vec2::new(22., 17.),
            egui::Align2::LEFT_TOP,
            "CURRENT CIRCUIT",
            FontId::proportional(12.),
            MINT,
        );
        p.text(
            origin + Vec2::new(21., 36.),
            egui::Align2::LEFT_TOP,
            self.prefs.track.label(),
            FontId::proportional(31.),
            Color32::WHITE,
        );
        p.text(
            origin + Vec2::new(22., 80.),
            egui::Align2::LEFT_TOP,
            match self.prefs.track {
                Track::Misano => "World Circuit Marco Simoncelli   /   Italy",
                Track::Nurburgring => "Grand Prix circuit   /   Germany",
            },
            FontId::proportional(14.),
            Color32::from_rgb(203, 219, 212),
        );
    }
    fn profile_heading(&mut self, ui: &mut egui::Ui, heading: &str) {
        let previous = self.prefs.track;
        profile_selector(ui, heading, &mut self.prefs.track, self.worker.is_none());
        if self.prefs.track != previous {
            self.state = serde_json::Value::Null;
            self.last_run = None;
            self.feedback("", false);
        }
    }
    fn session(&mut self, ui: &mut egui::Ui) {
        self.hero(ui);
        ui.add_space(9.);
        let busy = self.worker.is_some();
        frame(Color32::WHITE, 16)
            .stroke(Stroke::new(1.0_f32, LINE))
            .show(ui, |ui| {
                ui.set_min_width(ui.available_width());
                self.profile_heading(ui, "Server connection");
                ui.label(
                    RichText::new("Do not run bots on servers registered with the public lobby.")
                        .size(14.)
                        .strong()
                        .color(ALERT),
                );
                caption(
                    ui,
                    "Valid bot laps can be reported even over LAN. Check that lobby registration is off.",
                );
                ui.add_space(5.);
                ui.add_enabled_ui(!busy, |ui| {
                    ui.columns(2, |c| {
                        let w = c[0].available_width() - 20.;
                        let host_changed = self.passwords.endpoint_edit(edit(&mut c[0], "Server IPv4", &mut self.prefs.host, w));
                        let rejected = self.state["joinRejectCode"] == 6 && self.issue;
                        caption(&mut c[1], "Driver join password");
                        let input = c[1].add(
                            egui::TextEdit::singleline(&mut self.passwords.garage)
                                .password(true)
                                .hint_text("Leave blank for open servers")
                                .desired_width(w)
                                .margin(egui::Margin::symmetric(9, 6)),
                        );
                        if rejected && (input.changed() || host_changed) {
                            self.state = serde_json::Value::Null;
                            self.feedback("", false);
                        } else if rejected {
                            c[1].colored_label(ALERT, &self.note);
                        }
                    });
                    ui.horizontal(|ui| {
                        ui.vertical(|ui| self.passwords.endpoint_edit(edit(ui, "TCP port", &mut self.prefs.tcp, 77.)));
                        ui.vertical(|ui| self.passwords.endpoint_edit(edit(ui, "UDP port", &mut self.prefs.udp, 77.)));
                        ui.add_space(10.);
                        ui.vertical(|ui| {
                            caption(ui, "Bots");
                            ui.add_sized(
                                [65., 31.],
                                egui::DragValue::new(&mut self.prefs.count).range(1..=24),
                            );
                        });
                        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                            let ready = game_ready(&self.prefs) && runtime_ready(&self.prefs);
                            if !busy
                                && primary(
                                    ui,
                                    if ready {
                                        "Start bots"
                                    } else {
                                        "Set up to drive"
                                    },
                                )
                            {
                                if ready {
                                    self.launch(false)
                                } else {
                                    self.page = Page::Setup
                                }
                            }
                        });
                    });
                });
                if busy && smallbtn(ui, "Stop session") {
                    self.stop()
                }
            });
        ui.add_space(9.);
        title(ui, "Driver roster");
        if busy && self.state["phase"] == "driving" {
            let mut change = None;
            ui.horizontal_wrapped(|ui| {
                let joining = self.state["busyJoining"] == true;
                ui.add_enabled_ui(!joining, |ui| {
                    for (label, key, add) in [
                        ("Add driver", "availableNumbers", true),
                        ("Remove driver", "raceNumbers", false),
                    ] {
                        ui.menu_button(label, |ui| {
                            if let Some(rows) = self.state[key].as_array() {
                                if rows.is_empty() {
                                    ui.label("No drivers available");
                                }
                                egui::ScrollArea::vertical()
                                    .max_height(240.)
                                    .show(ui, |ui| {
                                        for number in rows.iter().filter_map(|v| v.as_u64()) {
                                            if ui.button(format!("#{number}")).clicked() {
                                                change = Some((number, add));
                                                ui.close_menu();
                                            }
                                        }
                                    });
                            }
                        });
                    }
                });
                if joining {
                    ui.spinner();
                }
                if let Some(msg) = self.state["lastMessage"].as_str() {
                    caption(ui, msg);
                }
            });
            if let (Some(worker), Some((n, add))) = (&self.worker, change) {
                match worker.change_driver(n, add) {
                    Ok(()) => self.feedback(format!("Requested change for #{n}"), false),
                    Err(e) => self.feedback(e.to_string(), true),
                }
            }
        }
        let nums = self.state["raceNumbers"].as_array();
        if busy && nums.is_some_and(|a| !a.is_empty()) {
            roster(ui, &self.state, nums.unwrap());
        } else {
            frame(Color32::WHITE,14).stroke(Stroke::new(1.0_f32,LINE)).show(ui,|ui|{
            ui.set_min_width(ui.available_width());caption(ui,if busy{"Waiting for the first driver update…"}else{"Connected bots and their lap times appear here when a session is running."});});
        }
    }
    fn setup(&mut self, ui: &mut egui::Ui) {
        let busy = self.worker.is_some();
        frame(Color32::WHITE, 16)
            .stroke(Stroke::new(1.0_f32, LINE))
            .show(ui, |ui| {
                ui.set_min_width(ui.available_width());
                self.profile_heading(ui, "Game & track data");
                ui.add_enabled_ui(!busy, |ui| {
                    caption(ui, "Licensed game installation · AC2-Win64-Shipping.exe");
                    ui.horizontal(|ui| {
                        let w = (ui.available_width() - 110.).max(100.);
                        ui.add(egui::TextEdit::singleline(&mut self.prefs.game).desired_width(w));
                        if smallbtn(ui, "Browse…") {
                            if let Some(p) = rfd::FileDialog::new()
                                .add_filter("Game executable", &["exe"])
                                .pick_file()
                            {
                                self.prefs.game = p.display().to_string();
                            }
                        }
                    });
                    caption(
                        ui,
                        &format!(
                            "{} profile · folder containing drivers.private.json",
                            self.prefs.track.label()
                        ),
                    );
                    ui.horizontal(|ui| {
                        let w = (ui.available_width() - 110.).max(100.);
                        ui.add(
                            egui::TextEdit::singleline(self.prefs.folder_mut()).desired_width(w),
                        );
                        if smallbtn(ui, "Choose folder") {
                            if let Some(p) = rfd::FileDialog::new().pick_folder() {
                                *self.prefs.folder_mut() = p.display().to_string();
                            }
                        }
                    });
                    if self.prefs.track == Track::Misano {
                        ui.checkbox(
                            &mut self.prefs.trace_bmw,
                            "Record BMW #28 corner diagnostics",
                        );
                    } else {
                        caption(
                            ui,
                            "Keep nurburgring.private.json.gz in the selected profile folder.",
                        );
                    }
                    ui.horizontal(|ui| {
                        if primary(ui, "Check profile") {
                            self.launch(true)
                        }
                        if smallbtn(ui, "Save settings") {
                            self.save()
                        }
                    });
                });
            });
        ui.add_space(12.);
        title(ui, "Local files");
        caption(ui, "%LOCALAPPDATA%\\ACCD Bot Client\\");
        egui::Grid::new("paths").spacing([22., 8.]).show(ui, |ui| {
            for (file, desc) in [
                ("settings.json", "Connection, paths and bot count"),
                ("runs/", "One folder per run with status and logs"),
                ("scene-cache/", "Reusable circuit data from the local game"),
            ] {
                ui.monospace(file);
                ui.label(desc);
                ui.end_row();
            }
        });
        if smallbtn(ui, "Open data folder") {
            self.open_dir(data_dir())
        }
        ui.add_space(8.);
        caption(ui, "Each circuit has its own local profile folder.");
    }
}
impl eframe::App for Garage {
    fn update(&mut self, ctx: &egui::Context, _: &mut eframe::Frame) {
        self.poll();
        self.circuits.poll();
        if ctx.input(|i| i.viewport().close_requested()) && self.circuits.running() {
            ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
            self.quitting = true;
            self.circuits.stop();
        }
        if ctx.input(|i| i.viewport().close_requested()) && self.worker.is_some() {
            ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
            if !self.quitting {
                self.quitting = true;
                self.stop()
            }
        }
        if self.quitting && self.worker.is_none() && !self.circuits.running() {
            ctx.send_viewport_cmd(egui::ViewportCommand::Close)
        }
        self.nav(ctx);
        if self.page == Page::Circuits {
            self.circuits.show(
                ctx,
                &mut self.prefs,
                &mut self.passwords,
                self.worker.is_some() || self.quitting,
            );
            if self.worker.is_some() || self.circuits.running() {
                ctx.request_repaint_after(Duration::from_millis(150));
            }
            return;
        }
        if self.page == Page::Offline {
            if self.worker.is_some() {
                egui::CentralPanel::default().show(ctx, |ui| {
                    title(ui, "Offline race");
                    caption(
                        ui,
                        "Wait for the live worker to stop. You can stop it in Session garage.",
                    );
                });
                ctx.request_repaint_after(Duration::from_millis(400));
            } else {
                self.race.show(ctx);
            }
            return;
        }
        egui::CentralPanel::default()
            .frame(egui::Frame::new().fill(PAPER).inner_margin(24))
            .show(ctx, |ui| {
                egui::ScrollArea::vertical()
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        caption(ui, "Assetto Corsa Competizione");
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new(if self.page == Page::Session {
                                    "Session garage"
                                } else {
                                    "Setup & files"
                                })
                                .size(32.)
                                .strong(),
                            );
                            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                let s = if self.worker.is_some() {
                                    self.state["phase"].as_str().unwrap_or("Starting")
                                } else {
                                    "Offline"
                                };
                                ui.label(RichText::new(s).color(if self.worker.is_some() {
                                    GREEN
                                } else {
                                    MUTED
                                }));
                            });
                        });
                        ui.add_space(8.);
                        match self.page {
                            Page::Session => self.session(ui),
                            Page::Setup => self.setup(ui),
                            Page::Offline | Page::Circuits => unreachable!(),
                        }
                        let inline = self.page == Page::Session
                            && self.issue
                            && self.state["joinRejectCode"] == 6;
                        if !self.note.is_empty() && !inline {
                            ui.add_space(8.);
                            ui.colored_label(if self.issue { ALERT } else { GREEN }, &self.note);
                        }
                        if self.page == Page::Session {
                            if let Some(p) = self.last_run.clone() {
                                if smallbtn(ui, "Open session folder") {
                                    self.open_dir(Ok(p))
                                }
                            }
                        }
                    });
            });
        if self.worker.is_some() {
            ctx.request_repaint_after(Duration::from_millis(400));
        }
    }
}
fn main() -> eframe::Result<()> {
    let mode = env::args().nth(1);
    match mode.as_deref() {
        Some("--offline") => return offline::run_cli(false, env::args_os().skip(2)),
        Some("--offline-self-test") => return offline::run_cli(true, env::args_os().skip(2)),
        Some("--worker") => std::process::exit(session::run_worker().unwrap_or_else(|e| {
            eprintln!("Worker failed: {e}");
            1
        })),
        Some("--run") => std::process::exit(session::headless().unwrap_or_else(|e| {
            eprintln!("Bot worker initialization failed: {e}");
            1
        })),
        Some("--self-test") => {
            if icon().rgba.len() != 64 * 64 * 4 || session::app_folder().is_err() {
                std::process::exit(1)
            }
            return Ok(());
        }
        _ => {}
    }
    let options = native_options([990., 666.]);
    eframe::run_native(TITLE, options, Box::new(|cc| Ok(Box::new(Garage::new(cc)))))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lap_details_require_a_reason_and_a_valid_position() {
        use serde_json::json;
        let mut car = json!({"lastMeasuredLap":{"lapMs":123000}});
        assert_eq!(lap_detail(&car), None);
        car["lastMeasuredLap"]["issue"] = json!({"reason":"Track limits", "trackFraction":0.321});
        assert_eq!(lap_detail(&car).as_deref(), Some("Track limits at 32.1%"));
        car["lastMeasuredLap"]["issue"] =
            json!({"reason":"Timing gap", "trackFraction":0.0, "gapMs":30.0});
        assert_eq!(
            lap_detail(&car).as_deref(),
            Some("Timing gap (30 ms) at 0.0%")
        );
        car["lastMeasuredLap"]["issue"]["trackFraction"] = json!(1.2);
        assert_eq!(lap_detail(&car), None);
        car["lastMeasuredLap"]["issue"] = json!(null);
        assert_eq!(lap_detail(&car), None);
    }

    #[test]
    fn the_full_lap_reason_fits_a_narrow_driver_list() {
        let ctx = egui::Context::default();
        let state = serde_json::json!({
            "displayNumberByRaceNumber":{"999":998},
            "lapTimingDiagnostics":{"cars":{"999":{
                "lastMeasuredLap":{"lapMs":123456,"issue":{
                    "reason":"Fewer than two loaded tyres","trackFraction":0.999
                }},
                "lastMeasuredVerdict":["Non-best"],
                "completeMeasuredLaps":3
            }}}
        });
        // Leave room for the sidebar, margins and scrollbar at minimum width.
        let mut checked = false;
        for _ in 0..3 {
            let output = ctx.run(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(Pos2::ZERO, Vec2::new(556., 240.))),
                    ..Default::default()
                },
                |ctx| {
                    egui::CentralPanel::default().show(ctx, |ui| {
                        roster(ui, &state, &[serde_json::json!(999)]);
                    });
                },
            );
            checked = false;
            for clipped in output.shapes {
                if let egui::Shape::Text(t) = clipped.shape {
                    let rect = egui::Rect::from_min_size(t.pos, t.galley.size());
                    assert!(clipped.clip_rect.expand(1.).contains_rect(rect), "{rect:?}");
                    checked |= t.galley.text() == "Fewer than two loaded tyres at 99.9%";
                }
            }
        }
        assert!(checked);
    }

    #[test]
    fn select_a_circuit_only_when_the_session_is_idle() {
        let ctx = egui::Context::default();
        let draw = |track: &mut Track, idle, events| {
            ctx.run(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(Pos2::ZERO, Vec2::new(520., 240.))),
                    events,
                    ..Default::default()
                },
                |ctx| {
                    egui::CentralPanel::default().show(ctx, |ui| {
                        profile_selector(ui, "Server connection", track, idle);
                    });
                },
            )
        };
        let find = |output: &egui::FullOutput, label: &str| {
            output.shapes.iter().find_map(|shape| match &shape.shape {
                egui::Shape::Text(t) if t.galley.text() == label => {
                    let rect = egui::Rect::from_min_size(t.pos, t.galley.size());
                    assert!(shape.clip_rect.expand(1.).contains_rect(rect));
                    Some(rect)
                }
                _ => None,
            })
        };
        let click = |track: &mut Track, idle, label| {
            let pos = find(&draw(track, idle, vec![]), label).unwrap().center();
            for pressed in [true, false] {
                draw(
                    track,
                    idle,
                    vec![
                        egui::Event::PointerMoved(pos),
                        egui::Event::PointerButton {
                            pos,
                            button: egui::PointerButton::Primary,
                            pressed,
                            modifiers: egui::Modifiers::NONE,
                        },
                    ],
                );
            }
        };
        let mut track = Track::default();
        click(&mut track, false, "Misano");
        assert!(find(&draw(&mut track, false, vec![]), "Nürburgring GP").is_none());
        click(&mut track, true, "Misano");
        draw(&mut track, true, vec![]);
        click(&mut track, true, "Nürburgring GP");
        assert_eq!(track, Track::Nurburgring);
        let output = draw(&mut track, true, vec![]);
        let label = find(&output, "Circuit").unwrap();
        assert!(find(&output, "Server connection").unwrap().right() < label.left());
        let choice = find(&output, "Nürburgring GP").unwrap();
        assert!(label.right() < choice.left(), "{label:?} {choice:?}");
    }

    #[test]
    fn suggest_a_local_profile_only_if_the_user_has_no_gp_directory() {
        let root = std::env::temp_dir().join(format!("gp-preferences-{}", std::process::id()));
        fs::create_dir(&root).unwrap();
        let gp = root.join("profiles/nurburgring");
        fs::create_dir_all(&gp).unwrap();
        fs::write(gp.join("provenance.private.json"), b"{}").unwrap();
        assert!(load_from(&root).unwrap().nurburgring_runtime.is_empty());
        fs::write(gp.join(Track::Nurburgring.cache()), b"").unwrap();
        let p = load_from(&root).unwrap();
        assert_eq!(p.track, Track::Misano);
        assert_eq!(Path::new(&p.nurburgring_runtime), gp);
        fs::write(
            root.join("settings.json"),
            br#"{"nurburgring_runtime":"selected"}"#,
        )
        .unwrap();
        assert_eq!(load_from(&root).unwrap().nurburgring_runtime, "selected");
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn changing_tracks_preserves_the_existing_misano_profile() {
        let mut p: Preferences = serde_json::from_str(r#"{"runtime":"existing"}"#).unwrap();
        assert_eq!(p.track, Track::Misano);
        assert_eq!(p.folder(), "existing");
        p.track = Track::Nurburgring;
        assert!(p.folder().is_empty());
        *p.folder_mut() = "gp".into();
        let saved = serde_json::to_value(&p).unwrap();
        assert_eq!(saved["track"], "nurburgring");
        let mut restored: Preferences = serde_json::from_value(saved).unwrap();
        assert_eq!(restored.folder(), "gp");
        restored.track = Track::Misano;
        assert_eq!(restored.folder(), "existing");
    }

    #[test]
    fn preferences_round_trip_without_credentials() {
        let input = r#"{"host":"127.0.0.1","count":8,"tcp":"9232","password":"test-only"}"#;
        let prefs: Preferences = serde_json::from_str(input).unwrap();
        let saved = serde_json::to_value(&prefs).unwrap();
        assert_eq!(saved["host"], "127.0.0.1");
        assert_eq!(saved["count"], 8);
        assert_eq!(saved["udp"], "9231");
        assert!(saved.get("password").is_none());
        assert!(!saved.to_string().contains("test-only"));
    }
}

#[test]
fn invalidate_both_passwords_when_either_page_changes_the_server() {
    let mut secrets = Passwords {
        garage: "previous".into(),
        circuit: "pending".into(),
    };
    assert!(!secrets.endpoint_edit(false));
    assert_eq!(secrets.garage, "previous");
    assert_eq!(secrets.circuit, "pending");
    assert!(secrets.endpoint_edit(true));
    assert!(secrets.garage.is_empty() && secrets.circuit.is_empty());
}
