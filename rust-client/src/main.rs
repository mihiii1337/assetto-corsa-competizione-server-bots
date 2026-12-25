#![windows_subsystem = "windows"]
use assetto_corsa_competizione_server_bots::{icon, native_options, offline, ICON};
mod appearance;
mod bootstrap;
mod circuits;
mod cockpit;
mod discovery;
mod profile;
#[allow(dead_code)]
#[path = "../../reference_files.rs"]
mod reference_files;
mod session;
use appearance::*;

use eframe::egui::{self, Align, Color32, FontId, Layout, Pos2, RichText, Stroke, Vec2};
use profile::Track;
use serde::{Deserialize, Serialize};
use session::{Settings, Worker};
use std::{
    collections::BTreeMap,
    env, fs, io,
    path::{Path, PathBuf},
    process::Command,
    time::Duration,
};

const TITLE: &str = "Assetto Corsa Competizione Server Bots";
const VERSION: &str = env!("CARGO_PKG_VERSION");

fn surface_progress(state: &serde_json::Value) -> Option<(u64, u64)> {
    if state["phase"] != "loading-world" || state["stage"] != "circuit" {
        return None;
    }
    let done = state["surfacesLoaded"].as_u64()?;
    let total = state["total"].as_u64()?;
    (total > 0 && done <= total).then_some((done, total))
}

// Each complete surface has at least one triangle. Older drivers report only
// the surface count. Use that count if either triangle count is missing or invalid.
fn road_geometry(state: &serde_json::Value, done: u64, total: u64) -> Option<(u64, u64)> {
    let loaded = state["trianglesLoaded"].as_u64()?;
    let all = state["trianglesTotal"].as_u64()?;
    let remaining = all.checked_sub(loaded)?;
    (loaded >= done
        && remaining >= total - done
        && (loaded == 0) == (done == 0)
        && (remaining == 0) == (total == done))
        .then_some((loaded, all))
}

fn loading_panel(ui: &mut egui::Ui, state: &serde_json::Value, can_cancel: bool) -> bool {
    let cancel = ui
        .horizontal_wrapped(|ui| {
            ui.spinner();
            caption(ui, &load_message(state));
            can_cancel && smallbtn(ui, "Cancel")
        })
        .inner;
    if let Some((done, total)) = surface_progress(state) {
        let (done, total) = road_geometry(state, done, total).unwrap_or((done, total));
        ui.add(
            egui::ProgressBar::new(done as f32 / total as f32)
                .desired_width(ui.available_width())
                .desired_height(6.)
                .fill(GREEN),
        );
    }
    cancel
}

fn load_message(state: &serde_json::Value) -> String {
    match state["phase"].as_str().unwrap_or_default() {
        "preparing-game" => "Preparing local session files…",
        "checking-track" => "Checking the installation and circuit…",
        "loading-world" => match state["stage"].as_str().unwrap_or_default() {
            "grid" => "Reading the starting grid…",
            "engine" => "Starting the Game Engine…",
            "circuit" => {
                if let Some((done, total)) = surface_progress(state) {
                    let mut text = match road_geometry(state, done, total) {
                        Some((loaded, all)) => {
                            let percent = u128::from(loaded) * 100 / u128::from(all);
                            format!("Road geometry {percent}%  ·  {done} of {total} surfaces")
                        }
                        None => format!("Road surfaces loaded: {done} of {total}"),
                    };
                    if let Some(ms) = state["elapsedMs"].as_u64() {
                        text.push_str(&format!("  ·  {} s since start", ms / 1000));
                    }
                    return text;
                }
                "Loading the circuit and road surfaces…"
            }
            "cars" => {
                if let (Some(current), Some(total)) =
                    (state["car"].as_u64(), state["total"].as_u64())
                {
                    return format!("Preparing simulation car {current} of {total}…");
                }
                "Preparing the cars…"
            }
            "field" => "Preparing the pit boxes and timing lines…",
            "physics" => "Starting the physics engine…",
            _ => "Loading the circuit…",
        },
        "physics-preflight" => "Checking the physics rate with 24 cars…",
        "driving" => "Waiting for the first driver update…",
        _ => "Preparing the session…",
    }
    .to_owned()
}

fn lap_detail(car: &serde_json::Value) -> Option<String> {
    let issue = &car["lastMeasuredLap"]["issue"];
    let reason = issue["reason"].as_str()?;
    let reason = if reason == "Track limits" {
        issue["limitCheck"]
            .as_str()
            .filter(|s| !s.is_empty())
            .unwrap_or(reason)
    } else {
        reason
    };
    let fraction = issue["trackFraction"]
        .as_f64()
        .filter(|f| (0.0..=1.0).contains(f))?;
    let gap = issue["gapMs"]
        .as_f64()
        .map(|ms| format!(" ({ms:.0} ms)"))
        .unwrap_or_default();
    Some(format!("{reason}{gap} at {:.1}%", fraction * 100.))
}

fn tyre_detail(sample: &serde_json::Value, loaded: u64, road: u64, missing: u64) -> Option<String> {
    let Some(value) = sample.get("tyreStates") else {
        // Earlier reports have only the totals.
        return Some(String::new());
    };
    let states = value.as_array()?;
    let names = ["Front left", "Front right", "Rear left", "Rear right"];
    if states.len() != names.len() {
        return None;
    }
    let mut counts = [0u64; 3];
    let mut text = String::from("\n");
    for (name, state) in names.into_iter().zip(states) {
        let description = match state.as_str()? {
            "road" => {
                counts[1] += 1;
                "On the road"
            }
            "offRoad" => "Off the road",
            "missingSurface" => {
                counts[2] += 1;
                "No surface data"
            }
            "noLoad" => {
                counts[0] += 1;
                "No load"
            }
            _ => return None,
        };
        text.push_str(&format!("\n{name}: {description}"));
    }
    (counts == [4 - loaded, road, missing]).then_some(text)
}

fn sample_span(count: &serde_json::Value) -> Option<String> {
    match u32::try_from(count.as_u64()?).ok()? {
        0 => None,
        1 => Some("One sample. Duration unknown.".into()),
        n => Some(format!("{n} samples over {} ms", u64::from(n - 1) * 10)),
    }
}

fn limit_interval(issue: &serde_json::Value, first: &serde_json::Value) -> Option<String> {
    let span = &issue["limitInterval"];
    let samples = span["samples"].as_u64()?;
    let loaded = span["minLoadedTyres"].as_u64()?;
    let road = span["minRoadTyres"].as_u64()?;
    let off = span["allOffRoadSamples"].as_u64()?;
    let margin = span["minMarginM"].as_f64()?;
    let first_margin = first["leftMarginM"]
        .as_f64()?
        .min(first["rightMarginM"].as_f64()?);
    let first_loaded = first["loadedTyres"].as_u64()?;
    let first_road = first["roadTyres"].as_u64()?;
    let all_off_at_start = first_loaded == 4 && first_road == 0;
    if !(1..=u32::MAX as u64).contains(&samples)
        || loaded > first_loaded
        || road > first_road
        || road > loaded
        || off > samples
        || (off > 0 && road != 0)
        || (all_off_at_start && off == 0)
        || (off == samples && (loaded < 4 || !all_off_at_start))
        || margin > first_margin
        || (margin <= 0.) != (first_margin <= 0.)
        || (samples == 1
            && (loaded != first_loaded || road != first_road || margin != first_margin))
    {
        return None;
    }
    let mut text = sample_span(&span["samples"])?;
    if samples == 1 {
        return Some(text);
    }
    text.push_str(&format!("\nMinimum loaded tyres on the road: {road}"));
    if margin < 0. {
        let excess = if margin > -0.001 {
            "less than 1 mm".to_string()
        } else if margin <= -1. {
            format!("{:.2} m", -margin)
        } else {
            format!("{:.0} mm", -margin * 1000.)
        };
        text.push_str(&format!("\nMaximum distance beyond the limit: {excess}"));
    }
    if off != 0 {
        text.push_str(&format!(
            "\nSamples with all four tyres off the road: {off}"
        ));
    }
    Some(text)
}

fn limit_detail(car: &serde_json::Value) -> Option<String> {
    let issue = &car["lastMeasuredLap"]["issue"];
    let (sample, missing) = match issue["reason"].as_str()? {
        "Track limits" => (&issue["limitSample"], false),
        "Missing evidence" => (&issue["missingSurface"], true),
        "Fewer than two loaded tyres" => (&issue["lowLoad"], false),
        _ => return None,
    };
    let loaded = sample["loadedTyres"].as_u64()?;
    let road = sample["roadTyres"].as_u64()?;
    if loaded > 4
        || road > loaded
        || (issue["reason"] == "Fewer than two loaded tyres" && loaded >= 2)
    {
        return None;
    }
    let (surface, missing_count) = if missing {
        let count = sample["missingTyres"].as_u64()?;
        if count == 0 || count > loaded - road {
            return None;
        }
        (
            format!("\nLoaded tyres without surface data: {count}"),
            count,
        )
    } else {
        (String::new(), 0)
    };
    let tyres = tyre_detail(sample, loaded, road, missing_count)?;
    let margin = |key: &str| {
        let metres = sample[key].as_f64()?;
        let mm = metres.abs() * 1000.;
        let distance = if mm < 1. {
            "less than 1 mm".to_string()
        } else if mm >= 1000. {
            format!("{:.2} m", metres.abs())
        } else {
            format!("{mm:.0} mm")
        };
        Some(if metres == 0. {
            "at the limit".to_string()
        } else if metres < 0. {
            format!("{distance} beyond the limit")
        } else {
            format!("{distance} inside the limit")
        })
    };
    let mut text = format!(
        "First failed check\nLoaded tyres: {loaded} of 4\nLoaded tyres on the road: {road}{surface}{tyres}\n\nCar centre\nLeft: {}\nRight: {}",
        margin("leftMarginM")?, margin("rightMarginM")?
    );
    let interval = if missing {
        sample_span(&sample["consecutiveSamples"])
    } else {
        limit_interval(issue, sample)
    };
    if let Some(interval) = interval {
        text.push_str("\n\nFirst interval\n");
        text.push_str(&interval);
    }
    Some(text)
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
                        .map(lap_time)
                        .unwrap_or_else(|| "—".into()),
                );
                ui.label(car["lastMeasuredVerdict"][0].as_str().unwrap_or("Pending"));
                ui.label(
                    car["completeMeasuredLaps"]
                        .as_u64()
                        .unwrap_or(0)
                        .to_string(),
                );
                if let Some(reason) = lap_detail(car) {
                    let response = ui.label(reason);
                    if let Some(detail) = limit_detail(car) {
                        response
                            .on_hover_cursor(egui::CursorIcon::Help)
                            .on_hover_text(detail);
                    }
                } else {
                    ui.label("—");
                }
                ui.end_row();
            }
        });
}

mod storage;
use storage::data_dir;
#[derive(Serialize, Deserialize, Clone)]
#[serde(default)]
struct Preferences {
    host: String,
    tcp: String,
    udp: String,
    count: u8,
    game: String,
    game_engine: bool,
    track: Track,
    // Keep both original settings keys for existing installations.
    runtime: String,
    nurburgring_runtime: String,
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    profile_folders: BTreeMap<Track, String>,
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
            game_engine: false,
            track: Track::default(),
            runtime: String::new(),
            nurburgring_runtime: String::new(),
            profile_folders: BTreeMap::new(),
            trace_bmw: false,
            circuit_id: "misano".into(),
            circuit_folder: String::new(),
        }
    }
}
impl Preferences {
    fn folder(&self) -> &str {
        self.folder_for(self.track)
    }
    fn folder_for(&self, track: Track) -> &str {
        match track {
            Track::Misano => &self.runtime,
            Track::Nurburgring => &self.nurburgring_runtime,
            _ => self.profile_folders.get(&track).map_or("", String::as_str),
        }
    }
    fn folder_mut(&mut self) -> &mut String {
        self.folder_for_mut(self.track)
    }
    fn folder_for_mut(&mut self, track: Track) -> &mut String {
        match track {
            Track::Misano => &mut self.runtime,
            Track::Nurburgring => &mut self.nurburgring_runtime,
            _ => self.profile_folders.entry(track).or_default(),
        }
    }
}
fn load_config() -> io::Result<Preferences> {
    load_from(&data_dir()?)
}

fn load_from(folder: &Path) -> io::Result<Preferences> {
    let mut prefs: Preferences = match fs::read(storage::child(folder, "settings.json")?) {
        Ok(bytes) => serde_json::from_slice(&bytes).map_err(io::Error::other)?,
        Err(e) if e.kind() == io::ErrorKind::NotFound => Preferences::default(),
        Err(e) => return Err(e),
    };
    if !misano_bridge::independent::circuit_files()
        .iter()
        .any(|(id, _)| *id == prefs.circuit_id)
    {
        prefs.circuit_id = "misano".into();
    }
    Ok(prefs)
}
// Let discovery resolve default profile locations again after the app moves.
fn portable_preferences(dir: &Path, original: &Preferences) -> Preferences {
    let mut p = original.clone();
    for track in Track::ALL {
        let value = p.folder_for(track);
        if !value.is_empty()
            && ["profiles", "stock-mesh-local/tracks"]
                .iter()
                .any(|base| Path::new(value) == dir.join(base).join(track.id()))
        {
            p.folder_for_mut(track).clear();
        }
    }
    p.profile_folders.retain(|_, path| !path.is_empty());
    p
}
fn save_config(p: &Preferences) -> io::Result<()> {
    save_to(&data_dir()?, p)
}
fn save_to(dir: &Path, p: &Preferences) -> io::Result<()> {
    // An unreadable file must survive a launch with fallback preferences.
    load_from(dir).map_err(settings_error)?;
    fs::create_dir_all(dir)?;
    let temp = storage::child(dir, &format!("settings-{}.tmp", std::process::id()))?;
    let dest = storage::child(dir, "settings.json")?;
    fs::write(
        &temp,
        serde_json::to_vec_pretty(&portable_preferences(dir, p))?,
    )?;
    if let Err(e) = fs::rename(&temp, dest) {
        let _ = fs::remove_file(temp);
        return Err(e);
    }
    Ok(())
}
fn settings_error(e: io::Error) -> io::Error {
    io::Error::new(
        e.kind(),
        format!(
            "Cannot read data/settings.json. Repair or rename the file and restart the app. {e}"
        ),
    )
}
fn game_ready(p: &Preferences) -> bool {
    let path = Path::new(&p.game);
    path.is_file()
        && path
            .file_name()
            .is_some_and(|n| n.eq_ignore_ascii_case("AC2-Win64-Shipping.exe"))
}
fn profile_selector(ui: &mut egui::Ui, heading: &str, track: &mut Track, idle: bool) {
    ui.horizontal(|ui| {
        title(ui, heading);
        ui.add_space((ui.available_width() - 290.).max(0.));
        caption(ui, "Circuit");
        ui.add_enabled_ui(idle, |ui| {
            egui::ComboBox::from_id_salt("garage-track")
                .width(210.)
                .height(310.)
                .selected_text(track.label())
                .show_ui(ui, |ui| {
                    let mut choices = Track::ALL;
                    choices.sort_by_key(|t| t.label());
                    for choice in choices {
                        ui.selectable_value(track, choice, choice.label());
                    }
                });
        });
    });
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
    settings_warning: Option<String>,
    note: String,
    issue: bool,
    logo: egui::TextureHandle,
    desk: cockpit::Desk,
}
impl Garage {
    fn new(cc: &eframe::CreationContext<'_>) -> Self {
        let ctx = &cc.egui_ctx;
        apply_style(ctx);
        let logo = ctx.load_texture(
            "Server Bots",
            egui::ColorImage::from_rgba_unmultiplied([64, 64], ICON),
            egui::TextureOptions::LINEAR,
        );
        let (mut prefs, settings_warning) = match load_config() {
            Ok(p) => (p, None),
            Err(e) => (Preferences::default(), Some(settings_error(e).to_string())),
        };
        discovery::detect(&mut prefs);
        Self::from_settings(prefs, settings_warning, logo)
    }
    fn from_settings(
        prefs: Preferences,
        settings_warning: Option<String>,
        logo: egui::TextureHandle,
    ) -> Self {
        Self {
            desk: cockpit::Desk::new(prefs.game_engine),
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
            settings_warning,
            note: String::new(),
            issue: false,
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
        let status = discovery::status(&self.prefs);
        if let Some(message) = status.problem(self.prefs.track) {
            self.page = Page::Setup;
            self.feedback(message, true);
            return;
        }
        let p = &self.prefs;
        let settings = (|| -> io::Result<Settings> {
            if check {
                return Ok(Settings::setup(
                    p.game.clone().into(),
                    p.track,
                    p.folder().into(),
                ));
            }
            Ok(Settings {
                host: p
                    .host
                    .trim()
                    .parse()
                    .map_err(|_| io::Error::other("Enter a server IPv4 address."))?,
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
                password: self.passwords.garage.clone(),
                trace_misano_bmw: p.track == Track::Misano && p.trace_bmw,
                check_profile_only: false,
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
                        format!(
                            "Preparing {} and testing physics offline…",
                            self.prefs.track.label()
                        )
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
                if check {
                    discovery::detect(&mut self.prefs);
                    if !self.quitting && (!s.success() || self.state["phase"] != "profile-ready") {
                        self.page = Page::Setup;
                    }
                }
                if let Some(reason) = session::worker_failure(&self.state) {
                    self.feedback(reason, true)
                } else if s.success() {
                    self.feedback(
                        if check && self.state["phase"] == "profile-ready" {
                            format!(
                                "{} ready   /   24 cars   /   {:.0} Hz",
                                self.prefs.track.label(),
                                self.state["measuredHz"].as_f64().unwrap_or_default()
                            )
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
    fn profile_heading(&mut self, ui: &mut egui::Ui, heading: &str) {
        let previous = self.prefs.track;
        profile_selector(ui, heading, &mut self.prefs.track, self.worker.is_none());
        if self.prefs.track != previous {
            self.state = serde_json::Value::Null;
            self.last_run = None;
            self.feedback("", false);
        }
    }
    fn garage_drivers(&mut self, ui: &mut egui::Ui) {
        let busy = self.worker.is_some();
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
            frame(Color32::WHITE, 14).stroke(Stroke::new(1.0_f32, LINE)).show(ui, |ui| {
                ui.set_min_width(ui.available_width());
                if busy {
                    loading_panel(ui, &self.state, false);
                } else {
                    caption(ui, "Connected bots and their lap times appear here when a session is running.");
                }
            });
        }
    }
    fn select_engine(&mut self, game: bool) {
        if self.desk.game != game {
            self.passwords = Passwords::default();
        }
        self.desk.game = game;
        self.prefs.game_engine = game;
    }
    fn setup_card(&mut self, ui: &mut egui::Ui) {
        let busy = self.worker.is_some();
        ui.set_min_width(ui.available_width());
        let before = self.prefs.track;
        self.profile_heading(ui, "Game Engine");
        let Ok(embedded) = bootstrap::embedded(self.prefs.track) else {
            self.feedback(bootstrap::INVALID_INDEX, true);
            return;
        };
        let mut changed = before != self.prefs.track;
        if changed {
            discovery::detect(&mut self.prefs);
        }
        ui.add_space(6.);
        caption(
            ui,
            "Installation   /   Select the folder that contains AC2.",
        );
        ui.add_enabled_ui(!busy, |ui| {
            ui.horizontal(|ui| {
                let w = (ui.available_width() - 240.).max(100.);
                if ui
                    .add(
                        egui::TextEdit::singleline(&mut self.prefs.game)
                            .desired_width(w)
                            .hint_text("Game executable"),
                    )
                    .changed()
                {
                    changed = true;
                }
                if smallbtn(ui, "Select game folder") {
                    if let Some(dir) = rfd::FileDialog::new().pick_folder() {
                        self.prefs.game = bootstrap::executable(&dir).display().to_string();
                        changed = true;
                    }
                }
                if smallbtn(ui, "Select EXE") {
                    if let Some(p) = rfd::FileDialog::new()
                        .add_filter("Game executable", &["exe"])
                        .pick_file()
                    {
                        self.prefs.game = p.display().to_string();
                        changed = true;
                    }
                }
            });
        });
        ui.add_space(6.);
        if busy && self.checking && loading_panel(ui, &self.state, true) {
            self.stop();
        }
        ui.add_space(8.);
        caption(
            ui,
            if embedded {
                "This circuit has built-in reference data."
            } else {
                "This circuit needs a local profile. Select its folder in Advanced."
            },
        );
        ui.add_enabled_ui(!busy, |ui| {
            ui.collapsing("Advanced", |ui| {
                self.advanced_setup(ui, &mut changed, embedded)
            });
        });
        if busy {
            return;
        }
        if changed {
            self.state = serde_json::Value::Null;
            self.last_run = None;
            self.feedback("", false);
        }
        ui.add_space(6.);
        let status = discovery::status(&self.prefs);
        if let Some(message) = status.problem(self.prefs.track) {
            caption(ui, &message);
        } else {
            ui.horizontal_wrapped(|ui| {
                if primary(ui, "Go to session") {
                    self.select_engine(true);
                    self.page = Page::Session;
                }
                if smallbtn(ui, "Run setup") {
                    self.select_engine(true);
                    self.launch(true);
                }
            });
            caption(ui, "Select Start bots to check the physics and connect. Select Run setup for a separate offline test.");
        }
        if (self.issue || status != discovery::Status::Found) && smallbtn(ui, "Use Native Engine") {
            self.select_engine(false);
            self.circuits.select(self.prefs.track.id().to_owned());
            self.page = Page::Session;
            self.feedback("", false);
        }
    }
    fn advanced_setup(&mut self, ui: &mut egui::Ui, changed: &mut bool, embedded: bool) {
        if !embedded {
            caption(ui, &format!("Put the profile in data/profiles/{}/ for automatic setup or select the folder that contains drivers.private.json.", self.prefs.track.id()));
            ui.horizontal(|ui| {
                let w = (ui.available_width() - 202.).max(100.);
                if ui
                    .add(egui::TextEdit::singleline(self.prefs.folder_mut()).desired_width(w))
                    .changed()
                {
                    *changed = true;
                }
                if smallbtn(ui, "Choose folder") {
                    if let Some(p) = rfd::FileDialog::new().pick_folder() {
                        *self.prefs.folder_mut() = p.display().to_string();
                        *changed = true;
                    }
                }
                if smallbtn(ui, "Auto") {
                    self.prefs.folder_mut().clear();
                    discovery::detect(&mut self.prefs);
                    *changed = true;
                }
            });
        }
        if self.prefs.track == Track::Misano {
            ui.checkbox(
                &mut self.prefs.trace_bmw,
                "Record BMW #28 corner diagnostics",
            );
        }
        if smallbtn(ui, "Save settings") {
            self.save()
        }
    }
    fn setup(&mut self, ui: &mut egui::Ui) {
        frame(Color32::WHITE, 16)
            .stroke(Stroke::new(1.0_f32, LINE))
            .show(ui, |ui| self.setup_card(ui));

        ui.add_space(12.);
        title(ui, "Local files");
        caption(ui, "data/ next to Server Bots.exe");
        egui::Grid::new("paths").spacing([22., 8.]).show(ui, |ui| {
            for (file, desc) in [
                ("settings.json", "Connection, paths and bot count"),
                ("runs/", "One folder per run with status and logs"),
                ("profiles/", "Local game profiles and circuit caches"),
                ("circuits/", "Your local measurements for the Native Engine"),
                ("scene-cache/", "Optional Misano cache"),
            ] {
                if file == "scene-cache/"
                    && !matches!(bootstrap::embedded(Track::Misano), Ok(false))
                {
                    continue;
                }
                ui.monospace(file);
                ui.label(desc);
                ui.end_row();
            }
        });
        if smallbtn(ui, "Open data folder") {
            self.open_dir(data_dir())
        }
        ui.add_space(8.);
        caption(
            ui,
            "Keep this folder private. It contains local game and session data.",
        );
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
        if let Some(text) = &self.settings_warning {
            egui::TopBottomPanel::top("settings-warning").show(ctx, |ui| {
                ui.colored_label(ALERT, text);
            });
        }
        if self.page == Page::Session {
            self.desk_page(ctx);
            if self.worker.is_some() || self.circuits.running() {
                ctx.request_repaint_after(Duration::from_millis(150));
            }
            return;
        }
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
                    caption(ui, "Go to Session and stop the bots first.");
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
                        title(ui,"Game setup");
                        caption(ui,"Select your installation. Start bots checks the selected circuit before you connect.");
                        ui.add_space(6.);
                        self.setup(ui);
                        if !self.note.is_empty() {
                            ui.add_space(8.);
                            ui.colored_label(if self.issue { ALERT } else { GREEN }, &self.note);
                        }
                        if let Some(p) = self.last_run.clone() {
                            if smallbtn(ui, "Open session folder") { self.open_dir(Ok(p)) }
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
        Some("--check-local-pack" | "--check-no-local-pack") => {
            let expected = mode.as_deref() == Some("--check-local-pack");
            std::process::exit(i32::from(
                !bootstrap::included().is_ok_and(|found| found == expected),
            ));
        }
        Some("--check-circuits") => {
            use assetto_corsa_competizione_server_bots::catalog;
            if !catalog::included() || catalog::check().is_err() {
                std::process::exit(1)
            }
            return Ok(());
        }
        Some("--setup-game") => {
            let args = env::args_os().skip(2).collect::<Vec<_>>();
            let [dir, track] = args.as_slice() else {
                std::process::exit(2)
            };
            let Some(track) = track.to_str().and_then(Track::from_id) else {
                std::process::exit(2)
            };
            let Ok(dir) = std::path::absolute(Path::new(dir)) else {
                std::process::exit(2)
            };
            let game = bootstrap::executable(&dir);
            let result = Worker::launch(Settings::setup(game, track, PathBuf::new())).and_then(
                |mut worker| {
                    let success = worker.process.wait()?.success();
                    Ok(success
                        && worker
                            .status()
                            .is_some_and(|s| s["phase"] == "profile-ready"))
                },
            );
            if let Err(error) = &result {
                eprintln!("Game setup failed: {error}");
            }
            std::process::exit(if matches!(result, Ok(true)) { 0 } else { 1 })
        }
        Some("--worker") => std::process::exit(session::run_worker().unwrap_or_else(|e| {
            eprintln!("Worker failed: {e}");
            1
        })),
        Some("--run") => std::process::exit(session::headless().unwrap_or_else(|e| {
            eprintln!("Bot worker initialization failed: {e}");
            1
        })),
        Some("--self-test") => {
            if bootstrap::check_pack().is_err()
                || icon().rgba.len() != 64 * 64 * 4
                || session::app_folder().is_err()
                || assetto_corsa_competizione_server_bots::catalog::check().is_err()
            {
                std::process::exit(1)
            }
            return Ok(());
        }
        _ => {}
    }
    let options = native_options([1110., 782.]);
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
        car["lastMeasuredLap"]["issue"]["limitCheck"] = json!("Outside the measured width");
        assert_eq!(
            lap_detail(&car).as_deref(),
            Some("Outside the measured width at 32.1%")
        );
        car["lastMeasuredLap"]["issue"]["reason"] = json!("Pit surface");
        assert_eq!(lap_detail(&car).as_deref(), Some("Pit surface at 32.1%"));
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
    fn match_the_four_wheels_to_the_totals_before_display() {
        use serde_json::json;
        let mut car = json!({"lastMeasuredLap":{"issue":{
            "reason":"Track limits","limitSample":{
                "leftMarginM":1.5,"rightMarginM":1.6,"loadedTyres":3,"roadTyres":1,
                "tyreStates":["offRoad","noLoad","offRoad","road"]
            }
        }}});
        let text = limit_detail(&car).unwrap();
        assert!(text.contains("Front left: Off the road\nFront right: No load\nRear left: Off the road\nRear right: On the road"));
        for wrong in [
            json!(["road", "noLoad", "road", "offRoad"]),
            json!(["road", "noLoad", "missingSurface", "offRoad"]),
            json!(["road", "noLoad", "offRoad"]),
            json!(["road", "noLoad", "offRoad", "unknown"]),
            json!(null),
        ] {
            car["lastMeasuredLap"]["issue"]["limitSample"]["tyreStates"] = wrong;
            assert!(limit_detail(&car).is_none());
        }
        car["lastMeasuredLap"]["issue"] = json!({
            "reason":"Fewer than two loaded tyres","lowLoad":{
                "leftMarginM":1.5,"rightMarginM":1.6,"loadedTyres":1,"roadTyres":1,
                "tyreStates":["road","noLoad","noLoad","noLoad"]
            }
        });
        assert_eq!(limit_detail(&car).unwrap().matches("No load").count(), 3);
        car["lastMeasuredLap"]["issue"]["lowLoad"]["loadedTyres"] = json!(2);
        assert!(limit_detail(&car).is_none());
        car["lastMeasuredLap"]["issue"] = json!({
            "reason":"Missing evidence","missingSurface":{
                "leftMarginM":1.5,"rightMarginM":1.6,"loadedTyres":3,"roadTyres":2,"missingTyres":1,
                "tyreStates":["missingSurface","noLoad","road","road"]
            }
        });
        assert!(limit_detail(&car)
            .unwrap()
            .contains("Front left: No surface data\nFront right: No load"));
    }

    #[test]
    fn show_missing_surface_data_only_for_consistent_counts() {
        use serde_json::json;
        let mut car = json!({"lastMeasuredLap":{"issue":{
            "reason":"Missing evidence","missingSurface":{
                "leftMarginM":7.5,"rightMarginM":1.6,
                "loadedTyres":4,"roadTyres":3,"missingTyres":1
            }
        }}});
        let text = limit_detail(&car).unwrap();
        assert!(text.contains("Loaded tyres without surface data: 1"));
        assert!(text.contains("Loaded tyres on the road: 3"));
        for count in [json!(0), json!(2), json!(null), json!(u64::MAX)] {
            car["lastMeasuredLap"]["issue"]["missingSurface"]["missingTyres"] = count;
            assert!(limit_detail(&car).is_none());
        }
        car["lastMeasuredLap"]["issue"]["missingSurface"]["missingTyres"] = json!(1);
        car["lastMeasuredLap"]["issue"]["reason"] = json!("Track limits");
        assert!(limit_detail(&car).is_none());
    }

    #[test]
    fn show_contact_and_width_only_for_a_complete_limit_sample() {
        use serde_json::json;
        let mut car = json!({"lastMeasuredLap":{"issue":{
            "reason":"Track limits","limitSample":{
                "leftMarginM":10.25,"rightMarginM":-0.125,
                "loadedTyres":4,"roadTyres":4
            }
        }}});
        let description = limit_detail(&car).unwrap();
        assert!(description.contains("Loaded tyres on the road: 4"));
        assert!(description.contains("Left: 10.25 m inside the limit"));
        assert!(description.contains("Right: 125 mm beyond the limit"));
        car["lastMeasuredLap"]["issue"]["limitSample"] = json!({
            "leftMarginM":0.0,"rightMarginM":0.0003,"loadedTyres":3,"roadTyres":0
        });
        let description = limit_detail(&car).unwrap();
        assert!(description.contains("Left: at the limit"));
        assert!(description.contains("Right: less than 1 mm inside the limit"));
        assert!(description.contains("Loaded tyres on the road: 0"));
        car["lastMeasuredLap"]["issue"]["reason"] = json!("Pit surface");
        assert!(limit_detail(&car).is_none());
        car["lastMeasuredLap"]["issue"]["reason"] = json!("Track limits");
        car["lastMeasuredLap"]["issue"]["limitSample"]["roadTyres"] = json!(4);
        assert!(limit_detail(&car).is_none());
        car["lastMeasuredLap"]["issue"]["limitSample"] = json!(null);
        assert!(limit_detail(&car).is_none());
    }

    #[test]
    fn show_the_first_interval_with_missing_surface_data() {
        use serde_json::json;
        let mut car = json!({"lastMeasuredLap":{"issue":{
            "reason":"Missing evidence","missingSurface":{
                "leftMarginM":14.01,"rightMarginM":1.99,
                "loadedTyres":4,"roadTyres":3,"missingTyres":1,
                "tyreStates":["road","road","road","missingSurface"]
            }
        }}});
        let first = limit_detail(&car).unwrap();
        assert!(!first.contains("First interval"));
        for count in [
            json!(null),
            json!(0),
            json!(-1),
            json!(1.5),
            json!(u64::MAX),
        ] {
            car["lastMeasuredLap"]["issue"]["missingSurface"]["consecutiveSamples"] = count;
            assert_eq!(limit_detail(&car).unwrap(), first);
        }
        for (n, text) in [
            (1, "One sample. Duration unknown."),
            (3, "3 samples over 20 ms"),
        ] {
            car["lastMeasuredLap"]["issue"]["missingSurface"]["consecutiveSamples"] = json!(n);
            assert_eq!(
                limit_detail(&car).unwrap(),
                format!("{first}\n\nFirst interval\n{text}")
            );
        }
    }

    #[test]
    fn show_only_consistent_intervals_and_keep_the_first_sample() {
        use serde_json::json;
        let mut car = json!({"lastMeasuredLap":{"issue":{
            "reason":"Track limits","limitSample":{
                "leftMarginM":-0.02,"rightMarginM":12.,"loadedTyres":4,"roadTyres":4
            },
            "limitInterval":{"samples":16,"minLoadedTyres":4,"minRoadTyres":3,
                "minMarginM":-0.094,"allOffRoadSamples":0}
        }}});
        let text = limit_detail(&car).unwrap();
        assert!(text.contains("16 samples over 150 ms"));
        assert!(text.contains("Minimum loaded tyres on the road: 3"));
        assert!(text.contains("94 mm"));
        assert!(text.contains("20 mm beyond the limit"));
        for (key, value) in [
            ("samples", json!(0)),
            ("samples", json!(u64::MAX)),
            ("minLoadedTyres", json!(1)),
            ("minMarginM", json!(0.)),
            ("allOffRoadSamples", json!(16)),
        ] {
            let mut invalid = car.clone();
            invalid["lastMeasuredLap"]["issue"]["limitInterval"][key] = value;
            let text = limit_detail(&invalid).unwrap();
            assert!(!text.contains("First interval"));
            assert!(text.contains("20 mm beyond the limit"));
        }
        car["lastMeasuredLap"]["issue"]["limitInterval"] = json!({
            "samples":1,"minLoadedTyres":4,"minRoadTyres":4,"minMarginM":-0.02,"allOffRoadSamples":0
        });
        assert!(limit_detail(&car)
            .unwrap()
            .contains("One sample. Duration unknown."));
    }

    #[test]
    fn the_full_lap_reason_fits_a_narrow_driver_list() {
        let ctx = egui::Context::default();
        let state = serde_json::json!({
            "displayNumberByRaceNumber":{"999":998},
            "lapTimingDiagnostics":{"cars":{"999":{
                "lastMeasuredLap":{"lapMs":123456,"issue":{
                    "reason":"Track limits","trackFraction":0.999,
                    "limitCheck":"Fewer than two loaded tyres on the road"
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
                    checked |=
                        t.galley.text() == "Fewer than two loaded tyres on the road at 99.9%";
                }
            }
        }
        assert!(checked);
    }

    #[test]
    fn show_only_valid_surface_counts_during_circuit_loading() {
        use serde_json::json;
        let mut s = json!({"phase":"loading-world","stage":"circuit","surfacesLoaded":37,
            "total":280,"elapsedMs":25765});
        assert_eq!(surface_progress(&s), Some((37, 280)));
        assert_eq!(
            load_message(&s),
            "Road surfaces loaded: 37 of 280  ·  25 s since start"
        );
        s["elapsedMs"] = json!(null);
        s["surfacesLoaded"] = json!(280);
        assert_eq!(load_message(&s), "Road surfaces loaded: 280 of 280");
        for total in [json!(0), json!(279), json!(null), json!(-1)] {
            s["total"] = total;
            assert_eq!(surface_progress(&s), None);
            assert_eq!(load_message(&s), "Loading the circuit and road surfaces…");
        }
        s["total"] = json!(280);
        s["stage"] = json!("cars");
        assert_eq!(surface_progress(&s), None);
        s["stage"] = json!("circuit");
        s["phase"] = json!("driving");
        assert_eq!(surface_progress(&s), None);
    }

    #[test]
    fn use_the_geometry_of_complete_surfaces_and_keep_the_old_count_as_a_fallback() {
        use serde_json::json;
        let mut state = json!({"phase":"loading-world","stage":"circuit",
            "surfacesLoaded":1, "total":3, "trianglesLoaded":90, "trianglesTotal":100});
        assert_eq!(
            load_message(&state),
            "Road geometry 90%  ·  1 of 3 surfaces"
        );
        for bad in [
            json!(0),
            json!(99),
            json!(100),
            json!(101),
            json!(-1),
            json!(null),
        ] {
            state["trianglesLoaded"] = bad;
            assert_eq!(load_message(&state), "Road surfaces loaded: 1 of 3");
        }
        state["surfacesLoaded"] = json!(3);
        state["trianglesLoaded"] = json!(99);
        assert_eq!(load_message(&state), "Road surfaces loaded: 3 of 3");
        state["trianglesLoaded"] = json!(100);
        assert_eq!(
            load_message(&state),
            "Road geometry 100%  ·  3 of 3 surfaces"
        );
        state["trianglesTotal"] = json!(null);
        assert_eq!(load_message(&state), "Road surfaces loaded: 3 of 3");
    }

    #[test]
    fn keep_the_surface_count_and_cancel_button_in_the_panel() {
        let state = serde_json::json!({"phase":"loading-world","stage":"circuit",
            "surfacesLoaded":118,"total":280,"elapsedMs":105765,
            "trianglesLoaded":97200, "trianglesTotal":100000});
        let ctx = egui::Context::default();
        apply_style(&ctx);
        for can_cancel in [false, true] {
            let output = ctx.run(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(Pos2::ZERO, Vec2::new(520., 140.))),
                    ..Default::default()
                },
                |ctx| {
                    egui::CentralPanel::default().show(ctx, |ui| {
                        assert!(!loading_panel(ui, &state, can_cancel));
                    });
                },
            );
            let mut label = false;
            let mut cancel = false;
            let mut bar = false;
            for clipped in output.shapes {
                match clipped.shape {
                    egui::Shape::Text(t) => {
                        let rect = egui::Rect::from_min_size(t.pos, t.galley.size());
                        assert!(clipped.clip_rect.expand(1.).contains_rect(rect));
                        label |= t.galley.text() == load_message(&state);
                        cancel |= t.galley.text() == "Cancel";
                    }
                    egui::Shape::Rect(r) if r.fill == GREEN && r.rect.width() > 450. => {
                        assert!(clipped.clip_rect.expand(1.).contains_rect(r.rect));
                        bar = true;
                    }
                    _ => {}
                }
            }
            assert!(label && bar);
            assert_eq!(cancel, can_cancel);
        }
    }

    #[test]
    fn show_the_current_start_step_before_any_driver_connects() {
        use serde_json::json;
        let message =
            load_message(&json!({"phase":"loading-world","stage":"cars","car":7,"total":24}));
        assert_eq!(message, "Preparing simulation car 7 of 24…");
        assert_eq!(
            load_message(&json!({"phase":"loading-world"})),
            "Loading the circuit…"
        );
        assert_eq!(
            load_message(&json!({"phase":"physics-preflight"})),
            "Checking the physics rate with 24 cars…"
        );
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
        assert!(find(&draw(&mut track, false, vec![]), "Barcelona").is_none());
        click(&mut track, true, "Misano");
        draw(&mut track, true, vec![]);
        click(&mut track, true, "Barcelona");
        assert_eq!(track.id(), "barcelona");
        track = Track::Nurburgring;
        let output = draw(&mut track, true, vec![]);
        let label = find(&output, "Circuit").unwrap();
        assert!(find(&output, "Server connection").unwrap().right() < label.left());
        let choice = find(&output, "Nürburgring GP").unwrap();
        assert!(label.right() < choice.left(), "{label:?} {choice:?}");
    }

    #[test]
    fn do_not_preselect_partial_gp_data_before_discovery() {
        let root = std::env::temp_dir().join(format!("gp-preferences-{}", std::process::id()));
        fs::create_dir(&root).unwrap();
        let gp = root.join("profiles/nurburgring");
        fs::create_dir_all(&gp).unwrap();
        fs::write(gp.join("provenance.private.json"), b"{}").unwrap();
        assert!(load_from(&root).unwrap().nurburgring_runtime.is_empty());
        fs::write(gp.join(Track::Nurburgring.cache()), b"").unwrap();
        let p = load_from(&root).unwrap();
        assert_eq!(p.track, Track::Misano);
        assert!(p.nurburgring_runtime.is_empty());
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
    fn preserve_separate_profile_paths_for_every_circuit() {
        let mut p = Preferences::default();
        for track in Track::ALL {
            p.track = track;
            assert!(p.folder().is_empty());
            *p.folder_mut() = format!("external/{}", track.id());
        }
        p.track = Track::Nurburgring24h;
        let saved = serde_json::to_value(portable_preferences(Path::new("data"), &p)).unwrap();
        assert_eq!(saved["runtime"], "external/misano");
        assert_eq!(saved["nurburgring_runtime"], "external/nurburgring");
        assert_eq!(
            saved["profile_folders"]["nurburgring_24h"],
            "external/nurburgring_24h"
        );
        let restored: Preferences = serde_json::from_value(saved).unwrap();
        assert_eq!(restored.track, Track::Nurburgring24h);
        for track in Track::ALL {
            assert_eq!(
                restored.folder_for(track),
                format!("external/{}", track.id())
            );
        }
    }

    #[test]
    fn preserve_damaged_settings_when_a_session_uses_defaults() {
        let dir = data_dir()
            .unwrap()
            .join(format!("damaged-{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        let file = dir.join("settings.json");
        fs::write(&file, b"{").unwrap();
        let error = save_to(&dir, &Preferences::default()).unwrap_err();
        assert!(error.to_string().contains("data/settings.json"));
        assert_eq!(fs::read(&file).unwrap(), b"{");
        fs::remove_file(&file).unwrap();
        save_to(&dir, &Preferences::default()).unwrap();
        assert_eq!(load_from(&dir).unwrap().host, "127.0.0.1");
        fs::remove_file(file).unwrap();
        fs::remove_dir(dir).unwrap();
    }

    #[test]
    fn default_profiles_follow_the_executable_after_a_move() {
        let root = Path::new("portable/data");
        for base in ["profiles", "stock-mesh-local/tracks"] {
            let mut p = Preferences {
                runtime: root.join(base).join("misano").display().to_string(),
                nurburgring_runtime: root.join(base).join("nurburgring").display().to_string(),
                profile_folders: BTreeMap::from([(
                    Track::Spa,
                    root.join(base).join("spa").display().to_string(),
                )]),
                ..Default::default()
            };
            let stored = portable_preferences(root, &p);
            assert!(stored.runtime.is_empty());
            assert!(stored.nurburgring_runtime.is_empty());
            assert!(stored.profile_folders.is_empty());
            assert!(!p.runtime.is_empty());
            p.nurburgring_runtime = "external/selected".into();
            let stored = portable_preferences(root, &p);
            assert_eq!(stored.nurburgring_runtime, p.nurburgring_runtime);
        }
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
