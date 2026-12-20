#![windows_subsystem = "windows"]
//! Windows entry point for the Rust driver. Do not link the garage worker.
mod appearance;
#[path = "../../atomic_file.rs"]
mod atomic_file;
mod circuits;

use appearance::*;
use assetto_corsa_competizione_server_bots::{icon, native_options, offline, ICON};
use eframe::egui::{self, Align, Color32, Layout, RichText, Stroke, Vec2};
use serde::{Deserialize, Serialize};
use std::{
    env, fs, io,
    path::{Path, PathBuf},
    time::Duration,
};

fn data_dir() -> io::Result<PathBuf> {
    env::var_os("LOCALAPPDATA")
        .filter(|s| !s.is_empty())
        .map(|p| PathBuf::from(p).join("ACCD Bot Client").join("independent"))
        .ok_or_else(|| io::Error::other("Windows app data is unavailable."))
}

#[derive(Serialize, Deserialize)]
#[serde(default)]
struct Preferences {
    host: String,
    tcp: String,
    udp: String,
    count: u8,
    circuit_id: String,
    circuit_folder: String,
}
impl Default for Preferences {
    fn default() -> Self {
        Self {
            host: "127.0.0.1".into(),
            tcp: "9232".into(),
            udp: "9231".into(),
            count: 1,
            circuit_id: "misano".into(),
            circuit_folder: String::new(),
        }
    }
}

fn load_from(folder: &Path) -> io::Result<Preferences> {
    match fs::read(folder.join("settings.json")) {
        Ok(bytes) => serde_json::from_slice(&bytes).map_err(io::Error::other),
        Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(Preferences::default()),
        Err(e) => Err(e),
    }
}
fn save_config(p: &Preferences) -> io::Result<()> {
    save_to(&data_dir()?, p)
}
fn save_to(dir: &Path, p: &Preferences) -> io::Result<()> {
    fs::create_dir_all(dir)?;
    let temp = dir.join(format!("settings-{}.tmp", std::process::id()));
    fs::write(&temp, serde_json::to_vec_pretty(p)?)?;
    atomic_file::replace(&temp, dir.join("settings.json")).inspect_err(|_| {
        let _ = fs::remove_file(&temp);
    })
}

#[derive(Default)]
struct Passwords {
    circuit: String,
}
impl Passwords {
    fn endpoint_edit(&mut self, changed: bool) {
        if changed {
            self.circuit.clear();
        }
    }
}

struct App {
    panel: circuits::Panel,
    prefs: Preferences,
    passwords: Passwords,
    race: Option<offline::Dashboard>,
    logo: egui::TextureHandle,
    quitting: bool,
}

impl App {
    fn new(ctx: &egui::Context, prefs: Preferences, panel: circuits::Panel) -> Self {
        apply_style(ctx);
        Self {
            logo: ctx.load_texture(
                "Server Bots",
                egui::ColorImage::from_rgba_unmultiplied([64, 64], ICON),
                egui::TextureOptions::LINEAR,
            ),
            panel,
            prefs,
            passwords: Passwords::default(),
            race: None,
            quitting: false,
        }
    }

    fn draw(&mut self, ctx: &egui::Context) {
        self.panel.poll();
        let busy = self.panel.running();
        if ctx.input(|i| i.viewport().close_requested()) && busy {
            ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
            self.quitting = true;
            self.panel.stop();
        }
        if self.quitting && !busy {
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            return;
        }
        egui::TopBottomPanel::top("navigation")
            .frame(egui::Frame::new().fill(INK).inner_margin(12))
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.image((self.logo.id(), Vec2::splat(34.)));
                    ui.label(
                        RichText::new("Server Bots")
                            .strong()
                            .size(20.)
                            .color(Color32::WHITE),
                    );
                    ui.label(RichText::new("Rust driver").color(MINT));
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        let text = if self.race.is_some() {
                            "Circuit sessions"
                        } else {
                            "Offline race"
                        };
                        if ui.add_enabled_ui(!busy, |ui| smallbtn(ui, text)).inner {
                            if let Some(mut race) = self.race.take() {
                                race.stop();
                            } else {
                                let mut race = offline::Dashboard::default();
                                race.enter_with_gearing(self.panel.gearing(), true);
                                self.race = Some(race);
                            }
                        }
                    });
                });
            });
        if let Some(race) = &mut self.race {
            race.show(ctx);
        } else {
            self.panel
                .show(ctx, &mut self.prefs, &mut self.passwords, self.quitting);
        }
        if self.panel.running() {
            ctx.request_repaint_after(Duration::from_millis(150));
        }
    }
}
impl eframe::App for App {
    fn update(&mut self, ctx: &egui::Context, _: &mut eframe::Frame) {
        self.draw(ctx);
    }
}

fn self_test() -> io::Result<()> {
    // Do not read the user's settings, contact a server or start a recorder.
    let ctx = egui::Context::default();
    let prefs = Preferences::default();
    let panel = circuits::Panel::with_folder(&prefs, PathBuf::new());
    let mut app = App::new(&ctx, prefs, panel);
    let output = ctx.run(Default::default(), |ctx| app.draw(ctx));
    if icon().rgba.len() != 64 * 64 * 4 || app.panel.running() || output.shapes.is_empty() {
        return Err(io::Error::other("The circuit page did not start."));
    }
    misano_bridge::independent::self_test()
}

fn main() -> eframe::Result {
    match env::args_os().nth(1).as_deref().and_then(|a| a.to_str()) {
        Some("--self-test") if env::args_os().len() == 2 => {
            if self_test().is_err() {
                std::process::exit(1);
            }
            return Ok(());
        }
        Some("--check-gearing") => {
            let args: Vec<_> = env::args_os().skip(2).collect();
            let (file, map) = match args.as_slice() {
                [file] => (file, None),
                [file, flag, map] if flag == "--map" => (file, Some(Path::new(map))),
                _ => std::process::exit(2),
            };
            let stop = std::sync::atomic::AtomicBool::new(false);
            let result = circuits::gearing::load(Path::new(file), &stop)
                .and_then(|fit| offline::check_gearing(Some(fit), map).map_err(io::Error::other));
            if result.is_err() {
                std::process::exit(1);
            }
            return Ok(());
        }
        Some("--offline-self-test") => return offline::run_cli(true, env::args_os().skip(2)),
        Some(_) => std::process::exit(2),
        None => {}
    }
    eframe::run_native(
        "Server Bots · Circuit sessions",
        native_options([990., 710.]),
        Box::new(|cc| {
            let prefs = match data_dir().and_then(|p| load_from(&p)) {
                Ok(p) => p,
                Err(e) => {
                    rfd::MessageDialog::new()
                        .set_level(rfd::MessageLevel::Error)
                        .set_title("Cannot read the circuit settings")
                        .set_description(format!("Check the settings file in %LOCALAPPDATA%\\ACCD Bot Client\\independent. {e}"))
                        .show();
                    return Err(e.into());
                }
            };
            let panel = circuits::Panel::new(&prefs);
            Ok(Box::new(App::new(&cc.egui_ctx, prefs, panel)))
        }),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn settings_save_the_layout_without_a_profile_or_password() {
        let root = env::temp_dir().join(format!("circuit-settings-{}", std::process::id()));
        fs::create_dir(&root).unwrap();
        let dir = root.join("independent");
        fs::write(root.join("settings.json"), b"other application").unwrap();
        let mut p = load_from(&dir).unwrap();
        p.circuit_id = "spa".into();
        save_to(&dir, &p).unwrap();
        p.count = 24;
        save_to(&dir, &p).unwrap();
        let saved = load_from(&dir).unwrap();
        assert_eq!(saved.circuit_id, "spa");
        assert_eq!(saved.count, 24);
        let obj = serde_json::to_value(saved).unwrap();
        assert_eq!(obj.as_object().unwrap().len(), 6);
        for key in [
            "host",
            "tcp",
            "udp",
            "count",
            "circuit_id",
            "circuit_folder",
        ] {
            assert!(obj.get(key).is_some());
        }
        assert_eq!(
            fs::read(root.join("settings.json")).unwrap(),
            b"other application"
        );
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn endpoint_change_removes_the_password() {
        let mut passwords = Passwords {
            circuit: "test".into(),
        };
        passwords.endpoint_edit(false);
        assert_eq!(passwords.circuit, "test");
        passwords.endpoint_edit(true);
        assert!(passwords.circuit.is_empty());
    }
}
