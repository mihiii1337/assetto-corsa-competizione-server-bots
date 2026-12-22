//! Unified session controls for the two driving engines.
use super::*;
use assetto_corsa_competizione_server_bots::catalog;
use egui::{pos2, vec2, Align2, Painter, Rect, Sense, StrokeKind, Ui};
use misano_bridge::independent::{circuit_files, layout_outline};

const NAV: Color32 = Color32::from_rgb(13, 28, 35);
const FADE: Color32 = Color32::from_rgb(168, 194, 197);
const ACTIVE: Color32 = Color32::from_rgb(9, 132, 98);
const TEAL: Color32 = Color32::from_rgb(22, 55, 62);
const FOG: Color32 = Color32::from_rgb(232, 248, 241);
const WHITE: Color32 = Color32::WHITE;

#[derive(Default)]
pub(super) struct Desk {
    pub(super) game: bool,
    map: Option<(String, io::Result<Route>)>,
}

struct Route {
    points: Vec<Pos2>,
    length: f64,
}

impl Route {
    fn load(id: &str) -> io::Result<Self> {
        let samples = layout_outline(id, &catalog::layout(id)?)?;
        let length = samples
            .windows(2)
            .map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]))
            .sum::<f64>();
        let mut bounds = Rect::NOTHING;
        let points = samples
            .iter()
            .step_by((samples.len() / 640).max(1))
            .map(|&[x, z]| {
                let point = pos2(x as f32, z as f32);
                bounds.extend_with(point);
                point
            })
            .collect::<Vec<_>>();
        if points.len() < 3 || !bounds.is_positive() || !bounds.is_finite() {
            return Err(io::Error::other("Invalid map outline."));
        }
        let scale = (1. / bounds.width()).min(0.5 / bounds.height());
        let points = points
            .iter()
            .map(|p| ((*p - bounds.center()) * scale).to_pos2())
            .collect();
        Ok(Self { points, length })
    }
    fn draw(&self, p: &Painter, r: Rect) {
        let scale = r.width().min(r.height() * 2.);
        let xy: Vec<_> = self
            .points
            .iter()
            .map(|v| r.center() + v.to_vec2() * scale)
            .collect();
        for (w, c) in [(10_f32, Color32::from_rgb(12, 43, 49)), (4., MINT)] {
            p.add(egui::Shape::closed_line(xy.clone(), Stroke::new(w, c)));
        }
        let start = xy[0];
        p.circle_filled(start, 6.5, NAV);
        p.circle_filled(start, 4.5, Color32::from_rgb(255, 198, 87));
        p.circle_stroke(start, 7., Stroke::new(1_f32, WHITE));
    }
}

fn text(p: &Painter, at: Pos2, anchor: Align2, label: &str, size: f32, color: Color32) {
    p.text(at, anchor, label, FontId::proportional(size), color);
}
fn engine_icon(p: &Painter, c: Pos2, game: bool, color: Color32) {
    let st = Stroke::new(1.8_f32, color);
    if game {
        p.circle_stroke(c, 12., st);
        p.circle_stroke(c, 3., st);
        for v in [vec2(-1., -0.18), vec2(1., -0.18), vec2(0., 1.)] {
            p.line_segment([c + v * 3., c + v * 12.], st);
        }
        p.line_segment(
            [c + vec2(-2., -11.5), c + vec2(2., -11.5)],
            Stroke::new(3_f32, color),
        );
    } else {
        for radius in [9., 4.] {
            p.rect_stroke(
                Rect::from_center_size(c, Vec2::splat(radius * 2.)),
                2,
                st,
                StrokeKind::Middle,
            );
        }
        for i in [-5., 0., 5.] {
            for s in [-1., 1.] {
                p.line_segment([c + vec2(i, s * 9.), c + vec2(i, s * 13.)], st);
                p.line_segment([c + vec2(s * 9., i), c + vec2(s * 13., i)], st);
            }
        }
    }
}

fn engine_card(ui: &mut Ui, game: bool, chosen: bool, hint: &str) -> bool {
    let (rect, response) = ui.allocate_exact_size(vec2(ui.available_width(), 76.), Sense::click());
    let p = ui.painter();
    let active = chosen || response.hovered() || response.has_focus();
    let name = if game { "Game Engine" } else { "Native Engine" };
    response.widget_info(|| {
        egui::WidgetInfo::selected(egui::WidgetType::RadioButton, ui.is_enabled(), chosen, name)
    });
    p.rect(
        rect,
        12,
        if chosen { FOG } else { WHITE },
        Stroke::new(
            if chosen { 1.6_f32 } else { 1. },
            if active { ACTIVE } else { LINE },
        ),
        StrokeKind::Inside,
    );
    let c = rect.left_center() + vec2(37., 0.);
    p.rect_filled(
        Rect::from_center_size(c, Vec2::splat(42.)),
        10,
        if chosen { NAV } else { PAPER },
    );
    engine_icon(p, c, game, if chosen { MINT } else { MUTED });
    text(p, c + vec2(35., -11.), Align2::LEFT_CENTER, name, 18., NAV);
    text(
        p,
        c + vec2(35., 12.),
        Align2::LEFT_CENTER,
        hint,
        13.,
        if chosen { GREEN } else { MUTED },
    );
    let end = rect.right_center() - vec2(25., 0.);
    p.circle_stroke(
        end,
        8.,
        Stroke::new(1.5_f32, if active { ACTIVE } else { LINE }),
    );
    if chosen {
        p.circle_filled(end, 4.5, ACTIVE);
    }
    response
        .on_hover_cursor(egui::CursorIcon::PointingHand)
        .clicked()
}

fn location(id: &str) -> &'static str {
    match id {
        "misano" => "Misano Adriatico, Italy",
        "imola" => "Imola, Italy",
        "monza" => "Monza, Italy",
        "brands_hatch" => "Kent, United Kingdom",
        "donington" => "Leicestershire, United Kingdom",
        "silverstone" => "Northamptonshire, United Kingdom",
        "oulton_park" => "Cheshire, United Kingdom",
        "snetterton" => "Norfolk, United Kingdom",
        "nurburgring" | "nurburgring_24h" => "Nürburg, Germany",
        "laguna_seca" => "Monterey, United States",
        "cota" => "Austin, United States",
        "watkins_glen" => "New York, United States",
        "indianapolis" => "Indiana, United States",
        "barcelona" => "Montmeló, Spain",
        "valencia" => "Cheste, Spain",
        "red_bull_ring" => "Spielberg, Austria",
        "suzuka" => "Suzuka, Japan",
        "zandvoort" => "Zandvoort, Netherlands",
        "hungaroring" => "Mogyoród, Hungary",
        "kyalami" => "Midrand, South Africa",
        "mount_panorama" => "Bathurst, Australia",
        "spa" => "Stavelot, Belgium",
        "zolder" => "Heusden-Zolder, Belgium",
        "paul_ricard" => "Le Castellet, France",
        _ => "Local layout",
    }
}

fn circuit_list() -> Vec<(&'static str, String)> {
    let mut ids = circuit_files()
        .iter()
        .map(|&(id, _)| (id, circuits::label(id)))
        .collect::<Vec<_>>();
    ids.sort_by(|a, b| a.1.cmp(&b.1));
    ids
}

impl Desk {
    pub(super) fn new(game: bool) -> Self {
        Self { game, map: None }
    }
}

impl Garage {
    pub(super) fn nav(&mut self, ctx: &egui::Context) {
        let idle = self.worker.is_none() && !self.circuits.running() && !self.quitting;
        egui::TopBottomPanel::top("top-menu")
            .exact_height(66.)
            .frame(egui::Frame::new().fill(NAV))
            .show(ctx, |ui| {
                let bar = ui.max_rect();
                let mut x = bar.left() + 25.;
                let mid = bar.center().y;
                let p = ui.painter().clone();
                p.image(
                    self.logo.id(),
                    Rect::from_center_size(pos2(x + 18., mid), Vec2::splat(38.)),
                    Rect::from_min_max(Pos2::ZERO, pos2(1., 1.)),
                    WHITE,
                );
                text(
                    &p,
                    pos2(x + 48., mid - 7.),
                    Align2::LEFT_CENTER,
                    "Server Bots",
                    20.,
                    WHITE,
                );
                text(
                    &p,
                    pos2(x + 48., mid + 13.),
                    Align2::LEFT_CENTER,
                    &format!("v{VERSION}    /    WINDOWS"),
                    10.,
                    FADE,
                );
                x += if bar.width() < 940. { 178. } else { 218. };
                for (page, name, w) in [
                    (Page::Session, "Session", 93.),
                    (Page::Offline, "Offline race", 115.),
                    (Page::Circuits, "Local circuits", 125.),
                    (Page::Setup, "Game setup", 120.),
                ] {
                    let rect = Rect::from_min_size(pos2(x, bar.top()), vec2(w, bar.height()));
                    let selected = self.page == page;
                    let action = ui.interact(
                        rect,
                        ui.id().with(name),
                        if idle { Sense::click() } else { Sense::hover() },
                    );
                    action.widget_info(|| {
                        egui::WidgetInfo::selected(egui::WidgetType::Button, idle, selected, name)
                    });
                    if selected {
                        p.rect_filled(
                            Rect::from_min_size(
                                rect.left_bottom() + vec2(12., -3.),
                                vec2(w - 24., 3.),
                            ),
                            0,
                            MINT,
                        );
                    }
                    text(
                        &p,
                        rect.center(),
                        Align2::CENTER_CENTER,
                        name,
                        15.,
                        if selected {
                            MINT
                        } else if idle && action.hovered() {
                            WHITE
                        } else {
                            FADE
                        },
                    );
                    if idle
                        && action
                            .on_hover_cursor(egui::CursorIcon::PointingHand)
                            .clicked()
                        && !selected
                    {
                        self.page = page;
                        if page == Page::Setup {
                            discovery::detect(&mut self.prefs);
                        }
                        if page == Page::Offline {
                            if catalog::included() {
                                let id = if self.desk.game {
                                    self.prefs.track.id()
                                } else {
                                    &self.circuits.track
                                };
                                self.race.enter_layout(id, self.circuits.gearing());
                            } else {
                                self.race.enter_with_gearing(self.circuits.gearing(), true);
                            }
                        } else {
                            self.race.stop();
                        }
                    }
                    x += w;
                }
                let status = if self.quitting {
                    "Stopping"
                } else if self.checking {
                    "Checking"
                } else if idle {
                    "Standby"
                } else {
                    "Running"
                };
                let c = pos2(bar.right() - 98., mid);
                p.circle_filled(c, 4., if idle { FADE } else { MINT });
                text(
                    &p,
                    c + vec2(12., 0.),
                    Align2::LEFT_CENTER,
                    status,
                    14.,
                    WHITE,
                );
            });
    }

    fn circuit_banner(&mut self, ui: &mut Ui, id: &str, busy: bool) -> Option<String> {
        let (r, _) = ui.allocate_exact_size(vec2(ui.available_width(), 167.), Sense::hover());
        let p = ui.painter_at(r);
        p.rect_filled(r, 15, TEAL);
        let a = r.left_top();
        let center = r.left() + r.width() * 0.69;
        for i in 0..34 {
            let x = center - 140. + i as f32 * 24.;
            let f = (i as f32 / 9.).min(1.);
            p.line_segment(
                [pos2(x, r.top()), pos2(x - 68., r.bottom())],
                Stroke::new(1_f32, Color32::from_white_alpha((12. * f) as u8)),
            );
        }
        for i in 0..6 {
            let y = r.top() + 24. * (i + 1) as f32;
            p.line_segment(
                [pos2(center - 133., y), pos2(r.right(), y)],
                Stroke::new(1_f32, Color32::from_white_alpha(9)),
            );
        }
        text(
            &p,
            a + vec2(24., 25.),
            Align2::LEFT_CENTER,
            "SELECTED CIRCUIT",
            11.5,
            MINT,
        );
        let name = circuits::label(id);
        let shrink = r.width() < 880. && name.chars().count() > 17;
        text(
            &p,
            a + vec2(23., 58.),
            Align2::LEFT_CENTER,
            &name,
            if shrink { 26. } else { 34. },
            WHITE,
        );
        let mut meta = location(id).to_owned();
        if catalog::included() {
            if self.desk.map.as_ref().is_none_or(|m| m.0 != id) {
                self.desk.map = Some((id.to_owned(), Route::load(id)));
            }
            if let Some((_, Ok(map))) = &self.desk.map {
                map.draw(
                    &p,
                    Rect::from_center_size(pos2(center + 10., r.center().y), vec2(300., 129.)),
                );
                meta.push_str(&format!("     /     {:.3} km", map.length / 1000.));
            }
        }
        text(
            &p,
            a + vec2(25., 91.),
            Align2::LEFT_CENTER,
            &meta,
            14.,
            FADE,
        );
        let mut selected = None;
        let choices = circuit_list();
        let i = choices.iter().position(|(key, _)| *key == id).unwrap_or(0);
        let offset = pos2(r.right() - 48., r.center().y);
        text(
            &p,
            offset,
            Align2::CENTER_CENTER,
            &format!("{:02} / {:02}", i + 1, choices.len()),
            12.,
            FADE,
        );
        for next in [false, true] {
            let sign = if next { 1. } else { -1. };
            let at = offset + vec2(0., sign * 37.);
            let button = Rect::from_center_size(at, Vec2::splat(33.));
            let response = ui.interact(
                button,
                ui.id().with(("step", next)),
                if busy { Sense::hover() } else { Sense::click() },
            );
            p.rect_filled(
                button,
                8,
                Color32::from_white_alpha(if response.hovered() && !busy { 43 } else { 19 }),
            );
            p.line(
                vec![
                    at + vec2(-5., -sign * 2.),
                    at + vec2(0., sign * 3.),
                    at + vec2(5., -sign * 2.),
                ],
                Stroke::new(1.7_f32, WHITE),
            );
            if !busy
                && response
                    .on_hover_cursor(egui::CursorIcon::PointingHand)
                    .on_hover_text(if next {
                        "Next circuit"
                    } else {
                        "Previous circuit"
                    })
                    .clicked()
            {
                let j = if next { i + 1 } else { i + choices.len() - 1 };
                selected = Some(choices[j % choices.len()].0.to_string());
            }
        }
        let select_box = Rect::from_min_size(a + vec2(24., 114.), vec2(194., 34.));
        ui.scope_builder(egui::UiBuilder::new().max_rect(select_box), |ui| {
            ui.add_enabled_ui(!busy, |ui| {
                ui.spacing_mut().interact_size.y = 32.;
                ui.visuals_mut().widgets.inactive.weak_bg_fill = WHITE;
                egui::ComboBox::from_id_salt("choose-circuit")
                    .width(185.)
                    .height(310.)
                    .selected_text(RichText::new("Change circuit").size(14.).strong())
                    .show_ui(ui, |ui| {
                        for (key, name) in choices {
                            let entry = if self.desk.game {
                                if let Some(track) = Track::from_id(key) {
                                    let source = match bootstrap::embedded(track) {
                                        Err(_) => discovery::Status::InvalidIndex.label(),
                                        Ok(true) => "Built in",
                                        Ok(false) if self.prefs.folder_for(track).is_empty() => {
                                            "Profile required"
                                        }
                                        Ok(false) => "Local folder",
                                    };
                                    format!("{name}   ·   {source}")
                                } else {
                                    name
                                }
                            } else {
                                name
                            };
                            if ui.selectable_label(id == key, entry).clicked() {
                                selected = Some(key.to_string());
                            }
                        }
                    });
            });
        });
        ui.advance_cursor_after_rect(r);
        selected
    }

    fn draw_connection(&mut self, ui: &mut Ui, busy: bool, game: bool) {
        let p = &mut self.prefs;
        let mut changed = false;
        let mut password_changed = false;
        ui.add_enabled_ui(!busy, |ui| {
            let total = ui.available_width();
            let server = (total * 0.29).floor();
            let port = (total * 0.116).floor();
            let stepper = 118.;
            let pass = total - server - port * 2. - stepper - 4. * ui.spacing().item_spacing.x;
            ui.horizontal_top(|ui| {
                let field = |ui: &mut Ui, name: &str, s: &mut String, w: f32, secret: bool| {
                    let mut change = false;
                    ui.allocate_ui_with_layout(vec2(w, 58.), Layout::top_down(Align::Min), |ui| {
                        caption(ui, name);
                        change = ui
                            .add_sized(
                                [w, 35.],
                                egui::TextEdit::singleline(s)
                                    .password(secret)
                                    .hint_text(if secret { "Optional" } else { "" })
                                    .margin(egui::Margin::symmetric(10, 9))
                                    .font(egui::FontId::proportional(15.)),
                            )
                            .changed();
                    });
                    change
                };
                changed |= field(ui, "Server IPv4", &mut p.host, server, false);
                changed |= field(ui, "TCP port", &mut p.tcp, port, false);
                changed |= field(ui, "UDP port", &mut p.udp, port, false);
                self.passwords.endpoint_edit(changed);
                let secret = if game {
                    &mut self.passwords.garage
                } else {
                    &mut self.passwords.circuit
                };
                password_changed = field(ui, "Driver password", secret, pass, true);
                ui.vertical(|ui| {
                    caption(ui, "Bots");
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 3.;
                        if ui.add_sized([33., 35.], egui::Button::new("−")).clicked() {
                            p.count = p.count.saturating_sub(1).max(1);
                        }
                        ui.add_sized([43., 35.], egui::DragValue::new(&mut p.count).range(1..=24));
                        if ui.add_sized([33., 35.], egui::Button::new("+")).clicked() {
                            p.count = p.count.saturating_add(1).min(24);
                        }
                    });
                });
            });
        });
        if changed || password_changed {
            if game {
                self.feedback("", false);
            } else {
                self.circuits.message.clear();
            }
        }
    }

    fn desk_body(&mut self, ui: &mut Ui) {
        let busy = self.circuits.running() || self.worker.is_some() || self.quitting;
        if ui.ctx().screen_rect().height() >= 640. {
            ui.horizontal(|ui| {
                ui.label(RichText::new("Session setup").size(26.).strong());
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    caption(ui, "Assetto Corsa Competizione")
                });
            });
            ui.add_space(3.);
        }
        ui.add_enabled_ui(!busy, |ui| {
            ui.columns(2, |cells| {
                let left = if catalog::included() {
                    "Rust physics and AI   /   25 circuits"
                } else {
                    "Rust physics and AI   /   Local files"
                };
                let mut game = self.desk.game;
                if engine_card(&mut cells[0], false, !game, left) {
                    game = false;
                }
                if engine_card(
                    &mut cells[1],
                    true,
                    game,
                    "Installed game   /   Check at start",
                ) {
                    game = true;
                }
                if game != self.desk.game {
                    self.select_engine(game);
                    self.feedback("", false);
                    if game {
                        if let Some(track) = Track::from_id(&self.circuits.track) {
                            if track != self.prefs.track {
                                self.state = serde_json::Value::Null;
                                self.last_run = None;
                            }
                            self.prefs.track = track;
                        }
                        discovery::detect(&mut self.prefs);
                    } else {
                        self.circuits.select(self.prefs.track.id().to_owned());
                    }
                }
            });
        });
        ui.add_space(4.);
        let game = self.desk.game;
        let id = if game {
            self.prefs.track.id().to_owned()
        } else {
            self.circuits.track.clone()
        };
        if let Some(id) = self.circuit_banner(ui, &id, busy) {
            if game {
                if let Some(track) = Track::from_id(&id) {
                    self.prefs.track = track;
                    discovery::detect(&mut self.prefs);
                    self.state = serde_json::Value::Null;
                    self.last_run = None;
                    self.feedback("", false);
                }
            } else {
                self.circuits.select(id);
            }
        }
        ui.add_space(5.);
        let game_status = (game && !busy).then(|| discovery::status(&self.prefs));
        frame(WHITE, 17)
            .stroke(Stroke::new(1_f32, LINE))
            .show(ui, |ui| {
                ui.set_min_width(ui.available_width());
                ui.horizontal(|ui| {
                    ui.label(RichText::new("Server connection").size(19.).strong());
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        let status = if game {
                            if self.checking {
                                "Testing offline"
                            } else if busy && self.state["phase"] != "driving" {
                                "Starting"
                            } else if busy {
                                "Session in progress"
                            } else if game_status == Some(discovery::Status::Found)
                                && self.state["phase"] == "profile-ready"
                            {
                                "Ready"
                            } else {
                                game_status.unwrap().label()
                            }
                        } else if catalog::included() {
                            "Built-in circuit"
                        } else {
                            "Use local circuits"
                        };
                        ui.label(
                            RichText::new(status)
                                .color(if game { MUTED } else { GREEN })
                                .size(13.),
                        );
                    });
                });
                self.draw_connection(ui, busy, game);
                ui.add_space(5.);
                ui.separator();
                ui.add_space(3.);
                let source = if game {
                    &self.note
                } else {
                    &self.circuits.message
                };
                let error = if game {
                    self.issue
                } else {
                    self.circuits.error
                };
                if !source.is_empty() {
                    ui.colored_label(if error { ALERT } else { GREEN }, source);
                }
                if !game {
                    if let Some((_, Err(e))) = &self.desk.map {
                        ui.colored_label(ALERT, e.to_string());
                    }
                }
                if !busy {
                    ui.horizontal(|ui| {
                        ui.vertical(|ui| {
                            ui.set_width(ui.available_width() - 185.);
                            ui.label(
                                RichText::new("Keep public lobby registration off.")
                                    .color(ALERT)
                                    .size(14.)
                                    .strong(),
                            );
                            caption(
                                ui,
                                "The server can report valid bot laps to the public lobby.",
                            );
                        });
                        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                            if game {
                                if game_status != Some(discovery::Status::Found) {
                                    if primary(ui, "Set up game") {
                                        discovery::detect(&mut self.prefs);
                                        self.page = Page::Setup;
                                    }
                                } else if primary(ui, "Start bots") {
                                    self.launch(false)
                                }
                            } else if !catalog::included() {
                                if primary(ui, "Use local files") {
                                    self.page = Page::Circuits;
                                }
                            } else {
                                let ready = self.desk.map.as_ref().is_some_and(|(key, v)| {
                                    key == &self.circuits.track && v.is_ok()
                                });
                                ui.allocate_ui_with_layout(
                                    vec2(150., 40.),
                                    Layout::top_down(Align::Max),
                                    |ui| {
                                        self.circuits.buttons(
                                            ui,
                                            &mut self.prefs,
                                            &mut self.passwords,
                                            ready,
                                            true,
                                        );
                                    },
                                );
                            }
                        });
                    });
                } else if game {
                    if primary(
                        ui,
                        if self.checking {
                            "Cancel setup"
                        } else {
                            "Stop session"
                        },
                    ) {
                        self.stop();
                    }
                } else {
                    self.circuits
                        .buttons(ui, &mut self.prefs, &mut self.passwords, true, true);
                }
            });
        ui.add_space(6.);
        ui.horizontal(|ui| {
            ui.label(RichText::new("Drivers").size(19.).strong());
            if !busy {
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if game {
                        if let Some(folder) = self.last_run.clone() {
                            if smallbtn(ui, "Open session folder") {
                                self.open_dir(Ok(folder))
                            }
                        }
                    } else {
                        caption(
                            ui,
                            "Join during practice or qualifying   /   Short formation type 3",
                        );
                    }
                });
            }
        });
        if game {
            self.garage_drivers(ui);
        } else if self.circuits.state["cars"].is_array() {
            self.circuits.roster(ui);
        } else {
            frame(WHITE, 15)
                .stroke(Stroke::new(1_f32, LINE))
                .show(ui, |ui| {
                    ui.set_min_width(ui.available_width());
                    ui.horizontal(|ui| {
                        let (rect, _) = ui.allocate_exact_size(vec2(35., 27.), Sense::hover());
                        for i in 0..3 {
                            let a = rect.left_top()
                                + vec2(5. + 9. * i as f32, 5. + (i % 2) as f32 * 5.);
                            ui.painter().line(
                                vec![a + vec2(0., 10.), a, a + vec2(6., 0.), a + vec2(6., 10.)],
                                Stroke::new(1.5_f32, MUTED),
                            );
                        }
                        caption(
                            ui,
                            if busy {
                                "Waiting for the session clock…"
                            } else {
                                "Start the bots to see their positions, speed and lap times."
                            },
                        );
                    });
                });
        }
    }

    pub(super) fn desk_page(&mut self, ctx: &egui::Context) {
        egui::CentralPanel::default()
            .frame(
                egui::Frame::new()
                    .fill(PAPER)
                    .inner_margin(egui::Margin::symmetric(26, 18)),
            )
            .show(ctx, |ui| {
                egui::ScrollArea::vertical()
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        ui.vertical_centered(|ui| {
                            let w = ui.available_width().min(1180.);
                            ui.allocate_ui_with_layout(
                                vec2(w, 0.),
                                Layout::top_down(Align::Min),
                                |ui| {
                                    ui.set_width(w);
                                    ui.spacing_mut().item_spacing.y = 8.;
                                    ui.visuals_mut().extreme_bg_color = PAPER;
                                    ui.visuals_mut().widgets.inactive.bg_stroke =
                                        Stroke::new(1_f32, LINE);
                                    self.desk_body(ui);
                                },
                            );
                        });
                    });
            });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn retain_the_password_on_return_to_the_same_engine_only() {
        let ctx = egui::Context::default();
        let logo = ctx.load_texture(
            "test",
            egui::ColorImage::new([1, 1], WHITE),
            Default::default(),
        );
        let mut app = Garage::from_settings(Preferences::default(), None, logo);
        app.select_engine(true);
        app.passwords.garage = "local test".into();
        app.select_engine(true);
        assert_eq!(app.passwords.garage, "local test");
        app.select_engine(false);
        assert!(app.passwords.garage.is_empty());
        app.passwords.circuit = "local test".into();
        app.select_engine(true);
        assert!(app.passwords.circuit.is_empty());
        assert!(app.prefs.game_engine && app.desk.game);
    }

    #[test]
    fn select_game_engine_and_change_circuit_without_starting_setup() {
        let ctx = egui::Context::default();
        let logo = ctx.load_texture(
            "test",
            egui::ColorImage::new([1, 1], WHITE),
            Default::default(),
        );
        // A request to run the offline check would open Setup for this path.
        let prefs = Preferences {
            game_engine: false,
            game: "missing-game-for-selection-test".into(),
            ..Default::default()
        };
        let mut app = Garage::from_settings(prefs, None, logo);
        app.page = Page::Session;
        let mut draw = |events| {
            ctx.run(
                egui::RawInput {
                    screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(1100., 850.))),
                    events,
                    ..Default::default()
                },
                |ctx| app.desk_page(ctx),
            )
        };
        draw(vec![]);
        // The next circuit button is below the circuit number.
        for (label, dy) in [("Game Engine", 0.), (" / 25", 37.)] {
            let pos = draw(vec![])
                .shapes
                .into_iter()
                .find_map(|s| match s.shape {
                    egui::Shape::Text(t) if t.galley.text().ends_with(label) => {
                        Some(t.pos + t.galley.size() * 0.5 + vec2(0., dy))
                    }
                    _ => None,
                })
                .expect("Session control");
            for pressed in [true, false] {
                draw(vec![
                    egui::Event::PointerMoved(pos),
                    egui::Event::PointerButton {
                        pos,
                        button: egui::PointerButton::Primary,
                        pressed,
                        modifiers: egui::Modifiers::NONE,
                    },
                ]);
            }
        }
        assert!(app.prefs.game_engine && app.desk.game);
        assert_ne!(app.prefs.track, Track::Misano);
        assert!(app.page == Page::Session);
        assert!(!app.checking && app.worker.is_none() && app.last_run.is_none());
    }

    #[test]
    fn each_circuit_has_a_location_and_an_ordered_menu_entry() {
        let tracks = circuit_list();
        assert_eq!(tracks.len(), 25);
        assert!(tracks.windows(2).all(|pair| pair[0].1 < pair[1].1));
        for (id, _) in tracks {
            assert_eq!(Track::from_id(id).unwrap().id(), id);
            assert_ne!(location(id), "Local layout");
            if catalog::included() {
                let route = Route::load(id).unwrap();
                assert!(route.length > 1000.);
                assert!(route.points.iter().all(|p| p.is_finite()));
            }
        }
    }
}
