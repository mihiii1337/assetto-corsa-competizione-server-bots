//! In-memory playback for the independent field. The same dashboard runs
//! inside the garage and as a separate app without live settings.
mod circuits;
mod outlines;
mod playback;
#[cfg(test)]
mod tests;
mod track;

pub use circuits::layout_name;
use circuits::{Circuit, LocalFile};
use eframe::egui::{
    self, pos2, vec2, Align2, Color32, FontId, Painter, Pos2, Rect, Sense, Stroke, Ui,
};
use playback::Playback;
use server_bots_sim::{
    dynamics::HZ,
    gearing::Calibration,
    race::{self, ClosedCourse, Frame},
};
use std::time::{Duration, Instant};

const BG: Color32 = Color32::from_rgb(14, 24, 31);
const PANEL: Color32 = Color32::from_rgb(25, 40, 49);
const RAIL: Color32 = Color32::from_rgb(50, 67, 78);
const TEXT: Color32 = Color32::from_rgb(243, 248, 246);
const DIM: Color32 = Color32::from_rgb(167, 188, 193);
const MINT: Color32 = Color32::from_rgb(108, 242, 187);
const GOLD: Color32 = Color32::from_rgb(255, 190, 93);
const RED: Color32 = Color32::from_rgb(255, 116, 96);
const SECOND: u64 = HZ as u64;

pub struct Dashboard {
    player: Playback,
    gearing: Option<Calibration>,
    focus: u8,
    route: Option<track::Map>,
    circuit: Circuit,
    local: LocalFile,
    setup_error: Option<String>,
    scroll_to_car: bool,
    list_height: f32,
}

impl Default for Dashboard {
    fn default() -> Self {
        Self {
            player: Playback::default(),
            gearing: None,
            focus: 23,
            route: None,
            circuit: Circuit::Oval,
            local: LocalFile::default(),
            setup_error: None,
            scroll_to_car: true,
            list_height: 0.,
        }
    }
}

fn text(p: &Painter, at: Pos2, align: Align2, s: impl ToString, size: f32, color: Color32) {
    p.text(at, align, s, FontId::proportional(size), color);
}

fn clock(ms: u64) -> String {
    format!("{}:{:02}.{:03}", ms / 60000, ms / 1000 % 60, ms % 1000)
}

fn stamp(tick: u64) -> String {
    let s = tick / SECOND;
    format!("{:02}:{:02}", s / 60, s % 60)
}

fn button(ui: &Ui, area: Rect, label: &str, active: bool, enabled: bool) -> bool {
    let res = ui.interact(
        area,
        ui.make_persistent_id(("race_control", label)),
        if enabled {
            Sense::click()
        } else {
            Sense::hover()
        },
    );
    let p = ui.painter();
    let hovered = enabled && (res.hovered() || res.has_focus());
    p.rect_filled(
        area,
        6,
        if !enabled {
            RAIL
        } else if active {
            if hovered {
                Color32::WHITE
            } else {
                MINT
            }
        } else if hovered {
            RAIL
        } else {
            PANEL
        },
    );
    let color = if !enabled {
        Color32::from_rgb(114, 133, 144)
    } else if active {
        BG
    } else {
        TEXT
    };
    text(p, area.center(), Align2::CENTER_CENTER, label, 14., color);
    if enabled {
        res.on_hover_cursor(egui::CursorIcon::PointingHand)
            .clicked()
    } else {
        false
    }
}

impl Dashboard {
    fn select_map(&mut self, path: &std::path::Path) {
        self.stop();
        self.focus = 1;
        self.circuit = Circuit::Map;
        self.local.outlines.choose(path);
    }

    /// Always take the current selection on entry. If the garage worker
    /// is active, wait for the operator to start the race after it stops.
    pub fn enter_with_gearing(&mut self, gearing: Option<Calibration>, ready: bool) {
        self.gearing = gearing;
        if ready {
            self.start();
        } else {
            self.stop();
        }
    }

    /// Start a new race on the selected built-in circuit, even on re-entry.
    pub fn enter_layout(&mut self, id: &str, gearing: Option<Calibration>) {
        self.gearing = gearing;
        let Some(&(id, _)) = circuits::LAYOUTS.iter().find(|e| e.0 == id) else {
            self.stop();
            self.setup_error = Some("Select a known circuit.".into());
            return;
        };
        self.focus = 1;
        self.circuit = Circuit::Layout(id);
        self.start();
    }

    pub fn start(&mut self) {
        self.stop();
        // On re-entry, wait for an explicit request before reading a file.
        match self.circuit {
            Circuit::Oval => self.prepare(Ok(None)),
            Circuit::Mixed => self.prepare(ClosedCourse::mixed().map(Some)),
            Circuit::Layout(id) => {
                self.setup_error = self.local.load_layout(id, self.gearing).err();
            }
            Circuit::Local | Circuit::Map => (),
        }
    }

    fn prepare(&mut self, course: Result<Option<ClosedCourse>, String>) {
        let result = course.and_then(|course| {
            let points = course
                .as_ref()
                .map_or_else(race::outline, |c| c.outline().to_vec());
            let finish_m = course.as_ref().map_or(100., |c| c.finish_m());
            self.route = Some(track::Map::new(points, course.is_none(), finish_m)?);
            // layout_course applies the calibration before it adds the pit lane.
            let gearing = match self.circuit {
                Circuit::Layout(_) => None,
                _ => self.gearing,
            };
            self.player.start(course, gearing);
            self.scroll_to_car = true;
            Ok(())
        });
        self.setup_error = result.err();
    }

    pub fn stop(&mut self) {
        self.player.stop();
        self.local.cancel();
        self.route = None;
        self.setup_error = None;
    }

    fn poll_course(&mut self) {
        if let Some(result) = self.local.poll() {
            self.prepare(result.map(Some));
        }
    }

    pub fn show(&mut self, ctx: &egui::Context) {
        self.poll_course();
        self.player.poll(Instant::now());
        egui::CentralPanel::default()
            .frame(egui::Frame::new().fill(BG))
            .show(ctx, |ui| {
                let bounds = ui.max_rect();
                // The OS can temporarily report a small area during a resize.
                if bounds.width() < 570. || bounds.height() < 480. {
                    text(
                        ui.painter(),
                        bounds.center(),
                        Align2::CENTER_CENTER,
                        "Enlarge the window to view the race.",
                        14.,
                        TEXT,
                    );
                    return;
                }
                let margin = if bounds.width() < 790. { 12. } else { 20. };
                let body = bounds.shrink2(vec2(margin, 0.));
                let head = Rect::from_min_size(body.min, vec2(body.width(), 66.));
                self.header(ui, head);
                if self.player.current().is_none() {
                    self.empty(ui, Rect::from_min_max(head.left_bottom(), body.max));
                    return;
                }
                let bottom = Rect::from_min_max(pos2(body.left(), body.bottom() - 99.), body.max);
                self.controls(ui, bottom);
                let Some(frame) = self.player.current() else {
                    return;
                };
                let top = head.bottom();
                let height = bottom.top() - top;
                let list_width = (body.width() * 0.268).clamp(186., 325.);
                let list = Rect::from_min_size(
                    pos2(body.right() - list_width, top),
                    vec2(list_width, height),
                );
                let view = Rect::from_min_max(
                    pos2(body.left(), top),
                    pos2(list.left() - 12., bottom.top()),
                );
                let reveal = std::mem::take(&mut self.scroll_to_car) || height != self.list_height;
                self.list_height = height;
                if let Some(slot) = standings(
                    ui,
                    list,
                    frame,
                    self.focus,
                    reveal,
                    self.circuit == Circuit::Oval,
                ) {
                    self.focus = slot;
                    ctx.request_repaint();
                }
                let Some(map) = self.route.as_ref() else {
                    return;
                };
                if let Some(slot) = track::view(ui, view, map, frame, self.focus) {
                    self.focus = slot;
                    self.scroll_to_car = true;
                    ctx.request_repaint();
                }
            });
        if self.player.playing() {
            ctx.request_repaint_after(Duration::from_millis(16));
        } else if self.local.busy()
            || (self.player.active() && !self.player.latest().is_some_and(|f| f.finished))
        {
            ctx.request_repaint_after(Duration::from_millis(60));
        }
    }

    fn header(&mut self, ui: &mut Ui, r: Rect) {
        let p = ui.painter();
        let x = r.left();
        let y = r.center().y;
        for i in 0..3 {
            let x = x + 5. + i as f32 * 8.;
            p.line_segment(
                [pos2(x, y + 10.), pos2(x + 8., y - 10.)],
                Stroke::new(5_f32, MINT),
            );
        }
        let wide = r.width() >= 780.;
        let model_sixth = self.gearing.is_some_and(Calibration::uses_model_sixth);
        let gearing_label = "Gears 1–5 measured / Model 6th";
        if wide {
            text(
                p,
                pos2(x + 43., y - 8.),
                Align2::LEFT_CENTER,
                "Offline race",
                23.,
                TEXT,
            );
            text(
                p,
                pos2(x + 44., y + 13.),
                Align2::LEFT_CENTER,
                if model_sixth {
                    gearing_label
                } else if self.gearing.is_some() {
                    "Calibrated gearing"
                } else {
                    "24 cars    /    2 laps"
                },
                13.,
                DIM,
            );
        } else if model_sixth {
            // Compact windows have room below the circuit buttons.
            text(
                p,
                pos2(x + 43., y + 24.),
                Align2::LEFT_CENTER,
                gearing_label,
                12.,
                DIM,
            );
        }
        let mut left = x + match (wide, model_sixth) {
            (false, _) => 43.,
            (true, true) => 252.,
            (true, false) => 192.,
        };
        for (circuit, width) in [
            (Circuit::Oval, 60.),
            (Circuit::Mixed, 68.),
            (Circuit::Local, 86.),
            (Circuit::Map, 92.),
        ] {
            let rect = Rect::from_min_size(pos2(left, y - 16.), vec2(width, 32.));
            let selected = self.circuit == circuit;
            if button(ui, rect, circuit.label(), selected, true) && !selected {
                self.circuit = circuit;
                self.focus = if circuit == Circuit::Oval { 23 } else { 1 };
                self.start();
                ui.ctx().request_repaint();
            }
            left += width + 6.;
        }
        if crate::catalog::included() {
            let width = (r.right() - left - 76.).min(206.);
            let rect = Rect::from_min_size(pos2(left, y - 16.), vec2(width, 32.));
            if let Some(id) = self.circuit.layout_menu(ui, rect) {
                self.enter_layout(id, self.gearing);
                ui.ctx().request_repaint();
            }
            left += width + 6.;
        }
        let p = ui.painter();
        if let Some(f) = self.player.current() {
            let (label, c) = if f.finished {
                ("FINISH", MINT)
            } else if f.green_tick.is_some() {
                ("RACING", MINT)
            } else if f.tick <= 3 * SECOND {
                ("GRID", GOLD)
            } else {
                ("FORMATION", GOLD)
            };
            let right = r.right() - 85.;
            // The track view also shows the phase in compact windows.
            if right - left >= 160. {
                p.circle_filled(pos2(right - 153., y), 3.5, c);
                text(p, pos2(right - 143., y), Align2::LEFT_CENTER, label, 12., c);
            }
            if right - left >= 60. {
                text(
                    p,
                    pos2(right - 4., y),
                    Align2::RIGHT_CENTER,
                    stamp(f.tick),
                    18.,
                    TEXT,
                );
            }
        }
        if (self.player.active() || self.local.busy())
            && button(
                ui,
                Rect::from_center_size(pos2(r.right() - 33., y), vec2(66., 32.)),
                "Stop",
                false,
                true,
            )
        {
            self.stop();
            ui.ctx().request_repaint();
        }
    }

    fn load_local(&mut self, ui: &Ui) {
        self.stop();
        self.setup_error = self.local.load(self.circuit).err();
        ui.ctx().request_repaint();
    }

    fn empty(&mut self, ui: &mut Ui, r: Rect) {
        let error = self.setup_error.as_deref().or(self.player.error());
        if self.player.active() || self.local.busy() {
            let message = if self.local.busy() {
                "Reading the circuit…"
            } else {
                "Preparing the grid…"
            };
            text(
                ui.painter(),
                r.center(),
                Align2::CENTER_CENTER,
                message,
                22.,
                TEXT,
            );
            return;
        }
        if matches!(self.circuit, Circuit::Local | Circuit::Map) {
            match self.local.show(ui, r, self.circuit, error) {
                circuits::Action::Edit => {
                    self.setup_error = None;
                    self.player.stop();
                }
                circuits::Action::Load => self.load_local(ui),
                circuits::Action::None => {}
            }
            return;
        }
        let center = r.center();
        let title = if error.is_some() {
            "The simulation stopped"
        } else {
            self.circuit.title()
        };
        text(
            ui.painter(),
            center - vec2(0., 68.),
            Align2::CENTER_CENTER,
            title,
            23.,
            TEXT,
        );
        let info = Rect::from_center_size(center, vec2((r.width() - 30.).min(530.), 72.));
        let mut sub = ui.new_child(egui::UiBuilder::new().max_rect(info));
        sub.vertical_centered(|ui| {
            ui.colored_label(
                if error.is_some() { RED } else { DIM },
                error.unwrap_or("Select a circuit above or start another race here."),
            );
        });
        if button(
            ui,
            Rect::from_center_size(center + vec2(0., 55.), vec2(140., 38.)),
            "Start race",
            true,
            true,
        ) {
            self.start();
            ui.ctx().request_repaint();
        }
    }

    fn controls(&mut self, ui: &mut Ui, r: Rect) {
        let Some(now) = self.player.current() else {
            return;
        };
        let tick = now.tick;
        let ended = now.finished;
        let Some(last) = self.player.latest() else {
            return;
        };
        let end = last.tick;
        let done = last.finished;
        let green = last.green_tick;
        let passing = last.pass_tick;
        let y = r.top() + 25.;
        let bar = Rect::from_min_max(pos2(r.left(), y - 11.), pos2(r.right() - 67., y + 11.));
        let seek = ui
            .interact(bar, ui.id().with("timeline"), Sense::click_and_drag())
            .on_hover_cursor(egui::CursorIcon::PointingHand);
        let extent = if done { end } else { self.player.limit_ticks() };
        let pos = |t: u64| bar.left() + bar.width() * t as f32 / extent as f32;
        let p = ui.painter();
        p.rect_filled(
            Rect::from_min_max(pos2(bar.left(), y - 2.), pos2(bar.right(), y + 2.)),
            2,
            PANEL,
        );
        p.rect_filled(
            Rect::from_min_max(pos2(bar.left(), y - 2.), pos2(pos(end), y + 2.)),
            2,
            RAIL,
        );
        p.rect_filled(
            Rect::from_min_max(pos2(bar.left(), y - 2.), pos2(pos(tick), y + 2.)),
            2,
            MINT,
        );
        for (when, color) in [(green, MINT), (passing, GOLD)] {
            if let Some(t) = when.filter(|n| *n <= end) {
                p.line_segment(
                    [pos2(pos(t), y - 6.), pos2(pos(t), y + 6.)],
                    Stroke::new(1.5_f32, color),
                );
            }
        }
        p.circle_filled(pos2(pos(tick), y), 5.5, TEXT);
        text(
            p,
            pos2(r.right(), y),
            Align2::RIGHT_CENTER,
            if done { stamp(end) } else { "Loading".into() },
            13.,
            DIM,
        );
        if seek.clicked() || seek.dragged() {
            if let Some(mouse) = seek.interact_pointer_pos() {
                self.player.seek(
                    ((mouse.x - bar.left()) as f64 / bar.width() as f64 * extent as f64).round()
                        as u64,
                );
                ui.ctx().request_repaint();
            }
        }
        let small = r.width() < 695.;
        let mut x = r.left();
        let mut next = |width: f32| {
            let rect = Rect::from_min_size(pos2(x, r.bottom() - 54.), vec2(width, 36.));
            x += width + if small { 4. } else { 7. };
            rect
        };
        let name = if ended {
            "Replay"
        } else if self.player.playing() {
            "Pause"
        } else {
            "Play"
        };
        if button(ui, next(if small { 72. } else { 94. }), name, true, true)
            || ui.input(|i| {
                i.focused
                    && i.events.iter().any(|e| {
                        matches!(
                            e,
                            egui::Event::Key {
                                key: egui::Key::Space,
                                pressed: true,
                                repeat: false,
                                ..
                            }
                        )
                    })
            }) && !ui.memory(|m| m.focused().is_some())
        {
            self.player.toggle();
            ui.ctx().request_repaint();
        }
        for speed in [1, 4, 16] {
            if button(
                ui,
                next(if small { 38. } else { 46. }),
                &format!("{speed}×"),
                self.player.rate == f64::from(speed),
                true,
            ) {
                self.player.rate = f64::from(speed);
                ui.ctx().request_repaint();
            }
        }
        let w = if small { 56. } else { 76. };
        if self.circuit == Circuit::Map {
            let width = (r.right() - 3. * (w + 5.) - x - 10.).min(360.);
            let menu = Rect::from_min_size(pos2(x + 5., r.bottom() - 54.), vec2(width, 36.));
            if self.local.outlines.menu(ui, menu) {
                self.load_local(ui);
                return;
            }
        }
        for (i, (label, target)) in [
            ("Finish", done.then_some(end)),
            ("Pass", passing),
            ("Green", green),
            ("Grid", Some(0)),
        ]
        .into_iter()
        .filter(|(label, _)| *label != "Pass" || self.circuit == Circuit::Oval)
        .enumerate()
        {
            let area = Rect::from_min_size(
                pos2(r.right() - (1 + i) as f32 * (w + 5.) + 5., r.bottom() - 54.),
                vec2(w, 36.),
            );
            if button(ui, area, label, false, target.is_some()) {
                if let Some(t) = target {
                    self.player.seek(t);
                    if label == "Pass" {
                        self.focus = 23;
                    }
                    self.scroll_to_car = true;
                    ui.ctx().request_repaint();
                }
            }
        }
    }
}

impl eframe::App for Dashboard {
    fn update(&mut self, ctx: &egui::Context, _: &mut eframe::Frame) {
        self.show(ctx);
    }
}

fn standings(
    ui: &mut Ui,
    area: Rect,
    frame: &Frame,
    focus: u8,
    reveal: bool,
    oval: bool,
) -> Option<u8> {
    let p = ui.painter_at(area);
    p.rect_filled(area, 12, PANEL);
    let x = area.left() + 12.;
    let y = area.top() + 20.;
    let wide = area.width() >= 254.;
    let end = area.right() - 16.;
    let label = if frame.finished {
        "RESULTS"
    } else {
        "RUNNING ORDER"
    };
    text(&p, pos2(x, y), Align2::LEFT_CENTER, label, 12., TEXT);
    text(&p, pos2(end, y), Align2::RIGHT_CENTER, "24", 13., MINT);
    let y = y + 24.;
    for (dx, s) in [(0., "Pos"), (38., "Car")] {
        text(&p, pos2(x + dx, y), Align2::LEFT_CENTER, s, 12., DIM);
    }
    if wide {
        text(
            &p,
            pos2(end - 89., y),
            Align2::RIGHT_CENTER,
            "km/h",
            12.,
            DIM,
        );
    }
    text(
        &p,
        pos2(end, y),
        Align2::RIGHT_CENTER,
        if frame.finished {
            "Race time"
        } else {
            "Best lap"
        },
        12.,
        DIM,
    );
    let list = Rect::from_min_max(area.min + vec2(6., 58.), area.max - vec2(5., 6.));
    let mut child = ui.new_child(egui::UiBuilder::new().max_rect(list));
    child.set_clip_rect(list);
    child.spacing_mut().item_spacing.y = 0.;
    let mut follow = None;
    let height = (list.height() / 24.).clamp(19., 38.);
    egui::ScrollArea::vertical()
        .id_salt("race-order")
        .auto_shrink([false, false])
        .show(&mut child, |ui| {
            for (index, car) in frame.cars.iter().enumerate() {
                let (row, _) =
                    ui.allocate_exact_size(vec2(ui.available_width(), height), Sense::hover());
                let res = ui
                    .interact(row, ui.id().with(("driver", car.slot)), Sense::click())
                    .on_hover_cursor(egui::CursorIcon::PointingHand);
                let active = focus == car.slot;
                if active && reveal {
                    res.scroll_to_me(Some(egui::Align::Center));
                }
                if res.clicked() {
                    follow = Some(car.slot);
                }
                let p = ui.painter();
                if active || res.hovered() || res.has_focus() {
                    p.rect_filled(
                        row,
                        4,
                        if active {
                            Color32::from_rgb(35, 78, 70)
                        } else {
                            RAIL
                        },
                    );
                }
                let y = row.center().y;
                let color = if active {
                    MINT
                } else if oval && car.slot == 21 {
                    GOLD
                } else {
                    TEXT
                };
                text(
                    p,
                    pos2(x + 16., y),
                    Align2::RIGHT_CENTER,
                    index + 1,
                    13.,
                    if active { MINT } else { DIM },
                );
                text(
                    p,
                    pos2(x + 38., y),
                    Align2::LEFT_CENTER,
                    format!("#{}", car.slot),
                    14.,
                    color,
                );
                if wide {
                    text(
                        p,
                        pos2(end - 89., y),
                        Align2::RIGHT_CENTER,
                        format!("{:.0}", car.speed_mps * 3.6),
                        13.,
                        DIM,
                    );
                }
                let time = if frame.finished {
                    car.finish_ms
                } else {
                    car.laps_ms.into_iter().flatten().min()
                };
                let value = time.map(clock).unwrap_or_else(|| "–".to_string());
                text(
                    p,
                    pos2(end, y),
                    Align2::RIGHT_CENTER,
                    value,
                    13.,
                    if time.is_some() { color } else { DIM },
                );
            }
        });
    follow
}

/// Accept only the optional `--map PATH` after the mode switch.
pub fn run_cli(
    test: bool,
    mut args: impl Iterator<Item = std::ffi::OsString>,
) -> eframe::Result<()> {
    let map = if let Some(flag) = args.next() {
        let Some(path) = args.next().map(std::path::PathBuf::from) else {
            std::process::exit(2);
        };
        if flag != "--map" || args.next().is_some() || !outlines::is_map(&path) {
            std::process::exit(2);
        }
        Some(path)
    } else {
        None
    };
    if test {
        if map.as_deref().map_or_else(self_test, check_map).is_err() {
            std::process::exit(1);
        }
        return Ok(());
    }
    run_with_map(map)
}

pub fn run() -> eframe::Result<()> {
    run_with_map(None)
}

/// Select the file and its folder. Wait for Start race to read the data.
pub fn run_with_map(map: Option<std::path::PathBuf>) -> eframe::Result<()> {
    eframe::run_native(
        "Server Bots | Offline race",
        crate::native_options([1120., 732.]),
        Box::new(move |cc| {
            cc.egui_ctx.set_visuals(egui::Visuals::light());
            let mut dashboard = Dashboard::default();
            if let Some(path) = map {
                dashboard.select_map(&path);
            } else {
                dashboard.start();
            }
            Ok(Box::new(dashboard))
        }),
    )
}

pub fn self_test() -> Result<(), String> {
    check_gearing(None, None)
}

/// Check the same transmission as the circuit session before connecting.
pub fn check_gearing(
    gearing: Option<Calibration>,
    map: Option<&std::path::Path>,
) -> Result<(), String> {
    let mut view = Dashboard {
        gearing,
        ..Default::default()
    };
    if let Some(path) = map {
        view.select_map(path);
        view.local.load(view.circuit)?;
        return check_race(&mut view, Duration::from_secs(600));
    }
    for circuit in [Circuit::Oval, Circuit::Mixed] {
        view.circuit = circuit;
        view.start();
        check_race(&mut view, Duration::from_secs(120))?;
        view.stop();
    }
    Ok(())
}

pub fn check_map(path: &std::path::Path) -> Result<(), String> {
    check_gearing(None, Some(path))
}

fn check_race(view: &mut Dashboard, timeout: Duration) -> Result<(), String> {
    let start = Instant::now();
    loop {
        if let Some(result) = view.local.poll() {
            view.prepare(result.map(Some));
        }
        view.player.poll(Instant::now());
        if let Some(msg) = view.setup_error.as_deref().or(view.player.error()) {
            return Err(msg.to_owned());
        }
        if view.player.latest().is_some_and(|f| f.finished) {
            return check_playback(&mut view.player, view.circuit);
        }
        if start.elapsed() > timeout {
            return Err("The local worker timed out.".into());
        }
        std::thread::sleep(Duration::from_millis(10));
    }
}

fn check_playback(player: &mut Playback, circuit: Circuit) -> Result<(), String> {
    player.seek(0);
    if !player
        .current()
        .is_some_and(|f| f.tick == 0 && f.cars.iter().all(|c| c.laps_ms == [None; 2]))
    {
        return Err("Invalid grid.".into());
    }
    let green = player
        .latest()
        .and_then(|f| f.green_tick)
        .ok_or("Missing green signal.")?;
    player.seek(green);
    if !player.current().is_some_and(|f| {
        f.tick == green
            && f.cars
                .iter()
                .all(|c| (69.8..=70.).contains(&(3.6 * c.speed_mps)))
    }) {
        return Err("Invalid formation speed.".into());
    }
    player.seek(u64::MAX);
    let finish = player.current().ok_or("No race result.")?;
    if !finish.finished
        || finish.pass_tick.is_some() != (circuit == Circuit::Oval)
        || finish
            .cars
            .iter()
            .any(|c| c.finish_ms.is_none() || c.laps_ms.contains(&None))
    {
        return Err("Incomplete race.".into());
    }
    Ok(())
}
