//! Select a test circuit. Only a request to start a local race reads a file.
#[path = "../../../track_outline.rs"]
mod track_outline;

use super::{button, outlines::Outlines, text, BG, DIM, MINT, PANEL, RAIL, RED, TEXT};
use eframe::egui::{self, pos2, vec2, Align2, Rect, Ui};
use server_bots_sim::{race::ClosedCourse, trajectory};
use std::{
    fs::File,
    io::Read,
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, LazyLock,
    },
    thread::{self, JoinHandle},
};

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Circuit {
    Oval,
    Mixed,
    Local,
    Map,
    Layout(&'static str),
}

/// Use the same display names in the launcher and the offline viewer.
pub fn layout_name(id: &str) -> String {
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

pub(super) static LAYOUTS: LazyLock<Vec<(&'static str, String)>> = LazyLock::new(|| {
    let mut layouts: Vec<_> = misano_bridge::independent::circuit_files()
        .iter()
        .map(|&(id, _)| (id, layout_name(id)))
        .collect();
    layouts.sort_by(|a, b| a.1.cmp(&b.1));
    layouts
});

pub(super) fn is_racing_line(path: &Path) -> bool {
    track_outline::line_name(path).is_some()
}

impl Circuit {
    pub(super) fn label(self) -> &'static str {
        match self {
            Self::Oval => "Oval",
            Self::Mixed => "Mixed",
            Self::Local => "Local CSV",
            Self::Map => "Track map",
            Self::Layout(id) => LAYOUTS
                .iter()
                .find(|e| e.0 == id)
                .map_or("Circuits", |e| e.1.as_str()),
        }
    }

    pub(super) fn title(self) -> &'static str {
        match self {
            Self::Oval => "Oval circuit",
            Self::Mixed => "Mixed circuit",
            Self::Local => "Use a local circuit",
            Self::Map => "Use a track outline",
            Self::Layout(_) => self.label(),
        }
    }

    pub(super) fn layout_menu(self, ui: &mut Ui, area: Rect) -> Option<&'static str> {
        let mut child = ui.new_child(egui::UiBuilder::new().max_rect(area));
        *child.visuals_mut() = egui::Visuals::dark();
        let active = matches!(self, Self::Layout(_));
        child.visuals_mut().override_text_color = Some(if active { MINT } else { TEXT });
        child.visuals_mut().widgets.inactive.weak_bg_fill = PANEL;
        child.visuals_mut().widgets.inactive.bg_stroke =
            egui::Stroke::new(1_f32, if active { MINT } else { RAIL });
        child.spacing_mut().interact_size.y = area.height();
        child.spacing_mut().button_padding = vec2(9., 6.);
        let label = if active { self.label() } else { "Circuits" };
        let mut next = None;
        egui::ComboBox::from_id_salt("built-in-circuits")
            .selected_text(label)
            .width(area.width())
            .height(300.)
            .truncate()
            .show_ui(&mut child, |ui| {
                *ui.visuals_mut() = egui::Visuals::dark();
                ui.set_width(205.);
                for (id, name) in LAYOUTS.iter() {
                    let selected = Self::Layout(id) == self;
                    if ui.selectable_label(selected, name).clicked() {
                        next = Some(*id);
                    }
                }
            })
            .response
            .on_hover_text(if active {
                label
            } else {
                "Select a built-in circuit"
            });
        next
    }
}

pub(super) enum Action {
    None,
    Edit,
    Load,
}

pub(super) struct LocalFile {
    pub(super) path: Option<PathBuf>,
    pub(super) crossing: String,
    pub(super) outlines: Outlines,
    job: Option<Import>,
}

struct Import {
    cancel: Arc<AtomicBool>,
    worker: JoinHandle<Result<ClosedCourse, String>>,
}

impl Default for LocalFile {
    fn default() -> Self {
        Self {
            path: None,
            crossing: "640".into(),
            outlines: Outlines::default(),
            job: None,
        }
    }
}

const BYTE_LIMIT: usize = 24 * 1024 * 1024;
const SAMPLE_LIMIT: usize = 400_000;

fn check(cancel: &AtomicBool) -> Result<(), String> {
    if cancel.load(Ordering::Relaxed) {
        return Err("Import cancelled.".into());
    }
    Ok(())
}

fn read_course(
    path: &Path,
    crossing: Option<f64>,
    cancel: &AtomicBool,
) -> Result<ClosedCourse, String> {
    check(cancel)?;
    match crossing {
        Some(distance) => {
            let file =
                File::open(path).map_err(|_| "Cannot open the file. Select another file.")?;
            read_positions(file, distance, cancel)
        }
        None if super::outlines::is_map(path) => track_outline::open(path, None),
        None => Err("Select a JSON outline or a file named <track>-raceline.csv. Use Local CSV for a 400 Hz recording.".into()),
    }
}

fn read_positions(
    mut file: impl Read,
    crossing: f64,
    cancel: &AtomicBool,
) -> Result<ClosedCourse, String> {
    const SIZE_ERROR: &str = "Use a file of at most 24 MiB and 400,000 positions.";
    let mut data = Vec::new();
    let mut chunk = [0u8; 64 * 1024];
    loop {
        check(cancel)?;
        let n = file
            .read(&mut chunk)
            .map_err(|_| "Cannot read the position file.")?;
        if n == 0 {
            break;
        }
        if data.len() + n > BYTE_LIMIT {
            return Err(SIZE_ERROR.into());
        }
        data.extend_from_slice(&chunk[..n]);
    }
    check(cancel)?;
    let csv = std::str::from_utf8(&data).map_err(|_| "Use a UTF-8 CSV file.")?;
    if csv.lines().nth(SAMPLE_LIMIT + 1).is_some() {
        return Err(SIZE_ERROR.into());
    }
    check(cancel)?;
    let points = trajectory::positions(csv)?;
    check(cancel)?;
    ClosedCourse::from_recording(&points, crossing)
}

#[test]
fn stop_during_a_read_prevents_another_read_or_parsing() {
    struct SlowFile<'a>(&'a AtomicBool);
    impl Read for SlowFile<'_> {
        fn read(&mut self, bytes: &mut [u8]) -> std::io::Result<usize> {
            assert!(
                !self.0.swap(true, Ordering::Relaxed),
                "read after cancellation"
            );
            bytes[0] = 255;
            Ok(1)
        }
    }
    let flag = AtomicBool::new(false);
    assert_eq!(
        read_positions(SlowFile(&flag), 640., &flag)
            .err()
            .as_deref(),
        Some("Import cancelled.")
    );
}

#[test]
fn reject_unreadable_or_oversize_recordings_before_route_extraction() {
    let flag = AtomicBool::new(false);
    assert!(matches!(read_positions(&[255u8][..],640.,&flag),Err(e) if e.contains("UTF-8")));
    for file in [
        std::io::repeat(b'x').take(BYTE_LIMIT as u64 + 1),
        std::io::repeat(b'\n').take(SAMPLE_LIMIT as u64 + 2),
    ] {
        assert!(matches!(read_positions(file,640.,&flag),Err(e) if e.contains("400,000")));
    }
}

impl LocalFile {
    fn crossing_distance(&self) -> Result<f64, String> {
        self.crossing
            .trim()
            .replace(',', ".")
            .parse::<f64>()
            .ok()
            .filter(|v| (10.0..=100_000.).contains(v))
            .ok_or_else(|| "Enter a crossing distance between 10 and 100,000 m.".into())
    }

    pub(super) fn load(&mut self, circuit: Circuit) -> Result<(), String> {
        let (path, crossing) = match circuit {
            Circuit::Map => (
                self.outlines.path().ok_or("Select a track map first.")?,
                None,
            ),
            Circuit::Local => (
                self.path.clone().ok_or("Select a CSV file first.")?,
                Some(self.crossing_distance()?),
            ),
            _ => return Err("Select a local circuit.".into()),
        };
        self.spawn(move |flag| read_course(&path, crossing, flag))
    }

    pub(super) fn load_layout(
        &mut self,
        id: &'static str,
        gearing: Option<super::Calibration>,
    ) -> Result<(), String> {
        if !crate::catalog::included() {
            return Err("This build has no built-in circuits.".into());
        }
        self.spawn(move |flag| {
            check(flag)?;
            let bytes = crate::catalog::layout(id).map_err(|e| e.to_string())?;
            check(flag)?;
            misano_bridge::independent::layout_course(id, &bytes, gearing)
                .map_err(|e| e.to_string())
        })
    }

    fn spawn(
        &mut self,
        read: impl FnOnce(&AtomicBool) -> Result<ClosedCourse, String> + Send + 'static,
    ) -> Result<(), String> {
        self.cancel();
        let cancel = Arc::new(AtomicBool::new(false));
        let flag = Arc::clone(&cancel);
        let worker = thread::Builder::new()
            .name("offline-circuit".into())
            .spawn(move || read(&flag))
            .map_err(|_| "Cannot start the circuit reader.")?;
        self.job = Some(Import { cancel, worker });
        Ok(())
    }

    pub(super) fn busy(&self) -> bool {
        self.job.is_some()
    }

    pub(super) fn cancel(&mut self) {
        // Do not block the viewer on an OS read. The CSV reader checks
        // the flag between chunks. Discard any late result from either reader.
        if let Some(job) = self.job.take() {
            job.cancel.store(true, Ordering::Relaxed);
        }
    }

    pub(super) fn poll(&mut self) -> Option<Result<ClosedCourse, String>> {
        if !self.job.as_ref()?.worker.is_finished() {
            return None;
        }
        Some(
            self.job
                .take()?
                .worker
                .join()
                .unwrap_or_else(|_| Err("Cannot prepare the circuit.".into())),
        )
    }

    pub(super) fn show(
        &mut self,
        ui: &mut Ui,
        area: Rect,
        circuit: Circuit,
        error: Option<&str>,
    ) -> Action {
        let map = circuit == Circuit::Map;
        let center = area.center() - vec2(0., 12.);
        let panel = Rect::from_center_size(center, vec2(area.width().min(580.), 350.));
        let p = ui.painter_at(panel);
        p.rect_filled(panel, 12, PANEL);
        let inner = panel.shrink(24.);
        let at = |dy: f32| inner.left_top() + vec2(0., dy);
        text(&p, at(10.), Align2::LEFT_CENTER, circuit.title(), 22., TEXT);
        text(
            &p,
            at(42.),
            Align2::LEFT_CENTER,
            if map {
                "Use one lap in metres. Select a JSON outline or <track>-raceline.csv."
            } else {
                "Use a 400 Hz position file. The cars drive the route at their own speed."
            },
            14.,
            DIM,
        );
        text(
            &p,
            at(65.),
            Align2::LEFT_CENTER,
            if map {
                "For height, add <track>-positions.csv beside the racing line."
            } else {
                "tick,x_m,y_m,z_m"
            },
            14.,
            MINT,
        );
        let mut result = Action::None;
        let choose = Rect::from_min_size(at(91.), vec2(118., 34.));
        p.rect_filled(choose.expand(1.), 6, RAIL);
        let (label, filter, extensions): (_, _, &[&str]) = if map {
            ("Choose map", "Track outline", &["json", "csv"])
        } else {
            ("Choose CSV", "Position CSV", &["csv"])
        };
        if button(ui, choose, label, false, true) {
            if let Some(path) = rfd::FileDialog::new()
                .add_filter(filter, extensions)
                .pick_file()
            {
                if map {
                    self.outlines.choose(&path);
                } else {
                    self.path = Some(path);
                }
                result = Action::Edit;
            }
        }
        let name_rect = Rect::from_min_max(
            choose.right_top() + vec2(12., 0.),
            pos2(inner.right(), choose.bottom()),
        );
        let ready = if map {
            !self.outlines.is_empty()
        } else {
            self.path.is_some()
        };
        if map && ready {
            if self.outlines.menu(ui, name_rect) {
                result = Action::Edit;
            }
        } else {
            let file = self
                .path
                .as_ref()
                .filter(|_| !map)
                .and_then(|p| p.file_name())
                .and_then(|s| s.to_str())
                .unwrap_or("No file selected");
            ui.put(
                name_rect,
                egui::Label::new(egui::RichText::new(file).size(14.).color(TEXT)).truncate(),
            );
        }
        let mut enter = false;
        if map {
            text(
                &p,
                at(161.),
                Align2::LEFT_CENTER,
                "Switch tracks",
                14.,
                TEXT,
            );
            text(
                &p,
                at(186.),
                Align2::LEFT_CENTER,
                "Keep <track>-segments.json beside the racing line for sector positions.",
                14.,
                DIM,
            );
            text(
                &p,
                at(207.),
                Align2::LEFT_CENTER,
                "During a race, use the list beside the speed controls to start a new race.",
                14.,
                DIM,
            );
        } else {
            text(
                &p,
                at(161.),
                Align2::LEFT_CENTER,
                "First crossing (m)",
                14.,
                TEXT,
            );
            let mut edit = ui.new_child(egui::UiBuilder::new().max_rect(Rect::from_min_size(
                at(145.) + vec2(140., 0.),
                vec2(104., 32.),
            )));
            edit.visuals_mut().override_text_color = Some(TEXT);
            edit.visuals_mut().extreme_bg_color = BG;
            let input = edit.add(
                egui::TextEdit::singleline(&mut self.crossing)
                    .desired_width(86.)
                    .char_limit(16)
                    .margin(egui::Margin::symmetric(8, 7))
                    .text_color(TEXT),
            );
            if input.changed() {
                result = Action::Edit;
            }
            enter = input.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
            text(
                &p,
                at(196.),
                Align2::LEFT_CENTER,
                "Enter the distance to a point on a straight that you cross twice.",
                14.,
                DIM,
            );
        }
        let note = Rect::from_min_size(at(220.), vec2(inner.width(), 42.));
        let mut child = ui.new_child(egui::UiBuilder::new().max_rect(note));
        child.set_clip_rect(note);
        child.colored_label(
            if error.is_some() { RED } else { DIM },
            error.unwrap_or(if map {
                ""
            } else {
                "Include 10 m before the first crossing and 10 m after the second."
            }),
        );
        let start = Rect::from_min_size(inner.right_bottom() - vec2(130., 36.), vec2(130., 36.));
        if button(ui, start, "Start race", true, ready) || ready && enter {
            result = Action::Load;
        }
        text(
            &p,
            at(284.),
            Align2::LEFT_CENTER,
            "24 cars    /    1 formation lap    /    2 timed laps",
            13.,
            DIM,
        );
        result
    }
}
