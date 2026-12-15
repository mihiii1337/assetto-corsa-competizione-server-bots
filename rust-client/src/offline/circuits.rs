//! Select a test circuit. Only a request to start a local race reads a file.
use super::{button, text, BG, DIM, MINT, PANEL, RAIL, RED, TEXT};
use eframe::egui::{self, pos2, vec2, Align2, Rect, Ui};
use server_bots_sim::{race::ClosedCourse, trajectory};
use std::{
    fs::File,
    io::Read,
    path::{Path, PathBuf},
    thread::{self, JoinHandle},
};

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Circuit {
    Oval,
    Mixed,
    Local,
}

impl Circuit {
    pub(super) fn label(self) -> &'static str {
        match self {
            Self::Oval => "Oval",
            Self::Mixed => "Mixed",
            Self::Local => "Local CSV",
        }
    }

    pub(super) fn title(self) -> &'static str {
        match self {
            Self::Oval => "Oval circuit",
            Self::Mixed => "Mixed circuit",
            Self::Local => "Use a local circuit",
        }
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
    job: Option<JoinHandle<Result<ClosedCourse, String>>>,
}

impl Default for LocalFile {
    fn default() -> Self {
        Self {
            path: None,
            crossing: "640".into(),
            job: None,
        }
    }
}

const BYTE_LIMIT: u64 = 24 * 1024 * 1024;
const SAMPLE_LIMIT: usize = 400_000;

fn read_course(path: &Path, crossing: f64) -> Result<ClosedCourse, String> {
    let file = File::open(path).map_err(|_| "Cannot open the file. Select a position CSV file.")?;
    read_positions(file, crossing)
}

fn read_positions(file: impl Read, crossing: f64) -> Result<ClosedCourse, String> {
    let mut csv = String::new();
    file.take(BYTE_LIMIT + 1)
        .read_to_string(&mut csv)
        .map_err(|_| "Cannot read the file. Use a UTF-8 CSV file.")?;
    if csv.len() as u64 > BYTE_LIMIT || csv.lines().count() > SAMPLE_LIMIT + 1 {
        return Err("Use a file of at most 24 MiB and 400,000 positions.".into());
    }
    let points = trajectory::positions(&csv)?;
    ClosedCourse::from_recording(&points, crossing)
}

#[test]
fn reject_unreadable_or_oversize_recordings_before_route_extraction() {
    assert!(matches!(read_positions(&[255u8][..],640.),Err(e) if e.contains("UTF-8")));
    for file in [
        std::io::repeat(b'x').take(BYTE_LIMIT + 1),
        std::io::repeat(b'\n').take(SAMPLE_LIMIT as u64 + 2),
    ] {
        assert!(matches!(read_positions(file,640.),Err(e) if e.contains("400,000")));
    }
}

impl LocalFile {
    pub(super) fn load(&mut self) -> Result<(), String> {
        let path = self.path.clone().ok_or("Select a CSV file first.")?;
        let crossing = self
            .crossing
            .trim()
            .replace(',', ".")
            .parse::<f64>()
            .ok()
            .filter(|v| (10.0..=100_000.).contains(v))
            .ok_or("Enter the distance in metres from the start of the file. Use at least 10 m.")?;
        self.job = Some(
            thread::Builder::new()
                .name("offline-circuit".into())
                .spawn(move || read_course(&path, crossing))
                .map_err(|_| "Cannot start the circuit reader.")?,
        );
        Ok(())
    }

    pub(super) fn busy(&self) -> bool {
        self.job.is_some()
    }

    pub(super) fn cancel(&mut self) {
        // Leave a pending file read on its own thread. No previous job
        // can publish a route after the user changes the circuit.
        self.job = None;
    }

    pub(super) fn poll(&mut self) -> Option<Result<ClosedCourse, String>> {
        if !self.job.as_ref()?.is_finished() {
            return None;
        }
        Some(
            self.job
                .take()?
                .join()
                .unwrap_or_else(|_| Err("Cannot prepare the circuit.".into())),
        )
    }

    pub(super) fn show(&mut self, ui: &mut Ui, area: Rect, error: Option<&str>) -> Action {
        let center = area.center() - vec2(0., 12.);
        let panel = Rect::from_center_size(center, vec2(area.width().min(580.), 350.));
        let p = ui.painter_at(panel);
        p.rect_filled(panel, 12, PANEL);
        let inner = panel.shrink(24.);
        let at = |dy: f32| inner.left_top() + vec2(0., dy);
        text(
            &p,
            at(10.),
            Align2::LEFT_CENTER,
            Circuit::Local.title(),
            22.,
            TEXT,
        );
        text(
            &p,
            at(42.),
            Align2::LEFT_CENTER,
            "Use a 400 Hz position file. The cars drive the route at their own speed.",
            14.,
            DIM,
        );
        text(
            &p,
            at(65.),
            Align2::LEFT_CENTER,
            "tick,x_m,y_m,z_m",
            14.,
            MINT,
        );
        let mut result = Action::None;
        let choose = Rect::from_min_size(at(91.), vec2(118., 34.));
        p.rect_filled(choose.expand(1.), 6, RAIL);
        if button(ui, choose, "Choose CSV", false, true) {
            if let Some(path) = rfd::FileDialog::new()
                .add_filter("Position CSV", &["csv"])
                .pick_file()
            {
                self.path = Some(path);
                result = Action::Edit;
            }
        }
        let file = self
            .path
            .as_ref()
            .and_then(|p| p.file_name())
            .and_then(|s| s.to_str())
            .unwrap_or("No file selected");
        let name_rect = Rect::from_min_max(
            choose.right_top() + vec2(12., 0.),
            pos2(inner.right(), choose.bottom()),
        );
        ui.put(
            name_rect,
            egui::Label::new(egui::RichText::new(file).size(14.).color(TEXT)).truncate(),
        );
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
        text(
            &p,
            at(196.),
            Align2::LEFT_CENTER,
            "Enter the distance to a point on a straight that you cross twice.",
            14.,
            DIM,
        );
        let note = Rect::from_min_size(at(220.), vec2(inner.width(), 42.));
        let mut child = ui.new_child(egui::UiBuilder::new().max_rect(note));
        child.set_clip_rect(note);
        child.colored_label(
            if error.is_some() { RED } else { DIM },
            error.unwrap_or("Include 10 m before the first crossing and 10 m after the second."),
        );
        let start = Rect::from_min_size(inner.right_bottom() - vec2(130., 36.), vec2(130., 36.));
        let ready = self.path.is_some();
        if button(ui, start, "Start race", true, ready)
            || ready && input.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter))
        {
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
