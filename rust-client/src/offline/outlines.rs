//! List sibling file names only when the user selects a track map.
use super::{MINT, PANEL, RAIL, TEXT};
use eframe::egui::{self, Rect, Ui};
use std::{
    ffi::OsString,
    fs,
    path::{Path, PathBuf},
};

#[derive(Default)]
pub(super) struct Outlines {
    folder: PathBuf,
    names: Vec<OsString>,
    selected: usize,
}

pub(super) fn is_map(path: &Path) -> bool {
    path.extension()
        .is_some_and(|s| s.eq_ignore_ascii_case("json"))
        || super::circuits::is_racing_line(path)
}

impl Outlines {
    pub(super) fn choose(&mut self, path: &Path) {
        let (Some(folder), Some(selected)) = (path.parent(), path.file_name()) else {
            return;
        };
        // Keep the selected file available even if we cannot list the folder.
        let mut names = vec![selected.to_owned()];
        let folder = if folder.as_os_str().is_empty() {
            Path::new(".")
        } else {
            folder
        };
        if let Ok(entries) = fs::read_dir(folder) {
            // Bound the work in the file picker, even in a large folder.
            for entry in entries.take(4096).flatten() {
                let name = entry.file_name();
                let lower = name.to_string_lossy().to_ascii_lowercase();
                if name != selected
                    && is_map(Path::new(&name))
                    && !lower.ends_with("-segments.json")
                    && !lower.ends_with("-markers.json")
                    && !lower.ends_with(".private.lane.json")
                    && entry.file_type().is_ok_and(|kind| kind.is_file())
                {
                    // A command line can use different uppercase letters
                    // for the selected file on a case-insensitive volume.
                    if name.eq_ignore_ascii_case(selected)
                        && fs::canonicalize(path).is_ok_and(|chosen| {
                            fs::canonicalize(entry.path()).is_ok_and(|sibling| sibling == chosen)
                        })
                    {
                        continue;
                    }
                    names.push(name);
                }
            }
        }
        names.sort_by_cached_key(|name| name.to_string_lossy().to_lowercase());
        self.selected = names.iter().position(|s| s == selected).unwrap();
        self.folder = folder.to_path_buf();
        self.names = names;
    }

    pub(super) fn path(&self) -> Option<PathBuf> {
        self.names.get(self.selected).map(|s| self.folder.join(s))
    }

    pub(super) fn is_empty(&self) -> bool {
        self.names.is_empty()
    }

    pub(super) fn menu(&mut self, ui: &mut Ui, area: Rect) -> bool {
        let Some(name) = self.names.get(self.selected) else {
            return false;
        };
        let mut child = ui.new_child(egui::UiBuilder::new().max_rect(area));
        *child.visuals_mut() = egui::Visuals::dark();
        child.visuals_mut().override_text_color = Some(TEXT);
        child.visuals_mut().widgets.inactive.weak_bg_fill = PANEL;
        child.visuals_mut().widgets.inactive.bg_stroke = egui::Stroke::new(1_f32, RAIL);
        child.visuals_mut().widgets.hovered.fg_stroke.color = MINT;
        child.spacing_mut().interact_size.y = area.height();
        child.spacing_mut().button_padding = egui::vec2(10., 9.);
        let before = self.selected;
        egui::ComboBox::from_id_salt("track-outline")
            .selected_text(name.to_string_lossy())
            .width(area.width())
            .height(180.)
            .truncate()
            .show_ui(&mut child, |ui| {
                // The popup is a separate area with the launcher's theme.
                *ui.visuals_mut() = egui::Visuals::dark();
                ui.set_width(area.width() - 20.);
                ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Truncate);
                for (index, name) in self.names.iter().enumerate() {
                    ui.selectable_value(&mut self.selected, index, name.to_string_lossy())
                        .on_hover_text(name.to_string_lossy());
                }
            });
        before != self.selected
    }
}

#[test]
fn an_alternate_spelling_of_one_file_does_not_add_a_second_choice() {
    let root = std::env::temp_dir().join(format!("outline-case-{}", std::process::id()));
    fs::create_dir(&root).unwrap();
    let file = root.join("Example.json");
    let other = root.join("example.JSON");
    fs::write(&file, b"{}").unwrap();
    let mut menu = Outlines::default();
    let same_file = other.is_file();
    if !same_file {
        fs::write(&other, b"{}").unwrap();
    }
    menu.choose(&other);
    assert_eq!(menu.names.len(), if same_file { 1 } else { 2 });
    assert_eq!(menu.path().unwrap(), other);
    fs::remove_dir_all(root).unwrap();
}
