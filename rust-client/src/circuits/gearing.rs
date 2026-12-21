//! Keep the ratios, the source of sixth gear and optional shift and braking estimates in memory.
//! Never save the source path.
use super::*;
use std::io::Read;

const MAX_BYTES: u64 = 128 * 1024 * 1024;
const TOO_LARGE: &str = "the recording exceeds 128 MiB";

fn read_limited(input: impl Read, limit: u64) -> io::Result<Vec<u8>> {
    // Check the stream as well as the file size. The file can grow after selection.
    let mut bytes = Vec::new();
    input.take(limit + 1).read_to_end(&mut bytes)?;
    if bytes.len() as u64 > limit {
        return Err(io::Error::other(TOO_LARGE));
    }
    Ok(bytes)
}

pub(crate) fn load(path: &Path, stop: &AtomicBool) -> io::Result<Calibration> {
    if !path
        .extension()
        .is_some_and(|ext| ext.eq_ignore_ascii_case("ld"))
    {
        return Err(io::Error::other("expected a MoTeC .ld file"));
    }
    let file = fs::File::open(path)?;
    let info = file.metadata()?;
    if !info.is_file() {
        return Err(io::Error::other("expected a local file"));
    }
    if info.len() > MAX_BYTES {
        return Err(io::Error::other(TOO_LARGE));
    }
    let bytes = read_limited(file, MAX_BYTES)?;
    if stop.load(Ordering::Relaxed) {
        return Err(io::ErrorKind::Interrupted.into());
    }
    Calibration::read_ld(&bytes)
        .map(|(_, fit)| fit)
        .map_err(io::Error::other)
}

impl Panel {
    pub(super) fn loading_gearing(&self) -> bool {
        self.task.as_ref().is_some_and(|t| t.kind == Kind::Gearing)
    }

    pub(super) fn load_gearing(&mut self, path: PathBuf) -> io::Result<()> {
        self.walls = None;
        self.task = Some(Task::spawn(Kind::Gearing, move |stop, _| {
            load(&path, stop)
                .map(Outcome::Gearing)
                .map_err(|e| io::Error::other(format!("Cannot load gearing ({e}).")))
        })?);
        self.error = false;
        self.message.clear();
        Ok(())
    }

    pub(super) fn gearing_controls(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            if self.loading_gearing() {
                ui.spinner();
                caption(ui, "Loading gearing…");
            } else if !self.running() {
                if smallbtn(ui, "Load gearing…") {
                    if let Some(path) = rfd::FileDialog::new()
                        .add_filter("MoTeC recording", &["ld"])
                        .pick_file()
                    {
                        if let Err(e) = self.load_gearing(path) {
                            self.message = e.to_string();
                            self.error = true;
                        }
                    }
                }
                if !self.running() && self.gearing.is_some() && smallbtn(ui, "Use model default") {
                    self.walls = None;
                    self.gearing = None;
                    self.error = false;
                    self.message.clear();
                }
            }
            if let Some(gearing) = self.gearing {
                let shift = match gearing.upshift_rpm() {
                    Some(rpm) => format!("Upshift at {rpm:.0} rpm"),
                    None => "Default upshift speed".into(),
                };
                let source = if gearing.uses_model_sixth() {
                    "Gears 1–5 measured   /   Model 6th"
                } else {
                    "Calibrated gearing"
                };
                ui.colored_label(GREEN, format!("{source}   /   {shift}"))
                    .on_hover_ui(|ui| {
                        let ratios = gearing.ratios();
                        if gearing.uses_model_sixth() {
                            ui.label(format!(
                                "Measured ratios for gears 1–5   {:.3?}",
                                &ratios[..5]
                            ));
                            ui.label(format!("Model ratio for gear 6   {:.3}", ratios[5]));
                            ui.label(
                                "The model uses the measured fifth gear ratio and the default \
                                 spacing between fifth and sixth gear.",
                            );
                        } else {
                            ui.label(format!("Estimated ratios for gears 1–6   {ratios:.3?}"));
                        }
                        ui.label(gearing.wheel_summary());
                        match gearing.braking_reduction() {
                            Some(fraction) => ui.label(format!(
                                "Estimated engine speed reduction under braking   {:.1}%",
                                fraction * 100.0
                            )),
                            None => ui.label("No engine speed adjustment under braking"),
                        };
                    });
            } else if self.running() {
                caption(ui, "Model gearing");
            } else {
                caption(
                    ui,
                    "Model gearing   /   A local MoTeC .ld file is optional.",
                );
            }
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn read_one_extra_byte_to_detect_an_oversized_recording() {
        assert_eq!(read_limited(&b"1234"[..], 4).unwrap(), b"1234");
        let mut input = &b"1234567"[..];
        assert_eq!(
            read_limited(&mut input, 4).unwrap_err().to_string(),
            TOO_LARGE
        );
        assert_eq!(input, b"67");
    }
}
