//! Compare practice departures with a user-selected set of wall faces.
use super::*;
use server_bots_sim::race::PitClearance;

pub(super) struct Report {
    file: String,
    rows: Vec<PitClearance>,
}

fn gap(m: f64) -> String {
    if m > 0. && m < 0.001 {
        "< 1 mm".into()
    } else {
        // Never round a lower bound up.
        format!("{:.3} m", (m * 1000.).floor() / 1000.)
    }
}

fn status(row: &PitClearance) -> (&'static str, Color32) {
    if row.gap_m == 0. {
        ("Contact", ALERT)
    } else if row.lower_bound_m == 0. {
        ("Possible contact", ALERT)
    } else {
        ("Clear", GREEN)
    }
}

impl Report {
    fn new(file: &Path, mut rows: Vec<PitClearance>) -> io::Result<Self> {
        if rows.is_empty() {
            return Err(io::Error::other("No pit boxes to check."));
        }
        // Put contact first, then uncertain intervals, then the smallest bounds.
        rows.sort_by(|a, b| {
            a.lower_bound_m
                .total_cmp(&b.lower_bound_m)
                .then(a.gap_m.total_cmp(&b.gap_m))
                .then(a.slot.cmp(&b.slot))
        });
        Ok(Self {
            file: file
                .file_name()
                .unwrap_or_default()
                .to_string_lossy()
                .into_owned(),
            rows,
        })
    }

    fn show(&self, ui: &mut egui::Ui) -> bool {
        let closest = &self.rows[0];
        let count = self
            .rows
            .iter()
            .filter(|row| row.lower_bound_m == 0.)
            .count();
        let summary = if count == 0 {
            format!(
                "All {} boxes clear of the supplied segments",
                self.rows.len()
            )
        } else {
            format!("Check {count} of {} boxes", self.rows.len())
        };
        frame(Color32::WHITE, 14)
            .stroke(Stroke::new(1_f32, LINE))
            .show(ui, |ui| {
                ui.set_min_width(ui.available_width());
                let (result, color) = status(closest);
                let dismiss = ui.horizontal_wrapped(|ui| {
                    ui.colored_label(color, RichText::new(summary).strong());
                    ui.label(format!("Box {}   ·   {result}   ·   Lower bound {}",
                        closest.slot, gap(closest.lower_bound_m)));
                    smallbtn(ui, "Dismiss")
                }).inner;
                caption(ui, &format!("Last offline check   /   {}   /   Supplied segments only. No external traffic.", self.file));
                egui::CollapsingHeader::new("Box results")
                    .default_open(count > 0)
                    .show(ui, |ui| self.table(ui));
                dismiss
            }).inner
    }

    fn table(&self, ui: &mut egui::Ui) {
        caption(ui, "The segment and tick refer to the closest sample. A zero lower bound alone means contact is possible between samples.");
        egui::ScrollArea::both()
            .max_height(235.)
            .id_salt("wall-rows")
            .show(ui, |ui| self.rows(ui));
        caption(
            ui,
            "Segment numbers start at 0. The simulation runs at 400 steps per second.",
        );
    }

    fn rows(&self, ui: &mut egui::Ui) {
        egui::Grid::new("wall-results")
            .striped(true)
            .min_col_width(40.)
            .spacing([16., 6.])
            .show(ui, |ui| {
                for header in [
                    "Box",
                    "Result",
                    "Lower bound",
                    "Sample gap",
                    "Segment",
                    "Tick",
                    "Join tick",
                ] {
                    ui.strong(header);
                }
                ui.end_row();
                for r in &self.rows {
                    let (label, color) = status(r);
                    ui.strong(r.slot.to_string());
                    ui.colored_label(color, label);
                    ui.monospace(gap(r.lower_bound_m))
                        .on_hover_text(format!("Interval ends at tick {}", r.bound_end_tick));
                    ui.monospace(gap(r.gap_m)).on_hover_text(format!(
                        "Car centre at X {:.3} m, Z {:.3} m",
                        r.centre[0], r.centre[1]
                    ));
                    ui.monospace(r.segment.to_string());
                    ui.monospace(r.tick.to_string());
                    ui.monospace(r.join_tick.to_string());
                    ui.end_row();
                }
            });
    }
}

impl Panel {
    pub(super) fn checking_walls(&self) -> bool {
        self.task.as_ref().is_some_and(|t| t.kind == Kind::Walls)
    }

    fn check_walls(&mut self, file: PathBuf) -> io::Result<()> {
        let folder = self.folder.clone();
        let id = self.track.clone();
        let gearing = self.gearing;
        let timing = self.estimate_timing().then_some([100., 8392., 16784.]);
        self.walls = None;
        self.message.clear();
        self.error = false;
        self.task = Some(Task::spawn(Kind::Walls, move |stop, _| {
            let rows = misano_bridge::independent::measure_pit_walls(
                &id, &folder, &file, timing, gearing, stop,
            )
            .map_err(|e| io::Error::other(format!("Cannot check pit walls. {e}")))?;
            Report::new(&file, rows).map(Outcome::Walls)
        })?);
        Ok(())
    }

    /// While the check runs, hide the session controls, including the start button.
    pub(super) fn wall_controls(&mut self, ui: &mut egui::Ui, ready: bool) -> bool {
        if self.checking_walls() {
            ui.horizontal_wrapped(|ui| {
                ui.spinner();
                caption(ui, "Checking the full car from each box to the circuit…");
                if smallbtn(ui, "Stop check") {
                    self.stop();
                }
            });
            return true;
        }
        if !ready || self.running() {
            return false;
        }
        ui.horizontal_wrapped(|ui| {
            if smallbtn(ui, "Check pit walls…") {
                if let Some(path) = rfd::FileDialog::new()
                    .add_filter("Measured wall segments", &["json"])
                    .pick_file()
                {
                    if let Err(e) = self.check_walls(path) {
                        self.error = true;
                        self.message = e.to_string();
                    }
                }
            }
            caption(
                ui,
                "Optional offline check. Select a JSON file with measured wall segments.",
            );
        });
        if self.walls.as_ref().is_some_and(|report| report.show(ui)) {
            self.walls = None;
        }
        self.checking_walls()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{Duration, Instant};

    fn row(slot: u8, gap_m: f64, lower_bound_m: f64) -> PitClearance {
        PitClearance {
            slot,
            segment: 1,
            tick: 3,
            centre: [1., 2.],
            gap_m,
            lower_bound_m,
            bound_end_tick: 4,
            join_tick: 9,
        }
    }

    #[test]
    fn distinguish_contact_from_an_uncertain_interval_and_a_small_positive_bound() {
        let file = Path::new("private/walls.json");
        assert!(Report::new(file, vec![]).is_err());
        let report = Report::new(
            file,
            vec![
                row(1, 1., 0.9),
                row(2, 0.01, 0.),
                row(3, 0., 0.),
                row(4, 0.03, 0.0008),
            ],
        )
        .unwrap();
        assert_eq!(report.file, "walls.json");
        assert_eq!(
            report.rows.iter().map(|r| r.slot).collect::<Vec<_>>(),
            [3, 2, 4, 1]
        );
        assert_eq!(status(&report.rows[0]).0, "Contact");
        assert_eq!(status(&report.rows[1]).0, "Possible contact");
        assert_eq!(status(&report.rows[2]).0, "Clear");
        assert_eq!(gap(0.0008), "< 1 mm");
        assert_eq!(gap(0.0129), "0.012 m");
        let ctx = egui::Context::default();
        let output = ctx.run(Default::default(), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| assert!(!report.show(ui)));
        });
        assert!(!output.shapes.is_empty());
    }

    fn wait(panel: &mut Panel) {
        let until = Instant::now() + Duration::from_secs(90);
        while panel.running() {
            assert!(Instant::now() < until);
            panel.poll();
            thread::sleep(Duration::from_millis(2));
        }
    }

    #[test]
    fn discard_old_results_on_refresh_error_and_stop() {
        let mut panel = Panel::with_folder(&Preferences::default(), PathBuf::new());
        let report = || Report::new(Path::new("test.json"), vec![row(1, 1., 0.9)]).unwrap();
        panel.walls = Some(report());
        panel.refresh();
        assert!(panel.walls.is_none());
        for stop in [false, true] {
            panel.walls = Some(report());
            panel.check_walls(PathBuf::new()).unwrap();
            assert!(panel.walls.is_none() && panel.checking_walls());
            if stop {
                panel.stop();
            }
            wait(&mut panel);
            assert_eq!(panel.error, !stop);
            assert!(panel.walls.is_none());
            assert!(panel
                .message
                .contains(if stop { "stopped" } else { "Cannot check" }));
        }
    }

    // Use a separate folder for the two synthetic probes. Never write
    // a wall file in the user's circuit folder.
    #[test]
    #[ignore = "requires 25 local layouts with 24 pit boxes in BOT_TEST_LAYOUTS"]
    fn check_the_panel_with_known_clearance_and_contact_on_all_circuits() {
        let folder = PathBuf::from(std::env::var_os("BOT_TEST_LAYOUTS").unwrap());
        let mut panel = Panel::with_folder(&Preferences::default(), folder);
        panel.refresh();
        let probe = super::super::tests::temporary_folder("pit-probe");
        let input = probe.join("probe.json");
        for &(id, stem) in circuit_files() {
            panel.track = id.into();
            let lane = fs::read(panel.folder.join(format!("{stem}.private.lane.json"))).unwrap();
            let layout: Value = serde_json::from_slice(&lane).unwrap();
            let first = &layout["boxes"][0];
            let x = first["position"][0].as_f64().unwrap();
            let z = first["position"][2].as_f64().unwrap();
            for hit in [false, true] {
                let segment = if hit {
                    [[x, z], [x + 1., z]]
                } else {
                    [[90000., 90000.], [90000., 90001.]]
                };
                let data = serde_json::json!({"track":id,"segments":[segment]}).to_string();
                fs::write(&input, &data).unwrap();
                panel.check_walls(input.clone()).unwrap();
                wait(&mut panel);
                assert!(!panel.error, "{id} {}", panel.message);
                let rows = &panel.walls.as_ref().unwrap().rows;
                assert_eq!(rows.len(), 24);
                if hit {
                    assert!(rows.iter().any(|r| first["slot"] == r.slot
                        && r.tick == 0
                        && r.gap_m == 0.
                        && r.lower_bound_m == 0.));
                } else {
                    assert!(rows.iter().all(|r| r.lower_bound_m > 0. && r.join_tick > 0));
                }
                assert_eq!(fs::read_to_string(&input).unwrap(), data);
            }
            println!("{id} passed both checks");
        }
        fs::remove_file(input).unwrap();
        fs::remove_dir(probe).unwrap();
    }
}
