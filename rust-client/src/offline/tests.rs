//! Exercise the viewer with a headless egui context.
use super::*;

fn at_grid(view: &mut Dashboard) {
    let start = Instant::now();
    loop {
        view.poll_course();
        view.player.poll(start);
        assert_eq!(view.setup_error, None);
        assert_eq!(view.player.error(), None);
        if let Some(grid) = view.player.current() {
            assert_eq!(grid.tick, 0);
            assert!(grid.cars.iter().all(|c| c.laps_ms == [None, None]));
            view.player.seek(0);
            return;
        }
        assert!(start.elapsed() < Duration::from_secs(10), "missing grid");
        std::thread::yield_now();
    }
}

#[test]
fn leaving_the_page_resets_the_race_without_reading_a_file() {
    let mut view = Dashboard::default();
    view.start();
    at_grid(&mut view);
    view.stop();
    view.circuit = Circuit::Local;
    view.start();
    assert!(view.route.is_none() && !view.player.active() && !view.local.busy());
    assert!(view.local.load(Circuit::Local).is_err());
}

#[test]
fn keep_the_latest_gearing_while_the_garage_worker_is_active() {
    let speed_mps: Vec<_> = (0..720).map(|i| 18. + i as f64 * 0.04).collect();
    let rpm = speed_mps
        .iter()
        .enumerate()
        .map(|(i, speed)| speed * [270., 220., 190., 160., 140., 110.][i / 120])
        .collect();
    let fit = Calibration::from_recording(&server_bots_sim::recording::Recording {
        speed_mps,
        rpm,
        gear: (0..240).map(|i| 1 + (i / 40) as i8).collect(),
        throttle: vec![0.6; 720],
        brake: vec![0.; 720],
        clutch: vec![0.; 720],
        steer_deg: vec![0.; 720],
        yaw_rate_rps: vec![0.; 240],
        lateral_raw: vec![0.; 240],
        longitudinal_raw: vec![0.; 240],
    })
    .unwrap();
    let mut view = Dashboard::default();
    for selection in [Some(fit), None] {
        view.enter_with_gearing(selection, false);
        assert!(!view.player.active() && view.route.is_none());
        view.start();
        at_grid(&mut view);
        assert_eq!(view.gearing, selection);
        view.stop();
    }
}

struct Screen {
    ctx: egui::Context,
    size: egui::Vec2,
    embedded: bool,
}

impl Screen {
    fn new(embedded: bool) -> Self {
        Self {
            ctx: egui::Context::default(),
            size: if embedded {
                vec2(840., 550.)
            } else {
                vec2(1120., 732.)
            },
            embedded,
        }
    }

    fn draw(&self, view: &mut Dashboard, events: Vec<egui::Event>) -> egui::FullOutput {
        let input = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, self.size)),
            events,
            ..Default::default()
        };
        self.ctx.run(input, |ctx| {
            if self.embedded {
                egui::SidePanel::left("nav")
                    .exact_width(182.)
                    .show(ctx, |_| {});
            }
            view.show(ctx)
        })
    }

    fn label(&self, view: &mut Dashboard, label: &str) -> Option<Rect> {
        self.draw(view, vec![]).shapes.iter().find_map(|s| {
            let egui::Shape::Text(text) = &s.shape else {
                return None;
            };
            if text.galley.text() != label {
                return None;
            }
            let bounds = Rect::from_min_size(text.pos, text.galley.size());
            assert!(
                s.clip_rect.expand(1.).contains_rect(bounds),
                "clipped {label}"
            );
            Some(bounds)
        })
    }
    fn click(&self, view: &mut Dashboard, label: &str) {
        let pos = self
            .label(view, label)
            .unwrap_or_else(|| panic!("missing {label}"))
            .center();
        for pressed in [true, false] {
            self.draw(
                view,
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
    }
}

#[test]
fn launch_each_built_in_grid_and_restart_the_same_layout() {
    let mut view = Dashboard::default();
    let layouts = &*circuits::LAYOUTS;
    assert!(layouts.windows(2).all(|pair| pair[0].1 < pair[1].1));
    assert_eq!(
        layouts.len(),
        misano_bridge::independent::circuit_files().len()
    );
    assert_eq!(layout_name("cota"), "Circuit of the Americas");
    if !crate::catalog::included() {
        view.enter_layout("misano", None);
        assert!(view.setup_error.is_some());
        assert!(!view.player.active() && !view.local.busy());
        return;
    }
    for (id, name) in layouts {
        view.enter_layout(id, None);
        assert_eq!(view.circuit.title(), name);
        at_grid(&mut view);
        assert!(!view.local.busy() && view.route.is_some(), "{id}");
        assert_eq!(view.player.current().unwrap().cars.len(), 24);
    }
    view.stop();
    view.enter_layout(layouts.last().unwrap().0, None);
    at_grid(&mut view);
    view.enter_layout("misano", None);
    assert!(view.local.busy());
    view.enter_layout("unknown", None);
    assert!(view.setup_error.is_some());
    assert!(view.route.is_none() && !view.player.active() && !view.local.busy());
}

#[test]
fn choose_a_built_in_circuit_in_both_windows() {
    for embedded in [false, true] {
        let screen = Screen::new(embedded);
        let mut view = Dashboard::default();
        view.start();
        at_grid(&mut view);
        if !crate::catalog::included() {
            assert!(screen.label(&mut view, "Circuits").is_none());
            continue;
        }
        screen.click(&mut view, "Circuits");
        screen.draw(&mut view, vec![]);
        screen.click(&mut view, "Barcelona");
        assert!(view.circuit == Circuit::Layout("barcelona"));
        at_grid(&mut view);
        assert!(screen.label(&mut view, "Barcelona").is_some());
        screen.click(&mut view, "Stop");
        assert!(!view.player.active());
        screen.click(&mut view, "Start race");
        at_grid(&mut view);
        screen.click(&mut view, "Mixed");
        at_grid(&mut view);
        assert!(view.circuit == Circuit::Mixed);
    }
}

#[test]
fn switch_layouts_from_an_active_grid_in_both_windows() {
    for embedded in [false, true] {
        let screen = Screen::new(embedded);
        let mut view = Dashboard::default();
        view.start();
        at_grid(&mut view);
        assert!(screen.label(&mut view, "Pass").is_some());
        screen.click(&mut view, "Mixed");
        at_grid(&mut view);
        assert!(view.circuit == Circuit::Mixed);
        assert_eq!(view.focus, 1);
        let pole = view
            .player
            .current()
            .unwrap()
            .cars
            .iter()
            .find(|c| c.slot == 1)
            .unwrap();
        let [x, y] = ClosedCourse::mixed().unwrap().outline()[0];
        assert!(((pole.center[0] - x).hypot(pole.center[1] - y) - 1.75).abs() < 0.01);
        assert!(screen.label(&mut view, "Pass").is_none());
        for label in ["Timing line", "Grid", "Green", "Finish", "Play"] {
            assert!(screen.label(&mut view, label).is_some(), "missing {label}");
        }
        screen.click(&mut view, "Stop");
        assert!(!view.player.active());
        screen.click(&mut view, "Start race");
        at_grid(&mut view);
        assert!(view.player.limit_ticks() > race::LIMIT);
        screen.click(&mut view, "Local CSV");
        assert!(!view.player.active());
        assert!(screen.label(&mut view, "Choose CSV").is_some());
        screen.click(&mut view, "Start race");
        assert!(!view.local.busy() && view.setup_error.is_none());
        screen.click(&mut view, "Oval");
        at_grid(&mut view);
        assert_eq!(view.player.limit_ticks(), race::LIMIT);
        assert!(screen.label(&mut view, "Pass").is_some());
    }
}

fn wait_for_input(view: &mut Dashboard, screen: &Screen) {
    let start = Instant::now();
    while view.local.busy() {
        screen.draw(view, vec![]);
        assert!(start.elapsed() < Duration::from_secs(30));
        std::thread::sleep(Duration::from_millis(3));
    }
}

#[test]
fn local_csv_uses_a_new_grid_and_can_recover_after_invalid_input() {
    use std::io::Write;
    let name = format!(
        "offline course {}-{}.csv",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    );
    let path = std::env::temp_dir().join(name);
    let mut file = std::io::BufWriter::new(std::fs::File::create_new(&path).unwrap());
    writeln!(file, "{}", server_bots_sim::trajectory::HEADER).unwrap();
    for (i, p) in server_bots_sim::test_course::course_with_laps(1., 1)
        .windows(2)
        .enumerate()
    {
        let [[x, z], [u, v]] = [p[0], p[1]];
        for j in 0..5 {
            let t = f64::from(j) / 5.;
            writeln!(
                file,
                "{},{},0,{}",
                i * 5 + j as usize,
                x + t * (u - x),
                z + t * (v - z)
            )
            .unwrap();
        }
    }
    file.flush().unwrap();
    drop(file);
    let mut view = Dashboard::default();
    let screen = Screen::new(true);
    screen.click(&mut view, "Local CSV");
    view.local.path = Some(path.clone());
    for value in ["NaN", "-1", "invalid", "100001", "80000"] {
        view.local.crossing = value.into();
        screen.click(&mut view, "Start race");
        wait_for_input(&mut view, &screen);
        let expected = if value == "80000" {
            "beyond the end"
        } else {
            "between 10 and 100,000 m"
        };
        assert!(
            view.setup_error
                .as_ref()
                .is_some_and(|msg| msg.contains(expected)),
            "{:?}",
            view.setup_error
        );
        assert!(!view.player.active());
    }
    view.local.crossing = "140,0".into();
    // Cancel a valid read, then load the same file for a new race.
    view.local.load(Circuit::Local).unwrap();
    view.stop();
    assert!(view.local.poll().is_none());
    assert!(!view.local.busy());
    screen.click(&mut view, "Start race");
    wait_for_input(&mut view, &screen);
    std::fs::remove_file(&path).unwrap();
    at_grid(&mut view);
    assert!(screen.label(&mut view, "Pass").is_none());
    screen.click(&mut view, "Stop");
    view.start();
    assert!(!view.player.active() && !view.local.busy());
}

#[test]
fn switch_local_maps_without_a_crossing_distance() {
    use std::fs;
    let folder = std::env::temp_dir().join(format!("offline-outlines-{}", std::process::id()));
    fs::create_dir(&folder).unwrap();
    fs::create_dir(folder.join("folder.json")).unwrap();
    fs::write(folder.join("skip.csv"), "").unwrap();
    let csv = "Centre-RACELINE.csv";
    let sectors = "Centre-segments.json";
    let lane = "Centre.private.lane.JSON";
    let markers = "Centre-MARKERS.json";
    fs::write(folder.join(markers), "{}").unwrap();
    fs::write(folder.join(lane), "{}").unwrap();
    let mut rows = String::from("x,z\n");
    for [x, z] in server_bots_sim::mixed_course::mixed_loop() {
        rows.push_str(&format!("{x},{z}\n"));
    }
    fs::write(folder.join(csv), rows).unwrap();
    fs::write(
        folder.join(sectors),
        r#"{"sectors":{"s1End":0.26,"s2End":0.71}}"#,
    )
    .unwrap();
    fs::write(folder.join("bad.json"), "{}").unwrap();
    let long_name = format!("alpha-{}.json", "long-track-".repeat(8));
    for (name, scale) in [(long_name.as_str(), 1.), ("West.JSON", 1.5)] {
        let mut points = server_bots_sim::mixed_course::mixed_loop();
        for [x, z] in &mut points {
            *x *= scale;
            *z *= scale;
        }
        let data = serde_json::json!({"points": points, "timingFromFirstPoint":[0.26,0.71]});
        fs::write(folder.join(name), data.to_string()).unwrap();
    }
    for embedded in [true, false] {
        let mut view = Dashboard::default();
        let screen = Screen::new(embedded);
        screen.ctx.set_visuals(egui::Visuals::light());
        screen.click(&mut view, "Track map");
        assert!(screen.label(&mut view, "Choose map").is_some());
        assert!(screen.label(&mut view, "First crossing (m)").is_none());
        view.local.crossing = "invalid".into();
        view.select_map(&folder.join("bad.json"));
        assert!(!view.local.busy() && !view.player.active());
        screen.click(&mut view, "bad.json");
        screen.draw(&mut view, vec![]);
        let first = screen.label(&mut view, &long_name).unwrap();
        let last = screen.label(&mut view, "West.JSON").unwrap();
        assert!(first.bottom() < last.top());
        assert!(screen.label(&mut view, "skip.csv").is_none());
        assert!(screen.label(&mut view, sectors).is_none());
        assert!(screen.label(&mut view, lane).is_none());
        assert!(screen.label(&mut view, markers).is_none());
        assert!(screen.label(&mut view, csv).is_some());
        assert!(screen.label(&mut view, "folder.json").is_none());
        screen.click(&mut view, &long_name);
        assert!(!view.local.busy() && !view.player.active());
        screen.click(&mut view, "Start race");
        wait_for_input(&mut view, &screen);
        at_grid(&mut view);
        let limit = view.player.limit_ticks();

        let selected = screen.label(&mut view, &long_name).unwrap();
        assert!(selected.left() > screen.label(&mut view, "16×").unwrap().right());
        assert!(selected.right() < screen.label(&mut view, "Grid").unwrap().left());
        screen.click(&mut view, &long_name);
        screen.draw(&mut view, vec![]);
        screen.click(&mut view, "West.JSON");
        wait_for_input(&mut view, &screen);
        at_grid(&mut view);
        assert!(view.player.limit_ticks() > limit);

        screen.click(&mut view, "West.JSON");
        screen.draw(&mut view, vec![]);
        screen.click(&mut view, csv);
        wait_for_input(&mut view, &screen);
        at_grid(&mut view);
        assert_eq!(view.player.limit_ticks(), limit);
        screen.click(&mut view, csv);
        screen.draw(&mut view, vec![]);
        screen.click(&mut view, "bad.json");
        wait_for_input(&mut view, &screen);
        assert!(view.route.is_none() && !view.player.active());
        let error = view.setup_error.as_deref().unwrap();
        assert!(!error.contains("offline-outlines"));
        screen.click(&mut view, "Local CSV");
        assert!(screen.label(&mut view, "No file selected").is_some());
        screen.click(&mut view, "Track map");
        assert!(screen.label(&mut view, "bad.json").is_some());
        assert!(!view.local.busy() && view.setup_error.is_none());
    }
    fs::remove_dir_all(folder).unwrap();
}

#[test]
#[ignore = "requires three local position files"]
fn recorded_races_reach_the_finish_in_the_viewer() {
    let mut view = Dashboard::default();
    let screen = Screen::new(true);
    screen.click(&mut view, "Local CSV");
    for variable in ["ACC_BOT_LONG_TRACE", "ACC_BOT_TRACE_26", "ACC_BOT_TRACE_93"] {
        view.local.path = Some(std::env::var_os(variable).unwrap().into());
        screen.click(&mut view, "Start race");
        wait_for_input(&mut view, &screen);
        at_grid(&mut view);
        let start = Instant::now();
        while !view.player.latest().is_some_and(|f| f.finished) {
            view.player.poll(Instant::now());
            assert_eq!(view.player.error(), None);
            assert!(start.elapsed() < Duration::from_secs(180));
            std::thread::sleep(Duration::from_millis(4));
        }
        let last = view.player.latest().unwrap().tick;
        assert!(last > race::LIMIT);
        check_playback(&mut view.player, Circuit::Local).unwrap();
        screen.click(&mut view, "Green");
        let frame = view.player.current().unwrap();
        assert_eq!(Some(frame.tick), frame.green_tick);
        println!(
            "{variable}: green {}, finish {last}, 24 cars and 48 laps",
            frame.tick
        );
        screen.click(&mut view, "Finish");
        assert!(view.player.current().unwrap().finished);
        screen.click(&mut view, "Replay");
        assert!(view.player.playing());
        assert_eq!(view.player.current().unwrap().tick, 0);
        screen.click(&mut view, "Stop");
        assert!(!view.player.active());
    }
}
