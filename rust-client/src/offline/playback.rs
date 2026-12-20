//! Keep the calculation clock separate from the display clock.
use server_bots_sim::{
    dynamics::HZ,
    race::{run_preview_with_gearing, ClosedCourse, Frame, FRAME_TICKS, LIMIT},
};
use std::{
    sync::mpsc::{self, Receiver, TryRecvError},
    thread::{self, JoinHandle},
    time::Instant,
};

const QUEUE: usize = 64;

struct Worker {
    frames: Receiver<Frame>,
    // The last frame is available only after a successful run.
    result: JoinHandle<Result<Frame, String>>,
}

impl Worker {
    fn finish(self) -> Result<Frame, String> {
        // A full channel can block the sender. Close it before the join.
        drop(self.frames);
        self.result
            .join()
            .map_err(|_| "The offline worker stopped unexpectedly.".to_string())?
    }
}

pub(super) struct Playback {
    worker: Option<Worker>,
    frames: Vec<Frame>,
    limit_ticks: u64,
    cursor: f64,
    last: Option<Instant>,
    playing: bool,
    error: Option<String>,
    pub(super) rate: f64,
}

impl Default for Playback {
    fn default() -> Self {
        Self {
            worker: None,
            frames: Vec::new(),
            limit_ticks: LIMIT,
            cursor: 0.,
            last: None,
            playing: false,
            error: None,
            rate: 1.,
        }
    }
}

impl Drop for Playback {
    fn drop(&mut self) {
        self.stop();
    }
}

impl Playback {
    pub(super) fn start(
        &mut self,
        course: Option<ClosedCourse>,
        gearing: Option<server_bots_sim::gearing::Calibration>,
    ) {
        match course {
            None => self.launch(LIMIT, move |publish| {
                run_preview_with_gearing(gearing, publish)
            }),
            Some(course) => self.launch(course.limit_ticks(), move |publish| {
                let course = match gearing {
                    Some(fit) => course.with_gearing(fit)?,
                    None => course,
                };
                let slots = std::array::from_fn(|i| (i + 1) as u8);
                course.run(&slots, publish).map(|_| ())
            }),
        }
    }

    pub(super) fn limit_ticks(&self) -> u64 {
        self.limit_ticks
    }

    fn launch(
        &mut self,
        limit_ticks: u64,
        run: impl FnOnce(&mut dyn FnMut(Frame) -> bool) -> Result<(), String> + Send + 'static,
    ) {
        self.stop();
        let (send, frames) = mpsc::sync_channel(QUEUE);
        let spawn = thread::Builder::new()
            .name("offline-race".into())
            .spawn(move || {
                let mut finish = None;
                run(&mut |frame| {
                    if frame.finished {
                        finish = Some(frame);
                        true
                    } else {
                        send.send(frame).is_ok()
                    }
                })?;
                finish.ok_or_else(|| "The offline worker stopped before the finish.".to_string())
            });
        match spawn {
            Ok(result) => {
                self.worker = Some(Worker { frames, result });
                self.limit_ticks = limit_ticks;
                self.playing = true;
            }
            Err(e) => self.error = Some(format!("Cannot start the offline worker. {e}")),
        }
    }

    pub(super) fn stop(&mut self) {
        if let Some(worker) = self.worker.take() {
            let _ = worker.finish();
        }
        self.frames = Vec::new();
        self.limit_ticks = LIMIT;
        self.cursor = 0.;
        self.last = None;
        self.playing = false;
        self.error = None;
    }

    fn receive(&mut self) -> Result<(), String> {
        while let Some(worker) = &self.worker {
            let frame = match worker.frames.try_recv() {
                Ok(frame) => frame,
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => self.worker.take().unwrap().finish()?,
            };
            // Green, the pass and the finish can fall between regular samples.
            // An event never shifts the next regular sample.
            let valid = match self.latest() {
                None => frame.tick == 0 && !frame.finished,
                Some(last) => {
                    let next = (last.tick / FRAME_TICKS + 1) * FRAME_TICKS;
                    let event = frame.finished
                        || (last.green_tick.is_none() && frame.green_tick == Some(frame.tick))
                        || (last.pass_tick.is_none() && frame.pass_tick == Some(frame.tick));
                    last.tick < frame.tick && (frame.tick == next || (event && frame.tick < next))
                }
            };
            if !valid || frame.tick > self.limit_ticks {
                return Err(format!("Invalid offline frame at tick {}.", frame.tick));
            }
            self.frames.push(frame);
        }
        Ok(())
    }

    pub(super) fn poll(&mut self, now: Instant) {
        if let Err(e) = self.receive() {
            self.stop();
            self.error = Some(e);
            return;
        }
        if !self.playing {
            return;
        }
        let Some((end, finished)) = self.latest().map(|f| (f.tick as f64, f.finished)) else {
            return;
        };
        if let Some(last) = self.last.replace(now) {
            let seconds = now.saturating_duration_since(last).as_secs_f64();
            self.cursor = (self.cursor + seconds * f64::from(HZ) * self.rate).min(end);
        }
        if finished && self.cursor >= end {
            self.playing = false;
            self.last = None;
        }
    }

    pub(super) fn toggle(&mut self) {
        if !self.active() {
            return;
        }
        if self.current().is_some_and(|frame| frame.finished) {
            self.cursor = 0.;
        }
        self.playing = !self.playing;
        self.last = None;
    }

    pub(super) fn seek(&mut self, tick: u64) {
        self.cursor = self.latest().map_or(0, |frame| tick.min(frame.tick)) as f64;
        self.playing = false;
        self.last = None;
    }

    pub(super) fn current(&self) -> Option<&Frame> {
        let end = self
            .frames
            .partition_point(|f| f.tick as f64 <= self.cursor);
        self.frames[..end].last()
    }

    pub(super) fn latest(&self) -> Option<&Frame> {
        self.frames.last()
    }

    pub(super) fn active(&self) -> bool {
        self.worker.is_some() || !self.frames.is_empty()
    }

    pub(super) fn playing(&self) -> bool {
        self.playing
    }

    pub(super) fn error(&self) -> Option<&str> {
        self.error.as_deref()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use server_bots_sim::race::Car;
    use std::time::Duration;

    fn frame(tick: u64, finished: bool) -> Frame {
        Frame {
            tick,
            green_tick: None,
            pass_tick: None,
            return_tick: None,
            finished,
            cars: std::array::from_fn(|i| Car {
                slot: (i + 1) as u8,
                center: [0.; 2],
                elevation_m: 0.,
                grade: 0.,
                yaw_rad: 0.,
                speed_mps: 0.,
                gear: 1,
                rpm: 0.,
                throttle: 0.,
                brake: 0.,
                steer: 0.,
                timing_started: false,
                laps_ms: [None; 2],
                finish_ms: None,
            }),
        }
    }

    fn collect(run: &mut Playback, now: Instant) {
        let timeout = Instant::now() + Duration::from_secs(5);
        while run.worker.is_some() {
            run.poll(now);
            assert!(Instant::now() < timeout, "worker did not stop");
            thread::yield_now();
        }
    }

    #[test]
    fn the_finish_must_be_at_or_before_the_run_limit() {
        let mut p = Playback::default();
        for tick in [9, 8] {
            p.launch(8, move |send| {
                send(frame(0, false));
                send(frame(tick, true));
                Ok(())
            });
            collect(&mut p, Instant::now());
            if tick > 8 {
                assert!(p.error().unwrap().contains("tick 9"));
                assert!(!p.active() && p.latest().is_none());
            } else {
                assert_eq!(p.error(), None);
                assert_eq!(p.limit_ticks(), 8);
                assert!(p.latest().unwrap().finished);
            }
        }
    }

    #[test]
    fn switching_circuits_clears_the_finish_and_replaces_the_grid_and_limit() {
        let course = ClosedCourse::mixed().unwrap();
        let limit = course.limit_ticks();
        assert!(limit > LIMIT);
        let mut p = Playback::default();
        p.frames.push(frame(0, false));
        p.frames.push(frame(16, true));
        p.seek(16);
        assert!(p.current().unwrap().finished);

        let mut grids = Vec::new();
        for (course, expected) in [(Some(course), limit), (None, LIMIT)] {
            p.start(course, None);
            assert!(p.playing() && p.current().is_none() && p.latest().is_none());
            assert_eq!(p.limit_ticks(), expected);
            let now = Instant::now();
            while p.current().is_none() {
                p.poll(now);
                assert_eq!(p.error(), None);
                assert!(now.elapsed() < Duration::from_secs(5), "missing grid");
                thread::yield_now();
            }
            let grid = p.current().unwrap();
            assert_eq!(grid.tick, 0);
            assert!(!grid.finished && grid.pass_tick.is_none());
            grids.push(grid.cars[0].center);
        }
        assert_ne!(grids[0], grids[1]);
    }

    #[test]
    fn pause_seek_and_replay_use_the_display_clock() {
        let mut p = Playback::default();
        let start = Instant::now();
        p.launch(LIMIT, |send| {
            for tick in [0, 16, 32, 48, 51] {
                send(frame(tick, tick == 51));
            }
            Ok(())
        });
        collect(&mut p, start);
        assert!(p.playing() && p.active());
        assert_eq!(p.current().unwrap().tick, 0);
        assert_eq!(p.latest().unwrap().tick, 51);
        p.poll(start + Duration::from_millis(40));
        assert_eq!(p.current().unwrap().tick, 16);
        p.toggle();
        let later = start + Duration::from_secs(60);
        p.poll(later);
        assert_eq!(p.current().unwrap().tick, 16);
        p.rate = 2.;
        p.toggle();
        p.poll(later);
        p.poll(later + Duration::from_millis(20));
        assert_eq!(p.current().unwrap().tick, 32);
        p.poll(later + Duration::from_secs(1));
        assert!(p.current().unwrap().finished && !p.playing());
        p.toggle();
        assert!(p.playing());
        assert_eq!(p.current().unwrap().tick, 0);
        p.seek(31);
        assert!(!p.playing());
        assert_eq!(p.current().unwrap().tick, 16);
        p.seek(u64::MAX);
        assert_eq!(p.current().unwrap().tick, 51);
        p.stop();
        assert!(!p.active() && p.frames.capacity() == 0);
    }

    #[test]
    fn event_samples_do_not_move_the_regular_display_clock() {
        let mut p = Playback::default();
        p.launch(LIMIT, |send| {
            for tick in [0, 16, 18, 32, 41, 48, 50] {
                let mut f = frame(tick, tick == 50);
                f.green_tick = (tick >= 18).then_some(18);
                f.pass_tick = (tick >= 41).then_some(41);
                send(f);
            }
            Ok(())
        });
        collect(&mut p, Instant::now());
        assert_eq!(p.error(), None);
        for (target, expected) in [
            (17, 16),
            (18, 18),
            (31, 18),
            (32, 32),
            (41, 41),
            (49, 48),
            (50, 50),
        ] {
            p.seek(target);
            assert_eq!(p.current().unwrap().tick, expected);
        }
    }

    #[test]
    fn wait_for_the_next_frame_without_borrowing_time_from_the_future() {
        let mut p = Playback::default();
        let now = Instant::now();
        p.frames.push(frame(0, false));
        p.toggle();
        p.poll(now);
        let later = now + Duration::from_secs(10);
        p.poll(later);
        assert!(p.playing());
        p.frames.push(frame(16, false));
        p.poll(later);
        assert_eq!(p.current().unwrap().tick, 0);
        p.poll(later + Duration::from_millis(40));
        assert_eq!(p.current().unwrap().tick, 16);
    }

    #[test]
    fn an_early_exit_or_failed_finish_cannot_leave_a_partial_result() {
        let mut p = Playback::default();
        p.launch(LIMIT, |send| {
            send(frame(0, false));
            Ok(())
        });
        collect(&mut p, Instant::now());
        assert!(p.error().unwrap().contains("before the finish"));
        assert!(!p.active() && !p.playing() && p.current().is_none());
        p.launch(LIMIT, |send| {
            send(frame(0, false));
            send(frame(16, true));
            Err("timing failed".into())
        });
        collect(&mut p, Instant::now());
        assert_eq!(p.error(), Some("timing failed"));
        assert!(p.latest().is_none());
        p.launch(LIMIT, |send| {
            send(frame(0, false));
            send(frame(32, true));
            Ok(())
        });
        collect(&mut p, Instant::now());
        assert!(p.error().unwrap().contains("tick 32"));
    }

    #[test]
    fn road_readings_follow_selection_and_seek_in_both_window_sizes() {
        use super::super::{track::Map, Dashboard};
        use eframe::egui::{self, vec2, Pos2, Rect};

        let mut view = Dashboard {
            route: Some(Map::new(server_bots_sim::race::outline(), true, 100.).unwrap()),
            ..Default::default()
        };
        let mut next = frame(16, false);
        next.cars[0].grade = 0.125;
        next.cars[0].elevation_m = 1234.5;
        next.cars[0].laps_ms[0] = Some(1_234_567);
        next.cars[1].grade = -0.023;
        next.cars[1].elevation_m = -13.4;
        next.cars.swap(0, 1);
        view.player.frames = vec![frame(0, false), next];

        let ctx = egui::Context::default();
        for size in [vec2(650., 550.), vec2(1120., 732.)] {
            for (tick, slot, grade, height) in [
                (16, 1, "+12.5 %", "+1234.5 m"),
                (16, 2, "-2.3 %", "-13.4 m"),
                (0, 2, "0.0 %", "0.0 m"),
            ] {
                view.focus = slot;
                view.player.seek(tick);
                let input = egui::RawInput {
                    screen_rect: Some(Rect::from_min_size(Pos2::ZERO, size)),
                    ..Default::default()
                };
                let output = ctx.run(input, |ctx| view.show(ctx));
                let labels: Vec<_> = output
                    .shapes
                    .iter()
                    .filter_map(|s| {
                        let egui::Shape::Text(t) = &s.shape else {
                            return None;
                        };
                        Some((t.galley.text(), Rect::from_min_size(t.pos, t.galley.size())))
                    })
                    .collect();
                for expected in [grade, height] {
                    let (_, bounds) = labels
                        .iter()
                        .find(|(label, _)| *label == expected)
                        .unwrap_or_else(|| panic!("missing {expected} at {size:?}"));
                    for (label, other) in &labels {
                        assert!(
                            *label == expected || !bounds.intersects(*other),
                            "{expected} overlaps {label} at {size:?}"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn an_embedded_view_keeps_the_selected_row_visible_after_a_resize() {
        use super::super::Dashboard;
        use eframe::egui::{self, pos2, vec2, Rect};
        let mut view = Dashboard {
            route: Some(
                super::super::track::Map::new(server_bots_sim::race::outline(), true, 100.)
                    .unwrap(),
            ),
            ..Default::default()
        };
        let mut grid = frame(0, false);
        for car in &mut grid.cars {
            car.center = [-9. * f64::from(car.slot), 0.];
        }
        view.player.frames.push(grid);
        let ctx = egui::Context::default();
        for (w, h) in [(1120., 732.), (840., 550.)] {
            let mut found = false;
            for i in 0..4 {
                let input = egui::RawInput {
                    screen_rect: Some(Rect::from_min_size(pos2(0., 0.), vec2(w, h))),
                    predicted_dt: 0.25,
                    ..Default::default()
                };
                let output = ctx.run(input, |ctx| {
                    egui::SidePanel::left("nav")
                        .exact_width(182.)
                        .show(ctx, |_| {});
                    view.show(ctx);
                });
                if i == 3 {
                    found = output.shapes.iter().any(|s| match &s.shape {
                        egui::Shape::Text(t) if t.galley.text() == "#23" && t.pos.x > w - 310. => {
                            s.clip_rect.contains(t.pos)
                                && s.clip_rect.contains(t.pos + t.galley.size())
                        }
                        _ => false,
                    });
                }
            }
            assert!(found, "selected row missing at {w} x {h}");
        }
    }

    #[test]
    fn stop_and_drop_release_a_worker_with_a_full_queue() {
        for close in [false, true] {
            let mut p = Playback::default();
            let (tx, rx) = mpsc::channel();
            p.launch(LIMIT, move |send| {
                for i in 0..QUEUE {
                    assert!(send(frame(i as u64 * FRAME_TICKS, false)));
                }
                tx.send("full").unwrap();
                assert!(!send(frame(QUEUE as u64 * FRAME_TICKS, false)));
                tx.send("closed").unwrap();
                Ok(())
            });
            assert_eq!(rx.recv_timeout(Duration::from_secs(5)).unwrap(), "full");
            if close {
                drop(p);
            } else {
                p.stop();
                assert!(p.error().is_none() && !p.active());
            }
            assert_eq!(rx.try_recv().unwrap(), "closed");
        }
    }
}
