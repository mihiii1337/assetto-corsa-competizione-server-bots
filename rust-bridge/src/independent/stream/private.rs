//! Run one field against a private server. All cars share a clock and road.
mod peer;
mod record;
mod roster;
use super::*;
use crate::schedule::Schedule;
use peer::{Outside, Peer};
use record::Reason;
pub use record::SessionRecord;
use roster::Roster;
pub use roster::RosterChange;
use std::{
    net::Ipv4Addr,
    path::PathBuf,
    sync::atomic::{AtomicBool, Ordering},
    thread,
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};

/// Use the race numbers that the server assigns. No connection starts until the
/// layout, timing lines and pit lane have loaded.
pub struct PrivateSession {
    pub track: String,
    pub folder: PathBuf,
    pub timing: Option<[f64; 3]>,
    pub host: Ipv4Addr,
    pub tcp: u16,
    pub udp: u16,
    pub password: String,
    pub count: u8,
}

pub fn circuit_files() -> &'static [(&'static str, &'static str)] {
    &server_track::CIRCUITS
}

impl PrivateSession {
    pub fn run(&self, stop: &AtomicBool, report: impl FnMut(Value)) -> io::Result<()> {
        self.run_with_roster(stop, &std::sync::mpsc::channel().1, report)
    }

    /// Send one change at a time. Wait for rosterRevision to increase
    /// before the next request. A refused change leaves the field active.
    pub fn run_with_roster(
        &self,
        stop: &AtomicBool,
        changes: &std::sync::mpsc::Receiver<RosterChange>,
        report: impl FnMut(Value),
    ) -> io::Result<()> {
        self.run_with_gearing(stop, changes, None, report)
    }

    /// Use the same transmission for all cars, including later arrivals.
    /// Apply the ratios before the pit tests and before any connection.
    pub fn run_with_gearing(
        &self,
        stop: &AtomicBool,
        changes: &std::sync::mpsc::Receiver<RosterChange>,
        gearing: Option<server_bots_sim::gearing::Calibration>,
        report: impl FnMut(Value),
    ) -> io::Result<()> {
        self.run_recorded(
            None,
            stop,
            changes,
            gearing,
            report,
            &mut SessionRecord::default(),
        )
    }

    /// Use a compiled circuit without access to the layout folder.
    /// The circuit supplies its own timing lines.
    pub fn run_with_layout(
        &self,
        data: &[u8],
        stop: &AtomicBool,
        changes: &std::sync::mpsc::Receiver<RosterChange>,
        gearing: Option<server_bots_sim::gearing::Calibration>,
        report: impl FnMut(Value),
    ) -> io::Result<()> {
        self.run_recorded(
            Some(data),
            stop,
            changes,
            gearing,
            report,
            &mut SessionRecord::default(),
        )
    }

    /// Keep the last group state in memory. Pass None to load a local layout.
    pub fn run_recorded(
        &self,
        data: Option<&[u8]>,
        stop: &AtomicBool,
        changes: &std::sync::mpsc::Receiver<RosterChange>,
        gearing: Option<server_bots_sim::gearing::Calibration>,
        mut report: impl FnMut(Value),
        record: &mut SessionRecord,
    ) -> io::Result<()> {
        *record = SessionRecord::default();
        if data.is_some() && self.timing.is_some() {
            return Err(io::Error::other(
                "Use the timing lines in the compiled circuit.",
            ));
        }
        if !(1..=24).contains(&self.count)
            || !crate::valid_server_endpoint(self.host, self.tcp, self.udp)
        {
            return Err(io::Error::other(
                "Check the server IPv4 address, both ports and the count of 1 to 24 cars.",
            ));
        }
        if data.is_none() && self.folder.as_os_str().is_empty() {
            return Err(io::Error::other("Select a layout folder."));
        }
        if self
            .timing
            .is_some_and(|times| times.iter().any(|v| !v.is_finite() || *v < 10.))
        {
            return Err(io::Error::other("Check the timing distances."));
        }
        report(json!({"phase":"Loading circuit"}));
        let road = match data {
            Some(bytes) => layout_course(&self.track, bytes, gearing)?,
            None => server_track::load_with_gearing(
                OsStr::new(&self.track),
                &self.folder,
                self.timing,
                gearing,
            )?,
        };
        let group = (SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos()
            % 10_000_000_000_000) as u64;
        let mut peers: Vec<Peer> = Vec::with_capacity(usize::from(self.count));
        record.phase = "connecting";
        for n in 101..101 + u16::from(self.count) {
            if stop.load(Ordering::Relaxed) {
                record.reason = Reason::ManualStop;
                return Ok(());
            }
            report(json!({"phase":"Connecting","connected":peers.len()}));
            let peer = match Peer::open(
                self,
                n,
                road.length_m(),
                group,
                peers.iter().map(|p| p.car),
                stop,
            ) {
                Err(_) if stop.load(Ordering::Relaxed) => {
                    record.reason = Reason::ManualStop;
                    return Ok(());
                }
                result => result?,
            };
            if peers.iter().any(|p| p.plan != peer.plan) {
                return Err(io::Error::other(
                    "The server gave inconsistent formation settings.",
                ));
            }
            peers.push(peer);
            record.active = peers.len();
        }
        let plan = peers[0].plan;
        let course = if let Some(approach) = plan.approach {
            approach.apply(road).map_err(io::Error::other)?
        } else {
            road
        };
        let origin = Instant::now();
        thread::scope(|scope| {
            let mut roster = Roster::new(scope, self, stop, changes, group, origin);
            Self::drive(&mut roster, stop, &course, peers, origin, report, record)
        })
    }

    fn drive(
        roster: &mut Roster<'_, '_>,
        stop: &AtomicBool,
        course: &ClosedCourse,
        mut peers: Vec<Peer>,
        origin: Instant,
        mut report: impl FnMut(Value),
        record: &mut SessionRecord,
    ) -> io::Result<()> {
        let reports = Reports {
            motion: Some(12),
            location_frames: true,
            timing_frames: true,
            lines: false,
        };
        let mut outside = Outside::default();
        outside.set_local(peers.iter().map(|p| p.car.local_car()).collect());
        let mut field: Option<Active<'_>> = None;
        let mut locations = updates::Locations::default();
        let mut state = Run::default();
        let mut ping = origin;
        let mut publish = ping;
        let mut waiting = None;
        record.phase = "waiting";
        record.active = peers.len();
        record.initial_formation_type = peers.first().map(|p| p.plan.procedure);
        record.initial_short_formation = peers.first().map(|p| p.plan.rules.short);
        report(json!({"phase":"Waiting for the server clock","connected":peers.len()}));
        while !stop.load(Ordering::Relaxed) {
            // For the last batch, wait before reading the sockets. Otherwise
            // a new deadline can arrive during the wait and go unread when
            // the local clock stops. Both waits use the same absolute time.
            if let Some(Active::Race(worker)) = field.as_ref() {
                if let Some(at) = state.final_poll_at(worker.session.closing.as_ref()) {
                    thread::sleep(at.saturating_duration_since(Instant::now()));
                }
            }
            let heartbeat = Instant::now() >= ping;
            let mut ready = true;
            let ended = state.finished && state.kind == 10;
            let results = if ended {
                peers[0]
                    .final_order(state.index, stop)
                    .map(|rows| (state.index, rows))
            } else {
                let poll = Instant::now();
                let peer::Poll {
                    ready: connected,
                    lost,
                    order,
                } = peer::poll_group(&mut peers, heartbeat, origin, &mut outside)?;
                record.interval.poll += poll.elapsed();
                if state.kind == 10 {
                    record.start_order(&peers, state.index, origin);
                }
                ready = connected;
                if !lost.is_empty() {
                    if ready
                        && order.is_none()
                        && state.wait_for_server(&peers, &lost, Instant::now())
                    {
                        // Poll the sockets again. Do not advance the field or
                        // process roster changes while the server is silent.
                        thread::sleep(Duration::from_millis(10));
                        continue;
                    }
                    for (_, error) in &lost {
                        if peer::timeout_report(error).is_some() {
                            record.heartbeat_timeouts = record.heartbeat_timeouts.saturating_add(1);
                        }
                    }
                    record.lost(peers.len(), lost.len());
                    if !ready || field.is_none() || lost.len() == peers.len() {
                        return Err(peer::stop_error(lost));
                    }
                    let active = field.as_mut().unwrap();
                    roster.disconnect(&state, active, &mut peers, &mut outside, lost)?;
                    record.reason = Reason::WorkerFailure;
                    locations.retain(active);
                    publish = Instant::now();
                }
                order
            };
            if let (Some(active), Some((index, rows))) = (field.as_ref(), results) {
                if let Some(mut row) = state.server_finish(
                    index,
                    &rows,
                    &active.session().entries,
                    peers.iter().map(|p| p.car),
                )? {
                    roster.status(&mut row);
                    record.reason = Reason::ConfirmedFinish;
                    record.phase = "ended";
                    report(row);
                    return Ok(());
                }
            }
            if ended {
                record.reason = if stop.load(Ordering::Relaxed) {
                    Reason::ManualStop
                } else {
                    Reason::LocalDeadline
                };
                return Ok(());
            }
            if heartbeat {
                ping = Instant::now() + Duration::from_secs(1);
            }
            if !ready {
                thread::sleep(Duration::from_millis(10));
                continue;
            }
            if let Some(active) = field.as_mut() {
                if roster.poll(&state, active, &mut peers, &mut outside) {
                    record.active = peers.len();
                    locations.retain(active);
                    publish = Instant::now();
                }
            }
            let Some(cmd) = state.command(&peers, &mut outside, origin, record)? else {
                let since = waiting.get_or_insert_with(Instant::now);
                if since.elapsed() > Duration::from_secs(90) {
                    return Err(io::Error::other(
                        "The server did not send the next clock or grid. Check the session format.",
                    ));
                }
                thread::sleep(Duration::from_millis(10));
                continue;
            };
            waiting = None;
            if stop.load(Ordering::Relaxed) {
                break;
            }
            let advancing = cmd["op"] == "advance";
            if advancing && peers[0].received_clock {
                if let (Some(Active::Race(worker)), Some((clock, _))) =
                    (field.as_mut(), peers[0].schedule.as_ref())
                {
                    worker.apply_overtime(*clock);
                    record.deadline(worker.session.closing.as_ref());
                }
            }
            let start = Instant::now();
            let Response::Once(reply) = handle_input(
                course,
                reports,
                &mut field,
                &mut locations,
                &serde_json::to_vec(&cmd)?,
                &outside.samples,
            )
            .map_err(io::Error::other)?
            else {
                unreachable!()
            };
            record.interval = record::Interval {
                start: Some(start),
                process: start.elapsed(),
                ..Default::default()
            };
            record.sample(&reply.fields, peers.len());
            if advancing {
                #[cfg(test)]
                trials::check_motion_clock(&reply, peers.len(), &state, origin, Instant::now());
                let send = Instant::now();
                transmit(&mut peers, &reply).inspect_err(|e| {
                    if peer::connection_lost(e) {
                        record.lost(peers.len(), 1);
                    }
                })?;
                record.interval.send = send.elapsed();
            }
            let mut row = reply.fields;
            if !advancing {
                if let Some(Active::Race(worker)) = field.as_ref() {
                    record.accepted_green(worker.schedule, origin);
                    record.deadline(worker.session.closing.as_ref());
                }
            }
            state.tick = row["tick"].as_u64().unwrap();
            state.finished = row["results"]
                .as_array()
                .is_some_and(|v| v.len() == peers.len());
            if !advancing
                || Instant::now() >= publish
                || state.finished
                || row["laps"].as_array().is_some_and(|v| !v.is_empty())
            {
                publish = Instant::now() + Duration::from_millis(250);
                row["connected"] = peers.len().into();
                row["observed"] = outside.len().into();
                roster.status(&mut row);
                if let Some(obj) = row.as_object_mut() {
                    for key in ["locationFrames", "timingFrames", "traffic"] {
                        obj.remove(key);
                    }
                }
                let publish_start = Instant::now();
                report(row);
                record.interval.report = publish_start.elapsed();
            }
            if cmd["op"] == "pitclock" {
                wait_for_traffic(&mut field);
            }
        }
        record.reason = Reason::ManualStop;
        Ok(())
    }
}

// Send stationary updates for the first 250 ms while the first traffic
// reports arrive. Keep any later release time from the server.
fn wait_for_traffic(field: &mut Option<Active<'_>>) {
    if let Some(Active::Pits(_, pits)) = field {
        pits.release_tick = pits
            .release_tick
            .max(u64::from(server_bots_sim::dynamics::HZ) / 4);
    }
}

fn transmit(peers: &mut [Peer], reply: &Reply<'_>) -> io::Result<()> {
    // The last batch can end the run without another poll. Only
    // defer failures in a phase that permits a connection loss.
    let phase = reply.fields["phase"].as_str().unwrap_or_default();
    for key in ["locationFrames", "updates", "timingFrames"] {
        if key == "updates" {
            for packet in reply.updates.iter().flatten() {
                destination(peers, packet.number)?.send(true, &packet.bytes, phase)?;
            }
        } else {
            for f in reply.fields[key].as_array().into_iter().flatten() {
                let n = serde_json::from_value(f["number"].clone())?;
                let bytes: Vec<u8> = serde_json::from_value(f["bytes"].clone())?;
                destination(peers, n)?.send(false, &bytes, phase)?;
            }
        }
    }
    Ok(())
}
fn destination(peers: &mut [Peer], n: u16) -> io::Result<&mut Peer> {
    peers
        .iter_mut()
        .find(|p| p.car.number == n)
        .ok_or_else(|| io::Error::other("Unknown car in a field update."))
}

#[derive(Default)]
struct Run {
    epoch: u64,
    index: u8,
    kind: u8,
    seen: u8,
    tick: u64,
    origin: Option<Instant>,
    release_ms: f64,
    finished: bool,
    resume_by: Option<Instant>,
    grid: Option<Vec<u8>>,
}
impl Run {
    fn next_batch_at(&self) -> Instant {
        self.origin.unwrap() + Duration::from_millis((self.tick + 12) * 5 / 2)
    }

    fn final_poll_at(&self, closing: Option<&Closing>) -> Option<Instant> {
        let closing = closing?;
        (!self.finished && closing.phase(self.tick + 12) == Some("ended"))
            .then(|| self.next_batch_at())
    }

    // The server can close overtime before the local deadline. Use its
    // final standings, including the positions of cars from other groups.
    // Do not replay lap or motion events on this last notification.
    fn server_finish(
        &self,
        index: u8,
        rows: &[crate::roster::RaceRow],
        entries: &[Entry],
        assignments: impl Iterator<Item = crate::independent::Assignment>,
    ) -> io::Result<Option<Value>> {
        if self.kind != 10 || self.index != index || self.seen & 8 == 0 {
            return Ok(None);
        }
        let mut cars = Vec::new();
        for car in assignments {
            let result = rows
                .iter()
                .find(|r| r.id == car.car_id && r.number == car.number)
                .ok_or_else(|| {
                    io::Error::other(format!("Check the server result for car #{}.", car.number))
                })?;
            let entry = entries
                .iter()
                .find(|e| e.number == car.number)
                .ok_or_else(|| io::Error::other("Check the final grid."))?;
            cars.push(
                json!({"number":car.number,"slot":entry.slot,"position":result.position,
                "completed":result.laps,"bestMs":result.best_ms}),
            );
        }
        cars.sort_by_key(|r| r["position"].as_u64());
        Ok(Some(
            json!({"session":"race","phase":"ended","epoch":self.epoch,"tick":self.tick,
            "connected":0,"laps":[],"cars":cars,"serverResults":true}),
        ))
    }

    // The server can end overtime early. Its next session can arrive
    // before our final tick. A group must not enter a second event.
    fn needs_start(&self, index: u8, kind: u8) -> io::Result<bool> {
        if self.epoch == 0 {
            return Ok(true);
        }
        if self.index == index && self.kind == kind {
            return Ok(false);
        }
        if self.kind == 10 {
            return Err(io::Error::other(
                "The server changed the session before the group finished the race. Check the server results.",
            ));
        }
        Ok(true)
    }

    // The server projects the schedule onto the clock used for UDP
    // replies. The hold can start before all peers receive the grid.
    // Use the same instant for the first timestamp and the step timer.
    fn begin(
        &mut self,
        clock: &Schedule,
        grid: Option<Vec<u8>>,
        clock_origin: Instant,
        now: Instant,
    ) -> u32 {
        let start = now.duration_since(clock_origin).as_millis() as u32;
        *self = Self {
            epoch: self.epoch + 1,
            index: clock.index,
            kind: clock.kind,
            seen: clock.present,
            origin: Some(now),
            release_ms: crate::schedule::relative(clock.bounds[1], f64::from(start)).max(0.),
            grid,
            ..Self::default()
        };
        start
    }

    fn green_timeout(
        &self,
        elapsed: Duration,
        plan: super::super::assignment::SessionPlan,
    ) -> bool {
        // Start the five-minute allowance at release. A late grid uses
        // only the remaining hold. Keep the race clock's one-hour limit.
        let limit_ms =
            (self.release_ms + 300_000. + plan.rules.extra_lap_ms).min(super::super::server::HOUR);
        self.seen & 8 == 0 && elapsed.as_secs_f64() * 1000. > limit_ms
    }

    fn batch_traffic(
        &self,
        outside: &mut Outside,
        now: Instant,
    ) -> Vec<crate::independent::Observation> {
        let start = self.origin.unwrap() + Duration::from_micros(self.tick * 2500);
        outside.snapshot(start.min(now))
    }

    fn command(
        &mut self,
        peers: &[Peer],
        outside: &mut Outside,
        clock_origin: Instant,
        record: &mut SessionRecord,
    ) -> io::Result<Option<Value>> {
        let Some((clock, frame)) = peers[0].schedule.as_ref() else {
            return Ok(None);
        };
        let Schedule {
            index,
            kind,
            present,
            ..
        } = *clock;
        if peers.iter().any(|p| {
            p.pit_ended
                || !p
                    .schedule
                    .as_ref()
                    .is_some_and(|(c, _)| c.index == index && c.kind == kind)
        }) {
            return Ok(None);
        }
        let race = kind == 10;
        let new = self.needs_start(index, kind)?;
        let grid = peers[0].grid.as_ref();
        if race && (grid.is_none() || peers.iter().any(|p| p.grid.as_ref() != grid)) {
            return Ok(None);
        }
        if new {
            if race && self.epoch == 0 {
                return Err(io::Error::other(
                    "Connect during practice or qualifying before the race.",
                ));
            }
            if !matches!(kind, 0 | 4 | 10) {
                return Err(io::Error::other("Unsupported server session."));
            }
            if race && present != 3 {
                return Err(io::Error::other("The race countdown has ended."));
            }
            if !race && present != 63 {
                return Ok(None);
            }
            let start = self.begin(clock, grid.cloned(), clock_origin, Instant::now());
            let epoch = self.epoch;
            outside.reset();
            if race {
                let local: Vec<_> = peers
                    .iter()
                    .map(|p| json!({"number":p.car.number,"carId":p.car.car_id}))
                    .collect();
                let mut race = json!({"op":"race","epoch":epoch,"startMs":start,
                    "grid":grid,"local":local,"schedule":frame});
                // For a full lap, omit the distance. A null value is invalid.
                if let Some(approach) = peers[0].plan.approach {
                    race["formationM"] = json!(approach.formation_m);
                }
                return Ok(Some(race));
            }
            let cars: Vec<_> = peers
                .iter()
                .map(|p| json!({"number":p.car.number,"slot":p.car.slot}))
                .collect();
            return Ok(Some(
                json!({"op":"pitclock","epoch":epoch,"startMs":start,"index":index,"cars":cars,"schedule":frame}),
            ));
        }
        if self.finished || (!race && peers.iter().any(|p| p.grid.is_some())) {
            return Ok(None);
        }
        let epoch = self.epoch;
        if race {
            if self.grid.as_ref() != grid {
                self.grid = grid.cloned();
                return Ok(Some(json!({"op":"regrid","epoch":epoch,"grid":grid})));
            }
            if present > self.seen && self.seen & 8 == 0 {
                self.seen = present;
                return Ok(Some(json!({"op":"signal","epoch":epoch,"schedule":frame})));
            }
            if self.green_timeout(self.origin.unwrap().elapsed(), peers[0].plan) {
                return Err(io::Error::other(
                    "No green signal. Check the formation settings and the lead car.",
                ));
            }
        }
        let target = self.next_batch_at();
        record.check_delay(target, Instant::now())?;
        // Capture the other cars before the wait. The field projects
        // these positions once during the next 12 steps.
        let observed = self.batch_traffic(outside, Instant::now());
        thread::sleep(target.saturating_duration_since(Instant::now()));
        let updates: Vec<_> = peers
            .iter()
            .map(|p| {
                json!({
                    "number":p.car.number, "carId":p.car.car_id,
                    "connectionId":p.car.connection_id, "sequence":p.sequence
                })
            })
            .collect();
        Ok(Some(
            json!({"op":"advance","epoch":epoch,"ticks":12,"updates":updates,"traffic":{"tick":self.tick,"cars":observed}}),
        ))
    }
}

#[cfg(test)]
mod trials {
    use super::*;

    // Check the encoded time before any socket write or server correction.
    // Use elapsed time for the deadline. Only the wire clock wraps.
    pub(super) fn check_motion_clock(
        reply: &Reply<'_>,
        cars: usize,
        run: &Run,
        origin: Instant,
        now: Instant,
    ) {
        let packets = reply.updates.as_ref().unwrap();
        let end = reply.fields["tick"].as_u64().unwrap();
        // A final partial batch can end before the next sample.
        let sample = run.tick / 12 * 12 + 12;
        if end < sample {
            assert!(packets.is_empty());
            return;
        }
        assert_eq!(packets.len(), cars);
        let due = run.origin.unwrap() + Duration::from_micros(sample * 2500);
        assert!(
            due <= now,
            "Early motion at epoch {}, tick {sample}",
            run.epoch
        );
        let expected = due.duration_since(origin).as_millis() as u32;
        for packet in packets {
            let stamp = u32::from_le_bytes(packet.bytes[6..10].try_into().unwrap());
            assert_eq!(stamp, expected, "Car #{} at tick {sample}", packet.number);
        }
    }

    #[test]
    fn keep_the_sample_time_when_the_clock_wraps_and_delivery_is_late() {
        let course = ClosedCourse::mixed().unwrap();
        let reports = Reports {
            motion: Some(12),
            ..Reports::default()
        };
        let mut field = None;
        let mut locations = updates::Locations::default();
        let origin = Instant::now();
        let start = (1_u64 << 32) - 15;
        let run = Run {
            epoch: 2,
            origin: Some(origin + Duration::from_millis(start)),
            ..Run::default()
        };
        let grid = json!({"op":"grid","epoch":2,"startMs":start,
            "cars":[{"number":33,"slot":1}],"releaseMs":500,"greenMs":3000});
        handle(
            &course,
            reports,
            &mut field,
            &mut locations,
            &serde_json::to_vec(&grid).unwrap(),
        )
        .unwrap();
        let step = br#"{"op":"advance","epoch":2,"ticks":12,"updates":[{"number":33,"connectionId":1,"carId":1001,"sequence":0}]}"#;
        let Response::Once(reply) =
            handle(&course, reports, &mut field, &mut locations, step).unwrap()
        else {
            unreachable!()
        };
        assert_eq!(reply.fields["tick"], 12);
        let due = run.origin.unwrap() + Duration::from_millis(30);
        check_motion_clock(&reply, 1, &run, origin, due);
        check_motion_clock(&reply, 1, &run, origin, due + Duration::from_millis(80));
    }

    #[test]
    fn wait_for_pit_traffic_and_keep_a_later_release() {
        let course = ClosedCourse::mixed().unwrap();
        for (ms, tick) in [(0, 100), (500, 200)] {
            let entries = vec![Entry { slot: 2, number: 7 }];
            let pits = Pits::new(&course, entries, 1, 0, ms).unwrap();
            let mut field = Some(Active::Pits("practice".into(), Box::new(pits)));
            wait_for_traffic(&mut field);
            let pits = field.as_mut().unwrap().pits().unwrap();
            assert_eq!(pits.release_tick, tick);
            let before = pits.field.cars()[0].motion.center;
            pits.advance_with_traffic(1, tick as u32, None).unwrap();
            assert_eq!(pits.field.cars()[0].motion.center, before);
            pits.advance_with_traffic(1, 100, None).unwrap();
            assert_ne!(pits.field.cars()[0].motion.center, before);
        }
    }

    #[test]
    fn poll_at_the_deadline_before_the_last_batch_even_for_a_partial_batch() {
        let origin = Instant::now();
        let mut run = Run {
            origin: Some(origin),
            tick: 2376,
            ..Run::default()
        };
        let due = origin + Duration::from_secs(6);
        let full = Closing::with_times(3200., 4000., 6000., true).unwrap();
        let mut short = Closing::with_times(3200., 4000., 5990., true).unwrap();
        assert!(run.final_poll_at(Some(&short)).is_none());
        run.tick += 12;
        assert_eq!(run.final_poll_at(Some(&short)), Some(due));
        assert_eq!(run.final_poll_at(Some(&full)), Some(due));
        assert_eq!(run.next_batch_at(), due);
        short.extend_end(7000.);
        assert!(run.final_poll_at(Some(&short)).is_none());
        run.finished = true;
        assert!(run.final_poll_at(Some(&full)).is_none());
    }

    #[test]
    fn accept_only_matching_race_results_and_keep_absolute_positions() {
        use crate::{independent::Assignment, roster::RaceRow};
        let run = Run {
            kind: 10,
            index: 2,
            seen: 63,
            epoch: 3,
            tick: 44000,
            ..Run::default()
        };
        let first = Assignment {
            number: 40,
            car_id: 7,
            slot: 1,
            model: 35,
            udp_port: 1,
            connection_id: 11,
        };
        let second = Assignment {
            number: 11,
            car_id: 9,
            slot: 2,
            connection_id: 12,
            ..first
        };
        let entries = [
            Entry {
                number: 40,
                slot: 3,
            },
            Entry {
                number: 11,
                slot: 4,
            },
        ];
        let mut rows = [
            RaceRow {
                id: 20,
                number: 5,
                position: 1,
                best_ms: Some(61000),
                laps: 9,
            },
            RaceRow {
                id: 9,
                number: 11,
                position: 2,
                best_ms: Some(62000),
                laps: 8,
            },
            RaceRow {
                id: 7,
                number: 40,
                position: 3,
                best_ms: None,
                laps: 2,
            },
        ];
        let end = |state: &Run, data: &[RaceRow]| {
            state.server_finish(2, data, &entries, [first, second].into_iter())
        };
        let report = end(&run, &rows).unwrap().unwrap();
        assert_eq!(
            report["cars"],
            json!([
                {"number":11, "slot":4, "position":2, "bestMs":62000, "completed":8},
                {"number":40, "slot":3, "position":3, "bestMs":null, "completed":2}
            ])
        );
        assert_eq!(report["phase"], "ended");
        assert_eq!(report["connected"], 0);
        assert_eq!(report["laps"], json!([]));
        for (kind, index, seen) in [(4, 2, 63), (10, 1, 63), (10, 2, 7)] {
            let state = Run {
                kind,
                index,
                seen,
                ..Run::default()
            };
            assert!(end(&state, &rows).unwrap().is_none());
        }
        assert!(end(&run, &rows[..2]).is_err());
        rows[1].number = 40;
        assert!(end(&run, &rows).is_err());
        rows[1].number = 11;
        rows[1].id = 70;
        assert!(end(&run, &rows).is_err());
    }

    #[test]
    fn stop_at_a_new_session_after_the_race_flag() {
        let mut run = Run::default();
        assert!(run.needs_start(0, 0).unwrap());
        run.epoch = 1;
        assert!(run.needs_start(1, 4).unwrap());
        run.kind = 4;
        run.index = 1;
        assert!(run.needs_start(2, 10).unwrap());
        run.kind = 10;
        run.index = 2;
        run.seen = 63;
        assert!(!run.needs_start(2, 10).unwrap());
        for (index, kind) in [(0, 0), (0, 4), (2, 4), (3, 10)] {
            let error = run.needs_start(index, kind).unwrap_err();
            assert!(error.to_string().contains("Check the server results"));
        }
    }

    #[test]
    fn a_late_grid_uses_only_the_remaining_countdown() {
        let origin = Instant::now();
        let course = ClosedCourse::mixed().unwrap();
        // Start the hold at 8 s. Repeat with the hold 512 ms before
        // the 32-bit clock wraps. In both cases the grid takes 800 ms.
        for (hold, elapsed) in [(8000_f32, 8800_u64), (-512., (1_u64 << 32) + 288)] {
            let mut frame = vec![40, 1];
            for boundary in [hold, hold + 3000.] {
                frame.push(1);
                frame.extend(boundary.to_le_bytes());
            }
            frame.extend([0; 5]);
            let mut tail = [0; 23];
            tail[18] = 10;
            frame.extend(tail);
            let clock = Schedule::decode(&frame).unwrap();
            let grid = vec![63, 1, 5, 0, 1, 0, 0, 0, 0, 2];
            let mut run = Run {
                epoch: 1,
                tick: 120,
                finished: true,
                ..Run::default()
            };
            let now = origin + Duration::from_millis(elapsed);
            let start = run.begin(&clock, Some(grid.clone()), origin, now);
            assert_eq!(run.release_ms, 2200.);
            assert_eq!(run.origin, Some(now));
            assert_eq!((run.epoch, run.tick, run.finished), (2, 0, false));
            assert_eq!(start, elapsed as u32);
            let mut worker = Worker::from_server(
                &course,
                vec![LocalCar {
                    car_id: 5,
                    number: 101,
                }],
                2,
                start,
                &grid,
                &frame,
                Some(150.),
            )
            .unwrap();
            // The phase applies at the start of the physics step.
            for _ in 0..8 {
                worker.advance(2, 110).unwrap();
            }
            assert_eq!(worker.phase(), Phase::Hold);
            worker.advance(2, 1).unwrap();
            assert_eq!(worker.phase(), Phase::Formation);
        }
    }

    #[test]
    fn keep_the_clock_across_practice_qualifying_and_race() {
        let origin = Instant::now();
        let mut run = Run::default();
        for (index, kind) in [0, 4, 10].into_iter().enumerate() {
            let time = 90000 * index as u64;
            let clock = Schedule {
                index: index as u8,
                kind,
                present: if kind == 10 { 3 } else { 63 },
                bounds: [time as f64; 7],
            };
            let now = origin + Duration::from_millis(time + 450);
            assert_eq!(run.begin(&clock, None, origin, now), time as u32 + 450);
            assert_eq!(run.epoch, index as u64 + 1);
            assert_eq!(run.origin, Some(now));
        }
    }

    #[test]
    fn check_settings_before_loading_files_or_opening_sockets() {
        let mut config = PrivateSession {
            host: Ipv4Addr::new(192, 0, 2, 1),
            tcp: 49632,
            udp: 49631,
            track: "misano".into(),
            count: 1,
            password: String::new(),
            folder: "unused".into(),
            timing: None,
        };
        let check = |c: &PrivateSession| {
            assert!(c
                .run(&AtomicBool::new(false), |_| panic!("Unexpected load"))
                .is_err());
        };
        // A unicast destination can reach the layout reader. Empty data
        // stops the session before it can open a connection.
        let mut loading = false;
        let error = config
            .run_with_layout(
                &[],
                &AtomicBool::new(false),
                &std::sync::mpsc::channel().1,
                None,
                |_| loading = true,
            )
            .unwrap_err();
        assert!(loading);
        assert_eq!(error.kind(), io::ErrorKind::UnexpectedEof);
        config.host = Ipv4Addr::BROADCAST;
        check(&config);
        config.host = Ipv4Addr::LOCALHOST;
        for n in [0, 25] {
            config.count = n;
            check(&config);
        }
        config.count = 1;
        config.timing = Some([100., f64::NAN, 123.]);
        check(&config);
    }

    #[test]
    #[ignore = "requires a private local ACCD server and circuit files"]
    fn drive_private() {
        let track = std::env::var("BOT_TEST_TRACK").unwrap();
        let timing = std::env::var("BOT_TEST_DISTANCES").ok().map(|s| {
            s.split_whitespace()
                .map(|v| v.parse::<f64>().unwrap())
                .collect::<Vec<_>>()
                .try_into()
                .unwrap()
        });
        let count = std::env::var("BOT_TEST_CARS").unwrap().parse().unwrap();
        let config = PrivateSession {
            host: Ipv4Addr::LOCALHOST,
            tcp: 49632,
            udp: 49631,
            track,
            count,
            password: String::new(),
            folder: std::env::var_os("BOT_TEST_LAYOUTS").unwrap().into(),
            timing,
        };
        let stop = AtomicBool::new(false);
        let mut previous = String::new();
        let require_results = std::env::var_os("BOT_TEST_RESULTS").is_some();
        let finish = require_results || std::env::var_os("BOT_TEST_FINISH").is_some();
        let mut received = false;
        let mut ended = false;
        let mut green = false;
        let mut timed = std::collections::BTreeSet::new();
        config
            .run(&stop, |row| {
                let key = format!("{} {}", row["session"], row["phase"]);
                if key != previous {
                    println!("Phase {key} {}", row["tick"]);
                    previous = key;
                }
                green |= row["phase"] == "green";
                for lap in row["laps"].as_array().into_iter().flatten() {
                    println!("{} lap {lap}", row["session"]);
                    if row["session"] == "race" && lap["valid"] == true {
                        timed.insert(lap["number"].as_u64().unwrap());
                    }
                }
                if row["serverResults"] == true {
                    assert!(!received);
                    received = true;
                    let cars = row["cars"].as_array().unwrap();
                    assert_eq!(cars.len(), usize::from(count));
                    let mut position = 0;
                    for car in cars {
                        let place = car["position"].as_u64().unwrap();
                        assert!(place > position);
                        position = place;
                        assert!(timed.contains(&car["number"].as_u64().unwrap()));
                        assert!(car["completed"].as_u64().unwrap() > 0);
                        assert!(car["bestMs"].as_u64().unwrap() > 0);
                    }
                    println!("Server results {}", row["cars"]);
                }
                ended |= row["session"] == "race" && row["phase"] == "ended";
                if !finish && timed.len() == usize::from(count) {
                    stop.store(true, Ordering::Relaxed);
                }
            })
            .unwrap();
        assert!(green);
        assert!(!finish || ended);
        assert!(!require_results || received, "No final server standings.");
        assert_eq!(timed.len(), usize::from(count));
    }
}
