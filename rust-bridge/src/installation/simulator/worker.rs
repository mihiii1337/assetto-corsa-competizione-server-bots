//! Native end-to-end Misano session. The simulator never leaves its owner thread.
use super::Simulator;
use crate::{
    clock::Crossing,
    join::{Join, Rejection},
    world::starter::{Car, Starters},
};
use serde::Deserialize;
use serde_json::{json, Value};
use std::{
    collections::{BTreeMap, VecDeque},
    fs, io,
    net::Ipv4Addr,
    path::{Path, PathBuf},
    thread,
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};
#[path = "../../../../atomic_file.rs"]
mod atomic_file;
mod disk;
mod peer;
mod recovery;
mod release;
use peer::Peer;
#[derive(Deserialize)]
struct Config {
    host: Ipv4Addr,
    tcp: u16,
    udp: u16,
    password: String,
    game: PathBuf,
    scene: PathBuf,
    count: usize,
    track: String,
    #[serde(rename = "preparedProfile")]
    profile: Profile,
    #[serde(default, rename = "traceMisanoBMW")]
    trace: bool,
}
#[derive(Deserialize)]
struct Profile {
    baseline: PathBuf,
    rolling: PathBuf,
    directory: PathBuf,
    departures: Vec<(u16, u8, f64)>,
}
fn err(text: impl Into<String>) -> io::Error {
    io::Error::other(text.into())
}
trait EngineResult<T> {
    fn at(self, name: &str) -> io::Result<T>;
}
impl<T> EngineResult<T> for crate::Result<T> {
    fn at(self, name: &str) -> io::Result<T> {
        self.map_err(|code| err(format!("Misano: {name} failed ({code})")))
    }
}
fn write(path: &str, v: Value) -> io::Result<()> {
    let tmp = format!("{path}.tmp");
    fs::write(&tmp, serde_json::to_vec(&v)?)?;
    atomic_file::replace(tmp, path)
}
fn status(mut v: Value) -> io::Result<()> {
    v["wallTime"] = json!(SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_secs_f64());
    v["bridgeBackend"] = json!("rust");
    v["clockBackend"] = json!("rust");
    v["track"] = json!("misano");
    write("status.json", v)
}
pub fn drive() -> io::Result<()> {
    let result = run();
    if let Err(e) = &result {
        let mut failure = json!({"phase":"failed","error":e.to_string()});
        if let Some(reason) = Rejection::from_error(e) {
            failure["joinRejectCode"] = json!(reason.code);
        }
        status(failure)?;
    }
    result
}
fn stop() -> bool {
    Path::new("stop").exists()
}
fn finish() -> io::Result<()> {
    status(json!({"phase":"stopped"}))
}
#[derive(Deserialize)]
struct Command {
    worker: u32,
    id: u64,
    action: String,
    number: u16,
}
struct Job {
    num: u16,
    seq: Option<u64>,
    handle: thread::JoinHandle<io::Result<Peer>>,
}
type Peers = BTreeMap<u16, Peer>;
struct Control {
    disk: disk::Disk,
    done: u64,
    pending: Option<Job>,
    requested: VecDeque<u16>,
    ids: BTreeMap<u16, (i32, u8)>,
    next_release: u64,
    next_join: Instant,
    last_message: String,
}
impl Control {
    fn state(&self, peers: &Peers) -> io::Result<()> {
        self.disk.state(
            json!({"worker":std::process::id(),"done":self.done,"active":peers.keys().collect::<Vec<_>>(),"message":self.last_message,"pending":self.pending.as_ref().map(|j|j.num)}),
        )
    }
    fn poll(&mut self, c: &Config, w: &mut Simulator, peers: &mut Peers) -> io::Result<()> {
        if self
            .pending
            .as_ref()
            .is_some_and(|j| j.handle.is_finished())
        {
            let job = self.pending.take().unwrap();
            let n = job.num;
            match job.handle.join().map_err(|_| err("Join thread failed"))? {
                Ok(mut p)
                    if !peers
                        .values()
                        .any(|other| other.pit == p.pit || other.car == p.car) =>
                {
                    w.park(p.id, p.pit).at("assigned pit")?;
                    w.set_member(p.id, true).at("activate driver")?;
                    self.next_release = (w.tick + 140).max(self.next_release);
                    p.release = Some(self.next_release);
                    self.next_release += 1200;
                    p.location(2);
                    eprintln!("Bot #{n} joined in pit {}", p.pit);
                    peers.insert(n, p);
                    self.last_message = format!("Joined #{n}");
                }
                other => {
                    self.last_message = match other {
                        Err(e) if Rejection::from_error(&e).is_some_and(Rejection::stops_batch) => {
                            self.requested.clear();
                            if peers.is_empty() && job.seq.is_none() {
                                // First join refused. Preserve the server reason through
                                // to the GUI and never retry the same settings per driver.
                                return Err(e);
                            }
                            // A manual addition or partial field must not disconnect
                            // anyone already driving.
                            e.to_string()
                        }
                        Err(e) => format!("#{n}: {e}"),
                        _ => format!("#{n}: duplicate assigned slot"),
                    };
                    eprintln!("{}", self.last_message);
                }
            }
            if let Some(id) = job.seq {
                self.done = id;
            }
            self.next_join = Instant::now() + Duration::from_millis(350);
            self.state(peers)?;
        }
        if self.pending.is_some() || Instant::now() < self.next_join {
            return Ok(());
        }
        let request = self
            .disk
            .command()
            .filter(|r| r.worker == std::process::id() && r.id == self.done + 1);
        let (n, seq) = if let Some(r) = request {
            if r.action == "remove" {
                if let Some(p) = peers.remove(&r.number) {
                    w.set_member(p.id, false).at("remove")?;
                    w.grid_slots.remove(&p.id);
                }
                self.requested.retain(|&n| n != r.number);
                self.done = r.id;
                self.last_message = format!("Removed #{}", r.number);
                return self.state(peers);
            }
            if r.action != "add"
                || !self.ids.contains_key(&r.number)
                || peers.contains_key(&r.number)
            {
                self.done = r.id;
                self.last_message =
                    "Unknown command, unavailable or already connected driver".into();
                return self.state(peers);
            }
            (r.number, Some(r.id))
        } else if let Some(n) = self.requested.pop_front() {
            if peers.contains_key(&n) {
                return Ok(());
            }
            (n, None)
        } else {
            return Ok(());
        };
        let (id, model) = self.ids[&n];
        let spec = Join {
            host: c.host,
            tcp: c.tcp,
            udp: c.udp,
            password: c.password.clone(),
            number: n,
            model,
            identity: format!("ACCD-LOCAL-ORIGINAL-AI-{n}"),
            team: "Server Bots".into(),
            first: "AI".into(),
            last: format!("Driver {n}"),
            short: "BOT".into(),
        };
        self.pending = Some(Job {
            num: n,
            seq,
            handle: thread::Builder::new().spawn(move || Peer::open(spec, id))?,
        });
        Ok(())
    }
}
fn run() -> io::Result<()> {
    let c: Config =
        serde_json::from_reader(io::stdin().lock()).map_err(|_| err("Invalid driver settings"))?;
    if c.track != "misano"
        || !(c.host.is_loopback() || c.host.is_private())
        || c.count > 24
        || c.tcp == 0
        || c.udp == 0
    {
        return Err(err("Check Misano, LAN endpoint and driver count"));
    }
    status(json!({"phase":"loading-world"}))?;
    let mut w = Simulator::open(&c.game).at("installed game")?;
    w.scene(&c.scene).at("scene")?;
    let mut ids = BTreeMap::new();
    for (&id, m) in &w.models {
        let n = serde_json::from_value::<u16>(m["raceNumber"].clone())?;
        let model = serde_json::from_value::<u8>(m["carModel"].clone())?;
        if ids.insert(n, (id, model)).is_some() {
            return Err(err("Duplicate bot number"));
        }
    }
    if ids.len() != 24
        || c.profile.departures.len() != 24
        || c.profile
            .departures
            .iter()
            .any(|(n, m, _)| ids.get(n).map(|i| i.1) != Some(*m))
    {
        return Err(err("Misano driver profile does not match the scene"));
    }
    for id in w.models.keys().copied().collect::<Vec<_>>() {
        if stop() {
            return finish();
        }
        w.construct_driver(id).at("driver construction")?;
    }
    w.restore_field(&c.profile.rolling).at("field restore")?;
    w.garage_reference(&c.profile.baseline)
        .at("pit reference")?;
    w.open_grid(&c.profile.directory.join("race-start"))
        .at("race reference")?;
    w.timing(&c.profile.rolling).at("timing gates")?;
    w.accelerate().at("Windows Hypervisor Platform")?;
    w.prepare_governor().at("formation controls")?;
    status(json!({"phase":"physics-preflight"}))?;
    for _ in 0..160 {
        w.step().at("warmup")?
    }
    let start = Instant::now();
    for _ in 0..800 {
        w.step().at("preflight")?
    }
    let hz = 800. / start.elapsed().as_secs_f64();
    eprintln!("24-car preflight {hz:.1} Hz");
    if hz < 400. {
        return status(
            json!({"phase":"insufficient-physics-rate","measuredHz":hz,"requiredHz":400}),
        );
    }
    for &(id, _) in ids.values() {
        w.set_member(id, false).at("suspend driver")?
    }
    let mut order = c.profile.departures.clone();
    order.sort_by(|a, b| a.2.total_cmp(&b.2));
    let mut control = Control {
        disk: disk::Disk::start()?,
        ids,
        done: 0,
        pending: None,
        requested: order.into_iter().take(c.count).map(|d| d.0).collect(),
        next_release: 0,
        next_join: Instant::now(),
        last_message: String::new(),
    };
    let mut peers = Peers::new();
    let mut lost = Vec::new();
    control.state(&peers)?;
    let mut report = Report::new(hz, c.trace);
    let mut buf = vec![0; 65536];
    let mut race = false;
    let mut departures = release::Queue::default();
    let mut traffic = super::traffic::Traffic::default();
    let mut first = w.tick;
    let mut t0 = Instant::now();
    let mut last_poll = t0 - Duration::from_secs(1);
    let mut last_send = last_poll;
    let mut last_info = last_poll;
    let mut since = t0;
    let mut window = first;
    loop {
        let now = Instant::now();
        let debt = (now - t0).as_secs_f64() * 400. - (w.tick - first) as f64;
        if debt > 800. {
            control.disk.close()?;
            return status(
                json!({"phase":"fell-behind-real-time","lagMs":debt*2.5,"tick":w.tick,"slowWorkerCalls":report.slow,"recentPhysicsClock":report.windows,"stagePeaksMs":report.maxima}),
            );
        }
        report.peak = report.peak.max(debt * 2.5);
        if now - last_poll >= Duration::from_millis(40) {
            last_poll = now;
            if control.disk.stopping()? {
                if !report.records.is_empty() {
                    control.disk.rows(std::mem::take(&mut report.records))?;
                }
                control.disk.close()?;
                return finish();
            }
            control.poll(&c, &mut w, &mut peers)?;
            if c.count > 0
                && peers.is_empty()
                && control.pending.is_none()
                && control.requested.is_empty()
            {
                return Err(err(format!(
                    "No drivers connected. {}",
                    control.last_message
                )));
            }
        }
        if now - last_info >= Duration::from_millis(350) {
            last_info = now;
            if now - since >= Duration::from_secs(2) {
                let elapsed = (now - since).as_secs_f64();
                report.windows.push_back(json!({"elapsedS":(now-report.start).as_secs_f64(),"hz":(w.tick-window) as f64/elapsed}));
                if report.windows.len() > 12 {
                    report.windows.pop_front();
                }
                since = now;
                window = w.tick;
            }
            report.show(&w, &peers, &control, &traffic)?;
        }
        report.measure("control", now);
        if peers.is_empty() {
            first = w.tick;
            t0 = now;
            since = now;
            window = w.tick;
            thread::sleep(Duration::from_millis(5));
            continue;
        }
        if debt < 1. {
            thread::sleep(Duration::from_micros(400));
            continue;
        }
        let network = Instant::now();
        let stamp = w.epoch.unwrap() + w.tick as f64 * 2.5;
        let publish = now - last_send >= Duration::from_millis(30);
        if w.tick.is_multiple_of(4) || publish {
            for n in lost.drain(..) {
                if let Some(p) = peers.remove(&n) {
                    w.set_member(p.id, false).at("send disconnect")?;
                    w.grid_slots.remove(&p.id);
                    control.state(&peers)?;
                }
            }
            let owned: Vec<_> = peers.values().map(|p| p.car).collect();
            let primary = peers.keys().next().copied();
            for (&n, p) in peers.iter_mut() {
                if let Err(e) = p.poll(
                    stamp.round_ties_even() as i64 as u32,
                    &mut buf,
                    Some(n) == primary,
                    &owned,
                ) {
                    lost.push(n);
                    control.last_message = format!("#{n}: {e}");
                    eprintln!("{}", control.last_message);
                }
            }
            for n in lost.drain(..) {
                let p = peers.remove(&n).unwrap();
                w.set_member(p.id, false).at("disconnect")?;
                w.grid_slots.remove(&p.id);
                control.state(&peers)?;
            }
            if peers.is_empty() {
                continue;
            }
            transition(&mut w, &mut peers, stamp, &mut race)?;
            {
                let current: Vec<_> = peers.values().map(|p| p.car).collect();
                let p = peers.values_mut().next().unwrap();
                traffic
                    .poll(&mut w, &current, &p.models, &mut p.incoming, stamp)
                    .at("external participant")?;
            }
        }
        report.measure("networkAndGrid", network);
        let step = Instant::now();
        departures.update(&mut w, &mut peers, &traffic)?;
        report.holds = departures.holds;
        if w.tick.is_multiple_of(4) {
            traffic.refresh(&w).at("opponent view")?;
        }
        w.step().map_err(|code| {
            eprintln!(
                "Failed physics tick {} with {} local and {} remote cars",
                w.tick,
                peers.len(),
                traffic.bodies().count()
            );
            err(format!("Misano: physics step failed ({code})"))
        })?;
        report.measure("physics", step);
        if report.recovery.due(w.tick, debt) {
            report.recovery.observe(&w, &peers, stamp + 2.5, now);
        }
        let send = Instant::now();
        if step.elapsed() > Duration::from_millis(20) {
            if report.slow.len() >= 20 {
                report.slow.pop_front();
            }
            report
                .slow
                .push_back(json!({"tick":w.tick,"stepMs":step.elapsed().as_secs_f64()*1000.}));
        }
        if traffic.active() {
            for (id, other) in traffic.contacts(&w).at("collision reports")? {
                if let Some(p) = peers.values_mut().find(|p| p.id == id) {
                    p.contact(other, (stamp + 2.5).round_ties_even() as i64 as u32);
                }
            }
        }
        for (&n, p) in peers.iter_mut() {
            if w.tick.is_multiple_of(4) && p.release.is_none() {
                let mut out = [Crossing::default(); 3];
                let mut location = 0;
                let count = w
                    .timing_sample(p.id, &mut out, &mut location)
                    .at("lap clock")?;
                if location > 0 {
                    p.location(location as u8)
                }
                for &e in &out[..count] {
                    p.sample(e);
                }
            }
            if publish {
                let packet = w
                    .motion(
                        p.id,
                        p.conn,
                        p.car,
                        p.seq,
                        (stamp + 2.5).round_ties_even() as i64 as u32,
                    )
                    .at("motion")?;
                if let Err(e) = p.send(&packet) {
                    control.last_message = format!("#{n}: {e}");
                    eprintln!("{}", control.last_message);
                    lost.push(n);
                    continue;
                }
                let xyz = w.position(p.id).at("body")?;
                if p.last_pos.is_none_or(|q| dist(xyz, q) > 0.5) {
                    p.last_pos = Some(xyz);
                    p.stopped_since = Some(now);
                }
                if c.trace && n == 28 {
                    report.trace(&packet, xyz, w.tick, &control.disk)?;
                }
            }
        }
        if publish {
            last_send = now;
        }
        report.measure("timingAndSend", send);
    }
}
fn dist(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|i| (a[i] - b[i]).powi(2)).sum::<f64>().sqrt()
}

fn transition(w: &mut Simulator, peers: &mut Peers, stamp: f64, race: &mut bool) -> io::Result<()> {
    let current = peers
        .values()
        .filter(|p| p.session.initialized != 0 && p.session.schedule.present != 0)
        .max_by_key(|p| (p.session.epoch, p.session.schedule.kind == 10))
        .map(|p| p.session.schedule);
    let Some(schedule) = current else {
        return Ok(());
    };
    let adapter = w
        .adapters
        .as_ref()
        .ok_or_else(|| err("Missing simulator adapter"))?;
    if schedule.kind != 10 {
        if *race {
            adapter.limit(&w.g, 0.).at("release controls")?;
            w.end_grid().at("end grid")?;
            for (i, p) in peers.values_mut().enumerate() {
                w.park(p.id, p.pit).at("return to pit")?;
                p.grid = None;
                p.release = Some(w.tick + 140 + 1200 * i as u64);
                p.location(2);
            }
            *race = false;
        }
        return Ok(());
    }
    let phase = schedule.phase(stamp);
    if !*race {
        adapter.limit(&w.g, 70.).at("formation limit")?;
        w.g.write(adapter.close_data().at("governor statistics")?, [0u8; 600])
            .at("reset speed peaks")?;
        *race = true;
    }
    if phase <= 1 {
        if peers.values().any(|p| {
            w.grid_slots
                .get(&p.id)
                .is_some_and(|&slot| Some(slot) != p.grid)
        }) {
            w.end_grid().at("grid reordering")?;
        }
        for p in peers.values_mut() {
            if let Some(slot) = p.grid {
                if w.grid_slots.get(&p.id) != Some(&slot) {
                    w.place_on_grid(p.id, slot).at("server starting slot")?;
                    p.release = None;
                    p.location(1);
                    eprintln!("Grid {} assigned to car {}", slot, p.car);
                }
            }
        }
    }
    if !w.grid_slots.is_empty() {
        let pole = if let Some((&id, _)) = w.grid_slots.iter().find(|(_, v)| **v == 1) {
            w.g.read::<f32>(w.drivers[&id].0 + 0x5ff8)
                .at("leader position")? as f64
        } else {
            f64::NAN
        };
        w.start_phase(phase, stamp, pole).at("formation phase")?;
    }
    Ok(())
}
struct Report {
    recovery: recovery::Monitor,
    holds: u64,
    maxima: BTreeMap<&'static str, f64>,
    start: Instant,
    hz: f64,
    windows: VecDeque<Value>,
    slow: VecDeque<Value>,
    peak: f64,
    trace: bool,
    count: u64,
    records: Vec<Value>,
}
impl Report {
    fn new(hz: f64, trace: bool) -> Self {
        Self {
            recovery: recovery::Monitor::default(),
            holds: 0,
            maxima: BTreeMap::new(),
            start: Instant::now(),
            hz,
            windows: VecDeque::new(),
            slow: VecDeque::new(),
            peak: 0.,
            trace,
            count: 0,
            records: Vec::new(),
        }
    }
    fn measure(&mut self, stage: &'static str, start: Instant) {
        let ms = start.elapsed().as_secs_f64() * 1000.;
        let peak = self.maxima.entry(stage).or_default();
        *peak = peak.max(ms);
    }
    fn trace(
        &mut self,
        packet: &[u8; 68],
        xyz: [f64; 3],
        tick: u64,
        disk: &disk::Disk,
    ) -> io::Result<()> {
        if self.count >= 20000 {
            return Ok(());
        }
        self.records
            .push(json!({"tick":tick,"xyz":xyz,"motion":&packet[5..]}));
        self.count += 1;
        if self.records.len() >= 16 {
            disk.rows(std::mem::take(&mut self.records))?;
        }
        Ok(())
    }
    fn show(
        &self,
        w: &Simulator,
        peers: &Peers,
        control: &Control,
        traffic: &super::traffic::Traffic,
    ) -> io::Result<()> {
        let mut assigned = json!({});
        let mut times = json!({});
        let mut measured = json!({});
        let mut stationary = json!({});
        let mut closing = json!({});
        let mut visible = json!({});
        for (&n, p) in peers {
            let k = n.to_string();
            assigned[&k] = json!(p.car);
            visible[&k] = json!(p.display);
            let t = &p.times;
            times[&k] = json!({"laps":t.laps,"eligible":t.eligible,"sectors":t.sectors});
            measured[&k] = json!({"lastMeasuredLap":{"lapMs":t.last},"lastMeasuredVerdict":[t.verdict],"completeMeasuredLaps":t.measured});
            if let Some(s) = p.stopped_since.filter(|s| s.elapsed().as_secs() > 1) {
                stationary[&k] = json!({"seconds":s.elapsed().as_secs_f64(),"position":p.last_pos});
                if let Some(sample) = self.recovery.starters.stationary.get(&u32::from(n)) {
                    stationary[&k]["engine"] = json!(sample);
                }
            }
        }
        if let Some(a) = &w.adapters {
            for &slot in w.grid_slots.values() {
                let ptr = a.close_data().at("formation stats")? + 24 * (slot as u64 - 1);
                let ticks = w.g.read::<u64>(ptr).at("formation ticks")?;
                let [last, peak] = w.g.read::<[f64; 2]>(ptr + 8).at("formation speed")?;
                closing[slot.to_string()] = json!({"lastKmh":last,"peakKmh":peak,"ticks":ticks});
            }
        }
        control.disk.snapshot(
            json!({
                "phase": "driving",
                "pitReleaseHolds": self.holds,
                "waitingForRelease": peers.iter().filter(|(_,p)|p.release.is_some()).map(|(&n,_)|n).collect::<Vec<_>>(),
                "stagePeaksMs": self.maxima,
                "externalContacts": traffic.reported,
                "wireSlotByRaceNumber": assigned,
                "displayNumberByRaceNumber": visible,
                "availableNumbers": control.ids.keys().filter(|n| !peers.contains_key(n)
                    && !control.requested.contains(n) && control.pending.as_ref().is_none_or(|j|j.num!=**n)).collect::<Vec<_>>(),
                "raceNumbers": peers.keys().collect::<Vec<_>>(),
                "submittedTimingByRaceNumber": times,
                "recentPhysicsClock": self.windows,
                "slowWorkerCalls": self.slow,
                "worstBacklogMs": self.peak,
                "stationaryDiagnostics": stationary,
                "engineRestartRequests": self.recovery.starters.requests,
                "engineObservationErrors": self.recovery.errors,
                "lapTimingDiagnostics":{"cars":measured},
                "measuredHz": self.hz,
                "externalUpdates": traffic.received,
                "missingModelUpdates": traffic.unknown,
                "perceptionPasses": w.adapters.as_ref().and_then(|a|a.view_count(&w.g).ok()),
                "lastMessage": control.last_message,
                "busyJoining": control.pending.is_some()||!control.requested.is_empty(),
                "bmwCornerTrace": self.trace.then(||json!({"samples":self.count,"file":"bmw-28.jsonl"})),
                "raceFormation":{"mode":w.formation.map(|f|f.mode),"closingSpeeds":closing}
            }),
        )
    }
}

#[cfg(test)]
mod offline;
