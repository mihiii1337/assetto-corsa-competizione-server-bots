//! Native end-to-end session. The simulator never leaves its owner thread.
use super::{Circuit, Simulator};
use crate::{
    clock::Crossing,
    join::{Join, Rejection},
    reference_files,
    track::scene::SurfaceProgress,
    world::starter::{Car, Starters},
};
use serde::Deserialize;
use serde_json::{json, Value};
use sha2::{Digest, Sha256};
use std::{
    collections::{BTreeMap, VecDeque},
    fs,
    io::{self, BufRead},
    net::Ipv4Addr,
    path::{Path, PathBuf},
    thread,
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};
#[path = "../../../../atomic_file.rs"]
mod atomic_file;
mod catch_up;
mod clock;
mod disk;
mod formation_gap;
mod group;
mod peer;
mod recovery;
mod release;
use peer::Peer;
#[derive(Deserialize)]
struct LiveSession {
    host: Ipv4Addr,
    tcp: u16,
    udp: u16,
    password: String,
    count: usize,
}
#[derive(Deserialize)]
struct Config {
    #[serde(default, rename = "checkProfileOnly")]
    check_profile_only: bool,
    #[serde(flatten)]
    session: Option<LiveSession>,
    game: PathBuf,
    scene: PathBuf,
    track: Circuit,
    #[serde(rename = "preparedProfile")]
    profile: Profile,
    #[serde(default, rename = "traceMisanoBMW")]
    trace: bool,
}
impl Config {
    // The launcher omits all connection settings for a profile check. Never
    // infer a check from missing settings or supply defaults for a live run.
    fn live_session(&self) -> io::Result<Option<&LiveSession>> {
        if self.check_profile_only {
            return Ok(None);
        }
        let session = self
            .session
            .as_ref()
            .ok_or_else(|| err("Missing or invalid server settings"))?;
        if !crate::valid_server_endpoint(session.host, session.tcp, session.udp)
            || session.count > 24
        {
            return Err(err("Check the server address, ports and driver count"));
        }
        Ok(Some(session))
    }
}

#[test]
fn only_an_explicit_profile_check_can_run_without_server_settings() {
    let mut input = json!({
        "game":"fixture", "scene":"fixture", "track":"misano",
        "preparedProfile": {
            "track":"misano", "early":"fixture", "baseline":"fixture",
            "rolling":"fixture", "directory":"fixture", "departures":[]
        },
        "host":"127.0.0.1", "tcp":9232, "udp":9231, "password":"", "count":1
    });
    let live = |input: &Value| -> io::Result<bool> {
        let cfg: Config = serde_json::from_value(input.clone())?;
        Ok(cfg.live_session()?.is_some())
    };
    assert!(live(&input).unwrap());
    input["checkProfileOnly"] = json!(false);
    assert!(live(&input).unwrap());
    for field in ["host", "tcp", "udp", "password", "count"] {
        let mut missing = input.clone();
        missing.as_object_mut().unwrap().remove(field);
        assert!(live(&missing).is_err(), "Missing {field}");
    }
    for (field, value) in [
        ("host", json!("0.0.0.0")),
        ("tcp", json!(0)),
        ("count", json!(25)),
    ] {
        let mut invalid = input.clone();
        invalid[field] = value;
        assert!(live(&invalid).is_err(), "Invalid {field}");
    }
    input["checkProfileOnly"] = json!(true);
    assert!(!live(&input).unwrap());
    for field in ["host", "tcp", "udp", "password", "count"] {
        input.as_object_mut().unwrap().remove(field);
    }
    assert!(!live(&input).unwrap());
    input.as_object_mut().unwrap().remove("checkProfileOnly");
    assert!(live(&input).is_err());
}

#[derive(Deserialize)]
struct Profile {
    track: Circuit,
    early: PathBuf,
    baseline: PathBuf,
    rolling: PathBuf,
    directory: PathBuf,
    departures: Vec<(u16, u8, f64)>,
}
impl Profile {
    fn verify(&self, circuit: Circuit, scene: &Path) -> io::Result<[String; 4]> {
        let root = &self.directory;
        let cache = circuit.cache();
        if self.track != circuit
            || self.baseline.parent() != Some(root.join("checkpoint").as_path())
            || self.rolling.parent() != Some(root.join("flying/checkpoint").as_path())
            || match circuit {
                Circuit::Misano => self.early != self.baseline,
                _ => {
                    scene != root.join(&cache)
                        || self.early.parent()
                            != Some(root.join("session-start/checkpoint").as_path())
                }
            }
        {
            return Err(err("The selected circuit and profile do not agree"));
        }
        let hash = |p: &Path| -> io::Result<String> {
            let mut digest = Sha256::new();
            io::copy(&mut reference_files::open(p)?, &mut digest)?;
            Ok(format!("{:x}", digest.finalize()))
        };
        let save = |path: &Path| -> io::Result<[String; 2]> {
            let prefix = path
                .file_name()
                .and_then(|p| p.to_str())
                .and_then(|s| s.strip_suffix("P.json"))
                .filter(|s| !s.is_empty() && s.bytes().all(|b| b.is_ascii_digit()))
                .ok_or_else(|| err("Invalid physics save name"))?;
            Ok([
                hash(path)?,
                hash(&path.with_file_name(format!("{prefix}R.json")))?,
            ])
        };
        let [bp, br] = save(&self.baseline)?;
        let [fp, fr] = save(&self.rolling)?;
        if circuit != Circuit::Misano {
            let proof: Value = serde_json::from_slice(&reference_files::read(
                root.join("provenance.private.json"),
            )?)?;
            let files = &proof["profileSha256"];
            if proof["version"] != 1
                || proof["track"] != circuit.name()
                || files[&cache] != hash(scene)?
            {
                return Err(err("The scene does not match the selected circuit profile"));
            }
            // Use only fixed names and paths selected by the launcher. No reads from manifest paths.
            for file in [
                "garage.private.json",
                "pit-starts.private.json",
                "race-start/original-grid-physics.private.jsonl.gz",
                "race-start/original-formation-slot-rules.private.jsonl.gz",
            ] {
                if files[file] != hash(&root.join(file))? {
                    return Err(err("The pit or grid reference has changed"));
                }
            }
        }
        Ok([bp, br, fp, fr])
    }
}
fn err(text: impl Into<String>) -> io::Error {
    io::Error::other(text.into())
}
trait EngineResult<T> {
    fn at(self, name: &str) -> io::Result<T>;
}
impl<T> EngineResult<T> for crate::Result<T> {
    fn at(self, name: &str) -> io::Result<T> {
        self.map_err(|code| err(format!("{name} failed ({code})")))
    }
}
fn write(path: &str, v: Value) -> io::Result<()> {
    let tmp = format!("{path}.tmp");
    fs::write(&tmp, serde_json::to_vec(&v)?)?;
    atomic_file::replace(tmp, path)
}
fn status(circuit: Option<Circuit>, mut v: Value) -> io::Result<()> {
    v["wallTime"] = json!(SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_secs_f64());
    v["bridgeBackend"] = json!("rust");
    v["clockBackend"] = json!("rust");
    v["track"] = json!(circuit);
    write("status.json", v)
}
/// The launcher places the driver next to its executable or in engine/.
/// Check the resolved paths before any relative status or trace write.
fn session_data(exe: &Path, session: &Path) -> io::Result<PathBuf> {
    let invalid = || err("Start the driver from the launcher in a portable session folder.");
    let data = session.ancestors().nth(2).ok_or_else(invalid)?;
    let root = data.parent().ok_or_else(invalid)?;
    let bin = exe.parent().ok_or_else(invalid)?;
    if (bin != root && bin != root.join("engine"))
        || data.file_name().is_none_or(|n| n != "data")
        || session.parent() != Some(data.join("runs").as_path())
        || !session
            .file_name()
            .and_then(|n| n.to_str())
            .is_some_and(|n| n.starts_with("rust-"))
    {
        return Err(invalid());
    }
    Ok(data.to_owned())
}

#[test]
fn portable_driver_requires_the_launcher_session_directory() {
    let root = Path::new("portable");
    let run = root.join("data/runs/rust-123-456");
    for path in ["driver.exe", "engine/driver.exe"] {
        let exe = root.join(path);
        assert_eq!(session_data(&exe, &run).unwrap(), root.join("data"));
        assert!(session_data(&exe, root).is_err());
        assert!(session_data(&exe, Path::new("other/data/runs/rust-123-456")).is_err());
        assert!(session_data(&exe, &root.join("data/profiles/rust-123-456")).is_err());
        assert!(session_data(&exe, &root.join("data/runs/profile")).is_err());
    }
}

fn read_config(input: impl io::Read) -> io::Result<Config> {
    let mut reader = io::BufReader::new(input);
    if reader.fill_buf()?.first() == Some(&0xF1) {
        reader.consume(1);
        reference_files::receive(&mut reader)?;
    }
    serde_json::from_reader(reader)
        .map_err(|_| err("Invalid driver settings or unsupported circuit"))
}

pub fn drive() -> io::Result<()> {
    let data = session_data(
        &std::env::current_exe()?.canonicalize()?,
        &std::env::current_dir()?.canonicalize()?,
    )?;
    let input = read_config(io::stdin().lock());
    let circuit = input.as_ref().ok().map(|c| c.track);
    let result = input.and_then(|config| run(config, &data));
    if let Err(e) = &result {
        let mut failure = json!({"phase":"failed","error":e.to_string()});
        if let Some(reason) = Rejection::from_error(e) {
            failure["joinRejectCode"] = json!(reason.code);
        }
        status(circuit, failure)?;
    }
    result
}
fn stop() -> bool {
    Path::new("stop").exists()
}
fn finish(circuit: Circuit) -> io::Result<()> {
    status(Some(circuit), json!({"phase":"stopped"}))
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
    fn poll(&mut self, c: &LiveSession, w: &mut Simulator, peers: &mut Peers) -> io::Result<()> {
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
                    p.placed(w.position(p.id).at("assigned pit position")?);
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
        let circuit = w.circuit;
        self.pending = Some(Job {
            num: n,
            seq,
            handle: thread::Builder::new().spawn(move || Peer::open(spec, id, circuit))?,
        });
        Ok(())
    }
}
enum LoadCount {
    Road(SurfaceProgress),
    Car(usize, usize),
}

// Report time from one monotonic clock. The launcher can miss short stages
// between polls. The worker log keeps the start time of each stage.
fn loading_status(stage: &str, counts: Option<LoadCount>, elapsed: Duration) -> Value {
    let mut report = json!({"phase":"loading-world","stage":stage,"elapsedMs":elapsed.as_millis()});
    match counts {
        Some(LoadCount::Road(p)) => {
            report["surfacesLoaded"] = json!(p.loaded);
            report["total"] = json!(p.total);
            report["trianglesLoaded"] = json!(p.triangles);
            report["trianglesTotal"] = json!(p.total_triangles);
        }
        Some(LoadCount::Car(current, total)) => {
            report["car"] = json!(current);
            report["total"] = json!(total);
        }
        None => {}
    }
    report
}

// A circuit can have hundreds of surfaces. Limit status file writes, but
// continue to check for a stop request between all surfaces.
fn report_surface(done: usize, total: usize, since_report: Duration) -> bool {
    done == 1 || done == total || since_report >= Duration::from_secs(1)
}

#[test]
fn distinguish_the_simulated_field_from_connected_drivers() {
    let report = loading_status(
        "cars",
        Some(LoadCount::Car(10, 24)),
        Duration::from_millis(32755),
    );
    assert_eq!(
        report,
        json!({
            "phase":"loading-world","stage":"cars","elapsedMs":32755,"car":10,"total":24
        })
    );
    let report = loading_status("field", None, Duration::from_secs(58));
    assert!(report.get("car").is_none() && report.get("total").is_none());
}

#[test]
fn report_completed_surfaces_separately_from_cars() {
    assert!(report_surface(1, 280, Duration::ZERO));
    assert!(!report_surface(2, 280, Duration::from_millis(999)));
    assert!(report_surface(3, 280, Duration::from_secs(1)));
    assert!(report_surface(280, 280, Duration::ZERO));
    let report = loading_status(
        "circuit",
        Some(LoadCount::Road(SurfaceProgress {
            loaded: 3,
            total: 280,
            triangles: 8647,
            total_triangles: 415596,
        })),
        Duration::from_millis(1225),
    );
    assert_eq!(
        report,
        json!({
            "phase":"loading-world", "stage":"circuit", "elapsedMs":1225,
            "surfacesLoaded":3, "total":280, "trianglesLoaded":8647, "trianglesTotal":415596
        })
    );
}

// Windows readers can hold the previous snapshot longer than the short
// retry period in atomic_file. Only setup can wait for another attempt.
fn publish_loading(
    mut publish: impl FnMut() -> io::Result<()>,
    stopped: impl Fn() -> bool,
) -> io::Result<bool> {
    let mut retries = 0;
    loop {
        if stopped() {
            return Ok(false);
        }
        match publish() {
            Ok(()) => return Ok(true),
            Err(e)
                if cfg!(windows)
                    && matches!(e.raw_os_error(), Some(5 | 32 | 33))
                    && retries < 8 =>
            {
                retries += 1;
                thread::sleep(Duration::from_millis(25));
            }
            Err(e) => return Err(e),
        }
    }
}

#[cfg(all(test, windows))]
mod loading_tests {
    use super::*;
    use std::os::windows::fs::OpenOptionsExt;

    #[test]
    fn replace_the_setup_report_after_a_reader_releases_it() -> io::Result<()> {
        let dir = std::env::temp_dir().join(format!("setup-report-{}", std::process::id()));
        fs::create_dir(&dir)?;
        let path = dir.join("status.json");
        let name = path.to_str().unwrap();
        write(name, json!({"surfacesLoaded":80}))?;
        let mut reader = Some(
            fs::OpenOptions::new()
                .read(true)
                .share_mode(3)
                .open(&path)?,
        );
        let mut attempts = 0;
        let report = json!({"surfacesLoaded":82});
        assert!(publish_loading(
            || {
                attempts += 1;
                if attempts == 2 {
                    assert_eq!(
                        serde_json::from_slice::<Value>(&fs::read(&path)?)?["surfacesLoaded"],
                        80
                    );
                    drop(reader.take());
                }
                write(name, report.clone())
            },
            || false
        )?);
        assert_eq!(attempts, 2);
        assert_eq!(serde_json::from_slice::<Value>(&fs::read(&path)?)?, report);
        fs::remove_file(path)?;
        fs::remove_dir(dir)
    }

    #[test]
    fn stop_between_attempts_and_return_persistent_errors() {
        let stopped = std::cell::Cell::new(false);
        let result = publish_loading(
            || {
                assert!(!stopped.replace(true));
                Err(io::Error::from_raw_os_error(32))
            },
            || stopped.get(),
        );
        assert!(!result.unwrap());
        for (code, expected) in [(5, 9), (32, 9), (33, 9), (112, 1)] {
            let mut attempts = 0;
            let error = publish_loading(
                || {
                    attempts += 1;
                    Err(io::Error::from_raw_os_error(code))
                },
                || false,
            )
            .unwrap_err();
            assert_eq!(error.raw_os_error(), Some(code));
            assert_eq!(attempts, expected);
        }
    }
}

// Read the grid before the simulator builds the surface and the drivers.
// The scene and race records must come from the same verified profile.
fn open_world(
    game: &Path,
    track: Circuit,
    profile: &Path,
    scene: &Path,
    expected: &[String; 4],
    mut begin: impl FnMut(&str, Option<LoadCount>) -> io::Result<bool>,
    stopped: fn() -> bool,
) -> io::Result<Option<Box<Simulator>>> {
    if !begin("grid", None)? {
        return Ok(None);
    }
    let grid = crate::race_reference::Grid::open(&profile.join("race-start"), scene, track)
        .at("race reference")?;
    if !begin("engine", None)? {
        return Ok(None);
    }
    let mut world = Simulator::for_circuit(game, track).at("installed game")?;
    if !begin("circuit", None)? {
        return Ok(None);
    }
    let mut last = Instant::now();
    let mut report_error = Ok(());
    let loaded = world
        .scene_for_profile(scene, Some(expected), stopped, |p| {
            if !report_surface(p.loaded, p.total, last.elapsed()) {
                return true;
            }
            match begin("circuit", Some(LoadCount::Road(p))) {
                Ok(keep_loading) => {
                    last = Instant::now();
                    keep_loading
                }
                Err(error) => {
                    report_error = Err(error);
                    false
                }
            }
        })
        .at("scene")?;
    report_error?;
    if !loaded {
        return Ok(None);
    }
    world.race_grid = Some(grid);
    Ok(Some(world))
}

// Use the completed physics tick. The worker samples the lap clock at 100 Hz.
fn lap_sample_due(tick: u64) -> bool {
    tick.is_multiple_of(4)
}

// A heartbeat reports the time of the reply. The last completed physics step
// can be hundreds of milliseconds old when the server assigns a new grid.
fn heartbeat_stamp(epoch: f64, first: u64, elapsed: Duration) -> u32 {
    let now = epoch + first as f64 * 2.5 + elapsed.as_secs_f64() * 1000.;
    now.round_ties_even() as i64 as u32
}

// Do not send old positions while the field waits on the grid. The server
// uses consecutive position timestamps to measure clock drift. A burst of
// catch-up steps after a grid restore would distort that measurement.
fn publish_position(
    formation: Option<crate::schedule::Formation>,
    mut assigned: impl Iterator<Item = bool>,
    steps: u64,
    elapsed: Duration,
    silence: Duration,
) -> bool {
    // Keep the normal send interval within two physics steps of real time.
    // Do not suppress all updates if a slow host cannot clear the backlog.
    silence >= Duration::from_secs(1)
        || elapsed.as_secs_f64() * 400. <= steps as f64 + 2.
        || !formation.is_some_and(|f| (f.mode, f.command) == (1, 0))
        || !assigned.all(|on_grid| on_grid)
}

#[test]
fn wait_for_current_grid_positions_without_skipping_moving_cars() {
    let publish = |phase, assigned, steps, ms, gap| {
        let formation = crate::schedule::Formation::default().next(phase, 0., 1., 0.8, 0.);
        publish_position(
            formation,
            [true, assigned].into_iter(),
            steps,
            Duration::from_millis(ms),
            Duration::from_millis(gap),
        )
    };
    assert!(publish(0, true, 400, 1000, 30));
    assert!(!publish(0, true, 401, 1437, 437));
    assert!(!publish(1, true, 490, 1467, 467));
    assert!(publish(1, false, 490, 1467, 467));
    assert!(publish(1, true, 600, 1505, 505));
    assert!(publish(1, true, 700, 2000, 1000));
    for phase in 2..=8 {
        assert!(publish(phase, true, 401, 1437, 437));
    }
}

#[test]
fn heartbeat_uses_elapsed_time_during_grid_loading() {
    let first = 960;
    let start = 6000.;
    let stamp = |ms| heartbeat_stamp(start, first, Duration::from_millis(ms));
    assert_eq!(stamp(1000), 9400);
    assert_eq!(stamp(1437), 9837);
    assert_eq!(stamp(1450), 9850);
    assert_eq!(
        heartbeat_stamp(start, first + 580, Duration::ZERO),
        stamp(1450)
    );
    assert_eq!(heartbeat_stamp(4294967295., 0, Duration::from_millis(2)), 1);
}

#[test]
fn sample_after_four_completed_physics_steps() {
    let ticks: Vec<_> = (961..=1360).filter(|&t| lap_sample_due(t)).collect();
    assert_eq!(ticks, (964..=1360).step_by(4).collect::<Vec<_>>());
}

#[derive(Debug, PartialEq)]
enum StartDecision {
    Stop,
    TooSlow,
    Ready,
}

fn check_start(
    hz: f64,
    stopped: impl Fn() -> bool,
    prepare: impl FnOnce() -> io::Result<()>,
) -> io::Result<StartDecision> {
    if stopped() {
        return Ok(StartDecision::Stop);
    }
    if !hz.is_finite() || hz < 400. {
        return Ok(StartDecision::TooSlow);
    }
    prepare()?;
    // The operator can cancel while the simulator replaces the test drivers.
    Ok(if stopped() {
        StartDecision::Stop
    } else {
        StartDecision::Ready
    })
}

#[test]
fn check_for_cancellation_before_and_after_driver_preparation() {
    use std::cell::Cell;
    let stop = Cell::new(false);
    let stopped = || stop.get();
    let ready = check_start(400., stopped, || Ok(())).unwrap();
    assert_eq!(ready, StartDecision::Ready);
    for hz in [399.99, f64::NAN, f64::INFINITY] {
        assert_eq!(
            check_start(hz, stopped, || unreachable!()).unwrap(),
            StartDecision::TooSlow
        );
    }
    let cancelled = check_start(401., stopped, || {
        stop.set(true);
        Ok(())
    })
    .unwrap();
    assert_eq!(cancelled, StartDecision::Stop);
    assert_eq!(
        check_start(401., stopped, || unreachable!()).unwrap(),
        StartDecision::Stop
    );
}

fn run(c: Config, data: &Path) -> io::Result<()> {
    let session = c.live_session()?;
    let started = Instant::now();
    let expected = c.profile.verify(c.track, &c.scene)?;
    let progress = |report: Value| publish_loading(|| status(Some(c.track), report.clone()), stop);
    let complete_setup = |report| {
        if progress(report)? {
            Ok(())
        } else {
            finish(c.track)
        }
    };
    let begin = |stage: &str, counts| -> io::Result<bool> {
        if stop() {
            return Ok(false);
        }
        let report = loading_status(stage, counts, started.elapsed());
        eprintln!("Startup {report}");
        progress(report)
    };
    let Some(mut w) = open_world(
        &c.game,
        c.track,
        &c.profile.directory,
        &c.scene,
        &expected,
        begin,
        stop,
    )?
    else {
        return finish(c.track);
    };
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
            .map(|row| row.0)
            .collect::<std::collections::BTreeSet<_>>()
            .len()
            != 24
        || c.profile
            .departures
            .iter()
            .any(|(n, m, _)| ids.get(n).map(|i| i.1) != Some(*m))
    {
        return Err(err("Driver profile does not match the scene"));
    }
    let mut preflight = crate::installation::simulator::preflight::Preflight::default();
    for (index, id) in w
        .models
        .keys()
        .copied()
        .collect::<Vec<_>>()
        .into_iter()
        .enumerate()
    {
        if !begin("cars", Some(LoadCount::Car(index + 1, ids.len())))? {
            return finish(c.track);
        }
        w.build_driver(id, Some(&mut preflight))
            .at("driver construction")?;
    }
    if !begin("field", None)? {
        return finish(c.track);
    }
    w.restore_field(&c.profile.rolling).at("field restore")?;
    w.profile_garages(&c.profile.baseline, &c.profile.early)
        .at("pit reference")?;
    w.timing(&c.profile.rolling).at("timing gates")?;
    if !begin("physics", None)? {
        return finish(c.track);
    }
    w.accelerate().at("Windows Hypervisor Platform")?;
    w.prepare_governor().at("formation controls")?;
    eprintln!(
        "Startup physics-preflight at {} ms",
        started.elapsed().as_millis()
    );
    if !progress(json!({"phase":"physics-preflight"}))? {
        return finish(c.track);
    }
    for _ in 0..160 {
        w.step().at("warmup")?
    }
    let first_cpu = clock::cpu();
    let start = Instant::now();
    for _ in 0..800 {
        w.step().at("preflight")?
    }
    let hz = 800. / start.elapsed().as_secs_f64();
    let preflight_cpu = clock::cpu_ms(first_cpu, clock::cpu());
    eprintln!("24-car preflight {hz:.1} Hz, worker CPU ms {preflight_cpu:?}");
    match check_start(hz, stop, || {
        preflight.finish(&mut w).at("prepare session drivers")
    })? {
        StartDecision::Stop => return finish(c.track),
        StartDecision::TooSlow => {
            return complete_setup(
                json!({"phase":"insufficient-physics-rate","measuredHz":hz,"requiredHz":400,"preflightWorkerCpuMs":preflight_cpu}),
            )
        }
        StartDecision::Ready => (),
    }
    eprintln!("Startup complete at {} ms", started.elapsed().as_millis());
    // Finish before creating the session command queue or opening a socket.
    let Some(session) = session else {
        return complete_setup(json!({
            "phase":"profile-ready", "profileBackend":"rust", "sceneSource":if reference_files::embedded(&c.scene) {"embedded"} else {"cache"},
            "drivers":ids.len(), "measuredHz":hz, "requiredHz":400,"preflightWorkerCpuMs":preflight_cpu
        }));
    };
    let mut order = c.profile.departures.clone();
    order.sort_by(|a, b| a.2.total_cmp(&b.2));
    let mut control = Control {
        disk: disk::Disk::start(c.track)?,
        ids,
        done: 0,
        pending: None,
        requested: order.into_iter().take(session.count).map(|d| d.0).collect(),
        next_release: 0,
        next_join: Instant::now(),
        last_message: String::new(),
    };
    let mut peers = Peers::new();
    let mut lost = Vec::new();
    control.state(&peers)?;
    let mut report = Report::new(hz, c.trace, preflight_cpu);
    let mut buf = vec![0; 65536];
    let mut race = false;
    let mut last_control = None;
    let mut departures = release::Queue::default();
    let mut traffic = super::traffic::Traffic::new(data);
    let mut gap_active = false;
    let mut first = w.tick;
    let mut t0 = Instant::now();
    let mut last_poll = t0 - Duration::from_secs(1);
    let mut last_send_check = last_poll;
    let mut last_position = last_poll;
    let mut last_info = last_poll;
    let mut since = t0;
    let mut window = first;
    loop {
        let control_start = clock::Stamp::now();
        let now = control_start.wall;
        let debt = (now - t0).as_secs_f64() * 400. - (w.tick - first) as f64;
        if debt > 800. {
            let last =
                report
                    .interval
                    .finish(now - since, w.tick - window, debt * 2.5, control_start.cpu);
            control.disk.close()?;
            return status(
                Some(c.track),
                json!({
                    "phase":"fell-behind-real-time", "lagMs":debt*2.5, "tick":w.tick,
                    "elapsedS":(now - report.start).as_secs_f64(),
                    "lastControl":last_control.filter(|_| !peers.is_empty()),
                    "slowWorkerCalls":report.slow, "recentPhysicsClock":report.windows,
                    "stagePeaksMs":report.maxima, "finalInterval":last,
                    "preflightWorkerCpuMs":preflight_cpu, "measuredHz":hz,
                    "workerPriority":report.catch_up.status()
                }),
            );
        }
        report.peak = report.peak.max(debt * 2.5);
        report.catch_up.update(now, debt * 2.5, !peers.is_empty());
        let show = now - last_info >= Duration::from_millis(350);
        if peers.is_empty() {
            // Start before the next poll. It can take time even when
            // no driver joins. Check the previous interval for a stop first.
            last_control = None;
            since = now;
            window = w.tick;
            report.interval.reset(control_start.cpu);
        } else if show && now - since >= Duration::from_secs(2) {
            let steps = w.tick - window;
            let mut sample =
                report
                    .interval
                    .finish(now - since, steps, debt * 2.5, control_start.cpu);
            sample["elapsedS"] = json!((now - report.start).as_secs_f64());
            sample["hz"] = json!(steps as f64 / (now - since).as_secs_f64());
            report.windows.push_back(sample);
            if report.windows.len() > 12 {
                report.windows.pop_front();
            }
            since = now;
            window = w.tick;
        }
        if now - last_poll >= Duration::from_millis(40) {
            last_poll = now;
            if control.disk.stopping()? {
                if !report.records.is_empty() {
                    control.disk.rows(std::mem::take(&mut report.records))?;
                }
                control.disk.close()?;
                return finish(c.track);
            }
            control.poll(session, &mut w, &mut peers)?;
            if session.count > 0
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
        if show {
            last_info = now;
            report.show(&w, &peers, &control, &traffic)?;
        }
        report.measure("control", control_start);
        if peers.is_empty() {
            first = w.tick;
            t0 = now;
            let idle = clock::Stamp::now();
            thread::sleep(Duration::from_millis(5));
            report.measure("idle", idle);
            continue;
        }
        if debt < 1. {
            let idle = clock::Stamp::now();
            thread::sleep(Duration::from_micros(400));
            report.measure("idle", idle);
            continue;
        }
        let network = clock::Stamp::now();
        let stamp = w.epoch.unwrap() + w.tick as f64 * 2.5;
        let send_due = now - last_send_check >= Duration::from_millis(30);
        if w.tick.is_multiple_of(4) || send_due {
            for n in lost.drain(..) {
                if let Some(p) = peers.remove(&n) {
                    w.set_member(p.id, false).at("send disconnect")?;
                    w.grid_slots.remove(&p.id);
                    control.state(&peers)?;
                }
            }
            let receive = clock::Stamp::now();
            let owned: Vec<_> = peers.values().map(|p| p.car).collect();
            let primary = peers.keys().next().copied();
            for (&n, p) in peers.iter_mut() {
                if let Err(e) = p.poll(
                    heartbeat_stamp(w.epoch.unwrap(), first, t0.elapsed()),
                    &mut buf,
                    Some(n) == primary,
                    &owned,
                ) {
                    lost.push(n);
                    control.last_message = format!("#{n}: {e}");
                    eprintln!("{}", control.last_message);
                }
            }
            let remove = clock::Stamp::now();
            for n in lost.drain(..) {
                let p = peers.remove(&n).unwrap();
                w.set_member(p.id, false).at("disconnect")?;
                w.grid_slots.remove(&p.id);
                control.state(&peers)?;
            }
            let grid = clock::Stamp::now();
            report.interval.part("sendLoss", w.tick, network, receive);
            report.interval.part("peerPoll", w.tick, receive, remove);
            report.interval.part("receiveLoss", w.tick, remove, grid);
            if peers.is_empty() {
                report.measure("networkAndGrid", network);
                continue;
            }
            let session_start = clock::Stamp::now();
            last_control = transition(&mut w, &mut peers, stamp, &mut race)?;
            let other = clock::Stamp::now();
            {
                let current: Vec<_> = peers.values().map(|p| p.car).collect();
                let p = peers.values_mut().next().unwrap();
                traffic
                    .poll(&mut w, &current, &p.models, &mut p.incoming, stamp)
                    .at("external participant")?;
            }
            let end = clock::Stamp::now();
            report
                .interval
                .part("sessionTransition", w.tick, session_start, other);
            report.interval.part("externalCars", w.tick, other, end);
        }
        report.measure("networkAndGrid", network);
        let step = clock::Stamp::now();
        departures.update(&mut w, &mut peers, &traffic)?;
        report.holds = departures.holds;
        if w.tick.is_multiple_of(4) {
            traffic.refresh(&w).at("opponent view")?;
        }
        if (w.tick.is_multiple_of(4) || send_due) && c.track == Circuit::Cota {
            gap_active = formation_gap::update(&w, &peers, &traffic, stamp, gap_active)
                .at("formation gap")?;
        }
        report.measure("releaseAndView", step);
        let physics = clock::Stamp::now();
        w.step().map_err(|code| {
            eprintln!(
                "Failed physics tick {} with {} local and {} remote cars",
                w.tick,
                peers.len(),
                traffic.bodies().count()
            );
            err(format!("Physics step failed ({code})"))
        })?;
        report.measure("simulationStep", physics);
        // Keep the original peak, which includes the release and the view.
        report.record_peak("physics", step.wall.elapsed().as_secs_f64() * 1000.);
        let checks = clock::Stamp::now();
        // Read contacts before a removal changes the indices in the contact table.
        let contacts = if traffic.active() {
            traffic.contacts(&w).at("collision reports")?
        } else {
            Vec::new()
        };
        let removed = check_positions(&mut peers, |id| w.position(id).at("body"))?;
        if !removed.is_empty() {
            for (n, id) in removed {
                w.set_member(id, false).at("position disconnect")?;
                w.grid_slots.remove(&id);
                control.last_message = format!(
                    "#{n}: disconnected after an invalid position at step {}",
                    w.tick
                );
                eprintln!("{}", control.last_message);
            }
            control.state(&peers)?;
            if peers.is_empty() {
                report.measure("vehicleChecks", checks);
                continue;
            }
        }
        if report.recovery.due(w.tick, debt) {
            report.recovery.observe(&w, &peers, stamp + 2.5, now);
        }
        report.measure("vehicleChecks", checks);
        let send = clock::Stamp::now();
        if step.wall.elapsed() > Duration::from_millis(20) {
            if report.slow.len() >= 20 {
                report.slow.pop_front();
            }
            report
                .slow
                .push_back(json!({"tick":w.tick,"stepMs":step.wall.elapsed().as_secs_f64()*1000.}));
        }
        for (id, other) in contacts {
            if let Some(p) = peers.values_mut().find(|p| p.id == id) {
                p.contact(other, (stamp + 2.5).round_ties_even() as i64 as u32);
            }
        }
        let publish = send_due
            && publish_position(
                w.formation,
                peers.values().map(|p| w.grid_slots.contains_key(&p.id)),
                w.tick - first,
                t0.elapsed(),
                last_position.elapsed(),
            );
        for (&n, p) in peers.iter_mut() {
            if lap_sample_due(w.tick) && p.release.is_none() {
                let mut out = [Crossing::default(); 3];
                let mut location = 0;
                let count = w
                    .session_sample(p.id, &mut out, &mut location, Some(&p.session))
                    .at("lap clock")?;
                if location > 0 {
                    p.location(location as u8)
                }
                for &e in &out[..count] {
                    let before = p.times.measured;
                    p.sample(e, w.lap_start(p.id));
                    if p.times.measured != before {
                        p.times.issue = w.lap_issue(p.id, e);
                    }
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
                p.low_rpm = recovery::low_rpm(&packet);
                if let Err(e) = p.send(&packet) {
                    control.last_message = format!("#{n}: {e}");
                    eprintln!("{}", control.last_message);
                    lost.push(n);
                    continue;
                }
                let xyz = p.step_position.ok_or_else(|| err("Missing position"))?;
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
            last_position = Instant::now();
        }
        if send_due {
            last_send_check = now;
        }
        report.measure("timingAndSend", send);
    }
}
// Apply the offline departure test's 12 m limit between consecutive physics
// steps. This catches a reset even on a step with no timing or network output.
fn check_positions(
    peers: &mut Peers,
    mut position: impl FnMut(i32) -> io::Result<[f64; 3]>,
) -> io::Result<Vec<(u16, i32)>> {
    let mut removed = Vec::new();
    for (&number, p) in peers.iter_mut() {
        let current = position(p.id)?;
        // A non-finite coordinate also fails the distance check.
        if p.step_position
            .is_some_and(|previous| dist(previous, current) < 12.)
        {
            p.step_position = Some(current);
        } else {
            removed.push((number, p.id));
        }
    }
    for &(number, _) in &removed {
        peers.remove(&number);
    }
    Ok(removed)
}

fn dist(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|i| (a[i] - b[i]).powi(2)).sum::<f64>().sqrt()
}

fn transition(
    w: &mut Simulator,
    peers: &mut Peers,
    stamp: f64,
    race: &mut bool,
) -> io::Result<Option<group::ControlSample>> {
    let current = group::control_schedule(peers.values().map(|p| &p.session), stamp, w.green_seen);
    let Some(schedule) = current else {
        return Ok(None);
    };
    let sample = group::ControlSample::new(&schedule, w.tick, stamp);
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
                p.placed(w.position(p.id).at("return position")?);
                p.grid = None;
                p.preceding = None;
                p.release = Some(w.tick + 140 + 1200 * i as u64);
                p.location(2);
            }
            *race = false;
        }
        return Ok(Some(sample));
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
                    p.placed(w.position(p.id).at("starting position")?);
                    p.release = None;
                    p.location(1);
                    eprintln!("Grid {} assigned to car {}", slot, p.car);
                }
            }
        }
    }
    if !w.grid_slots.is_empty() {
        w.scheduled_phase(&schedule, stamp).at("formation phase")?;
    }
    Ok(Some(sample))
}
struct Report {
    catch_up: catch_up::Worker,
    interval: clock::Interval,
    preflight_cpu: Option<f64>,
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
    fn new(hz: f64, trace: bool, preflight_cpu: Option<f64>) -> Self {
        Self {
            catch_up: catch_up::Worker::default(),
            interval: clock::Interval::default(),
            preflight_cpu,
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
    fn measure(&mut self, stage: &'static str, start: clock::Stamp) {
        let end = clock::Stamp::now();
        let ms = (end.wall - start.wall).as_secs_f64() * 1000.;
        self.interval
            .add(stage, ms, clock::cpu_ms(start.cpu, end.cpu));
        self.record_peak(stage, ms);
    }
    fn record_peak(&mut self, stage: &'static str, ms: f64) {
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
        let mut formation_cars = json!({});
        let mut visible = json!({});
        for (&n, p) in peers {
            let k = n.to_string();
            assigned[&k] = json!(p.car);
            visible[&k] = json!(p.display);
            formation_cars[&k] =
                p.formation_report(w.grid_slots.get(&p.id).copied(), w.lap_start(p.id));
            let t = &p.times;
            times[&k] = json!({"laps":t.laps,"eligible":t.eligible,"sectors":t.sectors});
            measured[&k] = json!({
                "lastMeasuredLap":{"lapMs":t.last,"issue":t.issue},
                "lastMeasuredVerdict":[t.verdict],
                "firstClockReset": w.first_clock_reset(p.id),
                "completeMeasuredLaps":t.measured
            });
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
                "workerPriority": self.catch_up.status(),
                "preflightWorkerCpuMs": self.preflight_cpu,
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
                "raceFormation":{
                    "mode":w.formation.map(|f|f.mode),"closingSpeeds":closing,
                    "clockMs":w.epoch.map(|epoch|epoch + w.tick as f64 * 2.5),
                    "cars":formation_cars
                }
            }),
        )
    }
}

#[cfg(test)]
pub(super) fn verify_fixture(
    track: Circuit,
    directory: PathBuf,
    baseline: PathBuf,
    early: PathBuf,
    rolling: PathBuf,
    scene: &Path,
) -> io::Result<[String; 4]> {
    Profile {
        track,
        directory,
        baseline,
        early,
        rolling,
        departures: vec![],
    }
    .verify(track, scene)
}

#[cfg(test)]
mod offline;
