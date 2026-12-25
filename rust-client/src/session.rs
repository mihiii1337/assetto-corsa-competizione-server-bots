#[path = "../../atomic_file.rs"]
mod atomic_file;
use crate::profile::Track;
use crate::{bootstrap, reference_files, storage};
use serde_json::{json, Value};
use std::{
    env,
    fs::{self, File},
    io::{self, Write},
    net::Ipv4Addr,
    os::windows::process::CommandExt,
    path::{Path, PathBuf},
    process::{Child, Command, Stdio},
    time::{SystemTime, UNIX_EPOCH},
};

pub fn app_folder() -> io::Result<PathBuf> {
    let installed = env::current_exe()?.parent().unwrap().to_owned();
    let engine = installed.join("engine");
    for dir in [engine, installed] {
        if dir.join("driver.exe").is_file() && dir.join("unicorn.dll").is_file() {
            return Ok(dir);
        }
    }
    Err(io::Error::new(
        io::ErrorKind::NotFound,
        "Missing native engine. Extract the entire ZIP before starting Server Bots.",
    ))
}
pub fn circuits(game: &Path) -> Vec<String> {
    let Some(ac2) = game.ancestors().nth(3) else {
        return Vec::new();
    };
    let mut tracks: Vec<String> = fs::read_dir(ac2.join("Content/Cache"))
        .into_iter()
        .flatten()
        .flatten()
        .filter(|d| d.path().join("fastlane.ai").is_file())
        .filter_map(|d| d.file_name().into_string().ok())
        .collect();
    tracks.sort_unstable();
    tracks
}
#[derive(serde::Deserialize, serde::Serialize)]
pub struct Settings {
    pub host: Ipv4Addr,
    pub tcp: u16,
    pub udp: u16,
    pub count: u8,
    pub track: Track,
    pub password: String,
    #[serde(default)]
    pub runtime: PathBuf,
    pub game: PathBuf,
    #[serde(default, rename = "traceMisanoBMW")]
    pub trace_misano_bmw: bool,
    #[serde(default, rename = "checkProfileOnly")]
    pub check_profile_only: bool,
}
impl Settings {
    pub fn setup(game: PathBuf, track: Track, runtime: PathBuf) -> Self {
        Self {
            game,
            track,
            runtime,
            host: Ipv4Addr::UNSPECIFIED,
            tcp: 0,
            udp: 0,
            count: 0,
            password: String::new(),
            trace_misano_bmw: false,
            check_profile_only: true,
        }
    }
    fn driver_input(&self) -> io::Result<Value> {
        let mut input = serde_json::to_value(self)?;
        if self.check_profile_only {
            for key in ["host", "tcp", "udp", "count", "password"] {
                input.as_object_mut().unwrap().remove(key);
            }
        }
        Ok(input)
    }
    fn validate(&self) -> io::Result<()> {
        if !self.check_profile_only
            && (!misano_bridge::valid_server_endpoint(self.host, self.tcp, self.udp)
                || self.count > 24)
        {
            return Err(io::Error::other(
                "Check the IPv4 address, ports and bot count (0–24)",
            ));
        }
        if !self.game.is_file()
            || !self
                .game
                .file_name()
                .unwrap_or_default()
                .eq_ignore_ascii_case("AC2-Win64-Shipping.exe")
        {
            return Err(io::Error::other(
                "Select the installed Assetto Corsa Competizione game executable",
            ));
        }
        if !circuits(&self.game).iter().any(|id| id == self.track.id()) {
            return Err(io::Error::other("Select a circuit installed with the game"));
        }
        if self.track != Track::Misano && self.trace_misano_bmw {
            return Err(io::Error::other("BMW #28 diagnostics require Misano."));
        }
        if bootstrap::embedded(self.track)?
            || (self.runtime.as_os_str().is_empty() && self.check_profile_only)
        {
            return Ok(());
        }
        let data_profile = !self.runtime.as_os_str().is_empty()
            && crate::profile::directory(&self.runtime, self.track)
                .join("drivers.private.json")
                .is_file();
        if !data_profile {
            return Err(io::Error::other(format!(
                "Select the {} profile folder containing drivers.private.json.",
                self.track.label()
            )));
        }
        Ok(())
    }
}
pub struct Worker {
    pub process: Child,
    pub folder: PathBuf,
}
impl Worker {
    pub fn launch(mut s: Settings) -> io::Result<Self> {
        if bootstrap::embedded(s.track)? {
            s.runtime.clear();
        } else if s.runtime.as_os_str().is_empty() && !s.check_profile_only {
            s.runtime = bootstrap::disk_folder(&storage::data_dir()?, s.track)?;
        } else if !s.runtime.as_os_str().is_empty() {
            s.runtime = std::path::absolute(&s.runtime)?;
        }
        s.validate()?;
        s.game = std::path::absolute(&s.game)?;
        if s.check_profile_only {
            s.password.clear();
        }
        let runs = storage::child(&storage::data_dir()?, "runs")?;
        fs::create_dir_all(&runs)?;
        let now = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_err(io::Error::other)?
            .as_nanos();
        let folder = runs.join(format!("rust-{}-{now}", std::process::id()));
        fs::create_dir(&folder)?;
        let output = File::create_new(folder.join("worker.log"))?;
        let input = serde_json::to_vec(&s)?;
        let mut child = Command::new(env::current_exe()?)
            .arg("--worker")
            .current_dir(&folder)
            .creation_flags(0x08000000)
            .stdin(Stdio::piped())
            .stdout(output.try_clone()?)
            .stderr(output)
            .spawn()?;
        if let Err(err) = child.stdin.take().unwrap().write_all(&input) {
            let _ = child.kill();
            let _ = child.wait();
            return Err(err);
        }
        Ok(Self {
            process: child,
            folder,
        })
    }
    pub fn change_driver(&self, number: u64, add: bool) -> io::Result<()> {
        let state: Value =
            serde_json::from_slice(&fs::read(self.folder.join("original-ai-state.json"))?)?;
        let worker = state["worker"]
            .as_u64()
            .ok_or_else(|| io::Error::other("Missing worker id"))?;
        let id = state["done"]
            .as_u64()
            .and_then(|n| n.checked_add(1))
            .ok_or_else(|| io::Error::other("Missing command id"))?;
        let path = self.folder.join("original-ai-command.json");
        if let Some(existing) = fs::read(&path)
            .ok()
            .and_then(|b| serde_json::from_slice::<Value>(&b).ok())
        {
            if existing["worker"] == worker
                && existing["id"].as_u64().is_some_and(|value| value >= id)
            {
                return Err(io::Error::other("A driver change is pending."));
            }
        }
        let tmp = storage::child(&self.folder, "driver-command.tmp")?;
        fs::write(
            &tmp,
            serde_json::to_vec(
                &json!({"worker":worker,"id":id,"number":number,"action":if add{"add"}else{"remove"}}),
            )?,
        )?;
        atomic_file::replace(tmp, path)
    }
    pub fn stop(&self) -> io::Result<()> {
        File::create(storage::child(&self.folder, "stop")?).map(drop)
    }
    pub fn status(&self) -> Option<Value> {
        serde_json::from_slice(&fs::read(self.folder.join("status.json")).ok()?).ok()
    }
}

fn report(folder: &Path, phase: &str, extras: Value) -> io::Result<()> {
    let mut snapshot = extras;
    snapshot["phase"] = json!(phase);
    snapshot["wallTime"] = json!(SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_err(io::Error::other)?
        .as_secs_f64());
    let tmp = storage::child(folder, "native-status.tmp")?;
    fs::write(&tmp, serde_json::to_vec(&snapshot)?)?;
    atomic_file::replace(tmp, folder.join("status.json"))
}

fn worker_main(mut s: Settings, folder: &Path) -> io::Result<i32> {
    let embedded = bootstrap::embedded(s.track)?;
    s.validate()?;
    if embedded || s.runtime.as_os_str().is_empty() {
        report(folder, "preparing-game", json!({"track":s.track}))?;
        s.runtime = bootstrap::resolve(&storage::data_dir()?, s.track)?;
    }
    let mut input = s.driver_input()?;
    input["working"] = json!(folder);
    input["bridgeBackend"] = json!("rust");
    report(
        folder,
        "checking-track",
        json!({"track":s.track,"profileBackend":"rust"}),
    )?;
    let (profile, scene_key) = crate::profile::prepare(&s.runtime, &s.game, s.track)?;
    if folder.join("stop").exists() {
        report(folder, "stopped", json!({"track":s.track}))?;
        return Ok(0);
    }
    let name = s.track.cache();
    let local = profile.directory.join(&name);
    // Only legacy Misano profiles can use a separate cache.
    let mut candidates = Vec::new();
    if !embedded && s.track == Track::Misano {
        candidates.push(storage::data_dir()?.join("scene-cache").join(&name));
    }
    candidates.push(local);
    let cache = candidates
        .into_iter()
        .find(|f| scene_key.matches(f))
        .ok_or_else(|| {
            if embedded {
                return io::Error::other("The installed game does not match the built-in circuit data. Check the game version and installation folder.");
            }
            io::Error::other(format!(
                "Missing or outdated scene. Put the matching {name} in the {} profile folder.",
                s.track.label()
            ))
        })?;
    input["scene"] = json!(cache);
    let grid = profile.directory.join("race-start");
    if profile.departures.len() != 24
        || !reference_files::is_dir(grid.join("grid-reference"))
        || !reference_files::is_file(grid.join("original-grid-physics.private.jsonl.gz"))
        || !reference_files::is_file(grid.join("original-formation-slot-rules.private.jsonl.gz"))
    {
        return Err(io::Error::other(format!(
            "Missing {} driver or short formation reference files.",
            s.track.label()
        )));
    }
    input["preparedProfile"] = serde_json::to_value(profile)?;
    let mut child = Command::new(app_folder()?.join("driver.exe"))
        .current_dir(folder)
        .creation_flags(0x08000000)
        .stdin(Stdio::piped())
        .spawn()?;
    let mut send_input = || -> io::Result<()> {
        let mut pipe = child.stdin.take().unwrap();
        if embedded {
            reference_files::send(&mut pipe, bootstrap::pack_for(s.track)?)?;
        }
        serde_json::to_writer(pipe, &input)?;
        Ok(())
    };
    if let Err(error) = send_input() {
        let _ = child.kill();
        let _ = child.wait();
        return Err(error);
    }
    let code = child.wait()?.code().unwrap_or(1);
    let last = fs::read(folder.join("status.json"))
        .ok()
        .and_then(|data| serde_json::from_slice(&data).ok());
    if s.check_profile_only
        && code == 0
        && !last.as_ref().is_some_and(|v: &Value| {
            v["phase"] == "profile-ready" || v["phase"] == "stopped" || worker_failure(v).is_some()
        })
    {
        return Err(io::Error::other(
            "The Game Engine did not finish its offline check.",
        ));
    }
    Ok(
        if code == 0 && last.as_ref().and_then(worker_failure).is_some() {
            1
        } else {
            code
        },
    )
}

fn clock_failure(state: &Value) -> String {
    let mut message = match state["lagMs"].as_f64() {
        Some(lag) => format!("The physics clock fell {lag:.0} ms behind real time."),
        None => "The physics clock fell behind real time.".into(),
    };
    if let Some(seconds) = state["elapsedS"].as_f64().filter(|t| *t >= 0.) {
        message.push_str(&format!(" The worker stopped after {seconds:.1} s."));
    }
    let sample = &state["lastControl"];
    let phase = match (sample["sessionKind"].as_u64(), sample["phase"].as_u64()) {
        (Some(0), _) => "practice",
        (Some(4), _) => "qualifying",
        (Some(10), Some(0 | 1)) => "grid",
        (Some(10), Some(2 | 3)) => "formation",
        (Some(10), Some(4)) => "race",
        (Some(10), Some(5..=7)) => "end of race",
        _ => return message,
    };
    message.push_str(&format!(" The last phase was {phase}."));
    message
}

pub fn worker_failure(state: &Value) -> Option<String> {
    match state["phase"].as_str()? {
        "insufficient-physics-rate" => Some(match (state["measuredHz"].as_f64(),state["requiredHz"].as_f64()){
            (Some(actual),Some(required))=>format!("Physics preflight reached {actual:.1} Hz. The session requires {required:.0} Hz."),
            _=>"The physics preflight fell below the required rate.".into()
        }),
        "fell-behind-real-time" => Some(clock_failure(state)),
        "failed"=>Some(state["error"].as_str().unwrap_or("The driving worker failed.").into()),
        _=>None
    }
}

pub fn run_worker() -> io::Result<i32> {
    let folder = env::current_dir()?;
    // A direct --worker invocation must not write a status file to the caller's directory.
    let runs = storage::child(&storage::data_dir()?, "runs")?;
    let name = folder
        .file_name()
        .and_then(|n| n.to_str())
        .filter(|n| n.starts_with("rust-"))
        .ok_or_else(|| io::Error::other("Start the worker from the launcher."))?;
    if storage::child(&runs, name)?.canonicalize()? != folder.canonicalize()? {
        return Err(io::Error::other("Invalid session folder."));
    }
    let result = serde_json::from_reader(io::stdin().lock())
        .map_err(io::Error::from)
        .and_then(|s| worker_main(s, &folder));
    if let Err(error) = &result {
        report(&folder, "failed", json!({"error":error.to_string()}))?
    }
    result
}
/// Start the same managed worker as the GUI, with credentials delivered on stdin.
pub fn headless() -> io::Result<i32> {
    let settings: Settings = serde_json::from_reader(io::stdin().lock())?;
    let mut worker = Worker::launch(settings)?;
    let announcement = json!({"working":worker.folder});
    let mut out = io::stdout().lock();
    if let Err(e) = writeln!(out, "{announcement}").and_then(|_| out.flush()) {
        worker.stop()?;
        worker.process.wait()?;
        return Err(e);
    }
    Ok(worker.process.wait()?.code().unwrap_or(1))
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn no_connection_data_reaches_the_driver_during_setup() {
        let mut settings = Settings::setup("game".into(), Track::Misano, Default::default());
        settings.password = "test-only".to_string();
        let input = settings.driver_input().unwrap();
        assert_eq!(input["checkProfileOnly"], true);
        for key in ["host", "tcp", "udp", "password", "count"] {
            assert!(input.get(key).is_none());
        }
        settings.check_profile_only = false;
        assert_eq!(settings.driver_input().unwrap()["password"], "test-only");
        assert!(settings.validate().is_err());
    }
    #[test]
    fn only_known_profile_ids_round_trip_on_the_wire() {
        let mut settings = json!({"host":"127.0.0.1","tcp":9232,"udp":9231,"count":1,
            "password":"","runtime":"fixture","game":"fixture","checkProfileOnly":true});
        for track in Track::ALL {
            settings["track"] = json!(track.id());
            let read: Settings = serde_json::from_value(settings.clone()).unwrap();
            assert_eq!(read.track, track);
            assert_eq!(serde_json::to_value(read).unwrap()["track"], track.id());
        }
        for invalid in ["", "nurburgring24h", "../misano", "unknown"] {
            settings["track"] = json!(invalid);
            assert!(serde_json::from_value::<Settings>(settings.clone()).is_err());
        }
    }

    #[test]
    fn show_the_last_control_phase_and_elapsed_time_only_when_available() {
        let mut state = json!({"phase":"fell-behind-real-time","lagMs":2040.1});
        let cause = "The physics clock fell 2040 ms behind real time.";
        assert_eq!(worker_failure(&state).unwrap(), cause);
        state["elapsedS"] = json!(65.34);
        let stop = format!("{cause} The worker stopped after 65.3 s.");
        for (kind, code, label) in [
            (0, None, "practice"),
            (4, None, "qualifying"),
            (10, Some(0), "grid"),
            (10, Some(1), "grid"),
            (10, Some(2), "formation"),
            (10, Some(3), "formation"),
            (10, Some(4), "race"),
            (10, Some(5), "end of race"),
            (10, Some(7), "end of race"),
        ] {
            state["lastControl"] = json!({"sessionKind":kind,"phase":code});
            assert_eq!(
                worker_failure(&state).unwrap(),
                format!("{stop} The last phase was {label}.")
            );
        }
        for sample in [
            Value::Null,
            json!({"sessionKind":10}),
            json!({"sessionKind":10,"phase":8}),
            json!({"sessionKind":255,"phase":4}),
        ] {
            state["lastControl"] = sample;
            assert_eq!(worker_failure(&state).unwrap(), stop);
        }
    }

    #[test]
    fn preflight_and_clock_failures_remain_visible_after_process_exit() {
        assert!(worker_failure(
            &json!({"phase":"insufficient-physics-rate","measuredHz":383.0,"requiredHz":400})
        )
        .unwrap()
        .contains("383.0 Hz"));
        assert!(
            worker_failure(&json!({"phase":"fell-behind-real-time","lagMs":3052.5}))
                .unwrap()
                .contains("ms behind")
        );
        assert!(worker_failure(&json!({"phase":"stopped"})).is_none());
    }
}
