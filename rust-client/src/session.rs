#[path = "../../atomic_file.rs"]
mod atomic_file;
use crate::profile::Track;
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
    pub runtime: PathBuf,
    pub game: PathBuf,
    #[serde(default, rename = "traceMisanoBMW")]
    pub trace_misano_bmw: bool,
    #[serde(default, rename = "checkProfileOnly")]
    pub check_profile_only: bool,
}
impl Settings {
    fn validate(&self) -> io::Result<()> {
        if !(self.host.is_private() || self.host.is_loopback())
            || self.tcp == 0
            || self.udp == 0
            || self.count > 24
        {
            return Err(io::Error::other(
                "Check the private IPv4 address, ports and bot count (0–24)",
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
        s.validate()?;
        s.game = std::path::absolute(&s.game)?;
        s.runtime = std::path::absolute(&s.runtime)?;
        let local = env::var_os("LOCALAPPDATA")
            .ok_or_else(|| io::Error::other("Missing Windows app data directory"))?;
        let runs = PathBuf::from(local).join("ACCD Bot Client/runs");
        fs::create_dir_all(&runs)?;
        let now = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_err(io::Error::other)?
            .as_nanos();
        let folder = runs.join(format!("rust-{}-{now}", std::process::id()));
        fs::create_dir(&folder)?;
        let output = File::create(folder.join("worker.log"))?;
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
        let tmp = self.folder.join("driver-command.tmp");
        fs::write(
            &tmp,
            serde_json::to_vec(
                &json!({"worker":worker,"id":id,"number":number,"action":if add{"add"}else{"remove"}}),
            )?,
        )?;
        atomic_file::replace(tmp, path)
    }
    pub fn stop(&self) -> io::Result<()> {
        File::create(self.folder.join("stop")).map(drop)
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
    let tmp = folder.join("native-status.tmp");
    fs::write(&tmp, serde_json::to_vec(&snapshot)?)?;
    atomic_file::replace(tmp, folder.join("status.json"))
}

fn worker_main(s: Settings, folder: &Path) -> io::Result<i32> {
    s.validate()?;
    let mut input = serde_json::to_value(&s)?;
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
    // The GP manifest binds its adjacent cache to the other profile files.
    let mut candidates = Vec::new();
    if s.track == Track::Misano {
        let app_data = folder
            .parent()
            .and_then(Path::parent)
            .ok_or_else(|| io::Error::other("Missing application data directory"))?;
        candidates.push(app_data.join("scene-cache").join(&name));
    }
    candidates.push(local);
    let cache = candidates
        .into_iter()
        .find(|f| scene_key.matches(f))
        .ok_or_else(|| {
            io::Error::other(format!(
                "Missing or outdated scene. Put the matching {name} in the {} profile folder.",
                s.track.label()
            ))
        })?;
    input["scene"] = json!(cache);
    let grid = profile.directory.join("race-start");
    if profile.departures.len() != 24
        || !grid.join("grid-reference").is_dir()
        || !grid
            .join("original-grid-physics.private.jsonl.gz")
            .is_file()
        || !grid
            .join("original-formation-slot-rules.private.jsonl.gz")
            .is_file()
    {
        return Err(io::Error::other(format!(
            "Missing {} driver or short formation reference files.",
            s.track.label()
        )));
    }
    if s.check_profile_only {
        report(
            folder,
            "profile-ready",
            json!({"track":s.track,"profileBackend":"rust","sceneSource":"cache",
                  "checkpointSlot":profile.car_id,"modelSlot":profile.model_slot,"drivers":profile.departures.len()}),
        )?;
        return Ok(0);
    }
    input["preparedProfile"] = serde_json::to_value(profile)?;
    let mut child = Command::new(app_folder()?.join("driver.exe"))
        .current_dir(folder)
        .creation_flags(0x08000000)
        .stdin(Stdio::piped())
        .spawn()?;
    if let Err(error) = serde_json::to_writer(child.stdin.take().unwrap(), &input) {
        let _ = child.kill();
        let _ = child.wait();
        return Err(error.into());
    }
    let code = child.wait()?.code().unwrap_or(1);
    let last = fs::read(folder.join("status.json"))
        .ok()
        .and_then(|data| serde_json::from_slice(&data).ok());
    Ok(
        if code == 0 && last.as_ref().and_then(worker_failure).is_some() {
            1
        } else {
            code
        },
    )
}

pub fn worker_failure(state: &Value) -> Option<String> {
    match state["phase"].as_str()? {
        "insufficient-physics-rate" => Some(match (state["measuredHz"].as_f64(),state["requiredHz"].as_f64()){
            (Some(actual),Some(required))=>format!("Physics preflight reached {actual:.1} Hz. The session requires {required:.0} Hz."),
            _=>"The physics preflight fell below the required rate.".into()
        }),
        "fell-behind-real-time" => Some(match state["lagMs"].as_f64(){
            Some(lag)=>format!("The physics clock fell {lag:.0} ms behind real time."),
            None=>"The physics clock fell behind real time.".into(),
        }),
        "failed"=>Some(state["error"].as_str().unwrap_or("The driving worker failed.").into()),
        _=>None
    }
}

pub fn run_worker() -> io::Result<i32> {
    let folder = env::current_dir()?;
    let result = serde_json::from_reader(io::stdin().lock())
        .map_err(io::Error::from)
        .and_then(|s| worker_main(s, &folder));
    if let Err(error) = &result {
        report(&folder, "failed", json!({"error":error.to_string()}))?
    }
    result
}
pub fn lap_time(ms: i64) -> String {
    format!("{}:{:02}.{:03}", ms / 60000, (ms / 1000) % 60, ms % 1000)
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
    fn only_known_profile_ids_round_trip_on_the_wire() {
        let mut settings = json!({"host":"127.0.0.1","tcp":9232,"udp":9231,"count":1,
            "password":"","runtime":"fixture","game":"fixture","checkProfileOnly":true});
        for track in [Track::Misano, Track::Nurburgring] {
            settings["track"] = json!(track.id());
            let read: Settings = serde_json::from_value(settings.clone()).unwrap();
            assert_eq!(read.track, track);
            assert_eq!(serde_json::to_value(read).unwrap()["track"], track.id());
        }
        for invalid in ["", "nurburgring_24h", "../misano", "unknown"] {
            settings["track"] = json!(invalid);
            assert!(serde_json::from_value::<Settings>(settings.clone()).is_err());
        }
    }

    #[test]
    fn measured_time_is_in_milliseconds() {
        assert_eq!(lap_time(108106), "1:48.106");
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
