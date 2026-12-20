//! Run the installed entry points in isolation. Do not use the real launcher settings.
#![cfg(windows)]

use std::{
    env, fs,
    path::PathBuf,
    process::{self, Command, Stdio},
    thread,
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};

struct Install {
    root: PathBuf,
    exe: PathBuf,
    profile: PathBuf,
}

impl Install {
    fn new(source: &str) -> Self {
        let stamp = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let root = env::temp_dir().join(format!("Server Bots test {} {stamp}", process::id()));
        fs::create_dir(&root).unwrap();
        let exe = root.join("Server Bots.exe");
        let profile = root.join("Empty profile");
        fs::create_dir(&profile).unwrap();
        fs::copy(source, &exe).unwrap();
        Self { root, exe, profile }
    }

    fn check(&self, args: &[&str], expected: i32) {
        // Set only the child's environment. No driver.exe, game or profile is present.
        let windows = PathBuf::from(env::var_os("SystemRoot").unwrap());
        let mut cmd = Command::new(&self.exe);
        cmd.args(args)
            .current_dir(&self.root)
            .stdin(Stdio::null())
            .env_clear()
            .env("SystemRoot", &windows)
            .env("WINDIR", &windows)
            .env("PATH", windows.join("System32"));
        for key in [
            "USERPROFILE",
            "HOME",
            "APPDATA",
            "LOCALAPPDATA",
            "ProgramFiles",
            "ProgramFiles(x86)",
            "TEMP",
            "TMP",
        ] {
            cmd.env(key, &self.profile);
        }
        let mut child = cmd.spawn().unwrap();
        let timeout = Instant::now() + Duration::from_secs(150);
        let status = loop {
            if let Some(status) = child.try_wait().unwrap() {
                break status;
            }
            if Instant::now() >= timeout {
                let _ = child.kill();
                let _ = child.wait();
                panic!("Timeout for {args:?}");
            }
            thread::sleep(Duration::from_millis(50));
        };
        assert_eq!(status.code(), Some(expected), "{args:?} returned {status}");
        assert!(
            fs::read_dir(&self.profile).unwrap().next().is_none(),
            "{args:?} wrote profile data"
        );
        let mut entries: Vec<_> = fs::read_dir(&self.root)
            .unwrap()
            .map(|e| e.unwrap().path())
            .collect();
        entries.sort();
        assert_eq!(
            entries,
            [&self.profile, &self.exe].map(PathBuf::clone),
            "{args:?}"
        );
    }
}

impl Drop for Install {
    fn drop(&mut self) {
        let _ = fs::remove_file(&self.exe);
        let _ = fs::remove_dir(&self.profile);
        let _ = fs::remove_dir(&self.root);
    }
}

#[test]
#[cfg_attr(
    debug_assertions,
    ignore = "Run both full races with cargo test --release."
)]
fn both_offline_entry_points_work_without_the_live_engine() {
    let launcher = Install::new(env!("CARGO_BIN_EXE_assetto-corsa-competizione-server-bots"));
    launcher.check(&["--self-test"], 1);
    launcher.check(&["--offline-self-test"], 0);
    let standalone = Install::new(env!("CARGO_BIN_EXE_offline-race"));
    standalone.check(&["--self-test"], 0);
}

#[test]
fn both_offline_entry_points_validate_map_arguments() {
    let launcher = Install::new(env!("CARGO_BIN_EXE_assetto-corsa-competizione-server-bots"));
    let standalone = Install::new(env!("CARGO_BIN_EXE_offline-race"));
    launcher.check(&["--offline", "--map"], 2);
    standalone.check(&["--map"], 2);
    for (app, test) in [
        (&launcher, "--offline-self-test"),
        (&standalone, "--self-test"),
    ] {
        app.check(&[test, "--map", "missing map.JSON"], 1);
        app.check(&[test, "--map", "missing-raceline.csv"], 1);
        app.check(&[test, "--map", "-raceline.csv"], 2);
        app.check(&[test, "--map", "track.csv"], 2);
        app.check(&[test, "--map", "map.json", "extra"], 2);
        app.check(&[test, "--unknown", "map.json"], 2);
    }
}

#[test]
fn circuit_app_starts_without_a_garage_worker_or_profile() {
    let app = Install::new(env!("CARGO_BIN_EXE_circuit-sessions"));
    app.check(&["--self-test"], 0);
    app.check(&["--run"], 2);
    app.check(&["--worker"], 2);
    app.check(&["--offline-self-test", "--map", "missing-raceline.csv"], 1);
}

#[test]
#[cfg_attr(
    debug_assertions,
    ignore = "Run the two races with cargo test --release."
)]
fn circuit_app_completes_the_offline_races() {
    Install::new(env!("CARGO_BIN_EXE_circuit-sessions")).check(&["--offline-self-test"], 0);
}
