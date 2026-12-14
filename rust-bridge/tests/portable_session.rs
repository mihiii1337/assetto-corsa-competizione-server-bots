//! Optional black-box check against the disposable LAN fixture.
//! No development runtime or compiler on the launched program's PATH.
use serde_json::{json, Value};
use std::{
    env, fs,
    io::{BufRead, BufReader, ErrorKind, Read, Write},
    net::{Ipv4Addr, TcpListener, UdpSocket},
    os::windows::process::CommandExt,
    path::{Path, PathBuf},
    process::{Child, Command, Stdio},
    thread::sleep,
    time::{Duration, Instant},
};

struct Running {
    child: Child,
    dir: PathBuf,
}
impl Running {
    fn wait(&mut self, seconds: u64, predicate: impl Fn(&Value) -> bool) -> Value {
        let start = Instant::now();
        loop {
            let state = fs::read(self.dir.join("status.json"))
                .ok()
                .and_then(|b| serde_json::from_slice::<Value>(&b).ok())
                .unwrap_or_default();
            if predicate(&state) {
                return state;
            }
            assert!(
                self.child.try_wait().unwrap().is_none(),
                "early exit at {}: {}",
                state["phase"],
                state["error"]
            );
            assert!(
                start.elapsed() < Duration::from_secs(seconds),
                "timeout at {}: {}",
                state["phase"],
                state["lastMessage"]
            );
            sleep(Duration::from_millis(120));
        }
    }
    fn issue(&self, number: u64, action: &str) {
        let ctrl: Value =
            serde_json::from_slice(&fs::read(self.dir.join("original-ai-state.json")).unwrap())
                .unwrap();
        let temp = self.dir.join("check.tmp");
        let msg = json!({"worker":ctrl["worker"],"id":ctrl["done"].as_u64().unwrap()+1,"action":action,"number":number});
        fs::write(&temp, serde_json::to_vec(&msg).unwrap()).unwrap();
        fs::rename(&temp, self.dir.join("original-ai-command.json")).unwrap();
    }
}
impl Drop for Running {
    fn drop(&mut self) {
        let _ = fs::write(self.dir.join("stop"), []);
        let _ = self.child.wait();
    }
}
fn local(key: &str) -> PathBuf {
    PathBuf::from(env::var_os(key).expect("local fixture variable"))
        .canonicalize()
        .unwrap()
}
fn data_only(folder: &Path) {
    for entry in fs::read_dir(folder).unwrap() {
        let p = entry.unwrap().path();
        if p.is_dir() {
            data_only(&p)
        } else {
            assert!(matches!(
                p.extension().and_then(|s| s.to_str()),
                Some("json" | "gz")
            ));
        }
    }
}
fn launch(spec: Value, count: u8) -> Running {
    let host: Ipv4Addr = spec[0].as_str().unwrap().parse().unwrap();
    if !host.is_loopback() {
        assert!(host.is_private());
        let expected: Ipv4Addr = env::var("MISANO_TEST_SERVER_IP")
            .expect("Explicitly select the disposable test server")
            .parse()
            .expect("Invalid test server IPv4");
        assert_eq!(host, expected);
    }
    for i in [1, 2] {
        assert!((36000..=65535).contains(&spec[i].as_u64().unwrap()));
    }
    let gui = local("MISANO_TEST_LAUNCHER");
    let profile = local("MISANO_TEST_DATA");
    data_only(&profile);
    let win = local("SystemRoot");
    let mut child = Command::new(&gui)
        .arg("--run")
        .current_dir(gui.parent().unwrap())
        .env(
            "PATH",
            env::join_paths([win.join("System32"), win]).unwrap(),
        )
        .env_remove("PYTHONHOME")
        .env_remove("PYTHONPATH")
        .env_remove("MISANO_DISPOSABLE_FIXTURE")
        .creation_flags(0x08000000)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let input = json!({"host":host,"tcp":spec[1],"udp":spec[2],"password":spec[3],"count":count,
        "track":"misano","game":env::var("ACC_BOT_TEST_GAME").unwrap(),"runtime":profile,"traceMisanoBMW":true});
    serde_json::to_writer(child.stdin.take().unwrap(), &input).unwrap();
    let mut buf = String::new();
    BufReader::new(child.stdout.take().unwrap())
        .read_line(&mut buf)
        .unwrap();
    let dir = serde_json::from_str::<Value>(&buf).unwrap()["working"]
        .as_str()
        .unwrap()
        .into();
    Running { child, dir }
}

#[test]
#[ignore = "requires the packaged launcher, installed game and local Misano profile"]
fn five_drivers_stop_after_one_password_refusal() {
    let tcp = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
    let udp = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
    let fixture = json!([
        "127.0.0.1",
        tcp.local_addr().unwrap().port(),
        udp.local_addr().unwrap().port(),
        ""
    ]);
    tcp.set_nonblocking(true).unwrap();
    let mut run = launch(fixture, 5);
    let start = Instant::now();
    let mut client = loop {
        match tcp.accept() {
            Ok((stream, _)) => break stream,
            Err(e) if e.kind() == ErrorKind::WouldBlock => {
                assert!(run.child.try_wait().unwrap().is_none());
                assert!(start.elapsed() < Duration::from_secs(160));
                sleep(Duration::from_millis(50));
            }
            Err(e) => panic!("{e}"),
        }
    };
    client.set_nonblocking(false).unwrap();
    client
        .set_read_timeout(Some(Duration::from_secs(5)))
        .unwrap();
    let mut size = [0; 2];
    client.read_exact(&mut size).unwrap();
    let mut request = vec![0; usize::from(u16::from_le_bytes(size))];
    client.read_exact(&mut request).unwrap();
    assert_eq!(&request[..4], &[9, 0, 1, 0]); // Empty join password
    let mut refusal = [0; 16];
    refusal[..4].copy_from_slice(&[14, 0, 0x0c, 6]);
    client.write_all(&refusal).unwrap();
    let state = run.wait(8, |s| s["phase"] == "failed");
    assert_eq!(state["joinRejectCode"], 6);
    assert!(state["error"].as_str().unwrap().contains("requires"));
    assert!(!run.child.wait().unwrap().success());
    assert_eq!(tcp.accept().unwrap_err().kind(), ErrorKind::WouldBlock);
}

#[test]
#[ignore = "requires two isolated workers and a disposable Misano server"]
fn five_drivers_join_an_occupied_track_and_change_roster() {
    let spec: Value =
        serde_json::from_str(&env::var("MISANO_DISPOSABLE_FIXTURE").unwrap()).unwrap();
    let mut other = launch(spec.clone(), 0);
    other.wait(160, |s| s["phase"] == "driving");
    other.issue(28, "add");
    other.wait(20, |s| {
        s["raceNumbers"] == json!([28]) && s["waitingForRelease"] == json!([])
    });
    println!("Independent car #28 has left its assigned box");
    let mut field = launch(spec, 5);
    let expected = json!([6, 26, 27, 76, 93]);
    let mut state = field.wait(160, |s| {
        s["raceNumbers"] == expected
            && s["busyJoining"] == false
            && s["perceptionPasses"].as_u64().unwrap_or_default() > 0
            && s["externalUpdates"].as_u64().unwrap_or_default() > 30
    });
    let log = fs::read_to_string(field.dir.join("worker.log")).unwrap();
    for (i, n) in [6, 93, 26, 27, 76].iter().enumerate() {
        assert!(log
            .lines()
            .any(|line| line == format!("Bot #{n} joined in pit {}", i + 2)));
    }
    println!("Five entrants in boxes 2-6 with active external traffic");
    for number in [26, 6, 93] {
        let before = state["perceptionPasses"].as_u64().unwrap();
        field.issue(number, "remove");
        field.wait(15, |s| {
            s["raceNumbers"]
                .as_array()
                .is_some_and(|a| a.len() == 4 && !a.contains(&json!(number)))
                && s["perceptionPasses"].as_u64().is_some_and(|n| n > before)
        });
        field.issue(number, "add");
        let updates = state["externalUpdates"].as_u64().unwrap();
        state = field.wait(20, |s| {
            s["raceNumbers"] == expected
                && s["busyJoining"] == false
                && s["externalUpdates"]
                    .as_u64()
                    .is_some_and(|n| n > updates + 50)
        });
        println!(
            "Restored #{number} with {} external updates and {} control calls",
            state["externalUpdates"], state["perceptionPasses"]
        );
    }
    let updates = state["externalUpdates"].as_u64().unwrap();
    let end = field.wait(60, |s| {
        s["raceNumbers"] == expected
            && s["waitingForRelease"] == json!([])
            && s["externalUpdates"]
                .as_u64()
                .is_some_and(|n| n > updates + 300)
    });
    let observer = other.wait(8, |s| {
        s["raceNumbers"] == json!([28]) && s["perceptionPasses"].as_u64().unwrap_or_default() > 0
    });
    println!("Five cars running. External updates {}, control calls {}, peak backlog {} ms. Independent peer received {} updates.",end["externalUpdates"],end["perceptionPasses"],end["worstBacklogMs"], observer["externalUpdates"]);
    fs::write(other.dir.join("stop"), []).unwrap();
    assert!(other.child.wait().unwrap().success());
    let after = field.wait(10, |s| {
        s["wallTime"].as_f64().unwrap_or_default() > end["wallTime"].as_f64().unwrap() + 4.
    });
    assert_eq!(after["raceNumbers"], expected);
    fs::write(field.dir.join("stop"), []).unwrap();
    assert!(field.child.wait().unwrap().success());
}

#[test]
#[ignore = "requires an explicitly provided disposable Misano test server and local profile"]
fn start_eight_then_remove_and_return_one_driver() {
    let spec: Value =
        serde_json::from_str(&env::var("MISANO_DISPOSABLE_FIXTURE").unwrap()).unwrap();
    let mut run = launch(spec, 8);
    let count = |s: &Value| s["raceNumbers"].as_array().map_or(0, Vec::len);
    let first = run.wait(160, |s| count(s) == 8 && s["busyJoining"] == false);
    assert_eq!(first["bridgeBackend"], "rust");
    let n = first["raceNumbers"][0].as_u64().unwrap();
    run.issue(n, "remove");
    run.wait(10, |s| {
        count(s) == 7 && !s["raceNumbers"].as_array().unwrap().contains(&json!(n))
    });
    run.issue(n, "add");
    let last = run.wait(25, |s| {
        count(s) == 8
            && s["recentPhysicsClock"]
                .as_array()
                .is_some_and(|a| a.len() >= 7)
    });
    assert!(last["raceNumbers"].as_array().unwrap().contains(&json!(n)));
    assert_eq!(last["clockBackend"], "rust");
    println!("8 -> 7 -> 8, peak debt {} ms", last["worstBacklogMs"]);
    fs::write(run.dir.join("stop"), []).unwrap();
    assert!(run.child.wait().unwrap().success());
    let stopped: Value =
        serde_json::from_slice(&fs::read(run.dir.join("status.json")).unwrap()).unwrap();
    assert_eq!(stopped["phase"], "stopped");
}
