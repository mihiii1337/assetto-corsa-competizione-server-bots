use serde_json::Value;
use std::{
    io::{Read, Write},
    process::{Command, Stdio},
    thread,
    time::{Duration, Instant},
};

pub fn run(commands: &[String]) -> Vec<Value> {
    run_with(commands, &[])
}

pub fn run_with(commands: &[String], options: &[&str]) -> Vec<Value> {
    let mut child = Command::new(env!("CARGO_BIN_EXE_driver"))
        .arg("--field")
        .args(options)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let mut input = child.stdin.take().unwrap();
    let mut output = child.stdout.take().unwrap().take(2 * 1024 * 1024);
    // Drain replies while the command stream can still fill the input pipe.
    let text = thread::scope(|scope| {
        scope.spawn(move || {
            for command in commands {
                writeln!(input, "{command}").unwrap();
            }
        });
        let reader = scope.spawn(move || {
            let mut text = String::new();
            output.read_to_string(&mut text).unwrap();
            text
        });
        let start = Instant::now();
        loop {
            if let Some(status) = child.try_wait().unwrap() {
                assert!(status.success(), "driver exited with {status}");
                break;
            }
            if start.elapsed() > Duration::from_secs(20) {
                let _ = child.kill();
                let _ = child.wait();
                panic!("driver did not finish");
            }
            thread::sleep(Duration::from_millis(10));
        }
        reader.join().unwrap()
    });
    assert!(text.ends_with('\n'));
    let replies: Vec<_> = text
        .lines()
        .map(|s| serde_json::from_str(s).unwrap())
        .collect();
    assert_eq!(replies.len(), commands.len());
    replies
}
