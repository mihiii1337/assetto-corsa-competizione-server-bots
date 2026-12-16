//! All records and all coordinates in these tests are synthetic.
use server_bots_sim::{driver::CircuitLine, mixed_course::mixed_loop};
use std::{fs, io::Write, path::PathBuf, process::Command};

struct TestDir(PathBuf);

impl TestDir {
    fn new(tag: &str) -> Self {
        let path = std::env::temp_dir().join(format!("Replay height {} {tag}", std::process::id()));
        fs::create_dir(&path).unwrap();
        let dir = Self(path);
        let mut file = fs::File::create_new(dir.0.join("Test-raceline.csv")).unwrap();
        writeln!(file, "x,z").unwrap();
        for [x, z] in mixed_loop() {
            writeln!(file, "{x},{z}").unwrap();
        }
        dir
    }
    fn run(&self, data: &[u8], ok: bool) {
        fs::write(self.0.join("Local drive.rpy"), data).unwrap();
        let output = Command::new(env!("CARGO_BIN_EXE_driver"))
            .current_dir(&self.0)
            .args(["--import-height", "Test-raceline.csv", "Local drive.rpy"])
            .output()
            .unwrap();
        assert_eq!(
            output.status.code(),
            Some(i32::from(!ok)),
            "{}",
            String::from_utf8_lossy(&output.stderr)
        );
        assert_eq!(output.stderr.is_empty(), ok);
        assert_eq!(output.stdout.is_empty(), !ok);
    }
    fn path(&self) -> PathBuf {
        self.0.join("Test-positions.csv")
    }
}

impl Drop for TestDir {
    fn drop(&mut self) {
        for file in ["Test-raceline.csv", "Local drive.rpy", "Test-positions.csv"] {
            let _ = fs::remove_file(self.0.join(file));
        }
        let _ = fs::remove_dir(&self.0);
    }
}

fn add_car(data: &mut Vec<u8>, start: f64, fraction: f64, gap: bool) {
    let line = CircuitLine::new(&mixed_loop()).unwrap();
    let n = (line.length_m() * fraction).ceil() as usize;
    let time = |i: usize| 250. + i as f64 * 0.025 + if gap && i >= n / 2 { 1.0 } else { 0.0 };
    data.extend((n as u32).to_le_bytes());
    for i in 0..n {
        let [x, z] = line.point((line.length_m() * start + i as f64).rem_euclid(line.length_m()));
        for a in [x, 40. + x * 0.01, z] {
            data.extend((a as f32).to_le_bytes());
        }
        data.extend([0; 84]);
        data.extend(time(i).to_le_bytes());
    }
    data.extend(2u32.to_le_bytes());
    for i in [0, n - 1] {
        data.extend([0; 40]);
        data.extend(time(i).to_le_bytes());
    }
}

#[test]
fn export_only_the_matching_pass_and_keep_the_previous_file() {
    let dir = TestDir::new("pass");
    let mut data = vec![25, 0, 9, 0, 4];
    add_car(&mut data, 0., 0.4, false);
    data.extend(b"unrelated data");
    add_car(&mut data, 0.36, 2.4, false);
    dir.run(&data, true);
    let text = fs::read_to_string(dir.path()).unwrap();
    let positions = server_bots_sim::trajectory::positions(&text).unwrap();
    let len = CircuitLine::new(&mixed_loop()).unwrap().length_m();
    // The source has more than two laps. Keep one lap and the overlap.
    assert!((len * 9.9..len * 11.).contains(&(positions.len() as f64)));
    for [x, y, _] in positions {
        assert!((y - 40. - x * 0.01).abs() < 0.0001);
    }
    let out = Command::new(env!("CARGO_BIN_EXE_driver"))
        .current_dir(&dir.0)
        .args(["--field", "--map", "Test-raceline.csv"])
        .output()
        .unwrap();
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    fs::write(dir.path(), "keep these measurements").unwrap();
    dir.run(&data, false);
    assert_eq!(
        fs::read_to_string(dir.path()).unwrap(),
        "keep these measurements"
    );
}

#[test]
fn reject_a_reset_or_a_short_drive_without_combining_two_cars() {
    let dir = TestDir::new("gap");
    let mut data = vec![25, 0];
    add_car(&mut data, 0., 0.6, false);
    add_car(&mut data, 0.6, 0.6, false);
    add_car(&mut data, 0., 1.3, true);
    dir.run(&data, false);
    assert!(!dir.path().exists());
}

#[test]
fn reject_a_wrong_format_a_truncated_record_and_invalid_counts() {
    let dir = TestDir::new("short");
    let mut data = vec![25, 0];
    add_car(&mut data, 0., 1.3, false);
    data[0] = 24;
    dir.run(&data, false);
    data[0] = 25;
    dir.run(&data[..data.len() - 1], false);
    data[2..6].copy_from_slice(&u32::MAX.to_le_bytes());
    dir.run(&data, false);
    dir.run(&[], false);
    assert!(!dir.path().exists());
}

#[test]
fn use_a_slow_lap_after_a_long_stop() {
    slow_lap("slow", 450., 1065);
}

#[test]
fn keep_a_slow_lap_between_two_long_stops() {
    slow_lap("long", 450., 2100);
    slow_lap("later", 1450., 3100);
}

fn slow_lap(label: &str, start: f64, end: u32) {
    let dir = TestDir::new(label);
    let mut data = vec![25, 0];
    let path = CircuitLine::new(&mixed_loop()).unwrap();
    // Drive a 600 second lap and another 15 seconds between stops.
    let n = end * 10 + 1;
    data.extend(n.to_le_bytes());
    for i in 0..n {
        let t = f64::from(i) / 10.;
        let s = (t - start).clamp(0., 615.) / 600. * path.length_m();
        let [x, z] = path.point(s.rem_euclid(path.length_m()));
        for a in [x, 40., z] {
            data.extend((a as f32).to_le_bytes());
        }
        data.extend([0; 84]);
        data.extend(t.to_le_bytes());
    }
    data.extend(2u32.to_le_bytes());
    for t in [0f64, f64::from(end)] {
        data.extend([0; 40]);
        data.extend(t.to_le_bytes());
    }
    dir.run(&data, true);
    let file = fs::read_to_string(dir.path()).unwrap();
    assert!((240_000..245_000).contains(&file.lines().count()));
}

#[test]
fn skip_a_bad_grade_and_use_the_next_lap() {
    let dir = TestDir::new("grade");
    let mut data = vec![25, 0];
    add_car(&mut data, 0., 2.1, false);
    // A smooth 20 m rise over 50 m in the first lap only.
    for i in 0..100 {
        let start = 6 + 104 * (300 + i) + 4;
        let old = f32::from_le_bytes(data[start..start + 4].try_into().unwrap());
        let y = old + (50. - (i as f32 - 50.).abs()) * 0.4;
        data[start..start + 4].copy_from_slice(&y.to_le_bytes());
    }
    dir.run(&data, true);
    let file = fs::read_to_string(dir.path()).unwrap();
    for [x, y, _] in server_bots_sim::trajectory::positions(&file).unwrap() {
        assert!((y - 40. - x * 0.01).abs() < 0.0001);
    }
}

#[test]
fn keep_a_complete_pass_after_an_initial_pause() {
    let dir = TestDir::new("pause");
    let mut data = vec![25, 0];
    add_car(&mut data, 0., 1.1, false);
    // Start the first position and control records two seconds earlier.
    let first = 6 + 96;
    let control = data.len() - 96 + 40;
    for at in [first, control] {
        data[at..at + 8].copy_from_slice(&248f64.to_le_bytes());
    }
    dir.run(&data, true);
}
