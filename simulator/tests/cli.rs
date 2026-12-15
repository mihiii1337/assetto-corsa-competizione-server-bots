use server_bots_sim::{comparison, dynamics::HZ, trajectory};
use std::fmt::Write;
use std::fs;
use std::path::PathBuf;
use std::process::{self, Command};
use std::sync::atomic::{AtomicU32, Ordering};

struct Sandbox(PathBuf);

impl Sandbox {
    fn new() -> Self {
        static NEXT: AtomicU32 = AtomicU32::new(0);
        let path = std::env::temp_dir().join(format!(
            "server bots sim {}-{}",
            process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed)
        ));
        fs::create_dir(&path).unwrap();
        Self(path)
    }

    fn run(&self, args: &[&str], expected_success: bool) -> String {
        let output = Command::new(env!("CARGO_BIN_EXE_server-bots-sim"))
            .current_dir(&self.0)
            .args(args)
            .output()
            .unwrap();
        assert_eq!(
            output.status.success(),
            expected_success,
            "{args:?} {output:?}"
        );
        if !expected_success {
            assert!(!output.stderr.is_empty(), "{args:?} failed silently");
            assert!(
                !String::from_utf8_lossy(&output.stderr).contains("panicked"),
                "{output:?}"
            );
        }
        String::from_utf8(output.stdout).unwrap()
    }

    fn read(&self, name: &str) -> String {
        fs::read_to_string(self.0.join(name)).unwrap()
    }
}

impl Drop for Sandbox {
    fn drop(&mut self) {
        // Only this test's freshly created directory can enter the sandbox.
        let _ = fs::remove_dir_all(&self.0);
    }
}

#[test]
fn circuit_test_checks_both_orders_and_prints_all_results() {
    let dir = Sandbox::new();
    let report = dir.run(&["circuit-test"], true);
    assert!(report.contains("Both input orders agree"));
    assert!(report.contains("Mixed circuit"));
    assert!(report.contains("24 finishers, 48 valid race laps, 0 contacts"));
    assert_eq!(
        report
            .lines()
            .skip_while(|s| !s.starts_with("Pos Slot"))
            .count(),
        25
    );
    dir.run(&["circuit-test", "extra"], false);
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 0);
}

#[test]
fn race_route_uses_a_local_position_file_without_changing_it() {
    let dir = Sandbox::new();
    let mut csv = format!("{}\n", trajectory::HEADER);
    let course = server_bots_sim::test_course::course_with_laps(1., 1);
    for (n, segment) in course.windows(2).enumerate() {
        let [[x, z], [u, v]] = [segment[0], segment[1]];
        for j in 0..5 {
            let t = f64::from(j) / 5.;
            writeln!(
                csv,
                "{},{},0,{}",
                n * 5 + j as usize,
                x + t * (u - x),
                z + t * (v - z)
            )
            .unwrap();
        }
    }
    fs::write(dir.0.join("path.csv"), &csv).unwrap();
    for bad in ["-1", "NaN", "bad", "5000"] {
        dir.run(&["race-route", "path.csv", bad], false);
    }
    let report = dir.run(&["race-route", "path.csv", "140"], true);
    assert!(report.contains("24 finishers, 48 valid race laps, 0 contacts"));
    assert!(report.contains("km/h"));
    assert_eq!(
        report
            .lines()
            .skip_while(|s| !s.starts_with("Pos Slot"))
            .count(),
        25
    );
    assert_eq!(dir.read("path.csv"), csv);
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 1);
}

#[test]
fn lap_test_keeps_a_faster_shortcut_out_of_the_best_time() {
    let dir = Sandbox::new();
    let output = dir.run(&["lap-test"], true);
    for expected in [
        "3 laps",
        "2 valid, 1 cut",
        "Lap 1 | valid",
        "Lap 2 | valid",
        "Lap 3 | invalid",
        "Best valid lap 1",
    ] {
        assert!(output.contains(expected), "{output}");
    }
    // Keep a margin over the former 40.220 s valid lap. The shortcut
    // is faster but must not set this time.
    let first = output
        .lines()
        .find_map(|s| s.strip_prefix("Best valid lap 1 | "))
        .unwrap()
        .strip_suffix(" ms")
        .unwrap()
        .parse::<u64>()
        .unwrap();
    assert!(first < 38_000, "{output}");
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 0);
    dir.run(&["lap-test", "unexpected"], false);
}

#[test]
fn session_test_checks_each_slot_and_writes_no_files() {
    let dir = Sandbox::new();
    let output = dir.run(&["session-test"], true);
    assert!(output.contains("3 cars, 2 slot orders, 1 restart, 0 contacts"));
    for (slot, validity) in [(3, "invalid"), (10, "valid"), (24, "valid")] {
        assert!(
            output.lines().any(|line| {
                line.starts_with(&format!("Slot {slot} | last "))
                    && line.contains(&format!(" ms ({validity}), best "))
            }),
            "{output}"
        );
    }
    assert!(output.contains("6 laps per run | 5 valid, 1 faster invalid lap in slot 3"));
    dir.run(&["session-test", "unexpected"], false);
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 0);
}

#[test]
fn grid_test_checks_two_orders_and_writes_no_files() {
    let dir = Sandbox::new();
    let output = dir.run(&["grid-test"], true);
    assert!(output.contains("24 cars, 2 slot orders, 24000 ticks each at 400 Hz"));
    assert!(output.contains("96 wheels on the road at the start | height 0 m"));
    assert!(output.contains("69.8 to 70 km/h after 5 s of driving"));
    assert!(output.contains("1152000 samples, 0 contacts"));
    dir.run(&["grid-test", "unexpected"], false);
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 0);
}

#[test]
fn formation_test_checks_both_turns_and_the_start_signal() {
    let dir = Sandbox::new();
    let output = dir.run(&["formation-test"], true);
    assert!(output.contains("Synthetic formation | 24 cars | 3 s hold"));
    for side in ["Left", "Right"] {
        assert!(output.contains(&format!("{side} turns | green at tick")));
    }
    assert_eq!(output.matches("0 contacts").count(), 2);
    assert_eq!(output.matches("minimum 1 s after green").count(), 2);
    assert_eq!(output.matches("peak brake 0.000").count(), 2);
    assert_eq!(output.matches("all cars past the line").count(), 2);
    dir.run(&["formation-test", "unexpected"], false);
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 0);
}

#[test]
fn crossing_test_compares_two_driver_orders() {
    let dir = Sandbox::new();
    let output = dir.run(&["crossing-test"], true);
    assert!(output.contains("2 drivers, 2 speeds, 2 input orders, 0 contacts"));
    assert_eq!(output.matches("minimum clearance").count(), 2);
    dir.run(&["crossing-test", "unexpected"], false);
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 0);
}

#[test]
fn the_faster_car_can_pass_on_either_side() {
    let dir = Sandbox::new();
    let output = dir.run(&["pass-test"], true);
    assert!(output.contains("Slot 11 passed slot 1"));
    assert!(output.contains("Slot 12 passed slot 2"));
    assert_eq!(output.matches("back in lane").count(), 2);
    assert!(output.contains("2 directions, 2 input orders, 0 contacts"));
    dir.run(&["pass-test", "extra"], false);
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 0);
}

#[test]
fn a_race_ends_when_the_last_of_24_cars_finishes() {
    let dir = Sandbox::new();
    let output = dir.run(&["race-test"], true);
    assert!(output.contains("slot 23 passed slot 21 at tick"));
    let mut lines = output.lines();
    assert!(lines
        .next()
        .unwrap()
        .contains("24 finishers, 1 formation lap, 48 valid race laps, 0 contacts"));
    let times = lines.next().unwrap().split_whitespace().collect::<Vec<_>>();
    let green: u64 = times[3].parse().unwrap();
    let last: u64 = times[9].parse().unwrap();
    assert!(green > 80 * u64::from(HZ) && last > green);
    assert!(lines.next().unwrap().contains("Race ms"));
    let mut slots = std::collections::BTreeSet::new();
    let mut winner = 0;
    let mut previous = 0;
    for position in 1..=24 {
        let row = lines
            .next()
            .unwrap()
            .split_whitespace()
            .map(|s| s.parse::<u64>().unwrap())
            .collect::<Vec<_>>();
        assert_eq!(row.len(), 6);
        assert_eq!(row[0], position);
        assert!((1..=24).contains(&row[1]) && slots.insert(row[1]));
        if position == 1 {
            winner = row[2];
        }
        assert!(row[2] >= previous);
        assert_eq!(row[3], row[2] - winner);
        assert!(row[4] > 0 && row[5] > 0 && row[4] + row[5] < row[2]);
        previous = row[2];
    }
    // The finish time is interpolated between steps and rounded to ms.
    assert!(previous.abs_diff((last - green) * 1000 / u64::from(HZ)) <= 3);
    assert!(lines.next().is_none());
    dir.run(&["race-test", "extra"], false);
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 0);
}

#[test]
fn late_wakeups_keep_all_samples_and_laps() {
    let dir = Sandbox::new();
    let output = dir.run(&["worker-test"], true);
    assert!(output.contains("12000 ticks due, limit 64 per call"));
    assert!(output.contains("Worker samples match the reference at every tick"));
    assert!(output.contains("24 cars, 24000 ticks, 576000 samples, 24 valid laps, 0 contacts"));
    dir.run(&["worker-test", "unexpected"], false);
    dir.run(&["worker-test", "--realtime", "extra"], false);
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 0);
}

#[test]
fn roster_changes_preserve_the_other_drivers() {
    let dir = Sandbox::new();
    let result = dir.run(&["roster-test"], true);
    assert!(result.contains("Synthetic roster | 3 cars, 2 slot orders, 0 contacts per run"));
    assert!(result.contains(
        "Slot 10 | 1 valid lap before removal, 400 ticks absent, 1 valid lap after rejoining"
    ));
    assert!(result.contains("Slots 3 and 24 | continuous motion and valid lap times"));
    dir.run(&["roster-test", "extra"], false);
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 0);
}

#[test]
fn impact_test_checks_each_order_and_world_frame() {
    let dir = Sandbox::new();
    let output = dir.run(&["impact-test"], true);
    assert!(output.contains("Synthetic impact | 32 cases, 1 report per pair"));
    assert!(output.contains("Peak middle car speed"));
    assert!(output.contains("peak residual overlap"));
    dir.run(&["impact-test", "extra"], false);
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 0);
}

#[test]
fn wall_test_runs_two_sessions_and_reports_each_load_window() {
    let dir = Sandbox::new();
    let output = dir.run(&["wall-test"], true);
    assert!(output.contains("24 cars, 2 sessions at 400 Hz, 1 restart"));
    assert!(output.contains("0 contacts on the first tick after restart and on release"));
    for number in [1, 2] {
        assert!(output.contains(&format!(
            "Session {number} | 24000 wall contacts, 1 per tick under pressure"
        )));
    }
    assert_eq!(output.matches("/24000 over 2.500 ms").count(), 2);
    dir.run(&["wall-test", "unexpected"], false);
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 0);
}

#[test]
fn pit_test_checks_a_full_field_without_input_files() {
    let dir = Sandbox::new();
    let output = dir.run(&["pit-test"], true);
    assert!(output.contains("24 exits in slot order"));
    assert!(output.contains("2 restarts, 0 contacts"));
    assert!(output.contains("1248000 samples"));
    // The test checks the simulation. CPU scheduling can vary by machine.
    assert!(output.contains("/52000 over 2.500 ms"));
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 0);
    dir.run(&["pit-test", "unexpected"], false);
}

#[test]
fn drive_route_checks_the_input_and_uses_no_recorded_pace() {
    let dir = Sandbox::new();
    let mut csv = format!("{}\n", trajectory::HEADER);
    for i in 0..=500 {
        writeln!(&mut csv, "{i},0,0,{}", f64::from(i) / 4.).unwrap();
    }
    let save = |text: &str| fs::write(dir.0.join("route.csv"), text).unwrap();
    save(&csv);
    let cmd = ["drive-route", "route.csv", "18", "100"];
    let report = dir.run(&cmd, true);
    assert!(report.contains("125.000 m") && report.contains("Peak path error 0.000 m"));
    for parameters in [["no", "50"], ["12", "NaN"], ["18", "17"], ["18", "126"]] {
        dir.run(&[cmd[0], cmd[1], parameters[0], parameters[1]], false);
    }
    for row in ["502,0,0,125", "501,0,0,130", "501,0,0,NaN"] {
        save(&format!("{csv}{row}\n"));
        dir.run(&cmd, false);
    }
    save("tick,x_m,y_m,z_m\n0,0,0,0\n1,0,0,0\n");
    dir.run(&cmd, false);
}

#[test]
fn replay_is_byte_exact_for_both_scenarios() {
    let hz = HZ as usize;
    for scenario in ["straight", "slalom"] {
        let dir = Sandbox::new();
        dir.run(&["simulate", scenario, "original.csv"], true);
        let original = dir.read("original.csv");
        let inputs = comparison::reference_controls(&original).unwrap();
        assert_eq!(inputs.len(), 16 * hz);
        if scenario == "straight" {
            assert!(inputs[..8 * hz]
                .iter()
                .all(|&(_, t, b, s)| (t, b, s) == (1.0, 0.0, 0.0)));
            assert!(inputs[8 * hz..9 * hz]
                .iter()
                .all(|&(_, t, b, s)| (t, b, s) == (0.0, 0.0, 0.0)));
            assert!(inputs[9 * hz..].iter().any(|&(_, _, b, _)| b > 0.0));
            let last = original.lines().last().unwrap();
            assert_eq!(last.split(',').nth(7).unwrap().parse::<f64>().unwrap(), 0.0);
        } else {
            assert!(inputs.iter().any(|i| i.3 > 0.0));
            assert!(inputs.iter().any(|i| i.3 < 0.0));
        }
        dir.run(&["replay", "original.csv", "replayed.csv"], true);
        assert!(
            original == dir.read("replayed.csv"),
            "{scenario} changed on replay"
        );
        let report = dir.run(&["compare", "original.csv", "replayed.csv"], true);
        assert!(report.contains(&format!("Gear mismatches: 0 / {}", 16 * hz)));
    }
}

#[test]
fn replay_uses_exact_controls_and_starts_from_rest() {
    let dir = Sandbox::new();
    let trace = format!(
        "{}\n0,0.500000000000001,0,0,100,50,1,25,0,5000,4",
        comparison::HEADER
    );
    fs::write(dir.0.join("in.csv"), &trace).unwrap();
    dir.run(&["replay", "in.csv", "out.csv"], true);
    let out = dir.read("out.csv");
    assert_eq!(
        comparison::reference_controls(&out).unwrap(),
        [(0, 0.500000000000001, 0.0, 0.0)]
    );
    let row = out.lines().nth(1).unwrap();
    let speed: f64 = row.split(',').nth(7).unwrap().parse().unwrap();
    assert!(speed > 0.0 && speed < 1.0, "{row}");
    dir.run(&["compare", "in.csv", "out.csv"], true);
}

#[test]
fn existing_outputs_and_input_are_never_overwritten() {
    let dir = Sandbox::new();
    dir.run(&["simulate", "straight", "in.csv"], true);
    let reference = dir.read("in.csv");
    fs::write(dir.0.join("out.csv"), "sentinel").unwrap();
    dir.run(&["simulate", "slalom", "out.csv"], false);
    assert_eq!(dir.read("out.csv"), "sentinel");
    dir.run(&["replay", "in.csv", "out.csv"], false);
    assert_eq!(dir.read("out.csv"), "sentinel");
    dir.run(&["replay", "in.csv", "in.csv"], false);
    assert!(reference == dir.read("in.csv"));
}

#[test]
fn invalid_data_is_rejected_before_creating_output() {
    let dir = Sandbox::new();
    let one = format!("{}\n0,0,0,0,0,0,0,0,0,1000,1", comparison::HEADER);
    fs::write(dir.0.join("in.csv"), &one).unwrap();
    let malformed = format!("{one}\n1,0,0,0,0,NaN,0,0,0,1000,1");
    for other in [
        one.replacen("0,0,0,0,", "0,1,0,0,", 1),
        format!("{one}\n1,0,0,0,0,0,0,0,0,1000,1"),
        malformed.clone(),
    ] {
        fs::write(dir.0.join("other.csv"), other).unwrap();
        dir.run(&["compare", "in.csv", "other.csv"], false);
    }
    fs::write(dir.0.join("bad.csv"), &malformed).unwrap();
    dir.run(&["replay", "bad.csv", "out.csv"], false);
    assert!(!dir.0.join("out.csv").exists());
    assert_eq!(dir.read("bad.csv"), malformed);
}

#[test]
fn position_only_tools_use_their_own_format() {
    let dir = Sandbox::new();
    let mut path = format!("{}\n", trajectory::HEADER);
    for tick in 0..=4 * HZ {
        let t = f64::from(tick) / f64::from(HZ);
        writeln!(path, "{tick},{},0,0", t * t).unwrap();
    }
    fs::write(dir.0.join("path.csv"), &path).unwrap();
    let summary = dir.run(&["trajectory", "path.csv"], true);
    assert!(summary.contains("3D path 16.000 m"), "{summary}");
    let follow = dir.run(&["follow-speed", "path.csv"], true);
    assert!(follow.contains("Reference 3D path 16.000 m"), "{follow}");
    assert!(follow.contains("RMS"), "{follow}");
    let guided = dir.run(&["follow-path", "path.csv"], true);
    assert!(guided.contains(" / 16.000 m"), "{guided}");
    assert!(
        guided.contains("Distance to local path, RMS 0.000 m"),
        "{guided}"
    );
    dir.run(&["replay", "path.csv", "out.csv"], false);
    assert!(!dir.0.join("out.csv").exists());
    assert_eq!(path, dir.read("path.csv"));
    fs::write(dir.0.join("bad.csv"), format!("{path}7,1,2,3\n")).unwrap();
    dir.run(&["trajectory", "bad.csv"], false);
    dir.run(&["follow-speed", "bad.csv"], false);
    dir.run(&["follow-path", "bad.csv"], false);
}

#[test]
fn cli_rejects_bad_arguments_and_limits_bench_field_size() {
    let dir = Sandbox::new();
    assert!(dir.run(&["--help"], true).contains("follow-speed"));
    dir.run(&["simulate", "unknown", "out.csv"], false);
    dir.run(&["simulate", "straight", "out.csv", "extra"], false);
    dir.run(&["replay", "missing.csv", "out.csv"], false);
    assert!(!dir.0.join("out.csv").exists());
    for invalid in ["0", "25", "-1", "1.5"] {
        dir.run(&["bench", invalid], false);
    }
    let report = dir.run(&["bench", "24"], true);
    assert!(report.contains(&format!("24 cars, {} field steps", HZ * 60)));
}
