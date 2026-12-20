//! Check the world-space path and the recording reader on Mixed.
mod common;
use serde_json::{json, Value};
use std::{fmt::Write, fs, io::Write as _, path::PathBuf, process::Command};

struct Input(PathBuf);
impl Input {
    fn new(name: &str, data: &str) -> Self {
        let path = std::env::temp_dir().join(format!("world pits {} {name}", std::process::id()));
        let mut file = fs::File::create_new(&path).unwrap();
        let input = Self(path);
        file.write_all(data.as_bytes()).unwrap();
        input
    }
    fn path(&self) -> &str {
        self.0.to_str().unwrap()
    }
}
impl Drop for Input {
    fn drop(&mut self) {
        let _ = fs::remove_file(&self.0);
    }
}

// The Mixed start straight has a heading of 0.37 rad. The lane is
// 12 m to the left and 1 m higher than the straight before the merge.
fn point(s: f64, offset: f64) -> [f64; 3] {
    let (sn, cs) = 0.37_f64.sin_cos();
    let u = ((s - 60.) / 100.).clamp(0., 1.);
    let y = 1. - u * u * (3. - 2. * u);
    [
        140. + s * cs - offset * y * sn,
        y,
        -230. + s * sn + offset * y * cs,
    ]
}
fn boxes() -> Value {
    json!([{"slot":19,"position":point(-80.,18.)},{"slot":2,"position":point(-45.,18.)}])
}
fn layout() -> Value {
    let lane: Vec<_> = (0..=140)
        .map(|i| point(-100. + 2. * f64::from(i), 12.))
        .collect();
    json!({"lane":lane,"boxes":boxes(),"limitEnd":50,"yieldAt":75,"speedLimitKmh":50})
}

fn verify(args: &[&str], box_offset: f64) {
    verify_departures(args, box_offset, -45.);
}

fn verify_departures(args: &[&str], box_offset: f64, second_station: f64) {
    let mut cmd=vec![
        json!({"op":"pits","session":"qualifying","epoch":1,"releaseMs":2000,"cars":[{"number":5,"slot":19}]}).to_string(),
        json!({"op":"join","epoch":1,"car":{"number":71,"slot":2}}).to_string(),
        json!({"op":"join","epoch":1,"car":{"number":82,"slot":1}}).to_string(),
    ];
    cmd.extend(vec![
        json!({"op":"advance","epoch":1,"ticks":400})
            .to_string();
        200
    ]);
    let rows = common::run_with(&cmd, args);
    let default = common::run(&cmd[..1]);
    assert_eq!(default[0]["ok"], true);
    assert_ne!(rows[0]["cars"][0]["xM"], default[0]["cars"][0]["xM"]);
    assert_eq!(rows[2]["ok"], false);
    assert!(rows[3..].iter().all(|r| r["ok"] == true));
    for (i, (slot, s)) in [(19, -80.), (2, second_station)].into_iter().enumerate() {
        let [x, y, z] = point(s, box_offset);
        let start = &rows[3]["motion"][0]["cars"][i];
        assert_eq!(start["slot"], slot);
        for (k, val) in [("xM", x), ("yM", y), ("zM", z)] {
            assert!((start[k].as_f64().unwrap() - val).abs() < 0.0001);
        }
        let mut descended = false;
        let mut speed = 0_f64;
        for r in &rows[3..] {
            let c = &r["cars"][i];
            if c["stage"] == "pit" {
                speed = speed.max(c["speedKmh"].as_f64().unwrap());
            }
            descended |= c["grade"].as_f64().unwrap() < -0.005;
        }
        assert!(descended && (48.0..=50.).contains(&speed));
        assert_eq!(rows.last().unwrap()["cars"][i]["heightM"], 0.);
        assert!(rows.iter().any(|r| r["laps"]
            .as_array()
            .is_some_and(|laps| laps.iter().any(|l| l["slot"] == slot && l["valid"] == true))));
    }
}

#[test]
fn start_in_measured_boxes_and_join_the_track() {
    let f = Input::new("lane.json", &layout().to_string());
    verify(&["--pit-lane", f.path(), "--motion", "400"], 18.);
}

#[test]
fn use_a_steeper_turn_for_close_boxes_and_reject_blocked_exits() {
    let mut data = layout();
    // The standard departure turn cannot clear the adjacent parked car.
    data["boxes"][1]["position"] = json!(point(-75.8, 18.));
    let file = Input::new("close.json", &data.to_string());
    let args = ["--pit-lane", file.path(), "--motion", "400"];
    verify_departures(&args, 18., -75.8);

    // Neither turn has enough clearance at 3.5 m. At 1.5 m the cars overlap.
    for station in [-76.5, -78.5] {
        data["boxes"][1]["position"] = json!(point(station, 18.));
        fs::write(&file.0, data.to_string()).unwrap();
        reject(&args);
    }
}

#[test]
fn use_the_full_box_offset_on_a_wide_pit_lane() {
    let mut data = layout();
    for (i, station) in [-80., -45.].into_iter().enumerate() {
        data["boxes"][i]["position"] = json!(point(station, 24.));
    }
    let file = Input::new("wide.json", &data.to_string());
    let args = ["--pit-lane", file.path(), "--motion", "400"];
    verify(&args, 24.);
    for offset in [15.499, 24.001] {
        data["boxes"][0]["position"] = json!(point(-80., offset));
        fs::write(&file.0, data.to_string()).unwrap();
        reject(&args);
    }
}

#[test]
fn generate_the_lane_from_a_drive_that_starts_after_one_box() {
    let mut data = String::from("tick,x_m,y_m,z_m\n");
    for t in 0..=2500 {
        let [x, y, z] = point(-70. + f64::from(t) / 10., 12.);
        writeln!(&mut data, "{t},{x},{y},{z}").unwrap();
    }
    let drive = Input::new("drive.csv", &data);
    let marks = json!({"boxes":boxes(),"startTick":0,"limitEndTick":700,"yieldTick":1200,"joinTick":2500,"extendBackM":30,"speedLimitKmh":50});
    let file = Input::new("marks.json", &marks.to_string());
    verify(
        &["--pit-drive", drive.path(), file.path(), "--motion", "400"],
        18.,
    );
    for (key, value) in [
        ("yieldTick", 700),
        ("joinTick", 2501),
        ("extendBackM", 251),
        ("extendBackM", 0),
    ] {
        let mut bad = marks.clone();
        bad[key] = json!(value);
        fs::write(&file.0, bad.to_string()).unwrap();
        reject(&["--pit-drive", drive.path(), file.path()]);
    }
    fs::write(&file.0, marks.to_string()).unwrap();
    let mut bad: Vec<_> = data.lines().collect();
    bad[11] = "10,1000,1,0";
    fs::write(&drive.0, bad.join("\n")).unwrap();
    reject(&["--pit-drive", drive.path(), file.path()]);
}

fn reject(args: &[&str]) {
    let out = Command::new(env!("CARGO_BIN_EXE_driver"))
        .arg("--field")
        .args(args)
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(1));
    assert!(out.stdout.is_empty() && !out.stderr.is_empty());
}

#[test]
fn select_measured_pits_by_exact_server_id_without_fallbacks() {
    let root = std::env::temp_dir().join(format!("server layout {}", std::process::id()));
    fs::create_dir(&root).unwrap();
    let path = |suffix: &str| root.join(format!("spielberg{suffix}"));
    let folder = root.to_str().unwrap();
    let args = ["--server-track", "red_bull_ring", folder, "--motion", "1"];
    let pts = server_bots_sim::mixed_course::mixed_loop();
    let mut line = String::from("x,z\n");
    for [x, z] in &pts {
        writeln!(&mut line, "{x},{z}").unwrap();
    }
    fs::write(path("-raceline.csv"), line).unwrap();
    fs::write(path(".private.lane.json"), layout().to_string()).unwrap();
    let sectors = path("-segments.json");
    fs::write(&sectors, r#"{"sectors":{"s1End":0.26,"s2End":0.71}}"#).unwrap();
    reject(&args); // No height.
    let route = server_bots_sim::driver::CircuitLine::new(&pts).unwrap();
    let mut height = String::from("tick,x_m,y_m,z_m\n");
    for tick in 0..((route.length_m() + 60.) * 5.) as usize {
        let [x, z] = route.point((42. + tick as f64 / 5.).rem_euclid(route.length_m()));
        writeln!(&mut height, "{tick},{x},0,{z}").unwrap();
    }
    fs::write(path("-positions.csv"), height).unwrap();
    let commands = [
        json!({"op":"pits","session":"qualifying","epoch":1,"releaseMs":3000,
            "cars":[{"number":105,"slot":19},{"number":112,"slot":2}]})
        .to_string(),
        json!({"op":"advance","epoch":1,"ticks":1}).to_string(),
    ];
    let check = |options: &[&str]| {
        let rows = common::run_with(&commands, options);
        let cars = rows[1]["motion"][0]["cars"].as_array().unwrap();
        assert_eq!(cars.len(), 2);
        for (number, slot, station) in [(105, 19, -80.), (112, 2, -45.)] {
            let car = cars.iter().find(|c| c["number"] == number).unwrap();
            assert_eq!(car["slot"], slot);
            for (axis, value) in ["xM", "yM", "zM"].into_iter().zip(point(station, 18.)) {
                assert!((car[axis].as_f64().unwrap() - value).abs() < 1e-5);
            }
        }
    };
    check(&args);
    for id in ["spielberg", "Red_Bull_Ring", "../red_bull_ring"] {
        reject(&["--server-track", id, folder]);
    }
    fs::write(&sectors, "{}").unwrap();
    reject(&args);
    let timing = [args.as_slice(), &["--timing", "100", "800", "1415"]].concat();
    check(&timing);
    let mut drive = String::from("tick,x_m,y_m,z_m\n");
    for t in 0..=2500 {
        let [x, y, z] = point(-70. + f64::from(t) / 10., 12.);
        writeln!(&mut drive, "{t},{x},{y},{z}").unwrap();
    }
    fs::write(path("-drive.csv"), drive).unwrap();
    reject(&timing); // Mixed sources.
    fs::remove_file(path(".private.lane.json")).unwrap();
    reject(&timing); // No markers.
    let markers = json!({"boxes":boxes(),"startTick":0,"limitEndTick":700,"yieldTick":1200,
        "joinTick":2500,"extendBackM":30,"speedLimitKmh":50});
    fs::write(path("-markers.json"), markers.to_string()).unwrap();
    check(&timing);
    let files = [
        "-drive.csv",
        "-markers.json",
        "-segments.json",
        "-positions.csv",
        "-raceline.csv",
    ];
    let gp = |suffix: &str| root.join(format!("nurburgring{suffix}"));
    for suffix in files {
        fs::rename(path(suffix), gp(suffix)).unwrap();
    }
    let mut variant = timing;
    variant[1] = "nurburgring";
    check(&variant);
    variant[1] = "nurburgring_24h";
    reject(&variant);
    let full = |suffix: &str| root.join(format!("nordschleife{suffix}"));
    for suffix in files {
        fs::rename(gp(suffix), full(suffix)).unwrap();
    }
    check(&variant);
    variant[1] = "nurburgring";
    reject(&variant);
    for suffix in files {
        fs::remove_file(full(suffix)).unwrap();
    }
    fs::remove_dir(root).unwrap();
}

#[test]
fn reject_wrong_track_and_invalid_markers_or_boxes() {
    let file = Input::new("invalid.json", "{}");
    for (key, value) in [
        ("limitEnd", json!(75)),
        ("yieldAt", json!(150)),
        ("speedLimitKmh", json!(40)),
        ("boxes", json!([])),
    ] {
        let mut bad = layout();
        bad[key] = value;
        fs::write(&file.0, bad.to_string()).unwrap();
        reject(&["--pit-lane", file.path()]);
    }
    for (key, value) in [
        ("/lane/140", json!(point(180., 12.).map(|x| x + 100.))),
        ("/lane/140/1", json!(0.7)),
        ("/lane/5", json!(point(-90., 0.))),
        ("/boxes/0/slot", json!(2)),
        ("/boxes/1/slot", json!(25)),
        ("/boxes/0/position", json!(point(-80., 6.))),
    ] {
        let mut bad = layout();
        *bad.pointer_mut(key).unwrap() = value;
        fs::write(&file.0, bad.to_string()).unwrap();
        reject(&["--pit-lane", file.path()]);
    }
}

#[test]
fn accept_exact_lane_clearance_and_keep_the_height_reference() {
    use server_bots_sim::race::{ClosedCourse, PitLane};
    let course = |offset: f64| {
        ClosedCourse::mixed().unwrap().with_pit_lane(PitLane {
            lane: (0..=140)
                .map(|i| point(-100. + 2. * f64::from(i), offset))
                .collect(),
            boxes: vec![(19, point(-80., offset + 6.))],
            limit_end: 50,
            yield_at: 75,
            speed_limit_kmh: 50.,
        })
    };
    assert!(course(7.999).is_err());
    let measured = course(8.).unwrap();
    let error = measured.with_recorded_heights(&[]).err().unwrap();
    assert!(
        error.contains("before you install a measured pit lane"),
        "{error}"
    );
}
