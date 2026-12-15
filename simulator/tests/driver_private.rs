//! Optional offline tests. Read private positions from caller-supplied paths.
//! The distances below locate test gates. They do not specify official lines.
use server_bots_sim::{
    driver::{Driver, Route},
    dynamics::{State, HZ},
    field::Field,
    pit::{Assignment, PitField},
    trajectory,
};
use std::{env, fs};

type TestResult<T = ()> = Result<T, Box<dyn std::error::Error>>;
const MERGE_M: f64 = 18.0;

fn route(variable: &str) -> TestResult<Route> {
    let path = env::var_os(variable).ok_or_else(|| format!("set {variable}"))?;
    let points = trajectory::positions(&fs::read_to_string(path)?)?;
    let route = Route::from_positions(&points, MERGE_M, 300.0)?;
    let start = route.vehicle().state();
    let [x, _, z] = points[0];
    assert!((start.x_m - x).hypot(start.y_m - z) < 1e-6);
    Ok(route)
}

struct Gate {
    center: [f64; 2],
    heading: f64,
}

impl Gate {
    fn new(route: &Route, distance: f64) -> Self {
        Self {
            center: route.point(distance),
            heading: route.heading(distance),
        }
    }

    fn local(&self, car: State) -> (f64, f64) {
        let (s, c) = self.heading.sin_cos();
        let x = car.x_m - self.center[0];
        let y = car.y_m - self.center[1];
        (x * c + y * s, y * c - x * s)
    }

    // Interpolate the centre of the moving car at the plane of the gate.
    // Driver progress alone cannot establish that the car crossed this line.
    fn crossing(&self, before: State, after: State) -> Option<f64> {
        let (a, left) = self.local(before);
        let (b, right) = self.local(after);
        if a >= 0.0 || b < 0.0 {
            return None;
        }
        let offset = left + (right - left) * (-a / (b - a));
        (offset.abs() <= 2.0 && (after.yaw_rad - self.heading).cos() > 0.98).then_some(offset)
    }
}

fn drive_lap(variable: &str, measured_lap_m: f64) -> TestResult {
    let route = route(variable)?;
    // Each long recording passes the same local gate twice. Check four
    // intermediate crossings in order before accepting the return.
    let stations = [640.0, 1640.0, 2640.0, 3640.0, 4640.0, 640.0];
    let gates = stations.map(|s| Gate::new(&route, s));
    let mut car = route.vehicle();
    let mut driver = Driver::new(route);
    let mut next = 0;
    let mut peak = 0.0_f64;
    for _ in 0..360 * HZ {
        let before = car.state();
        let command = driver.controls(std::slice::from_ref(&car), 0, true)?;
        let s = driver.progress_m();
        let error = driver.error_m().abs();
        assert!(error < 1.0, "{variable} error {error:.3} m at {s:.2} m");
        peak = peak.max(error);
        car.step(command);
        if let Some(offset) = gates[next].crossing(before, car.state()) {
            let expected = if next == gates.len() - 1 {
                stations[0] + measured_lap_m
            } else {
                stations[next]
            };
            assert!(
                (s - expected).abs() < 2.0,
                "{variable} gate {next} at {s:.2} m"
            );
            next += 1;
            if next == gates.len() {
                println!("{variable} returned near {s:.2} m, offset {offset:.3} m, peak path error {peak:.3} m");
                return Ok(());
            }
        }
    }
    Err(format!("{variable} missed gate {next}").into())
}

#[test]
#[ignore = "requires Misano #26 in ACC_BOT_TRACE_26"]
fn lap_26() -> TestResult {
    drive_lap("ACC_BOT_TRACE_26", 4156.22)
}

#[test]
#[ignore = "requires Misano #76 in ACC_BOT_LONG_TRACE"]
fn lap_76() -> TestResult {
    drive_lap("ACC_BOT_LONG_TRACE", 4152.41)
}

#[test]
#[ignore = "requires Misano #93 in ACC_BOT_TRACE_93"]
fn lap_93() -> TestResult {
    drive_lap("ACC_BOT_TRACE_93", 4157.10)
}

fn merge_behind_26(variable: &str) -> TestResult {
    let lane = route("ACC_BOT_TRACE_26")?;
    let exit = route(variable)?;
    let merge = Gate::new(&exit, MERGE_M);
    let downstream = Gate::new(&exit, 100.0);
    let mut field = Field::new(vec![lane.vehicle(), exit.vehicle()], vec![])?;
    let mut traffic = Driver::new(lane);
    let mut leaving = Driver::new(exit);
    let mut wait_ticks = 0;
    let mut peak = 0.0_f64;
    let mut merged = [false; 2];
    let mut passed = [false; 2];
    for _ in 0..60 * HZ {
        let cars = field.cars();
        let before = [cars[0].state(), cars[1].state()];
        // Request release while the other car approaches the merge.
        let release = merge.local(before[0]).0 >= -30.0;
        let commands = [
            traffic.controls(cars, 0, true)?,
            leaving.controls(cars, 1, release)?,
        ];
        if !merged[0] {
            assert!(!leaving.departed());
            assert!(before[1].speed_mps < 0.01);
            if release && before[0].speed_mps > 1.0 {
                wait_ticks += 1;
            }
        }
        for error in [traffic.error_m().abs(), leaving.error_m().abs()] {
            assert!(error < 1.0, "{variable} merge error {error:.3} m");
            peak = peak.max(error);
        }
        assert!(field.step(&commands)?.is_empty(), "contact in {variable}");
        for i in 0..2 {
            let after = field.cars()[i].state();
            merged[i] |= merge.crossing(before[i], after).is_some();
            passed[i] |= downstream.crossing(before[i], after).is_some();
        }
        if passed[1] {
            assert!(wait_ticks > 0 && leaving.departed());
            assert!(merged[0] && merged[1] && passed[0]);
            println!(
                "{variable} waited {wait_ticks} steps for approach, peak path error {peak:.3} m"
            );
            return Ok(());
        }
    }
    Err(format!("{variable} did not complete the merge").into())
}

#[test]
#[ignore = "requires Misano #6 in ACC_BOT_REFERENCE_OUT and #26 in ACC_BOT_TRACE_26"]
fn merge_6_behind_26() -> TestResult {
    merge_behind_26("ACC_BOT_REFERENCE_OUT")
}

#[test]
#[ignore = "requires Misano #76 in ACC_BOT_LONG_TRACE and #26 in ACC_BOT_TRACE_26"]
fn merge_76_behind_26() -> TestResult {
    merge_behind_26("ACC_BOT_LONG_TRACE")
}

#[test]
#[ignore = "requires all four Misano recordings in the same ground coordinates"]
fn ordered_departures_cross_one_shared_gate() -> TestResult {
    // The slot numbers set the release order for this test only. They do
    // not identify the original server assignments or the recorded drivers.
    let inputs = [
        (7, "ACC_BOT_TRACE_26", false),
        (2, "ACC_BOT_REFERENCE_OUT", false),
        (9, "ACC_BOT_TRACE_93", true),
        (3, "ACC_BOT_LONG_TRACE", true),
    ];
    let mut assigned = Vec::new();
    for (slot, var, stalled) in inputs {
        assigned.push(Assignment {
            slot,
            route: route(var)?,
            stalled,
        });
    }
    let gate = Gate::new(&assigned[1].route, 32.);
    let mut field = PitField::new(assigned, vec![], HZ * 14 / 10)?;
    let mut crossed = Vec::new();
    let mut peak = 0.0_f64;
    for tick in 1..=25 * HZ {
        let before: [State; 4] = std::array::from_fn(|i| field.cars()[i].state());
        assert_eq!(field.step(tick > HZ)?, 0, "contact at tick {tick}");
        for (i, sample) in field.samples().iter().enumerate() {
            assert_eq!((sample.slot, sample.tick), (inputs[i].0, u64::from(tick)));
            let after = field.cars()[i].state();
            assert_eq!(sample.center, [after.x_m, after.y_m]);
            if let Some(offset) = gate.crossing(before[i], after) {
                assert!(field
                    .first_motion(i)
                    .is_some_and(|start| start < sample.tick));
                assert!(sample.wheel_rad.iter().all(|v| *v > 0.));
                peak = peak.max(offset.abs());
                crossed.push(sample.slot);
            }
        }
    }
    assert_eq!(crossed, [2, 3, 7, 9]);
    assert!(peak < 0.5);
    for (i, (_, _, stalled)) in inputs.iter().enumerate() {
        assert_eq!(field.restart_count(i), Some(u64::from(*stalled)));
    }
    println!("Four cars passed one gate in slot order, peak offset {peak:.3} m");
    Ok(())
}
