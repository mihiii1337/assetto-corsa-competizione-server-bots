mod crossing_test;
mod formation_test;
mod grid_test;
mod impact_test;
mod lap_test;
mod pass_test;
mod pit_test;
mod race_test;
mod roster_test;
mod session_test;
mod step_times;
mod wall_test;
mod wheel_check;
mod worker_test;

use server_bots_sim::{
    comparison,
    driver::{Driver, Route},
    dynamics::{Controls, Vehicle, HZ},
    gearing, guidance, measure, recording, test_course, tracking, trajectory,
};
use std::{
    env,
    ffi::OsString,
    fs::{self, File},
    io::{self, BufWriter, Write},
    path::Path,
    process::ExitCode,
    time::Instant,
};

const USAGE: &str = "server-bots-sim commands:
  simulate <straight|slalom> <new.csv>
  replay <reference.csv> <new.csv>
  compare <reference.csv> <candidate.csv>
  trajectory <positions.csv>
  follow-speed <positions.csv>
  follow-path <positions.csv>
  drive-route <positions.csv> <merge-m> <pit-end-m>
  race-route <positions.csv> <crossing-m>
  lap-test
  grid-test
  formation-test
  pit-test
  session-test
  roster-test
  worker-test [--realtime]
  race-test
  circuit-test
  pass-test
  impact-test
  wall-test
  crossing-test
  measure <run.ld> <first> <last> <signed-ratio> [gear-run.ld] [--pit-limit-until <frame>]
  bench <1..24>";

fn scenario(tick: u32, slalom: bool) -> Controls {
    let t = tick as f64 / HZ as f64;
    if slalom && (3.0..9.0).contains(&t) {
        return Controls {
            throttle: 0.12,
            brake: 0.0,
            steer: 0.07 * (std::f64::consts::PI * (t - 3.0)).sin(),
        };
    }
    Controls {
        throttle: if t < 8.0 { 1.0 } else { 0.0 },
        brake: if t >= 9.0 { 1.0 } else { 0.0 },
        steer: 0.0,
    }
}

// The trace contains the controls used and the resulting state of each tick.
fn simulate(path: &Path, inputs: impl Iterator<Item = Controls>) -> io::Result<()> {
    let mut out = BufWriter::new(File::create_new(path)?);
    writeln!(out, "{}", comparison::HEADER)?;
    let mut car = Vehicle::default();
    let mut vmax = 0.0_f64;
    let mut distance = 0.0;
    for (tick, controls) in inputs.enumerate() {
        let last = car.state();
        car.step(controls);
        let s = car.state();
        vmax = vmax.max(s.speed_mps);
        distance += (s.x_m - last.x_m).hypot(s.y_m - last.y_m);
        writeln!(
            out,
            "{tick},{},{},{},{},{},{},{},{},{},{}",
            controls.throttle,
            controls.brake,
            controls.steer,
            s.x_m,
            s.y_m,
            s.yaw_rad,
            s.speed_mps,
            s.yaw_rate_rps,
            s.rpm,
            s.gear
        )?;
    }
    out.flush()?;
    println!(
        "Simulated path {distance:.3} m, peak {:.3} km/h",
        vmax * 3.6
    );
    Ok(())
}

// This times only the arithmetic loop. No file IO, game, network or scheduling.
fn bench(n: usize) {
    let mut cars = vec![Vehicle::default(); n];
    let frames = HZ * 60;
    let mut times = Vec::with_capacity(frames as usize);
    let start = Instant::now();
    for tick in 0..frames {
        let frame = Instant::now();
        for (i, car) in cars.iter_mut().enumerate() {
            car.step(scenario((tick + 13 * i as u32) % (16 * HZ), i % 2 == 0));
        }
        std::hint::black_box(&cars);
        times.push(frame.elapsed());
    }
    let elapsed = start.elapsed().as_secs_f64();
    times.sort_unstable();
    let us = |i: usize| times[i].as_secs_f64() * 1e6;
    let misses = times
        .iter()
        .filter(|d| d.as_secs_f64() > 1.0 / HZ as f64)
        .count();
    println!("Model only, {n} cars, {frames} field steps, {elapsed:.4} s wall time");
    println!(
        "Field step p50 {:.2} us, p99 {:.2} us, max {:.2} us, over budget {misses}",
        us(times.len() / 2),
        us(times.len() * 99 / 100),
        us(times.len() - 1)
    );
}

fn drive_route(route: Route) -> Result<(), String> {
    let mut car = route.vehicle();
    let length = route.length_m();
    let pit_end = route.pit_end_m();
    let [x, y] = route.point(length);
    let heading = route.heading(length);
    let (sin, cos) = heading.sin_cos();
    let mut driver = Driver::new(route);
    let mut peak = 0.0_f64;
    let mut pit_speed = 0.0_f64;
    let mut speed = 0.0_f64;
    let deadline = (30. + length / 3.).ceil() as u32 * HZ;
    for tick in 1..=deadline {
        let before = car.state();
        let controls = driver.controls(std::slice::from_ref(&car), 0, true)?;
        peak = peak.max(driver.error_m());
        if driver.progress_m() <= pit_end {
            pit_speed = pit_speed.max(before.speed_mps);
        }
        car.step(controls);
        let after = car.state();
        speed = speed.max(after.speed_mps);
        // Confirm a forward crossing of the end plane close to the last point.
        let start = (before.x_m - x) * cos + (before.y_m - y) * sin;
        let end = (after.x_m - x) * cos + (after.y_m - y) * sin;
        if driver.progress_m() >= length - 1.
            && start < 0.
            && end >= 0.
            && (after.yaw_rad - heading).cos() > 0.98
        {
            // Count lateral error at the crossing. Exclude forward travel
            // after the end of the path in the rest of the last tick.
            let fraction = -start / (end - start);
            let dx = before.x_m - x + fraction * (after.x_m - before.x_m);
            let dy = before.y_m - y + fraction * (after.y_m - before.y_m);
            let offset = (dy * cos - dx * sin).abs();
            if offset > 2. {
                break;
            }
            peak = peak.max(offset);
            println!(
                "Offline route {length:.3} m in {:.3} s at {HZ} Hz",
                f64::from(tick) / f64::from(HZ)
            );
            println!(
                "Peak path error {peak:.3} m, peak pit speed {:.2} km/h, peak speed {:.2} km/h",
                pit_speed * 3.6,
                speed * 3.6
            );
            return Ok(());
        }
        if driver.progress_m() >= length {
            break;
        }
    }
    Err("driver did not cross the end of the route".into())
}

fn run(args: &[OsString]) -> Result<(), Box<dyn std::error::Error>> {
    let metres = |v: &OsString| {
        v.to_str()
            .and_then(|s| s.parse::<f64>().ok())
            .ok_or("expected metres")
    };
    match args {
        [op, kind, out] if op == "simulate" => {
            let slalom = match kind.to_str() {
                Some("straight") => false,
                Some("slalom") => true,
                _ => return Err(USAGE.into()),
            };
            simulate(
                out.as_ref(),
                (0..16 * HZ).map(|tick| scenario(tick, slalom)),
            )?;
        }
        [op, input, out] if op == "replay" => {
            let controls = comparison::reference_controls(&fs::read_to_string(input)?)?;
            simulate(
                out.as_ref(),
                controls
                    .into_iter()
                    .map(|(_, throttle, brake, steer)| Controls {
                        throttle,
                        brake,
                        steer,
                    }),
            )?;
        }
        [op, a, b] if op == "compare" => {
            let report = comparison::compare_csv(&fs::read_to_string(a)?, &fs::read_to_string(b)?)?;
            println!("{report}");
        }
        [op, file] if op == "trajectory" => {
            println!("{}", trajectory::summarize(&fs::read_to_string(file)?)?);
        }
        [op, file] if op == "follow-speed" => {
            let points = trajectory::positions(&fs::read_to_string(file)?)?;
            println!("{}", tracking::follow_speed(&points)?);
        }
        [op, file] if op == "follow-path" => {
            let points = trajectory::positions(&fs::read_to_string(file)?)?;
            println!("{}", guidance::follow_path(&points)?);
        }
        [op, file, crossing] if op == "race-route" => {
            let points = trajectory::positions(&fs::read_to_string(file)?)?;
            race_test::route(&points, metres(crossing)?)?;
        }
        [op, file, merge, end] if op == "drive-route" => {
            let points = trajectory::positions(&fs::read_to_string(file)?)?;
            drive_route(Route::from_positions(
                &points,
                metres(merge)?,
                metres(end)?,
            )?)?;
        }
        [op, file, start, end, ratio, options @ ..] if op == "measure" => {
            let index = |v: &OsString| {
                v.to_str()
                    .and_then(|s| s.parse::<usize>().ok())
                    .ok_or("expected a 60 Hz sample index")
            };
            let (first, last) = (index(start)?, index(end)?);
            let (calibration, release) = match options {
                [prefix @ .., flag, frame] if flag == "--pit-limit-until" => {
                    (prefix, Some(index(frame)?))
                }
                _ => (options, None),
            };
            if calibration.len() > 1
                || calibration
                    .first()
                    .is_some_and(|s| s == "--pit-limit-until")
            {
                return Err("expected an optional gear recording and then an optional --pit-limit-until <frame>".into());
            }
            let ratio = ratio
                .to_str()
                .and_then(|s| s.parse::<f64>().ok())
                .ok_or("expected a signed steering ratio")?;
            let run = recording::read(&fs::read(file)?)?;
            let fit = if let [source] = calibration {
                let (other, calibration) = gearing::Calibration::read_ld(&fs::read(source)?)?;
                let sample = run
                    .speed_mps
                    .get(first..=last)
                    .filter(|s| s.len() >= 61)
                    .ok_or("expected at least one second of recorded data")?;
                if other.speed_mps.windows(sample.len()).any(|s| s == sample) {
                    return Err(
                        "the calibration includes the test interval. Select a separate run".into(),
                    );
                }
                Some(calibration)
            } else {
                None
            };
            let report = match (release, fit) {
                (Some(end), _) => measure::run_pit_exit(&run, first, last, ratio, fit, end)?,
                (None, Some(settings)) => {
                    measure::run_with_calibration(&run, first, last, ratio, settings)?
                }
                (None, None) => measure::run(&run, first, last, ratio, None)?,
            };
            println!("{}", measure::calibration_summary(fit));
            println!("{report}");
        }
        [op] if op == "lap-test" => lap_test::run()?,
        [op] if op == "grid-test" => grid_test::run()?,
        [op] if op == "formation-test" => formation_test::run()?,
        [op] if op == "pit-test" => pit_test::run()?,
        [op] if op == "session-test" => session_test::run()?,
        [op] if op == "roster-test" => roster_test::run()?,
        [op] if op == "race-test" => race_test::run()?,
        [op] if op == "circuit-test" => race_test::circuit()?,
        [op] if op == "pass-test" => pass_test::run()?,
        [op] if op == "worker-test" => worker_test::run(false)?,
        [op, mode] if op == "worker-test" && mode == "--realtime" => worker_test::run(true)?,
        [op] if op == "wall-test" => wall_test::run()?,
        [op] if op == "impact-test" => impact_test::run()?,
        [op] if op == "crossing-test" => crossing_test::run()?,
        [op, count] if op == "bench" => {
            let n = count
                .to_str()
                .and_then(|s| s.parse().ok())
                .filter(|n| (1..=24).contains(n))
                .ok_or("expected a car count between 1 and 24")?;
            bench(n);
        }
        [op] if op == "--help" || op == "-h" => println!("{USAGE}"),
        _ => return Err(USAGE.into()),
    }
    Ok(())
}

fn main() -> ExitCode {
    match run(&env::args_os().skip(1).collect::<Vec<_>>()) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("{e}");
            ExitCode::FAILURE
        }
    }
}
