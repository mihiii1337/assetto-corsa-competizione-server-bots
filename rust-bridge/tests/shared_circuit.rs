//! Two independent controllers exchange the positions at the same tick.
//! Neither can read the other driver's controls or intended line.
mod common;

use misano_bridge::independent::{Entry, Worker};
use serde_json::json;
use server_bots_sim::{
    contact::{resolve, Body},
    dynamics::Vehicle,
    race::{AssignedCar, ClosedCourse},
    rolling::Phase,
};

#[test]
fn the_field_command_accepts_a_snapshot_at_the_same_tick() {
    let course = ClosedCourse::mixed().unwrap();
    let mut source = Worker::new(
        &course,
        vec![Entry {
            number: 720,
            slot: 1,
        }],
        1,
        0,
        0,
        15_000,
    )
    .unwrap();
    source.advance(1, 400).unwrap();
    let snapshot = source.snapshot();
    let advance = json!({"op":"advance","epoch":1,"ticks":40,"traffic":snapshot}).to_string();
    let replies = common::run(&[
        json!({"op":"grid","epoch":1,"releaseMs":0,"greenMs":15_000,
            "cars":[{"number":6,"slot":3}]})
        .to_string(),
        advance.clone(),
        json!({"op":"advance","epoch":1,"ticks":400}).to_string(),
        advance,
    ]);
    assert_eq!(replies[1]["ok"], false);
    assert_eq!(replies[3]["ok"], true, "{}", replies[3]);
    assert_eq!(replies[3]["tick"], 440);
    assert_eq!(replies[3]["cars"][0]["number"], 6);
}

fn body(car: &AssignedCar) -> Body {
    Body {
        center: car.motion.center,
        yaw: car.motion.yaw_rad,
        yaw_rate: car.state.yaw_rate_rps,
        velocity: car.velocity_mps,
        ..Vehicle::default().body()
    }
}

fn exchange(
    course: &ClosedCourse,
    green_ms: u32,
    seconds: u32,
    group: fn(u8) -> bool,
    size: u8,
    ticks: u32,
) {
    let field = |second| {
        let entries = (1..=size)
            .filter(|&slot| group(slot) == second)
            .map(|slot| Entry {
                slot,
                number: 700 + u16::from(slot),
            })
            .collect();
        Worker::new(course, entries, 1, u32::MAX - 1500, 3000, green_ms).unwrap()
    };
    let mut a = field(false);
    let mut b = field(true);
    let mut laps = [0; 24];
    let mut min_gap = f64::INFINITY;
    let mut at_signal = 0;
    for _ in 0..seconds * 400 / ticks {
        let (left, right) = (a.snapshot(), b.snapshot());
        a.advance_with_traffic(1, ticks, Some(&right)).unwrap();
        b.advance_with_traffic(1, ticks, Some(&left)).unwrap();
        assert_eq!((a.tick(), a.phase()), (b.tick(), b.phase()));
        for (i, local) in a.cars() {
            for (j, observed) in b.cars() {
                let [x, z] = local.motion.center;
                let [ox, oz] = observed.motion.center;
                let gap = (x - ox).hypot(z - oz);
                min_gap = min_gap.min(gap);
                if gap < 5.21 {
                    assert!(
                        resolve(&mut body(local), &mut body(observed))
                            .unwrap()
                            .is_none(),
                        "tick {} car {i} and {j} overlap at {gap:?} m",
                        a.tick()
                    );
                }
            }
        }
        for lap in a.finishes().iter().chain(b.finishes()) {
            assert!(lap.valid);
            assert_eq!(lap.number, 700 + u16::from(lap.slot));
            assert_eq!(lap.elapsed_ms, lap.sectors_ms.iter().sum::<u64>());
            laps[usize::from(lap.slot - 1)] += 1;
        }
        for (_, car) in a.cars().chain(b.cars()) {
            if a.phase() == Phase::Formation {
                assert!(car.motion.speed_mps * 3.6 <= 70.);
                if a.tick() * 1000 == u64::from(green_ms) * 400 {
                    at_signal += 1;
                    let row = f64::from((car.motion.slot - 1) / 2);
                    let error = car.station_m + row * 9. - course.length_m();
                    assert!(
                        error.abs() < 2.,
                        "slot {} at green, error {error:.2} m",
                        car.motion.slot
                    );
                    assert!(car.motion.speed_mps * 3.6 > 69.8);
                }
            }
            assert_eq!(car.completed, laps[usize::from(car.motion.slot - 1)]);
        }
    }
    eprintln!(
        "{} cars, tick {}, gap {min_gap}, laps {:?}",
        size,
        a.tick(),
        &laps[..size as usize]
    );
    assert_eq!(at_signal, size);
    assert!(laps[..size as usize].iter().all(|&n| n >= 2));
}

#[test]
fn two_fields_share_alternate_rows() {
    exchange(
        &ClosedCourse::mixed().unwrap(),
        109800,
        240,
        |s| (s - 1) % 4 >= 2,
        4,
        40,
    );
}

#[test]
fn two_fields_share_the_circuit_in_parallel_lanes() {
    // Each controller owns one lane. An adjacent moving car on a
    // bend must not delay the formation and cost a timed lap.
    let course = ClosedCourse::mixed().unwrap();
    for (green, ticks) in [
        (109800, 20),
        (125000, 40),
        (145000, 20),
        (190000, 40),
        (193000, 20),
        (207000, 40),
    ] {
        exchange(&course, green, green / 1000 + 130, |s| s % 2 == 0, 4, ticks);
    }
    exchange(&course, 190000, 320, |s| s == 1 || s == 4, 4, 40);
}

#[test]
fn a_solo_car_reaches_the_signal_before_the_first_timing_line() {
    let course = ClosedCourse::mixed().unwrap();
    // The inside lane can cross the timing line during formation if
    // the driver ignores the scheduled signal. Change the assignment
    // during the hold. The clock wraps before release.
    let green_ms = 115_801_u32;
    let green_tick = (u64::from(green_ms) * 400).div_ceil(1000);
    let mut worker = Worker::new(
        &course,
        vec![Entry {
            number: 720,
            slot: 24,
        }],
        7,
        u32::MAX - 1500,
        3000,
        green_ms,
    )
    .unwrap();
    worker.advance(7, 200).unwrap();
    worker
        .assign(
            7,
            vec![Entry {
                number: 720,
                slot: 1,
            }],
        )
        .unwrap();
    let mut approach = 0;
    while worker.tick() < green_tick {
        worker.advance(7, 1).unwrap();
        let car = worker.cars().next().unwrap().1;
        if car.station_m > course.length_m() - 100. {
            assert!((69.8..=70.).contains(&(car.motion.speed_mps * 3.6)));
            approach += 1;
        }
        assert!(worker.finishes().is_empty());
    }
    assert_eq!(worker.phase(), Phase::Formation);
    assert!(approach > 2000);
    assert!((worker.cars().next().unwrap().1.station_m - course.length_m()).abs() < 1.);
    worker.advance(7, 1).unwrap();
    assert_eq!(worker.phase(), Phase::Green);
    for _ in 0..65 {
        worker.advance(7, 400).unwrap();
        if let Some(result) = worker.finishes().first() {
            assert_eq!((result.slot, result.number, result.valid), (1, 720, true));
            return;
        }
    }
    panic!("missing lap after green");
}

#[test]
#[ignore = "two independent controllers on Mixed with 24 cars"]
fn full_grid() {
    exchange(
        &ClosedCourse::mixed().unwrap(),
        109800,
        240,
        |s| (s - 1) % 4 >= 2,
        24,
        40,
    );
}

fn with_first_gear(course: ClosedCourse, first: f64) -> ClosedCourse {
    use server_bots_sim::{dynamics::WHEEL_RADIUS, gearing::Calibration, recording::Recording};
    use std::f64::consts::TAU;

    // Two seconds per gear. Sample speed at 60 Hz and gear at 20 Hz.
    let ratios = [first, 7., 5.5, 4.6, 3.9, 3.3];
    let speed_mps: Vec<_> = (0..720).map(|i| 18. + 0.04 * f64::from(i)).collect();
    let rpm = speed_mps
        .iter()
        .enumerate()
        .map(|(i, v)| v * ratios[i / 120] * 60. / (TAU * WHEEL_RADIUS))
        .collect();
    let run = Recording {
        speed_mps,
        rpm,
        throttle: vec![0.6; 720],
        brake: vec![0.; 720],
        clutch: vec![0.; 720],
        steer_deg: vec![0.; 720],
        gear: (0..240).map(|i| 1 + (i / 40) as i8).collect(),
        lateral_raw: vec![0.; 240],
        longitudinal_raw: vec![0.; 240],
        yaw_rate_rps: vec![0.; 240],
    };
    let fit = Calibration::from_recording(&run).unwrap();
    assert!((fit.ratios()[0] - first).abs() < 1e-9);
    course.with_gearing(fit).unwrap()
}

#[test]
fn the_first_row_reaches_green_with_a_tall_first_gear() {
    let course = with_first_gear(ClosedCourse::mixed().unwrap(), 8.5);
    // A single row has enough time even with the original launch.
    // Include both lanes and the full distance between the end rows.
    let entries = [1, 2, 23, 24]
        .into_iter()
        .map(|slot| Entry {
            slot,
            number: 700 + u16::from(slot),
        })
        .collect();
    let mut field = Worker::new(&course, entries, 1, 0, 3000, 109800).unwrap();
    for _ in 0..1098 {
        field.advance(1, 40).unwrap();
    }
    assert_eq!(field.phase(), Phase::Formation);
    for (_, car) in field.cars() {
        let row = f64::from((car.motion.slot - 1) / 2);
        let error = car.station_m + row * 9. - course.length_m();
        assert!(
            error.abs() < 2.,
            "slot {} at green, error {error:.2} m",
            car.motion.slot
        );
        let speed = car.motion.speed_mps * 3.6;
        assert!(speed > 69.8 && speed <= 70.);
    }
}

#[test]
#[ignore = "three full grids with two controllers and two timed laps each"]
fn full_grid_with_calibrated_first_gears() {
    for first in [8.5, 10., 11.2] {
        let course = with_first_gear(ClosedCourse::mixed().unwrap(), first);
        exchange(&course, 109800, 240, |s| (s - 1) % 4 >= 2, 24, 40);
    }
}

fn graded_course(slope: f64, first: f64) -> ClosedCourse {
    use server_bots_sim::test_course::course_with_laps;
    let points: Vec<_> = course_with_laps(1., 1)
        .windows(2)
        .flat_map(|pair| {
            let [x, z] = pair[0];
            (0..5).map(move |i| {
                let t = f64::from(i) / 5.;
                let x = x + (pair[1][0] - x) * t;
                [x, 100. + slope * x, z + (pair[1][1] - z) * t]
            })
        })
        .collect();
    with_first_gear(ClosedCourse::from_recording(&points, 140.).unwrap(), first)
}

#[test]
fn a_tall_first_gear_keeps_the_speed_limit_on_a_grade() {
    use server_bots_sim::race::AssignedField;

    for slope in [-0.19, 0.19] {
        let course = graded_course(slope, 8.5);
        let mut field = AssignedField::new(&course, &[1, 3]).unwrap();
        field.schedule_formation(0, 90 * 400);
        for _ in 0..8 * 400 {
            for car in field.step(Phase::Formation).unwrap() {
                assert!(car.grade.abs() > 0.18);
                assert!(road_kmh(car) <= 70.);
            }
        }
        for car in field.cars() {
            assert!(road_kmh(car) > 69.5);
        }
    }
}

fn road_kmh(car: &AssignedCar) -> f64 {
    let [vx, vz] = car.velocity_mps;
    let (sin, cos) = car.motion.yaw_rad.sin_cos();
    let vy = (vx * cos + vz * sin) * car.grade;
    vx.hypot(vz).hypot(vy) * 3.6
}

#[test]
fn keep_the_speed_limit_during_an_upshift_on_a_descent() {
    use server_bots_sim::race::AssignedField;
    let course = graded_course(-0.20, 14.34838);
    let mut field = AssignedField::new(&course, &[1]).unwrap();
    let mut shifted = false;
    for _ in 0..8 * 400 {
        let car = &field.step(Phase::Formation).unwrap()[0];
        assert!(car.grade < -0.19);
        shifted |= car.state.gear > 1;
        assert!(road_kmh(car) <= 70., "{} km/h", road_kmh(car));
    }
    assert!(shifted);
}

#[test]
fn keep_the_clock_when_a_short_approach_needs_more_time() {
    let course = with_first_gear(ClosedCourse::mixed().unwrap(), 8.5);
    // At 70 km/h the car could cover 150 m in 8 s, but it starts at rest.
    let mut car = Worker::with_formation(
        &course,
        vec![Entry {
            slot: 1,
            number: 701,
        }],
        1,
        0,
        0,
        8000,
        Some(150.),
    )
    .unwrap();
    for _ in 0..3200 {
        car.advance(1, 1).unwrap();
        assert_eq!(car.phase(), Phase::Formation);
        assert!(car.cars().next().unwrap().1.motion.speed_mps * 3.6 <= 70.);
    }
    assert!(car.cars().next().unwrap().1.station_m < -10.);
    car.advance(1, 1).unwrap();
    assert_eq!(car.phase(), Phase::Green);
}

#[test]
fn keep_clear_when_the_inside_car_changes_direction_at_the_second_exit() {
    use server_bots_sim::dynamics::HZ;
    use std::f64::consts::PI;

    // Two right turns of radius 45 m. The line is 230 m past the second exit.
    let arc = |x: f64, sign: f64| {
        (0..180).map(move |i| {
            let (sin, cos) = (PI * f64::from(i) / 180.).sin_cos();
            [x + sign * 45. * sin, -45. * (1. - sign * cos)]
        })
    };
    let points: Vec<_> = (0..180)
        .map(|x| [f64::from(x), 0.])
        .chain(arc(180., 1.))
        .chain((-229..=180).rev().map(|x| [f64::from(x), -90.]))
        .chain(arc(-230., -1.))
        .chain((-230..=0).map(|x| [f64::from(x), 0.]))
        .collect();
    let course = ClosedCourse::new(&points, [100., 350., 750.]).unwrap();
    let worker = |slots: [u8; 2]| {
        let entries = slots.map(|slot| Entry {
            slot,
            number: u16::from(slot),
        });
        Worker::new(&course, entries.into(), 1, 0, 3000, 61_870).unwrap()
    };
    let mut pair = worker([1, 2]);
    let mut outside = worker([1, 7]);
    // Report the inside car only. Omit the yaw rate for the last three
    // seconds of the approach and for the lane change.
    const EXIT: u64 = 19_981;
    while pair.tick() < EXIT {
        let mut report = pair.snapshot();
        report.cars.retain(|car| car.number == 2);
        if report.tick + 3 * u64::from(HZ) >= EXIT {
            report.cars[0].yaw_rate_rps = 0.;
        }
        outside.advance_with_traffic(1, 1, Some(&report)).unwrap();
        pair.advance(1, 1).unwrap();
    }
    assert_eq!(outside.phase(), Phase::Formation);
    let mut report = pair.snapshot();
    report.cars.retain(|car| car.number == 2);
    let initial = report.cars[0].yaw_rate_rps;
    report.cars[0].yaw_rate_rps = 0.;
    // Change to a left turn over 0.4 s at constant speed.
    let rate = |i| initial + (0.15 - initial) * (f64::from(i) / 160.).min(1.);
    let dt = 1. / f64::from(HZ);
    let mut first_brake = None;
    for step in 1..=1400 {
        outside.advance_with_traffic(1, 1, Some(&report)).unwrap();
        report.tick += 1;
        let car = &mut report.cars[0];
        let angle = (rate(step - 1) + rate(step)) * 0.5 * dt;
        let (sin, cos) = angle.sin_cos();
        let vx = car.vx_mps * cos - car.vz_mps * sin;
        let vz = car.vx_mps * sin + car.vz_mps * cos;
        car.x_m += (vx + car.vx_mps) * 0.5 * dt;
        car.z_m += (vz + car.vz_mps) * 0.5 * dt;
        car.yaw_rad += angle;
        car.vx_mps = vx;
        car.vz_mps = vz;
        for (number, local) in outside.cars() {
            if number == 1 && local.controls.brake > 0. {
                first_brake.get_or_insert(step);
            }
            let mut other = Vehicle::default().body();
            other.center = [car.x_m, car.z_m];
            other.yaw = car.yaw_rad;
            assert!(
                resolve(&mut body(local), &mut other).unwrap().is_none(),
                "step {step}, car {number}"
            );
        }
    }
    assert!(first_brake.is_some_and(|tick| tick <= 160));
}
