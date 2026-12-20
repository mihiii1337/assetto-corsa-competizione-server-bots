//! Use one synthetic acceleration run to set the gearing for a circuit.
use server_bots_sim::{
    dynamics::{HZ, WHEEL_RADIUS},
    gearing::Calibration,
    race::{outline, AssignedCar, AssignedField, ClosedCourse, PracticeField},
    recording::Recording,
    rolling::Phase,
};
use std::f64::consts::TAU;

const RATIOS: [f64; 6] = [10.2, 7.6, 6.2, 5.0, 4.2, 3.6];
const SHIFT_RPM: f64 = 6400.;

fn calibration(throttle: f64) -> Calibration {
    // Accelerate for two seconds in each gear. The shift is halfway
    // between the last and first gear samples at 20 Hz.
    let mut speed_mps = Vec::new();
    let mut rpm = Vec::new();
    let mut start = 16.;
    for ratio in RATIOS {
        let rpm_per_mps = ratio * 60. / (TAU * WHEEL_RADIUS);
        let end = SHIFT_RPM / rpm_per_mps;
        for i in 0..120 {
            let speed = start + (end - start) * (f64::from(i) + 1.5) / 120.;
            speed_mps.push(speed);
            rpm.push(speed * rpm_per_mps);
        }
        start = end;
    }
    let n = speed_mps.len();
    let run = Recording {
        speed_mps,
        rpm,
        throttle: vec![throttle; n],
        brake: vec![0.; n],
        clutch: vec![0.; n],
        steer_deg: vec![0.; n],
        gear: (0..n / 3).map(|i| 1 + (i / 40) as i8).collect(),
        lateral_raw: vec![0.; n / 3],
        longitudinal_raw: vec![0.; n / 3],
        yaw_rate_rps: vec![0.; n / 3],
    };
    let calibration = Calibration::from_recording(&run).unwrap();
    for (actual, expected) in calibration.ratios().into_iter().zip(RATIOS) {
        assert!((actual - expected).abs() < 1e-9);
    }
    calibration
}

fn check_rpm(car: &AssignedCar) {
    // Use only the forward component of the velocity in a turn.
    let [vx, vy] = car.velocity_mps;
    let (sin, cos) = car.motion.yaw_rad.sin_cos();
    let forward = vx * cos + vy * sin;
    let ratio = RATIOS[usize::from(car.state.gear - 1)];
    let rpm = forward * ratio * 60. / (TAU * WHEEL_RADIUS);
    assert!((car.state.rpm - rpm.max(1000.)).abs() < 1e-8, "{car:?}");
}

#[test]
fn practice_keeps_the_ratios_for_a_late_arrival_and_after_pit_exit() {
    let course = ClosedCourse::mixed()
        .unwrap()
        .with_gearing(calibration(1.))
        .unwrap();
    let mut field = PracticeField::new_at(&course, &[1], 0).unwrap();
    for _ in 0..10 * HZ {
        let car = field.step(true).unwrap()[0];
        check_rpm(&car);
        if car.state.rpm > 2000. {
            break;
        }
    }
    assert!(field.cars()[0].state.rpm > 2000.);
    field.join(24).unwrap();
    assert_eq!(field.cars()[1].motion.tick, field.tick());
    for _ in 0..40 * HZ {
        let cars = field.step(true).unwrap();
        for car in cars {
            check_rpm(car);
        }
        if cars[1].station_m > 160. && cars[1].state.gear >= 2 {
            assert_eq!(field.stage(1), "outLap");
            return;
        }
    }
    panic!("The late arrival did not accelerate on the circuit.");
}

#[test]
fn partial_throttle_keeps_the_generic_shift_threshold_with_the_fitted_ratios() {
    let fit = calibration(0.6);
    assert_eq!(fit.upshift_rpm(), None);
    let course = ClosedCourse::mixed().unwrap().with_gearing(fit).unwrap();
    let mut field = AssignedField::short_at(&course, &[1], 0, 150.).unwrap();
    let mut before = field.step(Phase::Formation).unwrap()[0].state;
    for _ in 0..10 * HZ {
        let car = field.step(Phase::Green).unwrap()[0];
        check_rpm(&car);
        if car.state.gear == 2 {
            assert!((before.rpm - 7900.).abs() < 10., "{before:?}");
            return;
        }
        before = car.state;
    }
    panic!("The car did not shift to second gear.");
}

#[test]
fn the_grid_car_uses_all_six_ratios_and_completes_a_valid_lap() {
    let fit = calibration(1.);
    assert!((fit.upshift_rpm().unwrap() - SHIFT_RPM).abs() < 1e-9);
    let course = ClosedCourse::new(&outline(), [100., 600., 1100.])
        .unwrap()
        .with_gearing(fit)
        .unwrap();
    let mut field = AssignedField::new(&course, &[1]).unwrap();
    let held = field.step(Phase::Hold).unwrap()[0];
    assert_eq!(held.motion.speed_mps, 0.);
    check_rpm(&held);
    for _ in 0..3 * HZ {
        check_rpm(&field.step(Phase::Formation).unwrap()[0]);
    }
    let mut before = field.cars()[0].state;
    assert_eq!(before.gear, 1);
    let mut gears = [false; 6];
    for _ in 0..90 * HZ {
        let car = field.step(Phase::Green).unwrap()[0];
        check_rpm(&car);
        gears[usize::from(car.state.gear - 1)] = true;
        if before.gear == 1 && car.state.gear == 2 {
            assert!((before.rpm - SHIFT_RPM).abs() < 10., "{before:?}");
        }
        before = car.state;
        if let Some(lap) = car.lap {
            assert_eq!(gears, [true; 6]);
            assert_eq!((car.completed, car.best, lap.invalid), (1, Some(lap), None));
            assert!(!lap.sectors_ms.contains(&0));
            assert_eq!(lap.sectors_ms.iter().sum::<u64>(), lap.elapsed_ms());
            return;
        }
    }
    panic!("The car did not complete a lap.");
}
