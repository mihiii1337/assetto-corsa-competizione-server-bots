//! Use synthetic server packets to check both paths to the formation driver.
use super::*;
use crate::independent::stream::{handle_input, updates, Active, ClosedCourse, Reports, Response};
use serde_json::json;

#[test]
fn a_turn_in_two_motion_reports_opens_the_same_rear_gap_on_both_inputs() {
    let course = ClosedCourse::mixed().unwrap();
    let now = Instant::now();
    let run = |private: bool, keep_samples: bool| {
        let mut outside = Outside::default();
        let mut field = None;
        let mut locations = updates::Locations::default();
        let grid = json!({"op":"grid","epoch":1,"greenMs":106800,"releaseMs":0,
            "cars":[{"number":7,"slot":1},{"number":8,"slot":3},{"number":9,"slot":4}]});
        handle_input(
            &course,
            Reports::default(),
            &mut field,
            &mut locations,
            &serde_json::to_vec(&grid).unwrap(),
            &[],
        )
        .unwrap();
        let Some(Active::Race(w)) = &field else {
            unreachable!()
        };
        let origin = w.field.cars()[0];
        let (sin, cos) = origin.motion.yaw_rad.sin_cos();
        let mut start = None;
        let mut peak = 0_f64;
        for tick in (0..6000).step_by(12) {
            let Some(Active::Race(w)) = &field else {
                unreachable!()
            };
            let local = w.field.cars()[0];
            let distance = local.station_m - origin.station_m;
            let ms = tick * 5u32 / 2;
            let mut rows = Vec::new();
            let mut add = |id: u16, x: f64, y: f64, vx: f64, vy: f64| {
                let mut row = [0; 63];
                row[..2].copy_from_slice(&id.to_le_bytes());
                row[3..7].copy_from_slice(&ms.to_le_bytes());
                for (i, value) in [
                    (9, origin.motion.center[0] + x * cos - y * sin),
                    (17, origin.motion.center[1] + x * sin + y * cos),
                    (
                        21,
                        origin.motion.yaw_rad + vy.atan2(vx) - std::f64::consts::FRAC_PI_2,
                    ),
                    (33, vx * cos - vy * sin),
                    (41, vx * sin + vy * cos),
                ] {
                    row[i..i + 4].copy_from_slice(&(value as f32).to_le_bytes());
                }
                rows.push(row);
            };
            // The partner starts to move across the straight. It slows
            // down and then turns back towards a parallel heading.
            let lead = 0.580694;
            if local.station_m < 155.274083 && start.is_none() {
                let gain = 1. + lead / (155.274083 - origin.station_m);
                add(
                    100,
                    distance * gain,
                    -3.5,
                    local.motion.speed_mps * gain,
                    0.,
                );
            } else {
                let (release, x, v) = *start.get_or_insert((ms, distance, local.motion.speed_mps));
                let t = f64::from(ms - release) * 0.001;
                let ramp = 0.968147;
                let f = (t / ramp).min(1.);
                let u = (t - 1.869979).clamp(0., ramp);
                let elapsed = f * (t - 0.5 * ramp * f);
                let forward = v + (15.322592 - v) * f;
                let dx = v * t + (15.322592 - v) * elapsed;
                let shift =
                    0.82249 * (elapsed - 0.5 * u * u / ramp - (t - 1.869979 - ramp).max(0.));
                add(
                    100,
                    x + lead + dx,
                    -3.5 + shift,
                    forward,
                    0.82249 * (f - u / ramp),
                );
                add(200, x - 29.402726 + 27.822712 * t, 2.034606, 27.822712, 0.);
                if (2.4..3.).contains(&t) {
                    peak = peak.max(distance - x - lead - dx);
                }
                if t >= 3. {
                    break;
                }
            }
            let mut command = json!({"op":"advance","epoch":1,"ticks":12});
            let instant = now + Duration::from_millis(ms.into());
            if private {
                for row in &rows {
                    outside.store(row, instant).unwrap();
                }
                command["traffic"] = json!({"tick":tick,"cars":outside.snapshot(instant)});
            } else {
                let mut packet = vec![57, rows.len() as u8];
                let mut cars = Vec::new();
                for (index, row) in rows.iter().enumerate() {
                    packet.extend_from_slice(row);
                    cars.push(json!({"carId":(index+1)*100,"number":901+index}));
                }
                command["relay"] = json!({"tick":tick,"observed":cars,"packets":[packet]});
            }
            let Response::Once(_) = handle_input(
                &course,
                Reports::default(),
                &mut field,
                &mut locations,
                &serde_json::to_vec(&command).unwrap(),
                if keep_samples { &outside.samples } else { &[] },
            )
            .unwrap() else {
                unreachable!()
            };
        }
        peak
    };
    // Without the original samples, only projected positions are available.
    let control = run(true, false);
    let gap = run(false, true);
    println!("Control {control} m, with entry prediction {gap} m");
    assert!(control < 6.5, "Control gap {control} m");
    assert_eq!(gap, run(true, true));
    assert!(gap > 7., "Rear gap {gap} m");
}
