//! Check the short formation on Mixed through the offline driver.
mod common;
use common::run;
use misano_bridge::independent::{Entry, Worker};
use serde_json::{json, Value};
use server_bots_sim::race::ClosedCourse;

#[test]
fn two_controllers_keep_their_columns_together_from_the_last_bend() {
    let course = ClosedCourse::mixed().unwrap();
    let column = |first: u8| {
        let entries = (first..=24)
            .step_by(2)
            .map(|slot| Entry {
                number: 100 + u16::from(slot),
                slot,
            })
            .collect();
        Worker::with_formation(&course, entries, 1, u32::MAX - 2500, 0, 16_610, Some(300.)).unwrap()
    };
    let mut left = column(1);
    let mut right = column(2);
    let mut samples = 0;
    for ticks in std::iter::repeat_n(40, 166).chain([4]) {
        let a = left.snapshot();
        let b = right.snapshot();
        left.advance_with_traffic(1, ticks, Some(&b)).unwrap();
        right.advance_with_traffic(1, ticks, Some(&a)).unwrap();
        let pole = left.cars().next().unwrap().1.station_m;
        for (_, car) in left.cars().chain(right.cars()) {
            let speed = car.motion.speed_mps * 3.6;
            let row = f64::from((car.motion.slot - 1) / 2) * 9.;
            assert!(
                (car.station_m + row - pole).abs() < 1.,
                "slot {} at {pole} m, error {}",
                car.motion.slot,
                car.station_m + row - pole
            );
            assert!(speed <= 70.);
            if pole >= -100. {
                assert!(speed >= 69.8);
                samples += 1;
            }
        }
    }
    assert!(samples > 24 * 48);
    assert!(left.cars().next().unwrap().1.station_m.abs() < 0.1);
}

fn grid(epoch: u32) -> Value {
    json!({"op":"grid","epoch":epoch,"releaseMs":3000,"greenMs":11765,
        "formationM":150.0,"cars":[{"number":720,"slot":1}]})
}

fn advance(ticks: u32) -> String {
    json!({"op":"advance","epoch":1,"ticks":ticks}).to_string()
}

#[test]
fn reassignment_keeps_the_short_grid_and_the_original_clock() {
    let mut commands = vec![
        grid(1).to_string(),
        advance(400),
        json!({"op":"assign","epoch":1,"cars":[{"number":720,"slot":24},{"number":6,"slot":1}]})
            .to_string(),
        advance(400),
        advance(400),
        advance(1),
    ];
    // The last formation step ends at 11,765 ms, 3,506 steps after release.
    commands.extend(vec![advance(400); 8]);
    commands.push(advance(305));
    let green = commands.len();
    commands.push(advance(1));
    commands.extend(vec![advance(400); 85]);
    let replies = run(&commands);
    for reply in &replies {
        assert_eq!(reply["ok"], true, "{reply}");
    }
    let station = |car: &Value| car["stationM"].as_f64().unwrap();
    assert!((station(&replies[0]["cars"][0]) + 150.).abs() < 1e-6);
    for (index, tick, phase) in [
        (2, 400, "hold"),
        (4, 1200, "hold"),
        (5, 1201, "formation"),
        (green - 1, 4706, "formation"),
        (green, 4707, "green"),
    ] {
        let reply = &replies[index];
        assert_eq!(reply["tick"], tick);
        assert_eq!(reply["stampMs"], f64::from(tick) * 2.5);
        assert_eq!(reply["phase"], phase);
    }
    for (i, (slot, row_m)) in [(24, 99.), (1, 0.)].into_iter().enumerate() {
        for reply in &replies[2..=4] {
            let car = &reply["cars"][i];
            assert_eq!(car["slot"], slot);
            assert!((station(car) + 150. + row_m).abs() < 1e-6);
            assert_eq!(car["speedKmh"], 0.);
        }
        let last = &replies[green - 1]["cars"][i];
        assert!((station(last) + row_m).abs() < 0.1, "{last}");
        for reply in &replies[5..green] {
            let car = &reply["cars"][i];
            if station(car) + row_m >= -100. {
                assert!((69.8..=70.).contains(&car["speedKmh"].as_f64().unwrap()));
            }
        }
        let lap = replies
            .iter()
            .flat_map(|reply| reply["laps"].as_array().unwrap())
            .find(|lap| lap["slot"] == slot)
            .unwrap();
        let start = lap["finishMs"].as_u64().unwrap() - lap["elapsedMs"].as_u64().unwrap();
        assert!(start > 11765 && start < 30000);
        assert_eq!(lap["valid"], true);
    }
}

#[test]
fn invalid_distances_leave_the_current_grid_and_next_epoch_available() {
    let lap = ClosedCourse::mixed().unwrap().length_m();
    let mut commands = vec![grid(1).to_string(), advance(400)];
    // At 70 km/h the car can cover less than 171 m in 8.765 seconds.
    for distance in [json!(null), json!("150"), json!(0), json!(-1), json!(180)] {
        let mut invalid = grid(2);
        invalid["formationM"] = distance;
        commands.push(invalid.to_string());
    }
    // Allow enough time to drive a full lap at the formation speed.
    for distance in [lap, lap + 1.] {
        let mut invalid = grid(2);
        invalid["formationM"] = distance.into();
        invalid["greenMs"] = 120000.into();
        commands.push(invalid.to_string());
    }
    let cars = json!([{"number":6,"slot":3}]);
    commands.push(json!({"op":"assign","epoch":1,"formationM":100,"cars":cars}).to_string());
    commands.push(
        json!({"op":"pits","session":"practice","epoch":2,"releaseMs":0,
            "formationM":150,"cars":cars})
        .to_string(),
    );
    let resume = commands.len();
    commands.extend([advance(400), advance(400), advance(1), grid(2).to_string()]);
    let replies = run(&commands);
    for i in 2..resume {
        assert_eq!(replies[i]["ok"], false, "accepted {}", commands[i]);
    }
    commands.drain(2..resume);
    let clean = run(&commands);
    assert!(clean.iter().all(|reply| reply["ok"] == true));
    assert_eq!(replies[resume..], clean[2..]);
}
