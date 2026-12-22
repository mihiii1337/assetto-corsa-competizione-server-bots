use server_bots_sim::{
    dynamics::HZ,
    motion::Sample,
    road::Road,
    rolling::{PassingField, Phase},
};

// The cars face +Y. Odd slots start at X = -1.75 m.
const LINE: [[f64; 2]; 2] = [[0., 0.], [0., 2500.]];
const POLE: f64 = 140.;

#[test]
fn speed_limits_require_distinct_assigned_slots_and_valid_speeds() {
    let road = Road::new(&LINE, 5.).unwrap();
    let valid =
        |limits: &[(u8, f64)]| PassingField::new(&[1, 11], &LINE, POLE, &road, limits).is_ok();
    assert!(valid(&[(11, 80.), (1, 20.)]));
    assert!(!valid(&[(2, 22.)]));
    assert!(!valid(&[(1, 22.), (1, 23.)]));
    for speed in [19.99, 80.01, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(!valid(&[(11, speed)]), "speed {speed}");
    }
}

fn run_straight(slots: &[u8], limits: &[(u8, f64)], mut check: impl FnMut(&[Sample])) {
    let road = Road::new(&LINE, 5.).unwrap();
    let mut field = PassingField::new(slots, &LINE, POLE, &road, limits).unwrap();
    for (phase, seconds) in [(Phase::Hold, 3), (Phase::Formation, 6)] {
        for _ in 0..seconds * HZ {
            field.step(phase).unwrap();
        }
    }
    let mut previous = field.samples()[1].center;
    assert!((previous[0] + 1.75).abs() < 0.1);
    assert!((field.samples()[0].center[1] - previous[1] - 45.).abs() < 1.);
    let finish = previous[1] + 1000.;
    for _ in 0..60 * HZ {
        field.step(Phase::Green).unwrap();
        let cars = field.samples();
        let [x, y] = cars[1].center;
        assert!((x - previous[0]).hypot(y - previous[1]) < 80. / f64::from(HZ));
        assert!((cars[0].center[0] + 1.75).abs() < 0.5);
        check(cars);
        if y >= finish {
            return;
        }
        previous = [x, y];
    }
    panic!("slot 11 did not travel 1000 m after green");
}

fn stays_behind(cars: &[Sample]) {
    let [x, y] = cars[1].center;
    assert!((x + 1.75).abs() < 0.5, "slot 11 left its lane at {y} m");
    assert!(cars[0].center[1] - y > 4.8, "insufficient gap at {y} m");
}

#[test]
fn equal_pace_keeps_both_cars_in_order() {
    run_straight(&[1, 11], &[], stays_behind);
}

#[test]
fn a_car_alongside_the_leader_blocks_the_pass() {
    let mut closest = f64::INFINITY;
    run_straight(&[1, 11, 2], &[(2, 22.), (1, 22.)], |cars| {
        stays_behind(cars);
        let [x, y] = cars[2].center;
        assert!((x - 1.75).abs() < 0.5 && (y - cars[0].center[1]).abs() < 1.);
        closest = closest.min(cars[0].center[1] - cars[1].center[1]);
    });
    assert!(closest < 30., "slot 11 did not catch the front row");
}

#[test]
fn the_faster_car_passes_and_returns_on_a_rotated_straight() {
    let mut alongside = false;
    let mut back_in_lane = false;
    run_straight(&[1, 11], &[(1, 22.)], |cars| {
        let [x, y] = cars[1].center;
        let lead = y - cars[0].center[1];
        if lead.abs() < 4.8 {
            assert!(
                x - cars[0].center[0] > 2.,
                "insufficient clearance at {y} m"
            );
            assert!(cars.iter().all(|car| car.speed_mps > 10.));
            alongside = true;
        }
        back_in_lane = lead > 4.8 && (x + 1.75).abs() < 0.5;
    });
    assert!(alongside && back_in_lane);
}

fn green<'a>(road: &'a Road, slots: &[u8], limits: &[(u8, f64)]) -> PassingField<'a> {
    let mut field = PassingField::new(slots, &LINE, POLE, road, limits).unwrap();
    for _ in 0..3 * HZ {
        field.step(Phase::Hold).unwrap();
    }
    for _ in 0..6 * HZ {
        field.step(Phase::Formation).unwrap();
    }
    field
}

#[test]
fn open_the_throttle_past_65_mps_only_when_the_slot_has_no_lower_target() {
    let road = Road::new(&LINE, 5.).unwrap();
    for limits in [&[][..], &[(1, 65.)][..]] {
        let mut field = green(&road, &[1], limits);
        let mut peak = 0.0_f64;
        for _ in 0..28 * HZ {
            field.step(Phase::Green).unwrap();
            let speed = field.samples()[0].speed_mps;
            peak = peak.max(speed);
            if (65.0..68.0).contains(&speed) {
                assert_eq!(field.commands()[0].throttle, 1.);
                assert_eq!(field.commands()[0].brake, 0.);
            }
        }
        if limits.is_empty() {
            assert!(peak > 68., "{peak}");
        } else {
            assert!((64.0..=65.).contains(&peak), "{peak}");
        }
    }
}

#[test]
fn a_close_follower_can_pass_without_forcing_the_leader_to_brake() {
    let road = Road::new(&LINE, 5.).unwrap();
    for (slot, pace, fast) in [(3, 20., 40.), (3, 45., 65.), (23, 42., 50.)] {
        let mut field = green(&road, &[1, slot], &[(1, pace), (slot, fast)]);
        let mut passed = false;
        for _ in 0..30 * HZ {
            field.step(Phase::Green).unwrap();
            let cars = field.samples();
            if cars[1].center[1] > cars[0].center[1] {
                passed = true;
                assert_eq!(
                    field.commands()[0].brake,
                    0.,
                    "leader braked at tick {}",
                    cars[0].tick
                );
            }
        }
        assert!(passed);
        assert!((field.samples()[1].center[0] + 1.75).abs() < 0.1);
        assert!(field.samples()[1].center[1] > field.samples()[0].center[1] + 12.);
    }
}

#[test]
fn a_safe_gap_between_two_cars_releases_the_lane_for_the_next_pass() {
    let road = Road::new(&LINE, 5.).unwrap();
    let mut field = green(&road, &[1, 5, 11, 21], &[(1, 39.), (5, 22.), (11, 39.)]);
    let mut first_home = false;
    let mut second_out = false;
    for _ in 0..30 * HZ {
        field.step(Phase::Green).unwrap();
        let cars = field.samples();
        if cars[2].center[1] > cars[1].center[1] + 12. && cars[2].center[0] < -1.6 {
            first_home = true;
        }
        if !first_home {
            assert!((cars[3].center[0] + 1.75).abs() < 0.1);
        }
        if cars[3].center[0] > 1.6 {
            assert!(first_home);
            second_out = true;
        }
    }
    let cars = field.samples();
    assert!(second_out && cars[3].center[0] < -1.6);
    assert!(cars[3].center[1] > cars[0].center[1] + 12.);
}

#[test]
fn a_gap_between_leaders_must_fit_both_following_distances() {
    let road = Road::new(&LINE, 5.).unwrap();
    for (rival, pace) in [(9, 32.67), (9, 42.), (11, 42.), (13, 48.)] {
        let mut field = green(&road, &[2, rival, 23], &[(2, pace), (rival, pace)]);
        for _ in 0..30 * HZ {
            field.step(Phase::Green).unwrap();
            assert!((field.samples()[2].center[0] + 1.75).abs() < 0.1);
        }
    }
}

#[test]
fn a_blocked_driver_returns_behind_the_rival_when_the_lane_clears() {
    let road = Road::new(&LINE, 5.).unwrap();
    for (slots, sign) in [([2, 9, 23], 1.), ([1, 10, 24], -1.)] {
        for pace in [20., 26.] {
            let mut field = green(&road, &slots, &[(slots[0], pace), (slots[1], 27.)]);
            let mut left = false;
            let mut returned = false;
            let mut passed = false;
            for _ in 0..75 * HZ {
                field.step(Phase::Green).unwrap();
                let [blocker, rival, chaser] = field.samples() else {
                    unreachable!()
                };
                let x = sign * chaser.center[0];
                if returned && x >= -1.6 {
                    assert!(chaser.center[1] > blocker.center[1] + 12.);
                }
                left |= x > 1.6;
                if !returned && left && x < -1.6 {
                    assert!(rival.center[1] - chaser.center[1] > 12.);
                    returned = true;
                }
                if returned && x < -1.6 && chaser.center[1] > rival.center[1] + 12. {
                    passed = true;
                    break;
                }
            }
            assert!(left && returned && passed, "blocked at {pace} m/s");
        }
    }
}

#[test]
fn a_pit_strip_between_the_lanes_prevents_a_change() {
    let road = Road::new(&LINE, 5.).unwrap().with_pit(&LINE, 0.5).unwrap();
    let mut field = green(&road, &[1, 11], &[(1, 22.)]);
    for _ in 0..20 * HZ {
        field.step(Phase::Green).unwrap();
        stays_behind(field.samples());
    }
}
