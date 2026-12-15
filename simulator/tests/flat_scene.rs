use server_bots_sim::{
    dynamics::{Controls, Vehicle, WHEEL_RADIUS},
    field::Field,
    motion::MotionSink,
    road::Road,
    scene::start_grid,
};
use std::f64::consts::FRAC_PI_2;

type Start = (u8, [f64; 2], f64);
const START: Start = (7, [10.0, 20.0], FRAC_PI_2);

fn road() -> Road {
    Road::new(&[[10.0, 0.0], [10.0, 60.0]], 2.0).unwrap()
}

fn grid(road: &Road, starts: &[Start]) -> Result<(Field, MotionSink), String> {
    let (slots, cars): (Vec<_>, Vec<_>) = starts
        .iter()
        .map(|&(slot, [x, y], yaw)| {
            let mut car = Vehicle::default();
            car.place(x, y, yaw);
            (slot, car)
        })
        .unzip();
    start_grid(road, &slots, cars)
}

fn close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-12, "{actual} vs {expected}");
}

#[test]
fn two_starts_match_the_wheel_locations_and_one_free_step() {
    let (mut a, mut motion_a) = grid(&road(), &[START]).unwrap();
    let (mut b, mut motion_b) = grid(&road(), &[START]).unwrap();
    assert_eq!(Road::HEIGHT_M, 0.0);
    assert!(motion_a.latest().is_empty());
    assert!(motion_b.latest().is_empty());
    assert_eq!(motion_a.current(), motion_b.current());
    assert_eq!(motion_a.current().len(), 1);
    let initial = motion_a.current()[0];
    assert_eq!((initial.slot, initial.tick), (7, 0));
    assert_eq!(initial.center, [10.0, 20.0]);
    assert_eq!(initial.yaw_rad, FRAC_PI_2);
    assert_eq!(initial.speed_mps, 0.0);
    assert_eq!(initial.wheel_rad, [0.0; 4]);

    // The car faces +Y. Its left wheels are on the low-X side.
    let expected = [[9.2, 21.45], [10.8, 21.45], [9.2, 18.65], [10.8, 18.65]];
    for ([x, y], [ex, ey]) in initial.wheel_centers().into_iter().zip(expected) {
        close(x, ex);
        close(y, ey);
    }

    let mut free = Vehicle::default();
    free.place(10.0, 20.0, FRAC_PI_2);
    let gas = Controls {
        throttle: 1.0,
        ..Controls::default()
    };
    free.step(gas);
    let state = free.state();
    assert!(a.step(&[gas]).unwrap().is_empty());
    assert!(b.step(&[gas]).unwrap().is_empty());
    let samples = motion_a.record(1, a.cars()).unwrap();
    assert_eq!(samples, motion_b.record(1, b.cars()).unwrap());
    assert_eq!(samples.len(), 1);
    let first = samples[0];
    assert_eq!(motion_a.current(), motion_a.latest());
    assert_eq!((first.slot, first.tick), (7, 1));
    assert_eq!(first.center, [state.x_m, state.y_m]);
    assert_eq!(first.yaw_rad, state.yaw_rad);
    assert_eq!(first.speed_mps, state.speed_mps);
    assert!(first.center[1] > initial.center[1]);
    for angle in first.wheel_rad {
        close(angle * WHEEL_RADIUS, first.center[1] - initial.center[1]);
    }
    assert_eq!(a.cars()[0].state(), state);
    assert_eq!(b.cars()[0].state(), state);
}

#[test]
fn reject_a_start_with_two_wheels_outside_or_one_in_the_pit() {
    // Two wheels still satisfy the lap clock's road rule.
    let shifted = Road::new(&[[11.5, 0.0], [11.5, 60.0]], 2.0).unwrap();
    assert!(grid(&shifted, &[START]).is_err());
    let pit = road().with_pit(&[[9.2, 21.0], [9.2, 22.0]], 0.1).unwrap();
    assert!(grid(&pit, &[START]).is_err());
}

#[test]
fn three_wheels_are_enough_for_a_lap_but_not_for_a_start() {
    // At the round end, only the outside front wheel misses the road.
    let edge = Road::new(&[[-20., 0.], [0., 0.]], 2.).unwrap();
    let start = (1, [0., 0.8], 0.);
    let wide = Road::new(&[[-20., 0.], [0., 0.]], 3.).unwrap();
    let (_, motion) = grid(&wide, &[start]).unwrap();
    let pose = &motion.current()[0];
    assert_eq!(
        edge.surface(pose).unwrap(),
        server_bots_sim::road::Surface::Road
    );
    assert!(grid(&edge, &[start]).is_err());
}

#[test]
fn reject_a_rolling_start_on_clear_road() {
    let mut car = Vehicle::rolling(5.0, 1).unwrap();
    car.place(10.0, 20.0, FRAC_PI_2);
    assert!(start_grid(&road(), &[7], vec![car]).is_err());
}

#[test]
fn reject_invalid_slots_poses_and_overlapping_bodies() {
    let clear = (8, [10.0, 30.0], FRAC_PI_2);
    assert!(grid(&road(), &[START, clear]).is_ok());
    assert!(grid(&road(), &[]).is_err());
    for slot in [0, 7, 25] {
        let other = (slot, [10.0, 30.0], FRAC_PI_2);
        assert!(grid(&road(), &[START, other]).is_err());
    }
    for invalid in [
        (8, [f64::NAN, 30.0], FRAC_PI_2),
        (8, [10.0, 30.0], f64::NAN),
        // The wheel positions are distinct, but the 4.8 m bodies overlap.
        (8, [10.0, 24.0], FRAC_PI_2),
    ] {
        assert!(grid(&road(), &[START, invalid]).is_err());
    }
}
