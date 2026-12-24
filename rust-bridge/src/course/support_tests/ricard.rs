use super::*;
use crate::track::Circuit;

// At step 6964 the car is at 69.63% of the lap.
const START: u64 = 6964;
const LEFT: u64 = 3394;
const FIRST_RIGHT: u64 = 6950;

mod surface;

fn left_pair(road: &mut Course) {
    road.wheels.swap(0, 1);
    road.wheels.swap(2, 3);
}

fn lap(
    circuit: Circuit,
    start: u64,
    steps: u64,
    length: f64,
    mut change: impl FnMut(u64, &mut Course, &mut Sample),
) -> (u32, Option<u64>) {
    let mut support = Support::for_circuit(circuit);
    let mut clock = Clock::new([0.25, 0.75, 1.], length).unwrap();
    let mut events = [Crossing::default(); 3];
    let mut deferred = Vec::new();
    for i in 0..=10001 {
        let mut s = Sample {
            serial: i * 4,
            time: i as f64 * 10.,
            position: ((i + 9999) % 10000) as f64 / 10000.,
            ..Sample::default()
        };
        let mut road = Course::test_road();
        road.position = s.position as f32;
        road.location = 1;
        if (start..=start + steps).contains(&i) {
            road.wheels[0].material.course = 0;
            road.wheels[2].material.course = 0;
            if i > start && i < start + steps {
                road.wheels[1].load = 0.;
                road.location = 0;
            }
            change(i - start, &mut road, &mut s);
        }
        s.reason = verdict(&road);
        road.reason = s.reason;
        road.has_evidence = u32::from(s.reason != 1);
        let n = support.observe(&mut clock, s, &road, || None, &mut events);
        assert_eq!(clock.eligible_at(s.serial), s.reason == 1);
        if let Some(tick) = support.pending_load_tick() {
            assert_eq!(tick, (start + 1) * 4);
            deferred.push(i);
        }
        for &event in &events[..n] {
            if event.sector == 2 {
                assert!(support.pending_load_tick().is_none());
                if event.reason == 1 {
                    assert_eq!(deferred, (start + 1..start + steps).collect::<Vec<_>>());
                }
                assert_eq!(event.splits, [25000, 50000, 25000]);
                return (event.reason, clock.lap_issue(event).map(|x| x.tick));
            }
        }
    }
    panic!("No lap");
}

#[test]
fn only_accept_the_measured_right_front_interval_at_paul_ricard() {
    for circuit in Circuit::ALL {
        let result = lap(circuit, START, 8, 6000., |_, _, _| {});
        if circuit == Circuit::PaulRicard {
            assert_eq!(result, (1, None));
        } else {
            assert_eq!(result, (4, Some((START + 1) * 4)), "{circuit:?}");
        }
    }
    for (start, steps, length) in [
        (START, 9, 5000.),     // Time only.
        (START, 8, 6500.),     // Distance only.
        (START - 2, 6, 6000.), // Start before the section.
        (START + 3, 7, 6000.), // End after the section.
        (START - 1, 2, 6000.), // No loss of load inside the measured part.
        (START + 6, 2, 6000.),
    ] {
        assert_eq!(
            lap(Circuit::PaulRicard, start, steps, length, |_, _, _| {}),
            (4, Some((start + 1) * 4))
        );
    }
}

#[test]
fn keep_the_two_right_intervals_separate() {
    let first_issue = (4, Some((FIRST_RIGHT + 1) * 4));
    for circuit in Circuit::ALL {
        let result = lap(circuit, FIRST_RIGHT, 5, 6900., |_, road, _| {
            road.left = 3.5;
        });
        if circuit == Circuit::PaulRicard {
            assert_eq!(result, (1, None));
        } else {
            assert_eq!(result, first_issue, "{circuit:?}");
        }
    }
    for (start, steps, length) in [
        (FIRST_RIGHT, 6, 5000.), // The second section permits both of these intervals.
        (FIRST_RIGHT, 5, 7200.),
        (6942, 5, 5900.), // Start before the section.
        (6956, 5, 5900.), // End after the section.
        (6943, 3, 5900.), // No loss of load in the measured part.
        (6957, 2, 5900.),
    ] {
        assert_eq!(
            lap(Circuit::PaulRicard, start, steps, length, |_, _, _| {}),
            (4, Some((start + 1) * 4))
        );
    }
    for case in 0..7 {
        let result = lap(
            Circuit::PaulRicard,
            FIRST_RIGHT,
            5,
            5900.,
            |step, road, s| match (case, step) {
                (0, 0) => road.left = 3.49,
                (1, 5) => road.right = 3.49,
                (2, 2) => road.wheels[1].material.address = 0,
                (3, 2) => road.wheels[3].load = 0.,
                (4, 3) => road.wheels[2].material.pit = 1,
                (5, 2) => s.serial += 1,
                (6, _) => left_pair(road),
                _ => {}
            },
        );
        assert_eq!(result, first_issue, "case {case}");
    }
}

#[test]
fn check_the_shorter_interval_on_the_left_at_paul_ricard() {
    for circuit in Circuit::ALL {
        let result = lap(circuit, LEFT, 5, 5900., |_, road, _| {
            left_pair(road);
            road.right = 2.;
        });
        if circuit == Circuit::PaulRicard {
            assert_eq!(result, (1, None));
        } else {
            assert_eq!(result, (4, Some((LEFT + 1) * 4)), "{circuit:?}");
        }
    }
    for (start, steps, length) in [
        (LEFT, 6, 4500.),
        (LEFT, 5, 6200.),
        (3390, 4, 5900.),
        (3406, 5, 5900.),
    ] {
        assert_eq!(
            lap(Circuit::PaulRicard, start, steps, length, |_, road, _| {
                left_pair(road)
            }),
            (4, Some((start + 1) * 4))
        );
    }
    for case in 0..8 {
        let result = lap(Circuit::PaulRicard, LEFT, 5, 5900., |step, road, s| {
            if case != 0 {
                left_pair(road);
            }
            match (case, step) {
                (1, 0) => road.left = 1.99,
                (2, 5) => road.right = 1.99,
                (3, 3) => road.wheels[0].material.address = 0,
                (4, 2) => road.wheels[2].load = 0.,
                (5, 2) => s.serial += 1,
                (6, 3) => road.wheels[1].material.pit = 1,
                (7, 3) => road.wheels[0].material.course = 0,
                _ => {}
            }
        });
        assert_eq!(result, (4, Some((LEFT + 1) * 4)), "case {case}");
    }
    assert_eq!(
        lap(
            Circuit::PaulRicard,
            START,
            4,
            5900.,
            |_, road, _| left_pair(road)
        ),
        (4, Some((START + 1) * 4))
    );
}

#[test]
fn keep_the_first_limit_if_a_later_observation_fails() {
    for case in 0..15 {
        let result = lap(
            Circuit::PaulRicard,
            START,
            8,
            6000.,
            |step, road, s| match (case, step) {
                (0, 0) | (1, 8) => road.wheels[0].material.course = 1,
                (2, 3) => road.wheels[1].material.address = 0,
                (3, 3) => road.wheels[1].material.course = 0,
                (4, 3) => road.wheels[1].material.category = 2,
                (5, 3) => road.wheels[3].load = 0.,
                (6, 3) => road.wheels[2].load = f32::NAN,
                (7, 3) => road.wheels[2].material.pit = 1,
                (8, 3) => road.right = 2.99,
                (9, 8) => road.offset = -1.1,
                (10, 3) => s.serial += 1,
                (11, 8) => s.time += 0.1,
                (12, 3) => road.wheels.swap(1, 3),
                (13, 3) => road.wheels[0].load = 0.,
                (14, 3) => road.wheels[0].material.category = 2,
                _ => {}
            },
        );
        assert_eq!(result, (4, Some((START + 1) * 4)), "case {case}");
    }
}
