use super::*;
use crate::track::Circuit;

// The first point in this section is at 68.948% of a synthetic lap.
const START: u64 = 17238;
const ISSUE: (u32, Option<u64>) = (4, Some((START + 1) * 4));

fn lap(
    circuit: Circuit,
    count: u64,
    length: f64,
    gate: f64,
    change: impl FnMut(u64, &mut Course, &mut Sample),
) -> (u32, Option<u64>) {
    lap_at(START, circuit, count, length, gate, change)
}

fn lap_at(
    start: u64,
    circuit: Circuit,
    count: u64,
    length: f64,
    gate: f64,
    mut change: impl FnMut(u64, &mut Course, &mut Sample),
) -> (u32, Option<u64>) {
    let mut clock = Clock::new([0.25, gate, 1.], length).unwrap();
    let mut support = Support::for_circuit(circuit);
    let mut events = [Crossing::default(); 3];
    for i in 0..=25001 {
        let mut s = Sample {
            serial: i * 4,
            time: i as f64 * 10.,
            position: ((i + 24999) % 25000) as f64 / 25000.,
            ..Sample::default()
        };
        let mut road = Course::test_road();
        road.location = 1;
        if (start..=start + count + 1).contains(&i) {
            road.left = 1.;
            road.right = 21.;
            road.offset = if i == start || i == start + count + 1 {
                -0.9
            } else {
                -1.15
            };
            change(i - start, &mut road, &mut s);
        }
        road.position = s.position as f32;
        road.reason = verdict(&road);
        road.has_evidence = u32::from(road.reason != 1);
        s.reason = road.reason;
        let n = support.observe(&mut clock, s, &road, || None, &mut events);
        assert_eq!(clock.eligible_at(s.serial), s.reason == 1);
        if let Some(tick) = support.pending_load_tick() {
            assert_eq!(tick, (start + 1) * 4);
        }
        for &event in &events[..n] {
            if event.sector == 2 {
                assert!(support.pending_load_tick().is_none());
                if gate == 0.65 {
                    assert_eq!(event.splits, [62500, 100000, 87500]);
                }
                return (event.reason, clock.lap_issue(event).map(|x| x.tick));
            }
        }
    }
    panic!("No complete lap");
}

#[test]
fn require_the_full_interval_to_be_in_the_austin_section() {
    // Move the same three points across each boundary in steps of 0.004%.
    for start in [17232, 17233, 17255, 17256] {
        assert_eq!(
            lap_at(start, Circuit::Cota, 1, 5400., 0.65, |_, _, _| {}),
            (4, Some((start + 1) * 4))
        );
    }
    for start in [17234, 17254] {
        assert_eq!(
            lap_at(start, Circuit::Cota, 1, 5400., 0.65, |_, _, _| {}),
            (1, None)
        );
    }
}

#[test]
fn require_both_endpoints_and_all_four_tyres_at_austin() {
    for track in Circuit::ALL {
        let expected = if track == Circuit::Cota {
            (1, None)
        } else {
            ISSUE
        };
        assert_eq!(lap(track, 13, 5400., 0.65, |_, _, _| {}), expected);
    }
    for i in [0, 1, 4, 7] {
        for change in 0..7 {
            let actual = lap(Circuit::Cota, 6, 5400., 0.65, |tick, road, s| {
                if tick == i {
                    match change {
                        0 => road.wheels[0].load = 0.,
                        1 => road.wheels[1].material.course = 0,
                        2 => road.wheels[2].material.address = 0,
                        3 => road.wheels[3].material.category = 2,
                        4 => road.location = 0,
                        5 => road.right = 10.,
                        _ => s.serial += 1,
                    }
                }
            });
            // The report must use the serial number of the actual first failure.
            let tick = (START + 1) * 4 + u64::from(change == 6 && i == 1);
            assert_eq!(actual, (4, Some(tick)), "Change {change} at sample {i}");
        }
    }
}

#[test]
fn keep_a_limit_failure_for_long_wide_or_interrupted_intervals() {
    for (count, length, gate) in [(14, 5400., 0.65), (13, 6500., 0.65), (6, 5400., 0.6896)] {
        assert_eq!(lap(Circuit::Cota, count, length, gate, |_, _, _| {}), ISSUE);
    }
    for change in 0..7 {
        assert_eq!(
            lap(Circuit::Cota, 6, 5400., 0.65, |tick, road, s| {
                if tick == 4 {
                    match change {
                        0 => road.offset = -1.16,
                        1 => road.offset = 21.01,
                        2 => s.time += 1.,
                        3 => s.position -= 0.00005,
                        4 => road.left = f32::NAN,
                        5 => road.wheels[0].load = f32::NAN,
                        _ => road.wheels[1].material.pit = 1,
                    }
                }
            }),
            ISSUE
        );
    }
}
