use super::*;
use crate::clock::{support::Support, Clock, Crossing, Sample};

// Drive at 50 m/s. The gates are at ticks 40, 80 and 120.
// A tick in this fixture is one observation (four physics steps).
fn lap(change: impl FnMut(u64, &mut Course, &mut Sample)) -> (u32, Option<u64>) {
    laps(1, change)[0]
}

fn laps(
    count: u64,
    mut change: impl FnMut(u64, &mut Course, &mut Sample),
) -> Vec<(u32, Option<u64>)> {
    let mut results = Vec::new();
    let mut clock = Clock::new([0.25, 0.5, 0.75], 80.).unwrap();
    let mut support = Support::default();
    let mut out = [Crossing::default(); 3];
    for i in 0..=120 + count * 160 {
        let mut road = Course {
            left: 4.,
            right: 4.,
            ..Course::default()
        };
        for wheel in &mut road.wheels {
            wheel.load = 100.;
            wheel.material.address = 1;
            wheel.material.category = 1;
            wheel.material.course = 1;
        }
        let mut s = Sample {
            time: i as f64 * 10.,
            position: (i % 160) as f64 / 160.,
            serial: i * 4,
            ..Sample::default()
        };
        change(i, &mut road, &mut s);
        s.reason = verdict(&road);
        road.reason = s.reason;
        road.has_evidence = u32::from(s.reason != 1);
        let n = support.observe(&mut clock, s, &road, &mut out);
        assert_eq!(clock.eligible_at(s.serial), s.reason == 1);
        for &event in &out[..n] {
            if event.sector == 2 {
                assert_eq!(i, 280 + results.len() as u64 * 160);
                assert_eq!(event.splits, [800, 400, 400]);
                results.push((
                    event.reason,
                    clock.lap_issue(event).map(|issue| issue.tick / 4),
                ));
            }
        }
    }
    assert_eq!(results.len() as u64, count);
    results
}

fn unload(road: &mut Course, count: usize) {
    for wheel in &mut road.wheels[count..] {
        wheel.load = 0.;
    }
}

#[test]
fn require_load_on_both_sides_and_on_one_tyre_in_the_interval() {
    assert_eq!(lap(|_, _, _| {}), (1, None));
    for n in [0, 1, 2] {
        let result = lap(|i, road, _| {
            if (170..175).contains(&i) {
                unload(road, if i == 172 { n } else { 0 });
            }
        });
        // Two loaded tyres start a new interval. Neither side has a
        // partial contact in that case.
        assert_eq!(result, if n == 1 { (1, None) } else { (3, Some(170)) });
    }
    assert_eq!(
        lap(|i, road, _| {
            if (170..176).contains(&i) {
                unload(road, 1);
            }
        }),
        (3, Some(170))
    );
}

#[test]
fn keep_a_cut_pit_or_missing_surface_separate_from_low_load() {
    for tick in [169, 170, 171, 172] {
        for (case, reason) in [(0, 3), (1, 3), (2, 4), (3, 5), (4, 3)] {
            let result = lap(|i, road, _| {
                if matches!(i, 170 | 171) {
                    unload(road, 1);
                }
                if i == tick {
                    match case {
                        0 => road.offset = 2.01,
                        1 => road.wheels[3].material.course = 0,
                        2 => road.offset = -4.,
                        3 => road.wheels[3].material.pit = 1,
                        _ => {
                            road.wheels[3].load = 0.;
                            road.wheels[3].material.address = 0;
                        }
                    }
                }
            });
            assert_eq!(result, (reason, Some(if reason == 3 { 170 } else { tick })));
        }
    }
}

#[test]
fn keep_the_first_low_sample_at_a_gate_or_a_discontinuity() {
    for first in [159, 198, 200, 238, 240, 278, 280] {
        let result = lap(|i, road, _| {
            if (first..first + 2).contains(&i) {
                unload(road, 1);
            }
        });
        assert_eq!(result, (3, Some(first)));
    }
    for case in 0..5 {
        let result = lap(|i, road, s| {
            if (170..175).contains(&i) {
                unload(road, 1);
            }
            if i == 171 {
                match case {
                    0 => s.serial += 1,
                    1 => s.time += 1.,
                    2 => road.wheels[0].load = f32::NAN,
                    3 => s.position -= 0.007,
                    _ => s.position += 0.007,
                }
            }
        });
        assert_eq!(result, (3, Some(170)));
    }
}

#[test]
fn keep_earlier_faults() {
    for (first, reason) in [(130, 4), (145, 5), (156, 2)] {
        assert_eq!(
            lap(|i, road, _| {
                if i == first {
                    match reason {
                        4 => road.offset = 4.,
                        5 => road.wheels[0].material.pit = 1,
                        _ => road.wheels[1].load = -1.,
                    }
                }
                if (170..174).contains(&i) {
                    unload(road, 1);
                }
            }),
            (reason, Some(first))
        );
    }
    assert_eq!(
        lap(|i, road, _| {
            if i == 120 {
                road.wheels[0].load = f32::NAN;
            }
        }),
        (2, Some(120))
    );
}

#[test]
fn check_the_whole_distance_between_supported_samples() {
    let result = lap(|i, road, s| {
        // All steps stay below 1 m. The interval spans 4.5 m in 60 ms.
        if (170..175).contains(&i) {
            unload(road, 1);
        }
        if (170..181).contains(&i) {
            s.position += (i - 169).min(181 - i) as f64 * 0.25 / 80.;
        }
    });
    assert_eq!(result, (3, Some(170)));
}

#[test]
fn close_a_pending_interval_at_the_finish_and_check_the_next_two_laps() {
    // Sample 279 also belongs to the lap that starts at 280. Keep its
    // original result, but do not carry the pending interval into that lap.
    let results = laps(3, |i, road, _| {
        if matches!(i, 278 | 279) {
            unload(road, 1);
        }
    });
    assert_eq!(results, [(3, Some(278)), (3, Some(279)), (1, None)]);
    let recovered = laps(2, |i, road, _| {
        if matches!(i, 277 | 278) {
            unload(road, 1);
        }
    });
    assert_eq!(recovered, [(1, None), (1, None)]);
}

#[test]
fn keep_three_known_road_contacts_for_one_observation() {
    for tyre in 0..4 {
        assert_eq!(
            lap(|i, road, _| {
                if i == 170 {
                    road.wheels[tyre].material = Material::default();
                }
            }),
            (1, None)
        );
    }
}

#[test]
fn require_identical_road_contacts_and_full_load_at_both_ends() {
    for at in 169..=171 {
        for case in 0..7 {
            let result = lap(|i, road, _| {
                if i == 170 {
                    road.wheels[0].material = Material::default();
                }
                if i == at {
                    match case {
                        0 => road.wheels[3].material.address = 12,
                        1 => road.wheels[3].load = 0.,
                        2 => road.offset = 2.01,
                        3 => road.wheels[3].material.course = 0,
                        4 => road.wheels[3].material.pit = 1,
                        5 => road.left = f32::INFINITY,
                        _ => road.wheels[2].material = Material::default(),
                    }
                }
            });
            let expected = match case {
                4 if at != 170 => (5, Some(at)),
                5 | 6 if at == 169 => (2, Some(at)),
                _ => (2, Some(170)),
            };
            assert_eq!(result, expected, "case {case} at sample {at}");
        }
    }
}

#[test]
fn reject_an_incomplete_read_even_if_three_contacts_match() {
    let mut road = Course {
        left: 4.,
        right: 4.,
        reason: 2,
        ..Course::default()
    };
    for w in &mut road.wheels {
        w.load = 1.;
        w.material = Material {
            address: 1,
            category: 1,
            course: 1,
            pit: 0,
        };
    }
    road.wheels[1].material = Material::default();
    assert!(!road.one_absent_contact([1; 4]));
    road.has_evidence = 1;
    assert!(road.one_absent_contact([1; 4]));
    road.wheels[1].material.pit = 1;
    assert!(!road.one_absent_contact([1; 4]));
    road.wheels[1].material.pit = 0;
    road.wheels[2].load = f32::NAN;
    assert!(!road.one_absent_contact([1; 4]));
}

#[test]
fn do_not_use_a_partial_contact_at_a_gate_or_after_a_break() {
    for tick in [159, 160, 199, 200, 239, 240, 279, 280] {
        assert_eq!(
            lap(|i, road, _| {
                if i == tick {
                    road.wheels[0].material = Material::default();
                }
            }),
            (2, Some(tick))
        );
    }
    for tick in [170, 171] {
        for case in 0..4 {
            assert_eq!(
                lap(|i, road, s| {
                    if i == 170 {
                        road.wheels[0].material = Material::default();
                    }
                    if i == tick {
                        match case {
                            0 => s.serial += 1,
                            1 => s.time += 1.,
                            2 => s.position -= 0.007,
                            _ => s.position += 0.007,
                        }
                    }
                }),
                (2, Some(170))
            );
        }
    }
    assert_eq!(
        laps(3, |i, road, _| {
            if i == 279 {
                road.wheels[0].material = Material::default();
            }
        }),
        [(2, Some(279)), (2, Some(279)), (1, None)]
    );
}
