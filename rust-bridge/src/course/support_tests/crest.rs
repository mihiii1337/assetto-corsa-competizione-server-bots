//! Synthetic samples at 10 ms intervals. Check the lap and the original control signal.
use super::*;
use crate::track::Circuit;

const CREST: u64 = 5262;

fn lap_at(
    circuit: Circuit,
    start: u64,
    duration: u64,
    length: f64,
    change: impl Fn(u64, &mut Course, &mut Sample, &mut Option<[f64; 3]>),
) -> (u32, Option<u64>) {
    let mut support = Support::for_circuit(circuit);
    let mut clock = Clock::new([0.25, 0.75, 1.], length).unwrap();
    let mut crossings = [Crossing::default(); 3];
    let mut count = 0;
    for i in 0..=10001 {
        let mut sample = Sample {
            time: i as f64 * 10.,
            position: ((i + 9999) % 10000) as f64 / 10000.,
            serial: i * 4,
            ..Sample::default()
        };
        let mut road = Course::test_road();
        road.position = sample.position as f32;
        let mut body = Some([i as f64 * 0.6, -(i as f64) * 0.02, 0.]);
        if (start..=start + duration).contains(&i) {
            let step = i - start;
            let loads = if step == 0 {
                [0., 0., 100., 100.]
            } else if step == duration {
                [100., 100., 0., 0.]
            } else if step == 1 || step + 1 == duration {
                [0., 0., 100., 0.]
            } else {
                [0.; 4]
            };
            for (wheel, load) in road.wheels.iter_mut().zip(loads) {
                wheel.load = load;
            }
            change(step, &mut road, &mut sample, &mut body);
        }
        sample.reason = verdict(&road);
        road.reason = sample.reason;
        road.has_evidence = u32::from(sample.reason != 1);
        let n = support.observe(&mut clock, sample, &road, || body, &mut crossings);
        assert_eq!(clock.eligible_at(sample.serial), sample.reason == 1);
        for &event in &crossings[..n] {
            assert_eq!(event.sector, count);
            count += 1;
            if event.sector == 2 {
                assert_eq!(i, 10001);
                assert_eq!(event.splits, [25000, 50000, 25000]);
                assert!(support.pending_load_tick().is_none());
                return (event.reason, clock.lap_issue(event).map(|issue| issue.tick));
            }
        }
    }
    panic!("The car did not finish its lap");
}

#[test]
fn limit_the_longer_interval_to_the_measured_crest() {
    for circuit in Circuit::ALL {
        let result = lap_at(circuit, CREST, 11, 6000., |_, _, _, _| {});
        if circuit == Circuit::MountPanorama {
            assert_eq!(result, (1, None));
        } else {
            assert_eq!(result, (3, Some((CREST + 1) * 4)), "{circuit:?}");
        }
    }
    for (start, duration, length) in [(5259, 10, 6000.), (5272, 10, 6000.), (CREST, 10, 7100.)] {
        assert_eq!(
            lap_at(
                Circuit::MountPanorama,
                start,
                duration,
                length,
                |_, _, _, _| {}
            ),
            (3, Some((start + 1) * 4))
        );
    }
}

#[test]
fn reject_an_incomplete_descent_and_keep_the_first_low_sample() {
    for case in 0..14 {
        let result = lap_at(
            Circuit::MountPanorama,
            CREST,
            10,
            6000.,
            |i, road, s, pos| match (case, i) {
                (0, 0) => road.wheels[0].load = 100.,
                (1, 10) => road.wheels.rotate_left(2),
                (2, 5) => road.right = 2.9,
                (3, 4) => *pos = None,
                (4, 3) => pos.as_mut().unwrap()[0] += 1.,
                (5, 7) => pos.as_mut().unwrap()[1] = f64::NAN,
                (6, _) => pos.as_mut().unwrap()[1] = 0.,
                (7, 2) => s.serial += 1,
                (8, 5) => road.wheels[0].material.course = 0,
                (9, 5) => road.wheels[0].load = 100.,
                // Only two consecutive samples have no load.
                (10, 4..=8) => road.wheels[0].load = 100.,
                (11, 0) | (12, 10) => *pos = None,
                (13, 6) => road.wheels[2].material.address = 0,
                _ => (),
            },
        );
        assert_eq!(result, (3, Some((CREST + 1) * 4)), "Case {case}");
    }
}

#[test]
fn check_time_and_load_limits_separately() {
    // Each rejection has one cause. All three intervals are shorter than 7 m.
    let reject = (3, Some((CREST + 1) * 4));
    let check = |ticks, first, last| {
        lap_at(
            Circuit::MountPanorama,
            CREST,
            ticks,
            5700.,
            |i, road, _, _| {
                if (1..ticks).contains(&i) {
                    unload(road, 0);
                    if !(first..=last).contains(&i) {
                        road.wheels[2].load = 100.;
                    }
                }
            },
        )
    };
    assert_eq!(check(12, 3, 10), reject, "120 ms");
    assert_eq!(check(9, 1, 8), reject, "No sample with one loaded tyre");
    assert_eq!(check(11, 1, 9), reject, "Nine samples without load");
    assert_eq!(
        check(11, 2, 9),
        (1, None),
        "110 ms with eight samples without load"
    );
}
