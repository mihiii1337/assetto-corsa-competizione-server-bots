use super::*;

const LOSS: u64 = 7011;
const MISSING: (u32, Option<u64>) = (2, Some(LOSS * 4));

fn drive(
    track: Circuit,
    tyre: usize,
    gate: f64,
    mut change: impl FnMut(u64, &mut Course, &mut Sample),
) -> (u32, Option<u64>) {
    let mut support = Support::for_circuit(track);
    let mut clock = Clock::new([0.25, gate, 1.], 5700.).unwrap();
    let mut out = [Crossing::default(); 3];
    for i in 0..=10021 {
        let mut s = Sample {
            serial: i * 4,
            time: i as f64 * 10.,
            position: ((i + 9999) % 10000) as f64 / 10000.,
            ..Sample::default()
        };
        let mut road = Course::test_road();
        if (LOSS - 1..=LOSS + 1).contains(&i) {
            for (j, wheel) in road.wheels.iter_mut().enumerate() {
                wheel.material.address = 100 + j as u64;
                wheel.material.course = (j % 2) as u8;
            }
            if i == LOSS {
                road.wheels[tyre].material = Material::default();
            }
        }
        change(i, &mut road, &mut s);
        road.position = s.position as f32;
        road.reason = verdict(&road);
        road.has_evidence = u32::from(road.reason != 1);
        road.location = u32::from(
            road.wheels
                .iter()
                .all(|w| w.material.address != 0 && w.load > 0.),
        );
        s.reason = road.reason;
        let n = support.observe(&mut clock, s, &road, || None, &mut out);
        assert_eq!(clock.eligible_at(s.serial), s.reason == 1);
        for &c in &out[..n] {
            if c.sector == 2 {
                assert_eq!(c.splits.iter().sum::<i64>(), 100000);
                return (c.reason, clock.lap_issue(c).map(|issue| issue.tick));
            }
        }
    }
    panic!("No finish");
}

#[test]
fn require_both_right_tyres_on_the_road_at_paul_ricard() {
    for track in Circuit::ALL {
        for tyre in 0..4 {
            let r = drive(track, tyre, 0.75, |_, _, _| {});
            if track == Circuit::PaulRicard && matches!(tyre, 0 | 2) {
                assert_eq!(r, (1, None));
            } else {
                assert_eq!(r, MISSING, "{track:?} tyre {tyre}");
            }
        }
    }
}

#[test]
fn keep_the_original_issue_if_the_surface_check_fails() {
    for gate in [0.701, 0.7011] {
        assert_eq!(drive(Circuit::PaulRicard, 2, gate, |_, _, _| {}), MISSING);
    }
    for case in 0..15 {
        let r = drive(Circuit::PaulRicard, 0, 0.75, |i, c, s| {
            if case == 14 {
                s.position = ((i + 9979) % 10000) as f64 / 10000.;
                return;
            }
            match (case, i as i64 + 1 - LOSS as i64) {
                (0, 0) | (1, 2) => c.wheels[0].material.address += 1,
                (2, 1) => c.wheels[3].material.address += 1,
                (3, 1) => c.wheels[2].material = Material::default(),
                (4, 1) => c.wheels[3].material.pit = 1,
                (5, 1) => c.wheels[1].load = 0.,
                (6, 1) => c.wheels[2].material.course = 1,
                (7, 2) => c.wheels[2].material = Material::default(),
                (8, 2) => c.left = 2.99,
                (9, 0) => c.right = 2.99,
                (10, 1) => c.left = 2.99,
                (11, 2) => s.serial += 1,
                (12, 1) => s.time += 1.,
                (13, 0) => s.position -= 0.0001,
                _ => {}
            }
        });
        assert_eq!(r, MISSING, "case {case}");
    }
}
