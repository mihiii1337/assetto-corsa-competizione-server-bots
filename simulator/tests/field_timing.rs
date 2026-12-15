use server_bots_sim::{
    motion::Sample,
    road::{Road, Surface},
    timing::{FieldTiming, Gate, Invalidation, Lap},
};
use std::f64::consts::PI;

const SLOTS: [u8; 2] = [24, 1];

fn gates() -> [Gate; 3] {
    [
        Gate::new([0., 0.], 0., 0.5).unwrap(),
        Gate::new([1., 0.], 0., 0.5).unwrap(),
        Gate::new([1., 2.], PI, 0.5).unwrap(),
    ]
}

// Each car moves 0.25 m per tick. Both cross the line at tick 2 and
// then every 40 ticks. Only the second car's left wheel enters the pit.
fn frame(tick: u64) -> [Sample; 2] {
    let step = (tick + 38) % 40;
    let d = step as f64 / 4.;
    let [x, y] = match step {
        0..=8 => [d, 0.],
        9..=16 => [2., d - 2.],
        17..=28 => [6. - d, 2.],
        29..=36 => [-1., 9. - d],
        _ => [d - 10., 0.],
    };
    SLOTS.map(|slot| Sample {
        slot,
        tick,
        center: [x, y + if slot == 1 { 0.125 } else { 0. }],
        yaw_rad: 0.,
        speed_mps: 100.,
        wheel_rad: [0.; 4],
    })
}

#[test]
fn require_complete_ticks_in_the_original_slot_order() {
    let road = Road::new(&[[-1., 0.], [2., 0.]], 3.).unwrap();
    for slots in [&[][..], &[0], &[25], &[1, 24, 1]] {
        assert!(FieldTiming::new(slots, &road, gates()).is_err());
    }
    let mut field = FieldTiming::new(&SLOTS, &road, gates()).unwrap();
    assert!(field.clock(2).is_none());
    let [a, b] = frame(1);
    for bad in [
        &[][..],
        &[a],
        &[a, b, a],
        &[b, a],
        &[a, a],
        &frame(0),
        &frame(2),
        &[a, frame(2)[1]],
    ] {
        assert!(field.observe(bad).is_err());
    }
    field.observe(&[a, b]).unwrap();
    assert!(field.observe(&frame(1)).is_err());
    assert!(field.observe(&frame(3)).is_err());
    field.observe(&frame(2)).unwrap();
}

#[test]
fn the_last_slot_can_reject_a_full_field_before_any_clock_advances() {
    let slots = std::array::from_fn::<_, 24, _>(|i| 24 - i as u8);
    let road = Road::new(&[[-1., 0.], [2., 0.]], 3.).unwrap();
    let mut field = FieldTiming::new(&slots, &road, gates()).unwrap();
    let all = |tick| {
        slots.map(|slot| Sample {
            slot,
            ..frame(tick)[0]
        })
    };
    field.observe(&all(1)).unwrap();
    let mut bad = all(2);
    bad[23].speed_mps = f64::NAN;
    assert!(field.observe(&bad).is_err());
    for slot in slots {
        assert_eq!(field.clock(slot).unwrap().start_ms(), None);
    }
    assert_eq!(field.observe(&all(2)).unwrap().len(), 24);
    for slot in slots {
        assert_eq!(field.clock(slot).unwrap().start_ms(), Some(5));
    }
}

#[test]
fn a_late_error_preserves_all_clocks_and_the_retry_reports_each_finish_once() {
    let road = Road::new(&[[-1., 0.], [2., 0.]], 3.)
        .unwrap()
        .with_pit(&[[1., 0.925], [2., 0.925]], 0.02)
        .unwrap();
    let mut field = FieldTiming::new(&SLOTS, &road, gates()).unwrap();
    for tick in 1..=83 {
        let samples = frame(tick);
        if matches!(tick, 1 | 2 | 3 | 42 | 82) {
            let history = |field: &FieldTiming| {
                SLOTS.map(|slot| {
                    let c = field.clock(slot).unwrap();
                    (c.start_ms(), c.completed(), c.last(), c.best())
                })
            };
            let before = history(&field);
            let mut bad = samples;
            bad[0].center = bad[1].center;
            assert_eq!(road.surface(&bad[0]).unwrap(), Surface::Pit);
            match tick {
                1 | 2 => bad[1].wheel_rad[0] = f64::NAN,
                3 => bad[1].center[0] = f64::NAN,
                _ => bad[1].center[0] += 1., // More than one tick of travel.
            }
            assert!(field.observe(&bad).is_err());
            assert_eq!(history(&field), before);
        }
        let reports = field.observe(&samples).unwrap();
        assert_eq!(reports.len(), samples.len());
        for (report, sample) in reports.iter().zip(samples) {
            assert_eq!(report.motion, sample);
            assert_eq!(report.surface, road.surface(&sample).unwrap());
            let expected = matches!(tick, 42 | 82).then(|| Lap {
                slot: sample.slot,
                start_ms: tick * 5 / 2 - 100,
                finish_ms: tick * 5 / 2,
                sectors_ms: [10, 40, 50],
                invalid: (sample.slot == 1).then_some(Invalidation::Pit),
            });
            assert_eq!(report.lap, expected);
        }
    }
    for slot in SLOTS {
        let clock = field.clock(slot).unwrap();
        assert_eq!(clock.completed(), 2);
        assert_eq!(clock.last().unwrap().finish_ms, 205);
        assert_eq!(
            clock.best().map(|lap| lap.finish_ms),
            (slot == 24).then_some(105)
        );
    }
}
