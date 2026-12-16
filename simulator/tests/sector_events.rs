use server_bots_sim::{
    motion::Sample,
    road::{Road, Surface},
    timing::{Crossing, FieldTiming, Gate, Invalidation, LapClock},
};

fn gates() -> [Gate; 3] {
    [0., 0.375, 1.125].map(|x| Gate::new([x, 0.], 0., 0.125).unwrap())
}

// One lap takes 12 ticks. The car returns outside the finite lines.
fn sample(tick: u64) -> Sample {
    let step = (tick - 1) % 12;
    let center = if step < 6 {
        [-0.125 + 0.25 * step as f64, 0.]
    } else {
        [-0.125 + 0.25 * (11 - step) as f64, 0.25]
    };
    Sample {
        slot: 24,
        tick,
        center,
        yaw_rad: 0.,
        speed_mps: 100.,
        wheel_rad: [0.; 4],
    }
}

#[test]
fn each_crossing_reports_the_rounded_times_for_completed_sectors() {
    let mut clock = LapClock::new(24, gates()).unwrap();
    assert_eq!(clock.crossing(), None);
    for tick in 1..=16 {
        let lap = clock.observe(&sample(tick), Surface::Road).unwrap();
        assert_eq!(lap.is_some(), tick == 14);
        // The first four crossing times are 3.75, 7.5, 15 and 33.75 ms.
        let (sector, time_ms, start_ms, splits_ms) = match tick {
            2 => (0, 4, 4, [0; 3]),
            3 => (1, 8, 4, [4, 0, 0]),
            6 => (2, 15, 4, [4, 7, 0]),
            14 => (3, 34, 4, [4, 7, 19]),
            15 => (1, 38, 34, [4, 0, 0]),
            _ => {
                assert_eq!(clock.crossing(), None, "tick {tick}");
                continue;
            }
        };
        let event = Crossing {
            slot: 24,
            time_ms,
            start_ms,
            sector,
            splits_ms,
            invalid: None,
        };
        assert_eq!(clock.crossing(), Some(event));
        if let Some(lap) = lap {
            assert_eq!(lap.sectors_ms, event.splits_ms);
            assert_eq!(clock.start_ms(), Some(event.time_ms));
            assert_eq!(clock.best(), Some(lap));
        }
    }
}

#[test]
fn a_stop_and_reversal_keep_the_first_split_and_the_first_cut() {
    let mut clock = LapClock::new(24, gates()).unwrap();
    let mut events = Vec::new();
    for tick in 1..=18 {
        // Stop on line 1, reverse over it and return to the line.
        let step = match tick {
            1..=3 => tick,
            4 => 3,
            5 => 2,
            _ => tick - 3,
        };
        let surface = match tick {
            5 => Surface::Cut,
            6 | 16 => Surface::Pit,
            _ => Surface::Road,
        };
        let mut motion = sample(step);
        motion.tick = tick;
        clock.observe(&motion, surface).unwrap();
        if let Some(event) = clock.crossing() {
            events.push((tick, event.sector, event.splits_ms, event.invalid));
        }
    }
    // The pit sample before the finish also applies to the new lap.
    assert_eq!(
        events,
        [
            (2, 0, [0; 3], None),
            (3, 1, [4, 0, 0], None),
            (9, 2, [4, 14, 0], Some(Invalidation::Cut)),
            (17, 3, [4, 14, 19], Some(Invalidation::Cut)),
            (18, 1, [4, 0, 0], Some(Invalidation::Pit)),
        ]
    );
    assert_eq!(clock.completed(), 1);
    assert_eq!(clock.last().unwrap().invalid, Some(Invalidation::Cut));
    assert_eq!(clock.best(), None);
}

#[test]
fn a_missed_line_suppresses_later_splits_until_a_new_start() {
    let mut clock = LapClock::new(24, gates()).unwrap();
    for tick in 1..=14 {
        let mut motion = sample(tick);
        if tick == 3 {
            motion.center[1] = 0.15; // Pass outside line 1.
        }
        let surface = if tick == 1 {
            Surface::Cut
        } else {
            Surface::Road
        };
        assert_eq!(clock.observe(&motion, surface).unwrap(), None);
        let event = clock.crossing().map(|c| (c.sector, c.time_ms, c.invalid));
        match tick {
            2 => assert_eq!(event, Some((0, 4, Some(Invalidation::Cut)))),
            14 => assert_eq!(event, Some((0, 34, None))),
            _ => assert_eq!(event, None),
        }
    }
    assert_eq!(clock.completed(), 0);
}

#[test]
fn only_an_accepted_field_replaces_the_crossings_by_slot() {
    let road = Road::new(&[[-4., 0.], [4., 0.]], 2.).unwrap();
    let mut field = FieldTiming::new(&[24, 3], &road, gates()).unwrap();
    let frame = |tick: u64| {
        let other = Sample {
            slot: 3,
            tick,
            ..sample((tick - 1).max(1))
        };
        [sample(tick), other]
    };
    field.observe(&frame(1)).unwrap();
    field.observe(&frame(2)).unwrap();
    let first = field.crossing(24).unwrap();
    assert_eq!(first.sector, 0);
    assert_eq!(field.crossing(3), None);
    assert_eq!(field.crossing(1), None);

    let mut bad = frame(3);
    bad[1].slot = 24;
    assert!(field.observe(&bad).is_err());
    assert_eq!(field.crossing(24), Some(first));
    assert_eq!(field.crossing(3), None);

    field.observe(&frame(3)).unwrap();
    assert_eq!(field.crossing(24).unwrap().sector, 1);
    let other = field.crossing(3).unwrap();
    assert_eq!((other.slot, other.sector, other.time_ms), (3, 0, 6));
    field.observe(&frame(4)).unwrap();
    assert_eq!(field.crossing(24), None);
    assert_eq!(field.crossing(3).unwrap().sector, 1);
}
