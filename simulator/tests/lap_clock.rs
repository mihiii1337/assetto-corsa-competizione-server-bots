//! Analytic timing fixtures. Each quarter metre takes one 400 Hz step.
//! These samples test the clock independently of steering and acceleration.

use server_bots_sim::{
    motion::Sample,
    road::Surface::{self, Cut, Pit, Road},
    timing::{Gate, Invalidation, Lap, LapClock},
};
use std::f64::consts::PI;

fn gates() -> [Gate; 3] {
    [
        Gate::new([0., 0.], 0., 0.5).unwrap(),
        Gate::new([4., 0.], 0., 0.5).unwrap(),
        Gate::new([4., 4.], PI, 0.5).unwrap(),
    ]
}

fn sample(tick: u64, center: [f64; 2]) -> Sample {
    Sample {
        slot: 4,
        tick,
        center,
        speed_mps: 100.,
        yaw_rad: 0.,
        wheel_rad: [0.; 4],
    }
}

struct Drive {
    clock: LapClock,
    pose: Sample,
    reports: Vec<Lap>,
}

impl Drive {
    fn new() -> Self {
        let pose = sample(0, [-1., 0.]);
        let mut clock = LapClock::new(pose.slot, gates()).unwrap();
        assert_eq!(clock.observe(&pose, Road).unwrap(), None);
        Self {
            clock,
            pose,
            reports: vec![],
        }
    }
    fn step(&mut self, dx: f64, dy: f64, road: Surface) {
        self.pose.tick += 1;
        self.pose.center[0] += dx;
        self.pose.center[1] += dy;
        self.pose.yaw_rad = dy.atan2(dx);
        self.pose.speed_mps = dx.hypot(dy) * 400.;
        if let Some(lap) = self.clock.observe(&self.pose, road).unwrap() {
            assert_eq!(lap.slot, self.pose.slot);
            assert_eq!(lap.sectors_ms.iter().sum::<u64>(), lap.elapsed_ms());
            self.reports.push(lap);
            assert_eq!(self.clock.completed(), self.reports.len() as u64);
            assert_eq!(self.clock.last(), Some(lap));
            assert_eq!(self.clock.start_ms(), Some(lap.finish_ms));
        }
    }
    fn to(&mut self, x: f64, y: f64) {
        let dx = (x - self.pose.center[0]) * 4.;
        let dy = (y - self.pose.center[1]) * 4.;
        assert!(dx == 0. || dy == 0.);
        for _ in 0..(dx.abs() + dy.abs()) as usize {
            self.step(dx.clamp(-1., 1.) / 4., dy.clamp(-1., 1.) / 4., Road);
        }
        assert_eq!(self.pose.center, [x, y]);
    }
    fn second(&mut self) {
        self.to(6., 0.);
        self.to(6., 4.);
        self.to(4., 4.);
    }
    fn finish(&mut self) {
        self.to(-1., 4.);
        self.to(-1., 0.);
        self.to(0., 0.);
    }
    fn recross(&mut self, direction: f64) {
        self.step(-0.25 * direction, 0., Road);
        self.step(0.25 * direction, 0., Road);
    }
}

#[test]
fn reverse_crossings_keep_original_splits_and_elapsed_time() {
    let mut d = Drive::new();
    d.to(0., 0.);
    assert_eq!(d.clock.start_ms(), Some(10));
    d.recross(1.);
    d.to(4., 0.);
    d.recross(1.);
    d.second();
    d.recross(-1.);
    d.step(0., 0., Road);
    d.step(0., 0., Road);
    assert_eq!(d.clock.start_ms(), Some(10));
    d.finish();
    assert_eq!(
        d.reports,
        [Lap {
            slot: 4,
            start_ms: 10,
            finish_ms: 250,
            sectors_ms: [45, 85, 110],
            invalid: None
        }]
    );
    assert_eq!(d.clock.best(), d.clock.last());
}

#[test]
fn first_violation_survives_reversal_and_cannot_set_a_best() {
    for (issue, other, reason) in [(Cut, Pit, Invalidation::Cut), (Pit, Cut, Invalidation::Pit)] {
        let mut d = Drive::new();
        d.to(3., 0.);
        d.step(-0.25, 0., issue);
        d.to(4., 0.);
        d.recross(1.);
        d.step(0., 0., other);
        d.second();
        d.finish();
        assert_eq!(d.clock.last().unwrap().invalid, Some(reason));
        assert_eq!(d.clock.best(), None);
        d.second();
        d.finish();
        assert_eq!(d.reports[1].invalid, None);
        assert_eq!(d.clock.best(), Some(d.reports[1]));
    }
}

#[test]
fn validity_at_the_finish_applies_to_both_laps() {
    for at_line in [true, false] {
        let mut d = Drive::new();
        d.second();
        d.to(-1., 4.);
        d.to(-1., 0.);
        d.to(-0.5, 0.);
        d.step(0.25, 0., if at_line { Road } else { Pit });
        d.step(0.25, 0., if at_line { Pit } else { Road });
        d.second();
        d.finish();
        assert_eq!(d.reports.len(), 2);
        assert!(d
            .reports
            .iter()
            .all(|lap| lap.invalid == Some(Invalidation::Pit)));
        assert_eq!(d.clock.best(), None);
    }
}

#[test]
fn faster_valid_lap_replaces_best_and_ties_keep_the_earlier_lap() {
    let mut d = Drive::new();
    d.to(2., 0.);
    for _ in 0..40 {
        d.step(0., 0., Road);
    }
    d.second();
    d.finish();
    assert_eq!(d.clock.best().unwrap().elapsed_ms(), 320);
    for _ in 0..2 {
        d.second();
        d.finish();
    }
    assert_eq!(d.clock.completed(), 3);
    assert_eq!(d.clock.best(), Some(d.reports[1]));
    assert_eq!(d.reports[1].sectors_ms, [40, 80, 100]);
    assert_eq!(d.clock.last(), Some(d.reports[2]));
}

#[test]
fn missing_or_reversed_splits_cannot_create_a_lap() {
    for skip_first in [true, false] {
        let mut d = Drive::new();
        d.to(2., 0.);
        if skip_first {
            d.to(2., 1.);
            d.to(6., 1.); // Miss sector one outside the width of the line.
            d.to(6., 4.);
        } else {
            d.to(6., 0.);
            d.to(6., 3.);
            d.to(2., 3.);
            d.to(2., 4.);
            d.to(6., 4.); // Cross sector two in the wrong direction.
        }
        d.finish();
        assert_eq!(d.clock.completed(), 0);
        assert_eq!(d.clock.last(), None);
        assert_eq!(d.clock.best(), None);
        d.second();
        d.finish();
        assert_eq!(d.reports.len(), 1);
        assert_eq!(d.reports[0].elapsed_ms(), 220);
    }
}

#[test]
fn each_car_keeps_its_own_history_when_only_one_enters_the_pit_lane() {
    let road = server_bots_sim::road::Road::new(
        &[[-1., 0.], [6., 0.], [6., 4.], [-1., 4.], [-1., 0.]],
        3.,
    )
    .unwrap()
    .with_pit(&[[2., 1.1], [3., 1.1]], 0.05)
    .unwrap();
    let mut clocks = [
        LapClock::new(1, gates()).unwrap(),
        LapClock::new(2, gates()).unwrap(),
    ];
    let mut d = Drive::new();
    for (x, y) in [(6., 0.), (6., 4.), (-1., 4.), (-1., 0.), (0., 0.)] {
        while d.pose.center != [x, y] {
            let dx = (x - d.pose.center[0]).clamp(-0.25, 0.25);
            let dy = (y - d.pose.center[1]).clamp(-0.25, 0.25);
            d.step(dx, dy, Road);
            for (i, clock) in clocks.iter_mut().enumerate() {
                let mut car = d.pose;
                car.slot = 1 + i as u8;
                // Keep both centres within the same finite gates.
                car.center[1] += i as f64 * 0.3;
                clock.observe(&car, road.surface(&car).unwrap()).unwrap();
            }
        }
    }
    assert_eq!(clocks[0].best().unwrap().elapsed_ms(), 220);
    assert_eq!(clocks[1].last().unwrap().invalid, Some(Invalidation::Pit));
    assert_eq!(clocks[1].best(), None);
}

#[test]
fn rejected_samples_do_not_change_the_running_lap() {
    let mut d = Drive::new();
    d.to(2., 0.);
    let next = sample(d.pose.tick + 1, [2.25, 0.]);
    for bad in [
        d.pose,
        Sample { slot: 3, ..next },
        Sample {
            tick: next.tick + 1,
            ..next
        },
        Sample {
            center: [2.4, 0.],
            ..next
        },
        Sample {
            yaw_rad: f64::NAN,
            ..next
        },
        Sample {
            wheel_rad: [f64::INFINITY; 4],
            ..next
        },
    ] {
        assert!(d.clock.observe(&bad, Cut).is_err());
    }
    d.second();
    d.finish();
    let lap = d.clock.best().unwrap();
    assert_eq!(lap.invalid, None);
    assert_eq!(lap.elapsed_ms(), 220);
}

#[test]
fn crossing_times_use_sub_tick_positions_and_round_once() {
    for (tick, before, after, ms) in [
        (32, -0.03125, 0.125, 80),   // 80.5 ms
        (130, -0.03125, 0.125, 326), // 325.5 ms
        (64, -0.09375, 0.0625, 162), // 161.5 ms
        (400, -0.0625, 0.1875, 1001),
        (400, -0.125, 0.125, 1001),
        (400, -0.1875, 0.0625, 1002),
        (400, -0.25, 0., 1002), // 1002.5 rounds to the even integer.
        (402, -0.25, 0., 1008),
        (399, -0.25, 0., 1000),
    ] {
        let mut clock = LapClock::new(4, gates()).unwrap();
        clock.observe(&sample(tick, [before, 0.]), Road).unwrap();
        clock.observe(&sample(tick + 1, [after, 0.]), Road).unwrap();
        assert_eq!(clock.start_ms(), Some(ms));
        assert_eq!(clock.completed(), 0);
    }
}

#[test]
fn quarter_turns_preserve_ties_away_from_the_gate_centre() {
    let [a, b, _] = gates();
    for (angle, before, after) in [
        (PI, [4.03125, 4.25], [3.875, 4.25]),
        (-PI, [4.03125, 3.75], [3.875, 3.75]),
        (PI / 2., [4.25, 3.96875], [4.25, 4.125]),
        (-PI / 2., [4.25, 4.03125], [4.25, 3.875]),
        (2. * PI, [3.96875, 3.75], [4.125, 3.75]),
    ] {
        let start = Gate::new([4., 4.], angle, 0.5).unwrap();
        let mut clock = LapClock::new(4, [start, a, b]).unwrap();
        clock.observe(&sample(130, before), Road).unwrap();
        clock.observe(&sample(131, after), Road).unwrap();
        // All five crossings occur at 325.5 ms.
        assert_eq!(clock.start_ms(), Some(326), "heading {angle}");
    }
}

#[test]
fn oblique_centre_crossings_round_ties_and_resolve_both_sides() {
    let [_, b, c] = gates();
    for heading in [1.0, -1.0, 0.43, -0.75] {
        let start = Gate::new([0., 0.], heading, 0.5).unwrap();
        for (tick, tied_ms) in [(33, 84), (35, 88)] {
            // The centre crossing is 2/5 of a tick after the first
            // sample. A small shift in x moves it off the tie.
            let lower = (tick * 5 + 2) / 2;
            for (shift, expected) in [(0., tied_ms), (1e-9, lower), (-1e-9, lower + 1)] {
                let mut clock = LapClock::new(4, [start, b, c]).unwrap();
                let before = sample(tick, [-0.09375 + shift, 0.]);
                let after = sample(tick + 1, [0.140625 + shift, 0.]);
                clock.observe(&before, Road).unwrap();
                clock.observe(&after, Road).unwrap();
                assert_eq!(clock.start_ms(), Some(expected), "heading {heading}");
            }
        }
    }
}

#[test]
fn motion_along_a_line_does_not_start_the_clock() {
    let [a, b, c] = gates();
    let mut clock = LapClock::new(4, [c, a, b]).unwrap();
    for (i, y) in [3.75, 4., 4.25, 4.].into_iter().enumerate() {
        clock.observe(&sample(i as u64, [4., y]), Road).unwrap();
        assert_eq!(clock.start_ms(), None);
    }
}

#[test]
fn invalid_or_ambiguous_gates_are_rejected() {
    assert!(Gate::new([0., 0.], 0., 0.).is_err());
    assert!(Gate::new([0., 0.], f64::NAN, 1.).is_err());
    assert!(Gate::new([f64::INFINITY, 0.], 0., 1.).is_err());
    assert!(LapClock::new(0, gates()).is_err());
    assert!(LapClock::new(25, gates()).is_err());
    let [a, b, _] = gates();
    for gate in [
        a,
        Gate::new([0., 0.], PI / 2., 1.).unwrap(),
        Gate::new([0.25, 0.], 0., 0.5).unwrap(),
    ] {
        assert!(LapClock::new(4, [a, b, gate]).is_err());
    }
}
