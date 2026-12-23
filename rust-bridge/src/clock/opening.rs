//! Measure the short race segment when all grid places are past the line.
//! Keep the normal clock for any grid that can cross the line in formation.
use super::{Clock, Sample};
use crate::schedule::{relative, Formation, Session};

pub(super) const PARTIAL: u32 = 7;

#[derive(Default)]
pub(crate) struct Opening {
    enabled: bool,
    before: Option<(u64, f64)>,
}

fn in_first_sector(position: f64, gates: [f64; 3]) -> bool {
    (0.0..=1.).contains(&position)
        && (position > gates[2] || (position < gates[0] && (position > 0. || gates[2] < 1.)))
}

impl Opening {
    pub(crate) fn for_grid(slots: &[f64], gates: [f64; 3]) -> Self {
        Self {
            enabled: slots.len() == 25 && slots.iter().all(|&p| in_first_sector(p, gates)),
            before: None,
        }
    }

    pub(crate) fn observe(
        &mut self,
        clock: &mut Clock,
        sample: Sample,
        session: &Session,
        placed: bool,
        formation: Option<Formation>,
    ) {
        if !self.enabled {
            return;
        }
        if !placed
            || clock.count != 0
            || clock.completed != 0
            || !in_first_sector(sample.position, clock.gates)
        {
            self.enabled = false;
            return;
        }
        let schedule = &session.schedule;
        let before = self.before.take();
        if session.valid == 0 || schedule.kind != 10 || schedule.present & 63 != 63 {
            return;
        }
        let green = schedule.bounds[3];
        let since = relative(sample.time, green);
        if since < 0. {
            if schedule.phase(sample.time) == 3
                && formation.is_some_and(|f| (f.mode, f.command) == (6, 2))
            {
                self.before = Some((session.epoch, green));
            }
            return;
        }
        self.enabled = false;
        let prev = clock.previous;
        // The finish can precede the position wrap. Compare distance from
        // the line so that both observations use the same direction.
        let distance = |p: f64| (p - clock.gates[2]).rem_euclid(1.0);
        // Require observations on both sides of the same server signal.
        // Never start from a late join, a gap, a reset or an estimated line.
        if before != Some((session.epoch, green))
            || schedule.phase(sample.time) != 4
            || !formation.is_some_and(|f| matches!((f.mode, f.command), (6, 2) | (1, 2)))
            || clock.has_previous == 0
            || sample.serial.checked_sub(prev.serial) != Some(4)
            || (sample.time - prev.time - 10.).abs() > 0.001
            || !(0.0..10.).contains(&since)
            || relative(prev.time, green) >= 0.
            || !in_first_sector(prev.position, clock.gates)
            || distance(sample.position) <= distance(prev.position)
        {
            return;
        }
        // The clock will wait for all three physical crossings. A cut or a
        // pit sample can still replace PARTIAL. Only the next lap is eligible.
        clock.count = 1;
        clock.stamps[0] = (sample.time - since).ceil() as i64;
        clock.reason = PARTIAL;
        clock.first_issue = Sample {
            reason: PARTIAL,
            ..sample
        };
        clock.first_invalid = Sample::default();
    }
}

impl Clock {
    pub(crate) fn partial_lap(&self) -> bool {
        self.count != 0 && self.first_issue.reason == PARTIAL
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        clock::{Crossing, ELIGIBLE, OUTSIDE},
        schedule::Schedule,
        submission::Times,
    };

    const GATES: [f64; 3] = [0.3, 0.7, 0.99];
    fn session(green: f64) -> Session {
        let mut s = Session::default();
        s.update(Schedule {
            bounds: [
                green - 900.,
                green - 700.,
                green - 600.,
                green,
                green + 5000.,
                green + 8000.,
                0.,
            ],
            kind: 10,
            present: 63,
            index: 0,
        });
        s
    }
    fn step(i: u64) -> Sample {
        Sample {
            serial: 4 * i,
            position: ((i + 10) % 100) as f64 / 100.,
            time: 1000. + 10. * i as f64,
            reason: ELIGIBLE,
            gap_ms: 0.,
        }
    }
    fn close() -> Formation {
        let mut f = Formation::default();
        (f.mode, f.command) = (6, 2);
        f
    }
    fn ready(s: &Session) -> (Opening, Clock) {
        let mut opening = Opening::for_grid(&[0.995; 25], GATES);
        let mut clock = Clock::new(GATES, 100.).unwrap();
        opening.observe(&mut clock, step(0), s, true, Some(close()));
        assert_eq!(clock.observe(step(0), &mut [Crossing::default(); 3]), 0);
        (opening, clock)
    }

    #[test]
    fn count_the_opening_once_and_keep_the_first_full_lap() {
        for cut in [false, true] {
            let s = session(1005.25);
            let (mut op, mut clock) = ready(&s);
            let mut times = Times::default();
            let mut frames = Vec::new();
            for i in 1..=189 {
                let mut sample = step(i);
                if cut && i == 33 {
                    sample.reason = OUTSIDE;
                }
                op.observe(&mut clock, sample, &s, true, Some(close()));
                let mut events = [Crossing::default(); 3];
                let n = clock.observe(sample, &mut events);
                for &c in &events[..n] {
                    times.clock_crossing(&s, c, clock.lap_start(), &mut frames);
                    if c.sector == 2 && times.laps == 1 {
                        assert_eq!(c.splits, [194, 400, 290]);
                        assert_eq!(c.reason, if cut { OUTSIDE } else { PARTIAL });
                        assert_eq!(times.eligible, 0);
                        assert_eq!(frames.len(), 57);
                        assert_eq!(frames[54], if cut { 1 } else { 2 });
                        assert_eq!(clock.lap_start(), Some(c.stamp));
                        assert!(!clock.partial_lap());
                    }
                }
            }
            assert_eq!((times.sectors, times.laps, times.eligible), (6, 2, 1));
            assert_eq!(times.last, Some(1000));
            assert_eq!(frames.len(), 114);
            assert_eq!(frames[111], 0);
        }
    }

    #[test]
    fn measure_forward_motion_on_both_sides_of_the_position_wrap() {
        let s = session(1005.);
        for (a, b, expected) in [
            (0.9960, 0.9961, true),
            (0.9961, 0.9960, false),
            (0.99999, 0.00001, true),
            (0.00001, 0.99999, false),
            (0.00001, 0.00002, true),
            (0.00002, 0.00001, false),
            (1., 0., false),
            (0., 1., false),
        ] {
            let mut clock = Clock::new(GATES, 7000.).unwrap();
            let mut op = Opening::for_grid(&[0.995; 25], GATES);
            for (i, position) in [(0, a), (1, b)] {
                let sample = Sample {
                    position,
                    ..step(i)
                };
                op.observe(&mut clock, sample, &s, true, Some(close()));
                let n = clock.observe(sample, &mut [Crossing::default(); 3]);
                assert_eq!(n, 0);
            }
            assert_eq!(clock.partial_lap(), expected, "{a} to {b}");
            assert_eq!(clock.lap_start(), expected.then_some(1005));
        }
    }

    #[test]
    fn require_the_whole_grid_to_be_in_sector_one() {
        let mut slots = [0.01; 25];
        slots[24] = 1.;
        slots[23] = 0.;
        assert!(Opening::for_grid(&slots, GATES).enabled);
        for bad in [0.8, 0.3, 0.99, f64::NAN, -0.1, 1.1] {
            slots[12] = bad;
            assert!(!Opening::for_grid(&slots, GATES).enabled);
        }
        assert!(!Opening::for_grid(&[0.01; 24], GATES).enabled);
        assert!(!Opening::for_grid(&[0.; 25], [0.3, 0.7, 1.]).enabled);
    }

    #[test]
    fn require_the_same_grid_signal_and_adjacent_samples() {
        for k in 0..14 {
            let mut s = session(1005.);
            let (mut op, mut clock) = ready(&s);
            let mut b = step(1);
            match k {
                0 => s.valid = 0,
                1 => s.schedule.kind = 4,
                2 => s.schedule.bounds[3] += 1.,
                3 => s.epoch += 1,
                4 => b.serial += 4,
                5 => b.time += 1.,
                6 => b.position = step(0).position,
                7 => b.position = 0.35,
                8 => clock.count = 1,
                9 => clock.completed = 1,
                10 => op = Opening::for_grid(&[0.02; 25], GATES),
                11 => s.schedule.present = 15,
                _ => (),
            }
            op.observe(&mut clock, b, &s, k != 12, (k != 13).then(close));
            assert!(!clock.partial_lap(), "{k}");
        }
    }

    #[test]
    fn require_close_formation_before_green_and_handle_clock_wrap() {
        for mode in [1, 5, 6] {
            let s = session(2.);
            let mut op = Opening::for_grid(&[0.995; 25], GATES);
            let mut clock = Clock::new(GATES, 100.).unwrap();
            for i in 0..2 {
                let mut sample = step(i);
                sample.time += 4_294_967_296. - 1005.;
                let mut f = close();
                f.mode = mode;
                op.observe(&mut clock, sample, &s, true, Some(f));
                clock.observe(sample, &mut [Crossing::default(); 3]);
            }
            assert_eq!(clock.lap_start(), (mode == 6).then_some(4_294_967_298));
        }
    }
}
