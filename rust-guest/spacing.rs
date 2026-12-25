//! Throttle control on a measured approach. This module has no game or network dependencies.
//! Use metres, seconds, metres per second and normalized forward lap positions.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Mode {
    Braking,
    SlowCorner,
    Closing,
    Paired,
    Follow,
    ReturnToLine,
    RaceStart,
}

#[derive(Clone, Copy)]
pub struct Car {
    pub position: f32,
    pub speed: f64,
    pub offset: f32,
}

impl Car {
    /// Signed distance along the circuit. The nearest car can be across the line.
    fn gap(self, other: Self, length: f64) -> f64 {
        let delta = other.position - self.position;
        let signed = if delta > 0.5 {
            delta - 1.
        } else if delta < -0.5 {
            delta + 1.
        } else {
            delta
        };
        f64::from(signed) * length
    }

    /// Check the second car only when we approach a slower car on our path.
    fn alongside(
        self,
        lead: Self,
        gap: f64,
        length: f64,
        mut others: impl Iterator<Item = Self>,
    ) -> bool {
        let range = 5.0..=self.speed * 0.34;
        range.contains(&gap)
            && others.any(|peer| {
                let ahead = self.gap(peer, length);
                peer.valid()
                    && peer.speed > lead.speed
                    && range.contains(&ahead)
                    && (ahead - gap).abs() < 5.
                    && (2.0..=6.0).contains(&(lead.offset - peer.offset).abs())
            })
    }

    fn valid(self) -> bool {
        (0.0..=1.0).contains(&self.position)
            && (0.0..=120.0).contains(&self.speed)
            && self.offset.is_finite()
    }
}

#[derive(Clone, Copy)]
pub struct Window {
    pub start: f32,
    pub end: f32,
    pub mode: Mode,
}

impl Window {
    pub fn contains(self, position: f32) -> bool {
        if self.mode == Mode::RaceStart {
            return (0.0..=1.0).contains(&position)
                && (position >= self.start || position < self.end);
        }
        self.start >= 0. && self.end <= 1. && position >= self.start && position < self.end
    }
}

pub const COUNT: usize = 8;
pub type Windows = [[f32; 3]; COUNT];
pub const START: f32 = 4.;
pub const CLOSING: f32 = 5.;
pub const PAIRED: f32 = 6.;
pub const FOLLOW: f32 = 7.;

// The first row can straddle the line. Consume the permission on the first
// exit. Reverse travel and the next lap must not enable it again.
pub fn select_after_green(windows: &Windows, position: f32, armed: &mut u8) -> Option<Window> {
    if *armed != 0 {
        let [start, end, kind] = windows[0];
        let window = Window {
            start,
            end,
            mode: Mode::RaceStart,
        };
        if kind == START && window.contains(position) {
            return Some(window);
        }
        *armed = 0;
    }
    select(windows, position)
}

pub fn select(windows: &Windows, position: f32) -> Option<Window> {
    for &[start, end, kind] in windows {
        if kind == START {
            continue;
        }
        if end == 0. || position < start {
            break;
        }
        if position < end {
            let mode = if kind == 1. {
                Mode::Braking
            } else if kind == 2. {
                Mode::ReturnToLine
            } else if kind == 3. {
                Mode::SlowCorner
            } else if kind == CLOSING {
                Mode::Closing
            } else if kind == PAIRED {
                Mode::Paired
            } else if kind == FOLLOW {
                Mode::Follow
            } else {
                return None;
            };
            return Some(Window { start, end, mode });
        }
    }
    None
}

/// Track one car in one section. The host clears all entries when the roster
/// or the race phase changes. The target is only a key for comparison.
#[derive(Clone, Copy, Default)]
#[repr(C)]
pub struct Follow {
    target: u64,
    start: f32,
    steps: u32,
}

impl Follow {
    pub const NEW: Self = Self {
        target: 0,
        start: 0.,
        steps: 0,
    };

    pub fn observe(
        &mut self,
        zone: Window,
        length: f64,
        car: Car,
        others: impl Iterator<Item = (u64, Car)>,
    ) -> Option<Car> {
        let previous = core::mem::take(self);
        if zone.mode != Mode::Follow
            || !zone.contains(car.position)
            || !car.valid()
            || car.speed <= 45.
            || !(500.0..=50000.0).contains(&length)
        {
            return None;
        }
        let mut nearest = car.speed * 0.23;
        let mut lead = None;
        for (key, peer) in others {
            if key == 0 || !peer.valid() || (peer.offset - car.offset).abs() >= 1.9 {
                continue;
            }
            let gap = car.gap(peer, length);
            if (1.0..nearest).contains(&gap) {
                nearest = gap;
                lead = Some((key, peer));
            }
        }
        let (target, peer) = lead?;
        self.target = target;
        self.start = zone.start;
        self.steps = if previous.target == target && previous.start == zone.start {
            previous.steps.saturating_add(1)
        } else {
            1
        };
        // At 400 Hz, 200 consecutive observations cover half a second.
        (self.steps >= 200).then_some(peer)
    }
}

#[derive(Clone, Copy, Default)]
#[repr(transparent)]
pub struct Lift(f32);

impl Lift {
    pub const NEW: Self = Self(0.);
    const STEP: f32 = 0.005;

    pub fn reducing(self) -> bool {
        self.0 > 0.
    }
    pub fn reset(&mut self) {
        *self = Self::NEW;
    }

    /// Outside the section, remove the remaining reduction at the same rate.
    /// If the driver closes the throttle, do not limit the next acceleration.
    pub fn release(&mut self, input: f32) -> f32 {
        if input == 0. || !(0.0..=1.0).contains(&input) {
            self.reset();
            return input;
        }
        self.0 = (self.0 - Self::STEP).max(0.);
        // Subtraction in f32 can leave a small remainder after 200 steps.
        if self.0 < 0.000001 {
            self.reset();
        }
        input.min(1. - self.0)
    }

    /// Call once per 400 Hz step. The caller must disable this control
    /// during formation, on pit entry, on pit exit and with an old roster.
    pub fn limit(
        &mut self,
        window: Option<Window>,
        length: f64,
        car: Car,
        others: impl Iterator<Item = Car> + Clone,
        input: f32,
    ) -> f32 {
        let Some(zone) = window.filter(|w| w.contains(car.position)) else {
            self.reset();
            return input;
        };
        if !car.valid() || !(0.0..=1.0).contains(&input) || !(500.0..=50000.0).contains(&length) {
            self.reset();
            return input;
        }
        let mut demand = 0.0_f64;
        let merge = zone.mode == Mode::ReturnToLine;
        let (threshold, horizon, seconds) = match zone.mode {
            // Only a confirmed lead car can use the slow corner control.
            Mode::Follow => return self.release(input),
            Mode::RaceStart => (20., 34., 0.34),
            Mode::SlowCorner => (45., 34., 0.46),
            Mode::Braking | Mode::Closing | Mode::Paired | Mode::ReturnToLine => (45., 22., 0.23),
        };
        if car.speed > threshold && (!merge || car.offset.abs() <= 1.5) {
            for other in others.clone() {
                if !other.valid() {
                    continue;
                }
                let gap = car.gap(other, length);
                if merge && gap < 0. && -gap < car.speed * 0.25 {
                    demand = 0.;
                    break;
                }
                if !(1.0..horizon).contains(&gap) {
                    continue;
                }
                let closing = car.speed - other.speed;
                if matches!(zone.mode, Mode::Closing | Mode::Paired) {
                    if closing <= 0. || (car.offset - other.offset).abs() >= 1.9 {
                        continue;
                    }
                    // Leave space for the pass even if the projected gap is large.
                    if zone.mode == Mode::Paired
                        && car.alongside(other, gap, length, others.clone())
                    {
                        demand = demand.max(((0.30 * car.speed - gap) / 6.).clamp(0., 1.));
                    }
                    if gap - 5. * closing >= 5. {
                        continue;
                    }
                }
                let desired = seconds * car.speed;
                if merge && (other.offset.abs() < 2.5 || closing >= 0. || gap > desired) {
                    continue;
                }
                let error = desired - gap + 1.35 * closing.clamp(-6., 6.);
                demand = demand.max((error / 6.).clamp(0., 1.));
            }
        }
        let fade = if zone.mode == Mode::RaceStart && car.position >= zone.start {
            1.
        } else {
            ((zone.end - car.position) / 0.003).clamp(0., 1.)
        };
        self.0 = (demand as f32 * fade)
            .max(self.0 - Self::STEP)
            .min(self.0 + Self::STEP);
        input.min(1. - self.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn car(metres: f32, speed: f64, offset: f32) -> Car {
        Car {
            position: 0.5 + metres / 5000.,
            speed,
            offset,
        }
    }
    fn window(mode: Mode) -> Option<Window> {
        Some(Window {
            start: 0.47,
            end: 0.53,
            mode,
        })
    }
    #[test]
    fn follow_the_same_nearest_car_for_200_steps() {
        let mut state = Follow::NEW;
        let zone = window(Mode::Follow).unwrap();
        let own = car(0., 50., 0.);
        let left = (7, car(3., 48., 1.9));
        let near = (8, car(8., 49., 0.));
        let far = (4, car(10., 47., 0.));
        for step in 1..=201 {
            let others = if step % 2 == 0 {
                [left, far, near]
            } else {
                [near, left, far]
            };
            let peer = state.observe(zone, 5000., own, others.into_iter());
            assert_eq!(peer.map(|c| c.speed), (step >= 200).then_some(49.));
        }
        for other in [far, near] {
            assert!(state
                .observe(zone, 5000., own, [other].into_iter())
                .is_none());
            assert_eq!(state.steps, 1);
        }
    }

    #[test]
    fn interrupt_following_when_a_measurement_is_missing_or_out_of_range() {
        let zone = window(Mode::Follow).unwrap();
        let own = car(0., 50., 0.);
        let lead = car(8., 50., 0.);
        for (driver, peer) in [
            (car(0., 45., 0.), Some(lead)),
            (own, None),
            (own, Some(car(0.5, 48., 0.))),
            (own, Some(car(-4., 48., 0.))),
            (own, Some(car(11.6, 48., 0.))),
            (own, Some(car(8., 48., -1.9))),
            (own, Some(car(8., 48., f32::NAN))),
            (own, Some(car(8., f64::NAN, 0.))),
        ] {
            let mut state = Follow {
                start: zone.start,
                target: 8,
                steps: 199,
            };
            assert!(state
                .observe(zone, 5000., driver, peer.map(|p| (8, p)).into_iter())
                .is_none());
            assert_eq!(state.steps, 0);
            assert!(state
                .observe(zone, 5000., own, [(8, lead)].into_iter())
                .is_none());
            assert_eq!(state.steps, 1);
        }
    }

    #[test]
    fn do_not_carry_the_follow_count_into_the_next_section() {
        let zone = window(Mode::Follow).unwrap();
        let mut state = Follow {
            start: 0.44,
            target: 7,
            steps: 199,
        };
        let own = car(0., 50., 0.);
        let lead = car(8., 50., 0.);
        assert!(state
            .observe(zone, 5000., own, [(7, lead)].into_iter())
            .is_none());
        assert_eq!(state.steps, 1);
        assert_eq!(once(Mode::Follow, &[lead]), 1.);
    }

    fn once(mode: Mode, others: &[Car]) -> f32 {
        let mut lift = Lift::NEW;
        lift.limit(
            window(mode),
            5000.,
            car(0., 52., 0.),
            others.iter().copied(),
            1.,
        )
    }
    #[test]
    fn paired_cars_leave_room_for_the_pass() {
        let a = car(13., 51., 0.);
        let b = car(10., 52., 3.);
        assert_eq!(once(Mode::Closing, &[a, b]), 1.);
        assert!(once(Mode::Paired, &[a, b]) < 1.);
        assert_eq!(once(Mode::Paired, &[a, b]), once(Mode::Paired, &[b, a]));
        assert_eq!(once(Mode::Paired, &[a]), 1.);
        assert_eq!(once(Mode::Paired, &[a, car(10., 51., 3.)]), 1.);
        assert_eq!(once(Mode::Paired, &[a, car(10., 53., 7.)]), 1.);
        assert_eq!(once(Mode::Paired, &[a, car(-1., 53., 3.)]), 1.);
        assert_eq!(once(Mode::Paired, &[a, car(7., 53., 3.)]), 1.);
        assert_eq!(once(Mode::Paired, &[a, car(10., f64::NAN, 3.)]), 1.);
        assert_eq!(
            once(Mode::Paired, &[car(13., 52., 0.), car(10., 53., 3.)]),
            1.
        );
        let single = car(13., 50., 0.);
        assert_eq!(
            once(Mode::Paired, &[single]),
            once(Mode::Closing, &[single])
        );
    }

    #[test]
    fn release_the_extra_limit_after_a_pass() {
        let mut lift = Lift::NEW;
        let a = car(13., 51., 0.);
        let b = car(10., 52., 3.);
        let mut apply = |peers: &[Car], input| {
            lift.limit(
                window(Mode::Paired),
                5000.,
                car(0., 52., 0.),
                peers.iter().copied(),
                input,
            )
        };
        for _ in 0..100 {
            assert_eq!(apply(&[a, b], 0.2), 0.2);
        }
        let capped = apply(&[a, b], 1.);
        assert!((capped - (1. - (0.30 * 52. - 13.) / 6.)).abs() < 0.0001);
        assert!(apply(&[a], 1.) > capped);
        for _ in 0..100 {
            apply(&[a], 1.);
        }
        assert_eq!(apply(&[a], 1.), 1.);
    }
    #[test]
    fn closing_section_checks_the_path_and_the_speed_of_the_other_car() {
        let mut windows = [[0.; 3]; COUNT];
        windows[0] = [0.30, 0.32, CLOSING];
        assert_eq!(select(&windows, 0.30).unwrap().mode, Mode::Closing);
        assert!(select(&windows, 0.32).is_none());
        for (gap, speed, offset, reduce) in [
            (13., 50., 0., true),
            (13., 50., 1.9, false),
            (13., 50., -1.9, false),
            (13., 51., 0., false),
            (4., 52., 0., false),
            (5., 53., 0., false),
            (-5., 40., 0., false),
        ] {
            let peer = car(gap, speed, offset);
            assert_eq!(once(Mode::Closing, &[peer]) < 1., reduce);
        }
        let ahead = car(13., 50., 0.);
        let beside = car(8., 49., 3.);
        for peers in [[ahead, beside], [beside, ahead]] {
            assert_eq!(once(Mode::Closing, &peers), 0.995);
        }
        assert_eq!(once(Mode::Braking, &[beside]), 0.995);
    }

    #[test]
    fn closing_releases_the_limit_when_the_other_car_moves_away() {
        // A fraction of 1/128 on this circuit gives an exact 10 m gap.
        let mut lift = Lift::NEW;
        let mut apply = |speed, offset, request| {
            let other = Car {
                position: 0.5 + 1. / 128.,
                speed,
                offset,
            };
            lift.limit(
                window(Mode::Closing),
                1280.,
                car(0., 52., 0.),
                [other].into_iter(),
                request,
            )
        };
        assert_eq!(apply(51., 0., 1.), 1.); // Exactly 5 m after 5 s.
        assert_eq!(apply(50., 0., 1.), 0.995);
        assert_eq!(apply(50., 0., 1.), 0.99);
        assert_eq!(apply(50., 2., 1.), 0.995);
        assert_eq!(apply(52., 0., 1.), 1.);
        assert_eq!(apply(50., 0., 0.2), 0.2);
    }

    #[test]
    fn use_the_start_section_once_and_keep_later_sections() {
        let mut table = [[0.; 3]; COUNT];
        table[0] = [0.94, 0.055, START];
        table[1] = [0.35, 0.40, 1.];
        let mut armed = 1;
        for u in [0.94, 0.99999, 1., 0., 0.054] {
            assert_eq!(
                select_after_green(&table, u, &mut armed).unwrap().mode,
                Mode::RaceStart
            );
        }
        for u in [0.055, 0.054, 0.95, 0., 0.04] {
            assert!(select_after_green(&table, u, &mut armed).is_none());
        }
        assert_eq!(
            select_after_green(&table, 0.366, &mut armed).unwrap().mode,
            Mode::Braking
        );
        for u in [0.4, -0.001, 1.01, f32::NAN] {
            let mut armed = 1;
            assert!(select_after_green(&table, u, &mut armed).is_none());
            assert_eq!(armed, 0);
        }
    }

    #[test]
    fn use_the_lower_speed_threshold_only_at_the_race_start() {
        let zone = Some(Window {
            start: 0.94,
            end: 0.055,
            mode: Mode::RaceStart,
        });
        let mut control = Lift::NEW;
        let mut apply = |u: f32, speed: f64, gap: f32| {
            let us = Car {
                position: u,
                speed,
                offset: 0.,
            };
            let other = Car {
                position: (u + gap / 5000.) % 1.,
                ..us
            };
            control.limit(zone, 5000., us, [other].into_iter(), 1.)
        };
        assert_eq!(apply(0.99, 20., 4.), 1.);
        assert_eq!(apply(0.99, 30., 11.), 1.);
        assert!(apply(0.9999, 30., 10.) < 1.);
        let at_line = apply(1., 30., 5.);
        assert!(at_line < 0.995);
        assert!(apply(0., 30., 5.) < at_line);
        assert_eq!(apply(0.055, 30., 5.), 1.);
    }

    #[test]
    fn reserve_more_space_only_on_the_approach_to_a_slow_corner() {
        let ahead = car(21., 52., 0.);
        assert_eq!(once(Mode::Braking, &[ahead]), 1.);
        assert!(once(Mode::SlowCorner, &[ahead]) < 1.);
        // At 52 m/s the target gap is 23.92 m.
        assert!(once(Mode::SlowCorner, &[car(23., 52., 0.)]) < 1.);
        assert_eq!(once(Mode::SlowCorner, &[car(24., 52., 0.)]), 1.);
        assert!(once(Mode::SlowCorner, &[car(31., 46., 0.)]) < 1.);
        assert_eq!(once(Mode::SlowCorner, &[car(35., 46., 0.)]), 1.);
        assert_eq!(once(Mode::SlowCorner, &[car(-5., 52., 0.)]), 1.);
    }

    #[test]
    fn keep_the_speed_threshold_and_the_driver_request_at_slow_corners() {
        let mut lift = Lift::NEW;
        let mut apply = |speed, request| {
            lift.limit(
                window(Mode::SlowCorner),
                5000.,
                car(0., speed, 0.),
                [car(8., 44., 0.)].into_iter(),
                request,
            )
        };
        assert_eq!(apply(45., 1.), 1.);
        assert_eq!(apply(55., 1.), 0.995);
        assert_eq!(apply(55., 0.25), 0.25);
        assert_eq!(apply(55., 0.), 0.);
        assert_eq!(lift.release(0.), 0.);
        assert!(!lift.reducing());
    }

    #[test]
    fn let_the_faster_driver_pass() {
        assert!(once(Mode::ReturnToLine, &[car(5., 53., -4.)]) < 1.);
        for a in [
            car(5., 51., -4.),
            car(5., 52., -4.),
            car(5., 53., 0.),
            car(-2., 55., -4.),
            car(15., 53., 5.),
        ] {
            assert_eq!(once(Mode::ReturnToLine, &[a]), 1.);
        }
    }
    #[test]
    fn include_a_car_behind_across_the_finish_line() {
        let zone = Some(Window {
            start: 0.,
            end: 0.02,
            mode: Mode::ReturnToLine,
        });
        let us = Car {
            position: 0.001,
            ..car(0., 52., 0.)
        };
        let front = Car {
            position: 0.002,
            ..car(0., 53., 3.)
        };
        let rear = Car {
            position: 0.9998,
            ..car(0., 51., 0.)
        };
        let apply = |cars: &[Car]| Lift::default().limit(zone, 5000., us, cars.iter().copied(), 1.);
        assert!(apply(&[front]) < 1.);
        assert_eq!(apply(&[front, rear]), 1.);
        assert_eq!(apply(&[rear, front]), 1.);
    }

    #[test]
    fn include_a_car_ahead_across_the_finish_line() {
        let zone = Some(Window {
            start: 0.98,
            end: 1.,
            mode: Mode::Braking,
        });
        let us = Car {
            position: 0.999,
            ..car(0., 52., 0.)
        };
        let front = Car {
            position: 0.0002,
            ..car(0., 51., 0.)
        };
        let apply = |other| Lift::default().limit(zone, 5000., us, [other].into_iter(), 1.);
        assert!(apply(front) < 1.);
        assert_eq!(
            apply(Car {
                position: 0.01,
                ..front
            }),
            1.
        );
    }

    #[test]
    fn allow_space_behind_in_either_order() {
        let front = car(4., 53., 3.);
        let rear = car(-6., 51., 1.);
        for cars in [[front, rear], [rear, front]] {
            assert_eq!(once(Mode::ReturnToLine, &cars), 1.);
            assert!(once(Mode::Braking, &cars) < 1.);
        }
    }
    #[test]
    fn obey_the_original_throttle_and_limit_the_rate() {
        let mut c = Lift::NEW;
        let mut previous = 1.;
        for i in 0..600 {
            let front = car(if i < 300 { 6. } else { 23. }, 49., 1.);
            let new = c.limit(
                window(Mode::Braking),
                5000.,
                car(0., 53., 0.),
                [front].into_iter(),
                1.,
            );
            assert!((new - previous).abs() <= 0.005001);
            if i == 250 {
                assert_eq!(new, 0.);
            }
            previous = new;
        }
        assert_eq!(previous, 1.);
        assert_eq!(
            c.limit(
                window(Mode::Braking),
                5000.,
                car(0., 53., 0.),
                [car(7., 47., 1.)].into_iter(),
                0.2
            ),
            0.2
        );
    }
    #[test]
    fn release_a_full_reduction_in_half_a_second() {
        let mut lift = Lift(1.);
        for i in 1..=200 {
            let input: f32 = if (40..100).contains(&i) { 0.1 } else { 1. };
            let expected = input.min(i as f32 * Lift::STEP);
            assert!((lift.release(input) - expected).abs() < 0.000001);
            assert_eq!(lift.reducing(), i < 200);
        }
        let mut invalid = Lift(1.);
        assert!(invalid.release(f32::NAN).is_nan());
        assert!(!invalid.reducing());
    }
    #[test]
    fn a_closed_throttle_ends_the_release() {
        let mut lift = Lift(0.75);
        assert!(lift.release(1.) < 0.26);
        assert_eq!(lift.release(0.), 0.);
        assert!(!lift.reducing());
        assert_eq!(lift.release(1.), 1.);
    }
    #[test]
    fn reset_when_disabled_and_ignore_invalid_data() {
        let mut c = Lift::NEW;
        let mut apply = |w, us, them| c.limit(w, 5000., us, [them].into_iter(), 1.);
        let us = car(0., 52., 0.);
        let them = car(7., 50., 1.);
        let w = window(Mode::Braking);
        for _ in 0..32 {
            assert!(apply(w, us, them) < 1.);
        }
        assert_eq!(apply(None, us, them), 1.);
        assert_eq!(apply(w, us, car(5., f64::NAN, 1.)), 1.);
        assert_eq!(apply(w, car(f32::NAN, 52., 0.), them), 1.);
        assert_eq!(apply(w, car(0., 25., 0.), them), 1.);
        assert_eq!(apply(w, car(0., 52., f32::NAN), them), 1.);
        assert_eq!(apply(w, car(-400., 52., 0.), them), 1.);
        assert_eq!(apply(w, us, us), 1.);
    }
}
