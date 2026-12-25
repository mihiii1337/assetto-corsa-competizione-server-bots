//! Share the formation pace with drivers in other controllers. Use only
//! the grid geometry, the caller's clock and the observed motion.
use super::{Body, Circuit, Lane, Sample, TrafficStep, ROW_M, TARGET_KMH};
use crate::{
    driver::RowPartner,
    dynamics::{State, HZ},
    field::MAX_CARS,
    guidance::project_near,
};

const SPEED: f64 = TARGET_KMH / 3.6;
const PREVIEW_M: usize = 600;
const ROW_TOLERANCE_M: f64 = 2.;
const SPEED_NOISE_MPS: f64 = 0.05;
pub(super) const HARD_BRAKING_MPS2: f64 = 20.;

fn following_speed(car: &Body, heading: f64) -> Option<f64> {
    let (sin, cos) = heading.sin_cos();
    let forward = car.velocity[0] * cos + car.velocity[1] * sin;
    ((car.yaw - heading).cos() > 0.98
        && forward > SPEED_NOISE_MPS
        && (car.velocity[1] * cos - car.velocity[0] * sin).abs() < forward.min(1.))
    .then_some(forward)
}

struct SpeedReport {
    speed: f64,
    age: u32,
    hard_braking: bool,
    entry_turn: super::EntryTurn,
}

struct Partner {
    number: u16,
    slot: usize, // zero-based
    last_speed: Option<SpeedReport>,
    recent_speed: Option<f64>,
    missing_steps: u32,
}

impl Partner {
    // Projected steps repeat the last velocity. They do not show that
    // braking has ended. Use the interval between actual measurements.
    fn report(&mut self, index: usize, speed: f64, step: TrafficStep<'_>) -> Report {
        let entry_turn = match step {
            TrafficStep::Relay(_, turns) => turns[index],
            _ => super::EntryTurn::default(),
        };
        let slowing = match step {
            TrafficStep::Measured(_) | TrafficStep::Relay(_, _) => {
                let (drop, steps) = self
                    .last_speed
                    .as_ref()
                    .map_or((0., 1), |last| (last.speed - speed, last.age + 1));
                self.last_speed = Some(SpeedReport {
                    speed,
                    age: 0,
                    entry_turn,
                    hard_braking: drop > HARD_BRAKING_MPS2 * f64::from(steps) / f64::from(HZ),
                });
                // Keep the immediate response to a measured drop. Only
                // strong deceleration justifies it on projected steps.
                drop > SPEED_NOISE_MPS
            }
            TrafficStep::Projected | TrafficStep::Racing(_) => {
                if let Some(last) = &mut self.last_speed {
                    last.age += 1;
                    if last.age >= HZ / 10 {
                        self.last_speed = None;
                    }
                }
                self.last_speed.as_ref().is_some_and(|m| m.hard_braking)
            }
        };
        Report {
            index,
            slowing,
            measured: !matches!(step, TrafficStep::Projected),
            entry_turn,
            recent_turn: self.recent_turn(),
            straight_projection: matches!(step, TrafficStep::Projected)
                && self
                    .last_speed
                    .as_ref()
                    .is_some_and(|m| m.entry_turn.rate_rps == 0. && !m.hard_braking),
        }
    }

    // Use only the angle lost before the report arrived. A projected
    // step does not confirm that the car continues to turn.
    fn missed_turn_rad(&self) -> f64 {
        self.recent_turn()
            .map_or(0., |turn| turn.rate_rps * turn.age_s)
    }

    fn recent_turn(&self) -> Option<super::EntryTurn> {
        let last = self.last_speed.as_ref()?;
        let turn = last.entry_turn;
        if turn.age_s < 1. / f64::from(HZ)
            || turn.age_s > 0.07
            || turn.age_s >= f64::from(HZ / 10 - last.age) / f64::from(HZ)
        {
            return None;
        }
        Some(turn)
    }

    // Do not act on an absent car. Keep only the speed reference for up
    // to 10 ms so that we can compare it with the next measured speed.
    fn miss_step(&mut self) {
        self.last_speed = None;
        self.missing_steps = self.missing_steps.saturating_add(1);
        if self.missing_steps > HZ / 100 {
            self.recent_speed = None;
        }
    }

    // The local driver's braking can hide a decrease in relative speed.
    // Track the other car by number. Use speed magnitude so a turn alone
    // does not look like braking. Allow 0.05 m/s of measurement noise
    // and let the reference fall by 0.5 m/s per second.
    fn holds_speed(&mut self, speed: f64) -> bool {
        let missing = std::mem::take(&mut self.missing_steps);
        let previous = self.recent_speed.replace(speed);
        let Some(previous) = previous else {
            return false;
        };
        let dt = (1. + f64::from(missing)) / f64::from(HZ);
        let reference = speed.max(previous - 0.5 * dt);
        self.recent_speed = Some(reference);
        speed + SPEED_NOISE_MPS >= reference
    }
}

#[derive(Clone, Copy)]
pub(super) struct Report {
    pub index: usize,
    pub slowing: bool,
    pub measured: bool,
    pub entry_turn: super::EntryTurn,
    // A projected step can use the direction and delay of the last
    // measurement to check clearance. It cannot confirm a new turn.
    pub recent_turn: Option<super::EntryTurn>,
    pub straight_projection: bool,
}

pub(super) struct Schedule {
    pub(super) layout: super::GridLayout,
    pub(super) green: Option<u64>,
    launch_steps: u32,
    pole_m: f64,
    signal_m: f64,
    lap_m: f64,
    local: [bool; MAX_CARS],
    partners: Vec<Partner>,
    reports: [Option<Report>; MAX_CARS],
    observed: [Option<RowPartner>; MAX_CARS],
    active: [bool; MAX_CARS],
    reserve: Vec<f64>,
    segments: [Vec<Segment>; 2],
}

#[derive(Clone, Copy)]
struct Segment {
    length: f64,
    speed: f64,
}

impl Schedule {
    pub(super) fn new(
        green: Option<u64>,
        circuit: Circuit,
        cars: &[Sample],
        lanes: &[Lane; 2],
        short_m: Option<f64>,
        short_signal_m: f64,
    ) -> Self {
        let mut signal_m = circuit.shift_at_m - circuit.lap_m;
        if short_m.is_some() {
            signal_m += short_signal_m;
        }
        let mut local = [false; MAX_CARS];
        for car in cars {
            local[usize::from(car.slot - 1)] = true;
        }
        // Sample each lane once. All rows use the same samples, with a
        // whole-metre offset for the distance from the front row.
        // A short formation uses the same launch as a full grid. Keep
        // the partner checks, but omit the full-lap pace calculation.
        let steps = if short_m.is_some() {
            0
        } else {
            PREVIEW_M.min(circuit.lap_m.ceil() as usize)
        };
        let segments = lanes.each_ref().map(|lane| {
            if steps == 0 {
                return Vec::new();
            }
            let last = steps + (MAX_CARS - 1) / 2 * ROW_M as usize;
            let mut end = lane.distance(signal_m);
            (1..=last)
                .map(|i| {
                    let start = lane.distance(signal_m - i as f64);
                    let limit = Segment {
                        length: end - start,
                        speed: lane.formation_speed((start + end) * 0.5),
                    };
                    end = start;
                    limit
                })
                .collect()
        });
        Self {
            layout: super::GridLayout::Paired,
            green,
            launch_steps: HZ,
            pole_m: signal_m - short_m.unwrap_or(circuit.lap_m),
            signal_m,
            lap_m: circuit.lap_m,
            local,
            partners: Vec::with_capacity(MAX_CARS - cars.len()),
            reports: [None; MAX_CARS],
            observed: [None; MAX_CARS],
            active: [false; MAX_CARS],
            reserve: vec![0.; steps + 1],
            segments,
        }
    }

    // A batch can omit the first sample after release. Match each
    // observed number to a vacant slot while the grid moves off.
    fn identify(
        &mut self,
        lanes: &[Lane; 2],
        traffic: &[Body],
        numbers: &[u16],
        local: f64,
        delayed_front: Option<(usize, f64)>,
    ) {
        if local > self.pole_m + ROW_M
            || numbers
                .iter()
                .all(|&n| self.partners.iter().any(|p| p.number == n))
        {
            return;
        }
        for (slot, &occupied) in self.local.iter().enumerate() {
            if occupied || self.partners.iter().any(|p| p.slot == slot) {
                continue;
            }
            let lane = &lanes[self.layout.lane(slot)];
            let s = local - self.layout.offset(slot);
            let d = lane.distance(s);
            let [x, y] = lane.line.point(d);
            let available = traffic.iter().zip(numbers.iter().copied());
            let mut matched = available.clone().find(|(car, number)| {
                (car.center[0] - x).hypot(car.center[1] - y) < 0.5
                    && (car.yaw - lane.line.heading(d)).cos() > 0.98
                    && !self.partners.iter().any(|p| p.number == *number)
            });
            // The first measurement can arrive after the two cars have
            // accelerated at different rates. Accept one moving driver
            // behind the expected station. Keep the same lateral limit.
            if let Some((_, first)) =
                delayed_front.filter(|(id, _)| matched.is_none() && *id == slot)
            {
                let lead = self.layout.offset(slot + 1) - self.layout.offset(slot);
                let mut candidates = available.filter(|(car, number)| {
                    let state = State {
                        x_m: car.center[0],
                        y_m: car.center[1],
                        ..State::default()
                    };
                    let (at, error) = project_near(&lane.path, state, s, lead);
                    error < 0.5
                        && at > first
                        && (0.0..lead).contains(&(s - at))
                        && following_speed(car, lane.line.heading(lane.distance(at))).is_some()
                        && !self.partners.iter().any(|p| p.number == *number)
                });
                let first = candidates.next();
                if candidates.next().is_none() {
                    matched = first;
                }
            }
            if let Some((_, number)) = matched {
                self.partners.push(Partner {
                    number,
                    slot,
                    last_speed: None,
                    recent_speed: None,
                    missing_steps: 0,
                });
            }
        }
    }

    pub(super) fn limit(
        &mut self,
        lanes: &[Lane; 2],
        traffic: &[Body],
        numbers: &[u16],
        local: f64,
        first: f64,
        step: TrafficStep<'_>,
    ) -> (f64, f64) {
        // Allow up to one second for the other driver to move off.
        let launch = self.launch_steps > 0;
        self.launch_steps = self.launch_steps.saturating_sub(1);
        self.reports.fill(None);
        self.observed.fill(None);
        let staggered_front = if matches!(self.layout, super::GridLayout::Staggered) {
            self.local
                .iter()
                .position(|&v| v)
                .filter(|i| i % 2 == 1)
                .map(|i| i - 1)
        } else {
            None
        };
        self.identify(
            lanes,
            traffic,
            numbers,
            local,
            staggered_front
                .filter(|_| !matches!(step, TrafficStep::Projected))
                .map(|slot| (slot, first)),
        );
        let mut waiting = false;
        let mut blocked = false;
        let mut active = self.local;
        let mut reference = local;
        let mut pace = SPEED;
        // The clock can delay green for more laps than the path stores.
        // Project on a stored lap. Keep the total distance for spacing.
        let offset = ((local - self.signal_m) / self.lap_m).floor().max(0.) * self.lap_m;
        let station = local - offset;
        for partner in &mut self.partners {
            let Some(j) = numbers.iter().position(|&n| n == partner.number) else {
                partner.miss_step();
                continue;
            };
            let car = traffic[j];
            let speed = car.velocity[0].hypot(car.velocity[1]);
            self.reports[partner.slot] = Some(partner.report(j, speed, step));
            let holds_speed = partner.holds_speed(speed);
            let row = self.layout.offset(partner.slot);
            let lane = &lanes[self.layout.lane(partner.slot)];
            let state = State {
                x_m: car.center[0],
                y_m: car.center[1],
                ..State::default()
            };
            let front = staggered_front == Some(partner.slot);
            let tolerance = if front {
                self.layout.offset(partner.slot + 1) - row
            } else {
                ROW_TOLERANCE_M
            };
            let (s, error) = project_near(&lane.path, state, station - row, tolerance);
            let delta = s + row - station;
            if error >= 1. || delta <= -tolerance || delta >= ROW_TOLERANCE_M {
                continue;
            }
            let progress = lane.distance(s);
            let heading = lane.line.heading(progress);
            // A late first report can leave less than 1 m of the original
            // lead. Keep the speed limit while the driver is ahead.
            // Use the normal row tolerance for all other checks.
            if front && error < 0.5 && (delta > -ROW_TOLERANCE_M || s + offset > first) {
                if let Some(speed) = following_speed(&car, heading) {
                    pace = pace.min(speed + delta / 0.6);
                }
            }
            if delta <= -ROW_TOLERANCE_M {
                continue;
            }
            let (sin, cos) = heading.sin_cos();
            let forward = car.velocity[0] * cos + car.velocity[1] * sin;
            // Match the moving front car before the staggered row splits.
            if let Some(front) = staggered_front {
                let aligned = error < 0.5 && (car.yaw - heading).cos() > 0.98;
                let on_grid = (s + row + offset - self.pole_m).abs() < 0.5;
                if aligned && on_grid && speed <= SPEED_NOISE_MPS {
                    if partner.slot == front {
                        waiting = true;
                    } else if partner.slot + 1 == front {
                        blocked = true;
                    }
                }
            }
            if forward < 0.5 {
                continue;
            }
            active[partner.slot] = true;
            self.observed[partner.slot] = Some(RowPartner {
                index: j,
                holds_speed,
                missed_turn_rad: partner.missed_turn_rad(),
            });
            // Keep the speed check above separate from the position
            // reference. Do not pull paired rows back on a straight.
            // In a bend, correct for different lane lengths. A report
            // can be up to 0.1 s old. Its velocity must fit a tangent
            // between the last reported position and this position.
            let adjacent = self.local[partner.slot ^ 1];
            let follows = if adjacent {
                let previous = lane.line.heading(progress - 0.1 * forward);
                let (ps, pc) = previous.sin_cos();
                let turn = sin * pc - cos * ps;
                let across = car.velocity[1] * cos - car.velocity[0] * sin;
                let earlier = car.velocity[1] * pc - car.velocity[0] * ps;
                turn.abs() > 0.001
                    && error < 0.25
                    && across.min(earlier) < 0.1
                    && across.max(earlier) > -0.1
            } else {
                true
            };
            if follows && (car.yaw - heading).cos() > 0.98 {
                reference = reference.min(s + row + offset);
            }
            pace = pace.min(lane.formation_speed(progress));
        }
        // After the launch interval, wait only when the car directly
        // ahead in our lane is also stationary on the grid.
        if waiting && (launch || blocked) {
            pace = 0.;
        }
        if active != self.active {
            self.update_reserve(active);
        }
        (reference, pace)
    }

    pub(super) fn row_partner(&self, slot: u8) -> Option<RowPartner> {
        // Adjacent zero-based slots share a row. The low bit is the lane.
        self.observed[usize::from(slot - 1) ^ 1]
    }

    // Use the original slot even after a car leaves its column. Only
    // use a position from the current report.
    pub(super) fn partner_report(&self, slot: u8) -> Option<Report> {
        let pair = usize::from(slot - 1) ^ 1;
        self.reports[pair]
    }

    // For each metre of the centre line, allow time for the longest
    // lane segment at the lowest speed of the occupied slots. Express
    // the extra time as distance at 70 km/h. An inside lane can save time.
    fn update_reserve(&mut self, active: [bool; MAX_CARS]) {
        self.active = active;
        let mut sum = 0.;
        for (i, r) in self.reserve[1..].iter_mut().enumerate() {
            let mut speed = SPEED;
            let mut longest = 0_f64;
            for (slot, &occupied) in active.iter().enumerate() {
                if occupied {
                    let segment = self.segments[slot % 2][i + slot / 2 * ROW_M as usize];
                    speed = speed.min(segment.speed);
                    longest = longest.max(segment.length);
                }
            }
            sum += SPEED * longest / speed - 1.;
            *r = sum;
        }
    }

    pub(super) fn approach(&self, reference: f64, tick: u64) -> f64 {
        let Some(green) = self.green else {
            return SPEED;
        };
        let distance = self.signal_m - reference;
        if distance < 120. {
            return SPEED;
        }
        let last = self.reserve.len() - 1;
        let d = distance.min(last as f64);
        let i = (d as usize).min(last - 1);
        let reserve = self.reserve[i] + (d - i as f64) * (self.reserve[i + 1] - self.reserve[i]);
        let remaining = green.saturating_sub(tick) as f64 / f64::from(HZ);
        let lead = SPEED * remaining - distance - reserve;
        let response_s = ((distance - 150.) / 30.).max(2.);
        let correction =
            (lead / response_s).clamp(0., (PREVIEW_M as f64 - distance).max(0.) * 0.12);
        let mut pace = SPEED - correction;
        // At 8 m/s the approach alone cannot absorb a long delay. Spread
        // the extra time over the lap. Leave at most 15 s to lose in the
        // last 500 m, where the normal approach can already request 8 m/s.
        let early_distance = distance - 500.;
        let extra_time = lead / SPEED - 15.;
        if early_distance > 0. && extra_time > 0. {
            pace = pace.min(early_distance / (early_distance / SPEED + extra_time));
        }
        pace.max(8.)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn partner() -> Partner {
        Partner {
            number: 10,
            slot: 0,
            last_speed: None,
            recent_speed: None,
            missing_steps: 0,
        }
    }

    #[test]
    fn expire_the_straight_projection_on_a_turn_a_gap_or_after_100_ms() {
        let mut car = partner();
        let mut turn = super::super::EntryTurn::default();
        let relay =
            |car: &mut Partner, turn| car.report(0, 15., TrafficStep::Relay(&[15.], &[turn]));
        let project = |car: &mut Partner| {
            car.report(0, 15., TrafficStep::Projected)
                .straight_projection
        };
        assert!(!relay(&mut car, turn).straight_projection);
        for _ in 1..HZ / 10 {
            assert!(project(&mut car));
        }
        assert!(!project(&mut car));
        relay(&mut car, turn);
        car.miss_step();
        assert!(!project(&mut car));
        turn.rate_rps = 0.1;
        relay(&mut car, turn);
        assert!(!project(&mut car));
    }

    #[test]
    fn match_the_vacant_staggered_slot_on_the_correct_side() {
        use crate::{
            driver::CircuitLine,
            dynamics::Vehicle,
            formation::OFFSET_M,
            test_course::{course_with_laps, LAP_M},
        };
        let line = CircuitLine::new(&course_with_laps(1., 4)).unwrap();
        let lanes = [OFFSET_M, -OFFSET_M].map(|m| Lane::new(&line, m).unwrap());
        let circuit = Circuit {
            shift_at_m: 140. + 2. * LAP_M,
            lap_m: LAP_M,
        };
        let start = 140. + LAP_M + 60.;
        for (slot, lane, back) in [(3, 0, 18.5), (4, 1, 14.)] {
            let own = Sample::new(slot, 0, &Vehicle::default()).unwrap();
            let mut plan = Schedule::new(None, circuit, &[own], &lanes, Some(150.), 210.);
            plan.layout = super::super::GridLayout::Staggered;
            let pos = lanes[lane].distance(start - back);
            let partner = Body {
                center: lanes[lane].line.point(pos),
                yaw: lanes[lane].line.heading(pos),
                ..Vehicle::default().body()
            };
            plan.limit(
                &lanes,
                &[partner],
                &[76],
                start,
                start - plan.layout.offset(slot as usize - 1),
                TrafficStep::Measured(&[]),
            );
            assert_eq!(plan.partner_report(slot).unwrap().index, 0);
        }
    }

    #[test]
    fn require_one_measured_driver_ahead_in_the_assigned_lane() {
        use super::super::GridLayout;
        use crate::{
            driver::CircuitLine,
            dynamics::Vehicle,
            formation::OFFSET_M,
            test_course::{course_with_laps, LAP_M},
        };

        let line = CircuitLine::new(&course_with_laps(1., 4)).unwrap();
        let lanes = [OFFSET_M, -OFFSET_M].map(|m| Lane::new(&line, m).unwrap());
        let circuit = Circuit {
            shift_at_m: 140. + 2. * LAP_M,
            lap_m: LAP_M,
        };
        let start = 140. + LAP_M + 60.;
        let own = Sample::new(4, 0, &Vehicle::default()).unwrap();
        let driver = |lane: &Lane, back: f64| {
            let d = lane.distance(start - back);
            let yaw = lane.line.heading(d);
            Body {
                center: lane.line.point(d),
                yaw,
                velocity: [4. * yaw.cos(), 4. * yaw.sin()],
                ..Vehicle::default().body()
            }
        };
        let identify = |cars: &[Body], step, layout: GridLayout, local| {
            let mut plan = Schedule::new(None, circuit, &[own], &lanes, Some(150.), 210.);
            plan.layout = layout;
            plan.limit(
                &lanes,
                cars,
                &[3, 7][..cars.len()],
                local,
                local - layout.offset(3),
                step,
            );
            plan.partner_report(4).map(|report| report.index)
        };
        let measured = TrafficStep::Measured(&[]);
        let find = |cars: &[Body]| identify(cars, measured, GridLayout::Staggered, start);
        let front = driver(&lanes[1], 15.);
        assert_eq!(find(&[front]), Some(0));
        assert_eq!(find(&[driver(&lanes[1], 16.5)]), Some(0));
        assert_eq!(find(&[driver(&lanes[1], 17.1)]), Some(0));
        assert_eq!(find(&[driver(&lanes[1], 18.0)]), Some(0));
        assert_eq!(find(&[driver(&lanes[1], 18.6)]), None);
        // Another row sets the pace. Slot 4 is 10 cm ahead of its
        // expected position. The measured car is already behind it.
        let mut plan = Schedule::new(None, circuit, &[own], &lanes, Some(150.), 210.);
        plan.layout = GridLayout::Staggered;
        plan.limit(
            &lanes,
            &[driver(&lanes[1], 18.45)],
            &[3],
            start,
            start - 18.40,
            measured,
        );
        assert!(plan.partner_report(4).is_none());
        assert_eq!(find(&[driver(&lanes[0], 15.)]), None);
        assert_eq!(find(&[front, driver(&lanes[1], 15.5)]), None);
        assert_eq!(find(&[front, driver(&lanes[1], 14.)]), Some(1));
        for velocity in [
            [0., 0.],
            front.velocity.map(|v| -v),
            [-front.velocity[1], front.velocity[0]],
        ] {
            assert_eq!(find(&[Body { velocity, ..front }]), None);
        }
        assert_eq!(
            identify(
                &[front],
                TrafficStep::Projected,
                GridLayout::Staggered,
                start
            ),
            None
        );
        assert_eq!(
            identify(
                &[driver(&lanes[0], ROW_M + 1.)],
                measured,
                GridLayout::Paired,
                start
            ),
            None
        );
        assert_eq!(
            identify(
                &[driver(&lanes[1], 5.)],
                measured,
                GridLayout::Staggered,
                start + 10.
            ),
            None
        );
    }

    #[test]
    fn release_the_staggered_row_when_the_lane_is_clear() {
        use crate::{
            driver::CircuitLine,
            dynamics::Vehicle,
            formation::OFFSET_M,
            test_course::{course_with_laps, LAP_M},
        };
        let line = CircuitLine::new(&course_with_laps(1., 4)).unwrap();
        let lanes = [OFFSET_M, -OFFSET_M].map(|m| Lane::new(&line, m).unwrap());
        let circuit = Circuit {
            shift_at_m: 140. + 2. * LAP_M,
            lap_m: LAP_M,
        };
        let start = 140. + LAP_M + 60.;
        let car = |slot| Sample::new(slot, 0, &Vehicle::default()).unwrap();
        let new_plan = |cars: &[Sample]| {
            let mut plan = Schedule::new(None, circuit, cars, &lanes, Some(150.), 210.);
            plan.layout = super::super::GridLayout::Staggered;
            plan
        };
        let stopped = |lane: &Lane, back: f64| {
            let d = lane.distance(start - back);
            Body {
                center: lane.line.point(d),
                yaw: lane.line.heading(d),
                ..Vehicle::default().body()
            }
        };
        let same_lane = stopped(&lanes[0], 4.5);
        let other_lane = stopped(&lanes[1], 14.);
        let pace = |plan: &mut Schedule, traffic: &[Body], numbers: &[u16]| {
            plan.limit(
                &lanes,
                traffic,
                numbers,
                start,
                start - 18.5,
                TrafficStep::Measured(&[]),
            )
            .1
        };
        let mut plan = new_plan(&[car(4)]);
        for _ in 0..HZ {
            assert_eq!(pace(&mut plan, &[other_lane], &[3]), 0.);
        }
        // One stationary car in the other lane cannot hold up the field.
        assert!(pace(&mut plan, &[other_lane], &[3]) > 0.);

        let mut plan = new_plan(&[car(6), car(4)]);
        for _ in 0..2 * HZ {
            assert_eq!(pace(&mut plan, &[other_lane, same_lane], &[3, 2]), 0.);
        }
        assert!(pace(&mut plan, &[other_lane], &[3]) > 0.);

        let mut plan = new_plan(&[car(4)]);
        assert_eq!(pace(&mut plan, &[other_lane], &[3]), 0.);
        assert!(pace(&mut plan, &[], &[]) > 0.);
        let mut away = other_lane;
        away.center[1] += 1.5;
        assert!(pace(&mut plan, &[away], &[3]) > 0.);

        // A car in an earlier local row must not wait for slot 3.
        let mut plan = new_plan(&[car(4), car(1)]);
        assert!(pace(&mut plan, &[other_lane], &[3]) > 0.);
    }

    #[test]
    fn keep_the_leading_row_in_view_if_green_is_delayed_by_several_laps() {
        use crate::{
            driver::CircuitLine,
            dynamics::Vehicle,
            formation::OFFSET_M,
            test_course::{course_with_laps, LAP_M},
        };
        let line = CircuitLine::new(&course_with_laps(1., 4)).unwrap();
        let lanes = [OFFSET_M, -OFFSET_M].map(|m| Lane::new(&line, m).unwrap());
        let circuit = Circuit {
            shift_at_m: 140. + 2. * LAP_M,
            lap_m: LAP_M,
        };
        let own = Sample::new(3, 0, &Vehicle::default()).unwrap();
        for signal in [0., 210., LAP_M - 1.] {
            let mut plan = Schedule::new(None, circuit, &[own], &lanes, Some(150.), signal);
            let start = 140. + LAP_M + signal - 150.;
            let front = Body {
                center: lanes[0].line.point(lanes[0].distance(start - 0.4)),
                velocity: [18., 0.],
                ..Vehicle::default().body()
            };
            for lap in [0., 1., 2., 3., 4., 8.] {
                let local = start + lap * LAP_M;
                let (reference, _) = plan.limit(
                    &lanes,
                    &[front],
                    &[76],
                    local,
                    local - ROW_M,
                    TrafficStep::Measured(&[]),
                );
                assert!((local - reference - 0.4).abs() < 0.02, "lap {lap}");
            }
        }
    }

    #[test]
    fn use_the_time_between_speed_measurements() {
        let measured = TrafficStep::Measured(&[]);
        for (steps, drop, expected) in [
            (4, 0.04, false),
            (4, 0.19, false),
            (4, 0.21, true),
            (40, 1.99, false),
            (40, 2.01, true),
        ] {
            let mut car = partner();
            assert!(!car.report(0, 18., measured).slowing);
            for _ in 1..steps {
                assert!(!car.report(0, 18., TrafficStep::Projected).slowing);
            }
            let speed = 18. - drop;
            assert_eq!(car.report(1, speed, measured).slowing, drop > 0.05);
            for _ in 1..HZ / 10 {
                assert_eq!(
                    car.report(1, speed, TrafficStep::Projected).slowing,
                    expected
                );
            }
            assert!(!car.report(1, speed, measured).slowing);
        }
    }

    #[test]
    fn keep_only_the_angle_before_arrival_until_the_measurement_expires() {
        let mut car = partner();
        let turn = super::super::EntryTurn {
            server_id: 7,
            rate_rps: -0.08,
            age_s: 0.025,
        };
        let turns = [turn];
        let relay = TrafficStep::Relay(&[], &turns);
        car.report(0, 18., relay);
        for _ in 0..30 {
            assert_eq!(car.missed_turn_rad(), turn.rate_rps * turn.age_s);
            let projected = car.report(0, 18., TrafficStep::Projected);
            assert_eq!(projected.entry_turn.rate_rps, 0.);
        }
        assert_eq!(car.missed_turn_rad(), 0.);

        car.report(0, 18., relay);
        car.miss_step();
        assert_eq!(car.missed_turn_rad(), 0.);
        car.report(0, 18., relay);
        car.report(0, 18., TrafficStep::Measured(&[]));
        assert_eq!(car.missed_turn_rad(), 0.);
        // A sum in seconds can round down at the 100 ms boundary.
        let short = super::super::EntryTurn {
            age_s: 0.010,
            ..turn
        };
        car.report(0, 18., TrafficStep::Relay(&[], &[short]));
        for _ in 0..36 {
            assert_eq!(car.missed_turn_rad(), short.rate_rps * short.age_s);
            car.report(0, 18., TrafficStep::Projected);
        }
        assert_eq!(car.missed_turn_rad(), 0.);
        for age_s in [0., 0.002, 0.071] {
            car.report(0, 18., relay);
            car.report(
                0,
                18.,
                TrafficStep::Relay(&[], &[super::super::EntryTurn { age_s, ..turn }]),
            );
            assert_eq!(car.missed_turn_rad(), 0.);
        }
    }

    #[test]
    fn expire_the_last_measurement_after_one_tenth_of_a_second() {
        let mut car = partner();
        let measured = TrafficStep::Measured(&[]);
        assert!(!car.report(0, 19., measured).slowing);
        assert!(car.report(0, 18., measured).slowing);
        for _ in 1..HZ / 10 {
            assert!(car.report(0, 18., TrafficStep::Projected).slowing);
        }
        assert!(!car.report(0, 18., TrafficStep::Projected).slowing);
        assert!(!car.report(0, 14., measured).slowing);
    }

    #[test]
    fn reset_the_braking_check_after_one_missing_step() {
        let mut car = partner();
        let measured = TrafficStep::Measured(&[]);
        assert!(!car.report(0, 18., measured).slowing);
        assert!(!car.report(0, 17.96, measured).slowing);
        let next = car.report(2, 17.90, measured);
        assert_eq!(next.index, 2);
        assert!(next.slowing);
        car.miss_step();
        assert!(!car.report(0, 17.90, TrafficStep::Projected).slowing);
        assert!(!car.report(0, 17.75, measured).slowing);
    }

    #[test]
    fn compare_the_speed_of_the_same_car_after_a_short_gap() {
        let mut car = partner();
        assert!(!car.holds_speed(18.));
        assert!(car.holds_speed(17.98));
        for _ in 0..HZ / 100 {
            car.miss_step();
        }
        assert!(car.holds_speed(18.));
        car.miss_step();
        assert!(!car.holds_speed(17.8));
        assert!(!car.holds_speed(17.8));
        for _ in 0..HZ {
            car.holds_speed(17.8);
        }
        assert!(car.holds_speed(17.8));
        for _ in 0..=HZ / 100 {
            car.miss_step();
        }
        assert!(!car.holds_speed(17.8));
        assert!(car.holds_speed(17.8));
    }
}
