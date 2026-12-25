//! Apply server schedules and race grids to the offline field.
//! The caller supplies complete message bodies from one clock domain.
use super::{
    assigned_entries, boundary_tick, closing::Closing, Entry, LocalCar, Pits, Schedule, Session,
    TimingCollector, Worker,
};
use crate::{grid::grid, schedule::relative};
use server_bots_sim::{formation::TARGET_KMH, race::ClosedCourse};

pub(super) struct ServerRace {
    pub(super) local: Vec<LocalCar>,
    clock: Schedule,
    intervals: Intervals,
    extended: bool,
}

struct Grid {
    cars: Vec<Entry>,
    order: Vec<Option<u16>>,
}

fn entries(frame: &[u8], local: &[LocalCar]) -> Result<Grid, String> {
    let bytes = frame.strip_prefix(&[0x3f]).ok_or("Expected a race grid.")?;
    let rows = grid(bytes).map_err(|_| "Invalid race grid.")?;
    let order: Vec<_> = rows.iter().map(|row| Some(row.car_id)).collect();
    let cars = assigned_entries(&order, local)?;
    Ok(Grid { cars, order })
}

const GREEN: u8 = 1 << 3;
const FLAG: u8 = 1 << 4;
pub(super) const HOUR: f64 = 3_600_000.;
// A message can project a deadline past the next 32-bit rollover.
const MAX_READING: f64 = (1_u64 << 32) as f64 * 1.5;

impl<'a> Pits<'a> {
    pub(super) fn from_server(
        course: &'a ClosedCourse,
        cars: Vec<Entry>,
        epoch: u64,
        start_ms: u32,
        index: u8,
        schedule: &[u8],
    ) -> Result<(&'static str, Self), String> {
        let clock = Schedule::decode(schedule).ok_or("Invalid pit schedule.")?;
        let name = match clock.kind {
            0 => "practice",
            4 => "qualifying",
            _ => return Err("Supply a practice or qualifying schedule.".into()),
        };
        if clock.index != index || clock.present != 0x3f {
            return Err("Check the session index and supply six pit times.".into());
        }
        // A car can join long after release. Earlier readings can be
        // negative on the new connection. Use the same 32-bit clock for
        // the assignment, the reports and both deadlines.
        let raw = clock.bounds;
        let [hold, release, formation, open, flag, end, _] =
            raw.map(|v| relative(v, f64::from(start_ms)));
        if raw[..6]
            .iter()
            .any(|v| !(-2147483648.0..=MAX_READING).contains(v))
            || hold > release
            || release - hold > HOUR
            || release > HOUR
            || release != formation
            || release != open
            || open >= flag
            || end - open > 2147483648.
        {
            return Err("Check the pit release and the order of the session times.".into());
        }
        let closing = Closing::pit_deadlines(flag, end)?;
        let mut worker = Self::new(course, cars, epoch, start_ms, 0)?;
        // Use the original fraction of a millisecond at the 400 Hz boundary.
        worker.release_tick = boundary_tick(start_ms, raw[1]);
        worker.session.confirm_timing(clock, Some(closing));
        Ok((name, worker))
    }
}

// A projection of the same boundary can change when the server updates
// its clock estimate. Use the original release as the time reference.
// Each difference can have a rounding error at both ends of the interval.
// Entry [i][j] is the upper bound on time[j] - time[i]. The reverse
// entry supplies the negative lower bound. The schedule has at most six times.
type Intervals = Box<[[f64; 6]; 6]>;

fn difference(a: f64, b: f64) -> f64 {
    let delta = a - b;
    if delta.abs() < 2147483648. {
        delta
    } else {
        relative(a, b)
    }
}

// A coarse release can hide a change between two precise times. Compare
// every pair (at most 15) in prefix order, so new markers only add pairs.
fn check_intervals(times: &[f64], previous: Option<&ServerRace>) -> Result<Intervals, String> {
    let below = |x: f64| (x - f64::from((x as f32).next_down())) * 0.5;
    let above = |x: f64| (f64::from((x as f32).next_up()) - x) * 0.5;
    let mut bounds = previous.map_or_else(
        || Box::new([[f64::INFINITY; 6]; 6]),
        |race| race.intervals.clone(),
    );
    for (i, &end) in times.iter().enumerate() {
        bounds[i][i] = 0.;
        for (j, &start) in times[..i].iter().enumerate() {
            // The order check uses release as its reference. The interval
            // from countdown to finish can exceed half a clock cycle.
            let ms = (end - start).rem_euclid((1_u64 << 32) as f64);
            bounds[i][j] = bounds[i][j].min((below(end) + above(start) - ms).min(0.));
            bounds[j][i] = bounds[j][i].min(ms + above(end) + below(start));
        }
    }
    // Check all chains of intervals. A negative cycle would require
    // a marker to occur before itself. Save only the direct bounds so
    // repeated messages cannot accumulate rounding errors in the sums.
    let mut paths = *bounds;
    for k in 0..times.len() {
        let via = paths[k];
        for row in paths.iter_mut().take(times.len()) {
            let step = row[k];
            for (value, tail) in row.iter_mut().zip(via).take(times.len()) {
                *value = value.min(step + tail);
            }
        }
    }
    if (0..times.len()).any(|i| paths[i][i] < 0.) {
        return Err("A known race interval changed.".into());
    }
    Ok(bounds)
}

fn read_clock(
    frame: &[u8],
    start_ms: u32,
    formation_m: Option<f64>,
    previous: Option<&ServerRace>,
) -> Result<(Schedule, Intervals), String> {
    let mut clock = Schedule::decode(frame).ok_or("Invalid race schedule.")?;
    // These messages contain a countdown, an optional formation marker,
    // then green with either both closing times or neither.
    if clock.kind != 10 || !matches!(clock.present, 3 | 7 | 15 | 63) {
        return Err(
            "Supply consecutive race times with a release and a complete finish window.".into(),
        );
    }
    let n = clock.present.count_ones() as usize;
    let start = f64::from(start_ms);
    let raw = clock.bounds;
    let release = raw[1];
    if raw[..n].iter().any(|v| !(-HOUR..=MAX_READING).contains(v)) {
        return Err("Race time outside the clock range.".into());
    }
    let offsets = raw.map(|v| difference(v, release));
    // Validate this projection before using any previously accepted
    // times. Rounding tolerance must never hide a reversed interval.
    if offsets[..n].windows(2).any(|w| w[0] > w[1]) || (n == 6 && offsets[3] >= offsets[4]) {
        return Err("Check the order of the incoming race times.".into());
    }
    let intervals = check_intervals(&raw[..n], previous)?;
    if let Some(race) = previous {
        let old = race.clock;
        if old.index != clock.index
            || old.present > clock.present
            || (old.present & GREEN != 0 && clock.present != old.present)
        {
            return Err("The signal does not extend the active race schedule.".into());
        }
        for (i, bound) in clock.bounds[..n].iter_mut().enumerate() {
            // At rollover the old formation marker can round past
            // green. Read those two times from the same projection.
            let first_green = old.present & GREEN == 0 && clock.present & GREEN != 0;
            if old.present & (1 << i) == 0 || (i == 2 && first_green) {
                *bound = old.bounds[1] + offsets[i];
            } else {
                *bound = old.bounds[i];
            }
        }
    }
    let ms = clock.bounds.map(|v| relative(v, start));
    if ms[0] < -HOUR
        || !(0.0..=HOUR - 1000.).contains(&ms[1])
        || ms[..n].windows(2).any(|w| w[0] > w[1])
        || (n >= 3 && ms[2] > HOUR)
    {
        return Err("Check the order and the time of release.".into());
    }
    let latest = if clock.present & GREEN != 0 {
        ms[3]
    } else {
        HOUR
    };
    let duration = latest - ms[1];
    if latest > HOUR
        || duration < 1000.
        || formation_m.is_some_and(|m| m > duration * TARGET_KMH / 3600.)
    {
        return Err("Allow time for formation. Give green within one hour.".into());
    }
    Ok((clock, intervals))
}

// Do not let the phase calculation run past green. Closing limits the
// final batch and scores the race after the flag.
fn phases(mut clock: Schedule) -> Schedule {
    clock.present &= 15;
    clock
}

fn limits(clock: Schedule, start_ms: u32) -> Result<Option<Closing>, String> {
    if clock.present & FLAG == 0 {
        return Ok(None);
    }
    let ms = |i: usize| relative(clock.bounds[i], f64::from(start_ms));
    Closing::race_deadlines(ms(3), ms(4), ms(5)).map(Some)
}

impl Session {
    // Set the timing state once, when the server first confirms green.
    // A repeat signal must preserve all the sector and lap history.
    fn confirm_timing(&mut self, clock: Schedule, closing: Option<Closing>) {
        self.timing = closing
            .as_ref()
            .map(|_| TimingCollector::from_server(self.start_ms, clock, &self.entries));
        self.closing = closing;
    }
}

impl<'a> Worker<'a> {
    /// Use one race grid (0x3f) and one schedule (0x28). Include each
    /// message type. Omit the transport length. Use the client's clock.
    pub fn from_server(
        course: &'a ClosedCourse,
        local: Vec<LocalCar>,
        epoch: u64,
        start_ms: u32,
        grid: &[u8],
        schedule: &[u8],
        formation_m: Option<f64>,
    ) -> Result<Self, String> {
        if epoch == 0 {
            return Err("Use a positive epoch.".into());
        }
        let Grid { cars, order } = entries(grid, &local)?;
        let (clock, intervals) = read_clock(schedule, start_ms, formation_m, None)?;
        let closing = limits(clock, start_ms)?;
        let mut worker = Self::build(course, cars, epoch, start_ms, phases(clock), formation_m)?;
        worker.field.enable_formation_timing()?;
        worker.field.follow_grid_order(&order);
        worker.session.confirm_timing(clock, closing);
        worker.server = Some(ServerRace {
            local,
            clock,
            intervals,
            extended: false,
        });
        Ok(worker)
    }

    // The live server can give the field one full overtime period from
    // the leader's finish. Keep the initial clock as the reference. Only
    // the last marker can move. A change of the clock offset does not count.
    pub(super) fn apply_overtime(&mut self, update: Schedule) {
        let now = self.tick();
        let (Some(race), Some(closing), Some(timing)) = (
            &mut self.server,
            &mut self.session.closing,
            &mut self.session.timing,
        ) else {
            return;
        };
        if race.extended
            || update.kind != 10
            || update.index != race.clock.index
            || update.present != 63
            || closing.phase(now) != Some("flag")
        {
            return;
        }
        let raw = &update.bounds[..6];
        let start = f64::from(self.session.start_ms);
        let flag = relative(race.clock.bounds[4], start);
        let end = relative(race.clock.bounds[5], start);
        let period = end - flag;
        let new_period = difference(raw[5], raw[4]);
        let new_end = flag + new_period;
        // The new deadline minus one overtime period is the leader's finish.
        // Allow the same two seconds of delay as the live motion clock.
        let elapsed_ms = now as f64 * 1000. / f64::from(super::HZ);
        if new_period <= period
            || new_period > 2. * period
            || new_end - period > elapsed_ms + 2000.
            || new_end >= 2147483648.
            || raw.iter().any(|t| !(-HOUR..=MAX_READING).contains(t))
            || check_intervals(&raw[..5], Some(race)).is_err()
            || check_intervals(raw, Some(race)).is_ok()
        {
            return;
        }
        closing.extend_end(new_end);
        timing.extend_end(new_end);
        race.extended = true;
    }

    /// A network loss can retire a car between green and the flag.
    /// Never use its pit box to identify the race slot.
    pub(super) fn retire(&mut self, epoch: u64, number: u16) -> Result<(), String> {
        self.session.check(epoch)?;
        let tick = self.tick();
        let closing = self
            .session
            .closing
            .as_mut()
            .ok_or("Missing race finish window.")?;
        closing.check_roster(tick)?;
        let race = self.server.as_mut().ok_or("Start a server race first.")?;
        let entries = &mut self.session.entries;
        let i = entries
            .iter()
            .position(|e| e.number == number)
            .ok_or("Unknown race number.")?;
        let slot = entries[i].slot;
        self.field.retire(slot)?;
        closing.remove(slot);
        entries.remove(i);
        race.local.retain(|car| car.number != number);
        self.session.clear_reports();
        Ok(())
    }

    /// Keep the same local cars in the new order. Only valid before release.
    pub fn regrid(&mut self, epoch: u64, grid: &[u8]) -> Result<(), String> {
        let race = self.server.as_ref().ok_or("Start a server race first.")?;
        let Grid { cars, order } = entries(grid, &race.local)?;
        self.replace_grid(epoch, cars)?;
        self.field.follow_grid_order(&order);
        Ok(())
    }

    /// Add a formation marker or green. Never rewind or reset a moving car.
    pub fn signal(&mut self, epoch: u64, schedule: &[u8]) -> Result<(), String> {
        self.session.check(epoch)?;
        let race = self.server.as_mut().ok_or("Start a server race first.")?;
        let start = self.session.start_ms;
        let (clock, intervals) = read_clock(schedule, start, self.formation_m, Some(race))?;
        if race.clock.present & GREEN == 0 && clock.present & GREEN != 0 {
            let closing = limits(clock, start)?;
            let tick = self.field.tick();
            if closing.as_ref().is_some_and(|c| c.phase(tick).is_some()) {
                return Err("The flag time has passed.".into());
            }
            if self.phase == super::Phase::Hold {
                // Use the same plan as a complete grid before the first
                // formation step. After release preserve partner history.
                super::set_formation(&mut self.field, start, &clock);
            } else {
                self.field.confirm_green(
                    boundary_tick(start, clock.bounds[1]),
                    boundary_tick(start, clock.bounds[3]),
                );
            }
            self.session.confirm_timing(clock, closing);
        }
        self.schedule = phases(clock);
        race.clock = clock;
        race.intervals = intervals;
        self.session.clear_reports();
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn grid(order: [u16; 4]) -> Vec<u8> {
        let mut data = vec![63, 4];
        for id in order {
            data.extend(id.to_le_bytes());
            data.extend([0; 6]);
        }
        data
    }

    #[test]
    fn keep_the_server_order_for_each_group_in_each_grid() {
        let local = [
            LocalCar {
                car_id: 901,
                number: 4,
            },
            LocalCar {
                car_id: 75,
                number: 1,
            },
        ];
        let Grid { cars, order } = entries(&grid([101, 75, 201, 901]), &local).unwrap();
        assert_eq!([cars[0].slot, cars[1].slot], [4, 2]);
        assert_eq!(order, [101, 75, 201, 901].map(Some));
        assert_eq!(
            entries(&grid([101, 201, 901, 75]), &local).unwrap().order,
            [101, 201, 901, 75].map(Some)
        );
        assert_eq!(
            entries(&grid([75, 201, 101, 901]), &local).unwrap().order,
            [75, 201, 101, 901].map(Some)
        );
        assert!(entries(&grid([101, 201, 101, 901]), &local).is_err());
    }

    #[test]
    fn use_the_new_predecessor_after_a_server_grid_change() {
        use super::super::traffic::{Observation, RelaySample, Traffic};
        let course = ClosedCourse::mixed()
            .unwrap()
            .with_short_green(0.)
            .unwrap()
            .with_staggered_short_grid();
        let local = vec![
            LocalCar {
                car_id: 901,
                number: 4,
            },
            LocalCar {
                car_id: 75,
                number: 1,
            },
        ];
        let mut frame = vec![40, 2];
        for time in [0_f32, 3000., 3000., 11765., 20000., 25000.] {
            frame.push(1);
            frame.extend(time.to_le_bytes());
        }
        frame.push(0);
        let mut tail = [0; 23];
        tail[18] = 10;
        frame.extend(tail);
        let mut race = Worker::from_server(
            &course,
            local,
            1,
            0,
            &grid([75, 901, 101, 201]),
            &frame,
            Some(150.),
        )
        .unwrap();
        race.regrid(1, &grid([75, 101, 201, 901])).unwrap();
        let mut pose = Observation::from_car(71, &race.field.cars()[0]);
        let (sin, cos) = pose.yaw_rad.sin_cos();
        pose.x_m -= cos + 5. * sin;
        pose.z_m += 5. * cos - sin;
        for step in 0..125 {
            let tick = race.tick();
            let snapshot = Traffic {
                tick,
                cars: vec![pose],
            };
            let report = RelaySample {
                id: 201,
                sequence: step,
                stamp_ms: step as u32 * 30,
                y_m: 0.,
                vy_mps: 0.,
                pose,
                age_s: 0.,
            };
            race.advance_reports(1, 12, Some(&snapshot), &[report])
                .unwrap();
        }
        let cars = race.field.cars();
        assert_eq!(cars[0].motion.slot, 4);
        assert!(cars[0].motion.speed_mps < 0.1);
        assert!(cars[1].motion.speed_mps > 0.1);
    }

    #[test]
    fn a_server_race_can_end_at_the_flag() {
        let course = ClosedCourse::mixed().unwrap();
        let grid = [63, 1, 71, 0, 1, 0, 0, 0, 0, 2];
        let local = vec![LocalCar {
            car_id: 71,
            number: 22,
        }];
        let frame = |times: &[f32]| {
            let mut data = vec![40, 2];
            for time in times {
                data.push(1);
                data.extend(time.to_le_bytes());
            }
            data.resize(data.len() + 7 - times.len(), 0);
            let mut tail = [0; 23];
            tail[18] = 10;
            data.extend(tail);
            data
        };
        let complete = frame(&[0., 3000., 3000., 11765., 20000., 20000.]);
        let initial = frame(&[0., 3000., 3000.]);
        let mut race =
            Worker::from_server(&course, local.clone(), 1, 0, &grid, &initial, Some(150.)).unwrap();
        for _ in 0..8 {
            race.advance(1, 400).unwrap();
        }
        for invalid in [
            [0., 3000., 3000., 11765., 20000., 19999.],
            [0., 3000., 3000., 11765., 11765., 20000.],
        ] {
            assert!(race.signal(1, &frame(&invalid)).is_err());
        }
        race.signal(1, &complete).unwrap();
        race.signal(1, &complete).unwrap();
        let direct =
            Worker::from_server(&course, local, 1, 0, &grid, &complete, Some(150.)).unwrap();
        for worker in [&race, &direct] {
            let limits = worker.session.closing.as_ref().unwrap();
            assert_eq!(limits.deadline_ms(), 20000);
            assert_eq!(limits.phase(7999), None);
            assert_eq!(limits.phase(8000), Some("ended"));
        }
        for _ in 0..12 {
            race.advance(1, 400).unwrap();
        }
        assert_eq!(race.tick(), 8000);
        assert!(race.advance(1, 1).is_err());
        assert!(Closing::new(11765, Some(20000), Some(20000), true).is_err());
    }

    #[test]
    fn accept_one_later_server_deadline_only_during_race_overtime() {
        let course = ClosedCourse::mixed().unwrap();
        let grid = [63, 1, 71, 0, 1, 0, 0, 0, 0, 2];
        let local = vec![LocalCar {
            car_id: 71,
            number: 22,
        }];
        let mut frame = vec![40, 2];
        for time in [0_f32, 3000., 3000., 11765., 20000., 25000.] {
            frame.push(1);
            frame.extend(time.to_le_bytes());
        }
        frame.push(0);
        let mut tail = [0; 23];
        tail[18] = 10;
        frame.extend(tail);
        let mut race =
            Worker::from_server(&course, local, 1, 0, &grid, &frame, Some(150.)).unwrap();
        let mut clock = Schedule::decode(&frame).unwrap();
        // The server also changed the projection of its clock by 80 ms.
        for time in &mut clock.bounds[..6] {
            *time += 80.;
        }
        let mut later = clock;
        later.bounds[5] += 3000.;
        race.apply_overtime(later);
        assert!(!race.server.as_ref().unwrap().extended);
        for _ in 0..23 {
            race.advance(1, 400).unwrap();
        }
        let mut wrong = later;
        wrong.bounds[4] -= 1.;
        let mut excessive = later;
        excessive.bounds[5] += 2001.;
        for invalid in [
            clock,
            wrong,
            excessive,
            Schedule { index: 3, ..later },
            Schedule { kind: 4, ..later },
            Schedule {
                present: 15,
                ..later
            },
        ] {
            race.apply_overtime(invalid);
            assert!(!race.server.as_ref().unwrap().extended);
        }
        race.apply_overtime(later);
        assert!(race.server.as_ref().unwrap().extended);
        later.bounds[5] += 1000.;
        race.apply_overtime(later);
        for _ in 0..4 {
            race.advance(1, 400).unwrap();
        }
        assert_eq!(race.tick(), 27 * 400);
        race.advance(1, 400).unwrap();
        assert_eq!(race.tick(), 28 * 400);
        assert!(race.advance(1, 1).is_err());
    }

    #[test]
    #[ignore = "24 cars on Mixed through the end of a timed race"]
    fn keep_timing_for_all_other_slots_after_three_retirements() {
        let course = ClosedCourse::mixed().unwrap();
        let mut grid = vec![63, 24];
        let mut local = Vec::new();
        for i in 1..=24_u16 {
            let car_id = 170 + i;
            grid.extend(car_id.to_le_bytes());
            grid.extend([1, 0, 0, 0, 0, 2]);
            local.push(LocalCar {
                car_id,
                number: 70 + i,
            });
        }
        local.reverse();
        let mut clock = vec![40, 8];
        for time in [0_f32, 3000., 3000., 11765., 200000., 240000.] {
            clock.push(1);
            clock.extend(time.to_le_bytes());
        }
        clock.push(0);
        let mut tail = [0; 23];
        tail[18] = 10;
        clock.extend(tail);
        let mut race =
            Worker::from_server(&course, local, 2, 0, &grid, &clock, Some(150.)).unwrap();
        assert!(race.retire(2, 71).is_err());
        for _ in 0..120 {
            race.advance(2, 400).unwrap();
            if race.cars().all(|(_, car)| car.best.is_some()) {
                break;
            }
        }
        let previous: Vec<_> = race.cars().map(|(n, c)| (n, *c)).collect();
        let tick = race.tick();
        assert!(previous.iter().all(|(_, c)| c.best.is_some()));
        assert!(race.retire(1, 71).is_err());
        for number in [71, 82, 94] {
            race.retire(2, number).unwrap();
            assert!(race.retire(2, number).is_err());
        }
        assert_eq!(race.tick(), tick);
        assert_eq!(race.cars().len(), 21);
        assert_eq!(race.server.as_ref().unwrap().local.len(), 21);
        for (number, car) in race.cars() {
            assert!(![71, 82, 94].contains(&number));
            assert!(previous.contains(&(number, *car)));
        }
        while race.tick() < 200 * 400 {
            race.advance(2, 400).unwrap();
            assert!(race
                .timing()
                .unwrap()
                .frames()
                .iter()
                .all(|f| race.session.entries.contains(&f.entry)));
        }
        assert!(race.retire(2, 72).is_err());
        for _ in 0..40 {
            race.advance(2, 400).unwrap();
        }
        let closing = race.session.closing.as_ref().unwrap();
        for &entry in &race.session.entries {
            let score = closing.score(entry.slot);
            let stats = race.timing().unwrap().stats(entry).unwrap();
            assert!(
                score.completed >= 2 && score.finish_ms.is_some(),
                "car {}",
                entry.number
            );
            assert_eq!(u64::from(stats.laps), score.completed);
            assert!(score.best_ms.is_some());
        }
    }
}
