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
}

fn entries(frame: &[u8], local: &[LocalCar]) -> Result<Vec<Entry>, String> {
    let bytes = frame.strip_prefix(&[0x3f]).ok_or("Expected a race grid.")?;
    let rows = grid(bytes).map_err(|_| "Invalid race grid.")?;
    let order: Vec<_> = rows.iter().map(|row| Some(row.car_id)).collect();
    assigned_entries(&order, local)
}

const GREEN: u8 = 1 << 3;
const FLAG: u8 = 1 << 4;
const HOUR: f64 = 3_600_000.;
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
    if offsets[..n].windows(2).any(|w| w[0] > w[1])
        || (n == 6 && (offsets[3] >= offsets[4] || offsets[4] >= offsets[5]))
    {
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
    Closing::with_times(ms(3), ms(4), ms(5), true).map(Some)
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
        let cars = entries(grid, &local)?;
        let (clock, intervals) = read_clock(schedule, start_ms, formation_m, None)?;
        let closing = limits(clock, start_ms)?;
        let mut worker = Self::build(course, cars, epoch, start_ms, phases(clock), formation_m)?;
        worker.session.confirm_timing(clock, closing);
        worker.server = Some(ServerRace {
            local,
            clock,
            intervals,
        });
        Ok(worker)
    }

    /// Keep the same local cars in the new order. Only valid before release.
    pub fn regrid(&mut self, epoch: u64, grid: &[u8]) -> Result<(), String> {
        let race = self.server.as_ref().ok_or("Start a server race first.")?;
        self.replace_grid(epoch, entries(grid, &race.local)?)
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
