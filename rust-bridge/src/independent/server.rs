//! Apply a server grid and successive race schedules to the offline field.
//! The caller supplies complete message bodies from one clock domain.
use super::{
    assigned_entries, boundary_tick, closing::Closing, Entry, LocalCar, Schedule, Session,
    TimingCollector, Worker,
};
use crate::{grid::grid, schedule::relative};
use server_bots_sim::{formation::TARGET_KMH, race::ClosedCourse};

pub(super) struct ServerRace {
    local: Vec<LocalCar>,
    clock: Schedule,
    intervals: [Interval; 7],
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

// A projection of the same boundary can change when the server updates
// its clock estimate. Use the original release as the time reference.
// Each difference can have a rounding error at both ends of the interval.
#[derive(Clone, Copy)]
struct Interval {
    ms: f64,
    minimum: f64,
    maximum: f64,
}

fn interval(a: f64, b: f64) -> Interval {
    let half_unit = |v: f64| {
        let x = (v as f32).abs();
        f64::from(x.next_up() - x) * 0.5
    };
    let delta = a - b;
    let ms = if delta.abs() < 2147483648. {
        delta
    } else {
        relative(a, b)
    };
    let tolerance = half_unit(a) + half_unit(b);
    Interval {
        ms,
        minimum: ms - tolerance,
        maximum: ms + tolerance,
    }
}

fn read_clock(
    frame: &[u8],
    start_ms: u32,
    formation_m: Option<f64>,
    previous: Option<&ServerRace>,
) -> Result<(Schedule, [Interval; 7]), String> {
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
    let mut intervals = raw.map(|v| interval(v, release));
    // Validate this projection before using any previously accepted
    // times. Rounding tolerance must never hide a reversed interval.
    if intervals[..n].windows(2).any(|w| w[0].ms > w[1].ms)
        || (n == 6 && (intervals[3].ms >= intervals[4].ms || intervals[4].ms >= intervals[5].ms))
    {
        return Err("Check the order of the incoming race times.".into());
    }
    if let Some(race) = previous {
        let old = race.clock;
        if old.index != clock.index
            || old.present > clock.present
            || (old.present & GREEN != 0 && clock.present != old.present)
        {
            return Err("The signal does not extend the active race schedule.".into());
        }
        for (i, bound) in clock.bounds[..n].iter_mut().enumerate() {
            let current = intervals[i];
            if old.present & (1 << i) != 0 {
                // Each reading restricts the possible interval. A later
                // coarse reading must not undo a precise measurement.
                let prior = race.intervals[i];
                intervals[i].minimum = current.minimum.max(prior.minimum);
                intervals[i].maximum = current.maximum.min(prior.maximum);
                if intervals[i].minimum > intervals[i].maximum {
                    return Err("A known race interval changed.".into());
                }
                if i == 2 && old.present & GREEN == 0 && clock.present & GREEN != 0 {
                    // Take the formation marker and the first green from
                    // the same message. At rollover the previous marker
                    // can round past green. Both phases use formation.
                    *bound = old.bounds[1] + current.ms;
                } else {
                    *bound = old.bounds[i];
                }
            } else {
                *bound = old.bounds[1] + current.ms;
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
