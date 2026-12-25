//! Line-oriented transport for local controllers. A caller can advance
//! several ticks per message without losing lap events inside the batch.
mod clearance;
pub use clearance::{check_pit_walls, measure_pit_walls};
mod compiled;
pub use compiled::{compile_layout, layout_course, layout_outline, validate_layout};
mod drive;
#[cfg(test)]
mod loopback;
mod pits;
mod practice;
pub use practice::{import_measurements, import_practice};
mod private;
pub use private::{circuit_files, PrivateSession, RosterChange, SessionRecord};
mod relay;
mod replay;
mod server_track;
#[cfg(windows)]
pub use practice::{record_height, record_layout, record_missing, record_sectors};
pub use replay::import_height;
#[path = "../../../track_outline.rs"]
mod track_outline;
pub use track_outline::read_sectors;
mod updates;

use super::{
    assigned_entries, closing::Closing, motion::Sampler, Entry, LocalCar, MotionFrame, Observation,
    Pits, Session, TimingCollector, Traffic, Worker,
};
use serde::{
    de::{value::MapAccessDeserializer, MapAccess, Visitor},
    Deserialize, Deserializer,
};
use serde_json::{json, Value};
use server_bots_sim::{dynamics::HZ, race::ClosedCourse, rolling::Phase, trajectory};
use std::{
    ffi::{OsStr, OsString},
    fs::File,
    io::{self, BufRead, Read, Write},
};

const LINE_BYTES: u64 = 8192;
const NEED_SESSION: &str = "Start a pit session or set the grid first.";

#[derive(Clone, Copy, Default)]
struct Reports {
    lines: bool,
    timing_frames: bool,
    location_frames: bool,
    motion: Option<u32>,
}

fn timing_window(flag: Option<u32>, end: Option<u32>) -> Result<(u32, u32), String> {
    flag.zip(end)
        .ok_or_else(|| "Set flagMs and endMs to use --timing-frames.".into())
}

// Serialize the sample slice directly. A one-second command can contain
// 9,600 car samples. Avoid building a JSON tree for each one.
#[derive(serde::Serialize)]
struct Reply<'a> {
    #[serde(flatten)]
    fields: Value,
    #[serde(skip_serializing_if = "Option::is_none")]
    motion: Option<&'a [MotionFrame]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    updates: Option<Vec<updates::Packet>>,
}

// A derived struct also accepts a positional array. Require field names
// for assignments, observations and their clock.
fn object<'de, D: Deserializer<'de>, T: Deserialize<'de>>(input: D) -> Result<T, D::Error> {
    struct Object<T>(std::marker::PhantomData<T>);
    impl<'de, T: Deserialize<'de>> Visitor<'de> for Object<T> {
        type Value = T;

        fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            f.write_str("an object with named fields")
        }

        fn visit_map<A: MapAccess<'de>>(self, map: A) -> Result<T, A::Error> {
            T::deserialize(MapAccessDeserializer::new(map))
        }
    }
    input.deserialize_map(Object(std::marker::PhantomData))
}

#[derive(Deserialize)]
#[serde(bound(deserialize = "T: Deserialize<'de>"))]
struct Named<T>(#[serde(deserialize_with = "object")] T);

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Order {
    order: Vec<Option<u16>>,
    local: Vec<Named<LocalCar>>,
}

#[derive(Deserialize)]
#[serde(untagged)]
enum Cars {
    Slots(Vec<Entry>),
    FromOrder(Named<Order>),
}

impl Cars {
    fn entries(self) -> Result<Vec<Entry>, String> {
        match self {
            Self::Slots(entries) => Ok(entries),
            Self::FromOrder(Named(input)) => {
                let local: Vec<_> = input.local.into_iter().map(|car| car.0).collect();
                assigned_entries(&input.order, &local)
            }
        }
    }
}

impl<'de> Deserialize<'de> for Entry {
    fn deserialize<D: Deserializer<'de>>(input: D) -> Result<Self, D::Error> {
        #[derive(Deserialize)]
        #[serde(deny_unknown_fields)]
        struct Fields {
            number: u16,
            slot: u8,
        }
        let Fields { number, slot } = object(input)?;
        Ok(Self { number, slot })
    }
}

impl<'de> Deserialize<'de> for Observation {
    fn deserialize<D: Deserializer<'de>>(input: D) -> Result<Self, D::Error> {
        #[derive(Deserialize)]
        #[serde(deny_unknown_fields, rename_all = "camelCase")]
        struct Fields {
            number: u16,
            x_m: f64,
            z_m: f64,
            yaw_rad: f64,
            vx_mps: f64,
            vz_mps: f64,
            #[serde(default)]
            yaw_rate_rps: f64,
        }
        let Fields {
            number,
            x_m,
            z_m,
            yaw_rad,
            vx_mps,
            vz_mps,
            yaw_rate_rps,
        } = object(input)?;
        Ok(Self {
            number,
            x_m,
            z_m,
            yaw_rad,
            vx_mps,
            vz_mps,
            yaw_rate_rps,
        })
    }
}

// An omitted set and an explicit empty set have different meanings.
// Reject a null value so it cannot clear the last observation.
fn snapshot<'de, D: Deserializer<'de>>(input: D) -> Result<Option<Traffic>, D::Error> {
    #[derive(Deserialize)]
    #[serde(deny_unknown_fields)]
    struct Fields {
        tick: u64,
        cars: Vec<Observation>,
    }
    let Fields { tick, cars } = object(input)?;
    Ok(Some(Traffic { tick, cars }))
}

// Optional numbers can be absent. Reject an explicit null.
fn supplied<'de, D: Deserializer<'de>, T: Deserialize<'de>>(
    input: D,
) -> Result<Option<T>, D::Error> {
    T::deserialize(input).map(Some)
}

#[derive(Deserialize)]
#[serde(
    tag = "op",
    rename_all = "lowercase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum Command {
    Race {
        epoch: u64,
        start_ms: u32,
        local: Vec<Named<LocalCar>>,
        grid: Vec<u8>,
        schedule: Vec<u8>,
        #[serde(default, deserialize_with = "supplied")]
        formation_m: Option<f64>,
    },
    Regrid {
        epoch: u64,
        grid: Vec<u8>,
    },
    Signal {
        epoch: u64,
        schedule: Vec<u8>,
    },
    Grid {
        epoch: u64,
        cars: Cars,
        #[serde(default)]
        start_ms: u32,
        release_ms: u32,
        green_ms: u32,
        #[serde(default, deserialize_with = "supplied")]
        formation_m: Option<f64>,
        #[serde(default, deserialize_with = "supplied")]
        flag_ms: Option<u32>,
        #[serde(default, deserialize_with = "supplied")]
        end_ms: Option<u32>,
    },
    PitClock {
        epoch: u64,
        start_ms: u32,
        index: u8,
        cars: Cars,
        schedule: Vec<u8>,
    },
    Pits {
        session: String,
        epoch: u64,
        cars: Cars,
        #[serde(default)]
        start_ms: u32,
        release_ms: u32,
        #[serde(default, deserialize_with = "supplied")]
        flag_ms: Option<u32>,
        #[serde(default, deserialize_with = "supplied")]
        end_ms: Option<u32>,
    },
    Assign {
        epoch: u64,
        cars: Cars,
    },
    Join {
        epoch: u64,
        car: Entry,
    },
    Leave {
        epoch: u64,
        number: u16,
    },
    Advance {
        epoch: u64,
        ticks: u32,
        #[serde(default, deserialize_with = "snapshot")]
        traffic: Option<Traffic>,
        #[serde(default, deserialize_with = "supplied")]
        relay: Option<Named<relay::Relay>>,
        #[serde(default, deserialize_with = "supplied")]
        updates: Option<Vec<Named<updates::Destination>>>,
    },
    Drive {
        epoch: u64,
        ticks: u32,
    },
}

enum Active<'a> {
    Race(Box<Worker<'a>>),
    Pits(String, Box<Pits<'a>>),
}

enum Response<'a, 'b> {
    Once(Reply<'b>),
    Drive {
        active: &'b mut Active<'a>,
        ticks: u32,
    },
}

impl<'a> Active<'a> {
    fn session(&self) -> &Session {
        match self {
            Self::Race(w) => &w.session,
            Self::Pits(_, w) => &w.session,
        }
    }

    fn pits(&mut self) -> Result<&mut Pits<'a>, String> {
        match self {
            Self::Pits(_, w) => Ok(w),
            Self::Race(_) => Err("Cars can join or leave only in practice or qualifying.".into()),
        }
    }

    fn advance(&mut self, epoch: u64, ticks: u32, traffic: Option<&Traffic>) -> Result<(), String> {
        match self {
            Self::Race(w) => w.advance_with_traffic(epoch, ticks, traffic),
            Self::Pits(_, w) => w.advance_with_traffic(epoch, ticks, traffic),
        }
    }

    fn reply(&self, reports: Reports) -> Reply<'_> {
        let session = self.session();
        let (name, phase, tick, samples) = match self {
            Self::Race(w) => {
                let phase = match w.phase() {
                    Phase::Hold => "hold",
                    Phase::Formation => "formation",
                    Phase::Green => "green",
                };
                ("race", phase, w.tick(), w.field.cars())
            }
            Self::Pits(name, w) => (name.as_str(), w.phase(), w.field.tick(), w.field.cars()),
        };
        let cars: Vec<_> = session
            .entries
            .iter()
            .zip(samples)
            .enumerate()
            .map(|(i, (entry, car))| {
                let s = car.state;
                let motion = car.motion;
                let mut report = json!({
                    "number":entry.number, "slot":motion.slot, "stationM":car.station_m,
                    "xM":motion.center[0], "zM":motion.center[1], "yawRad":motion.yaw_rad,
                    "vxMps":car.velocity_mps[0], "vzMps":car.velocity_mps[1],
                    "speedKmh":motion.speed_mps*3.6, "wheelRad":motion.wheel_rad,
                    "heightM":car.elevation_m, "grade":car.grade,
                    "gear":s.gear, "rpm":s.rpm, "yawRateRps":s.yaw_rate_rps,
                    "throttle":car.controls.throttle, "brake":car.controls.brake,
                    "steer":car.controls.steer, "completed":car.completed,
                    "bestMs":car.best.map(|lap| lap.elapsed_ms())
                });
                if let Self::Pits(_, w) = self {
                    report["stage"] = w.field.stage(i).into();
                }
                if let Some(closing) = &session.closing {
                    let score = closing.score(entry.slot);
                    report["completed"] = score.completed.into();
                    report["bestMs"] = score.best_ms.into();
                    report["finishMs"] = score.finish_ms.into();
                }
                report
            })
            .collect();
        let mut reply = json!({
            "ok":true, "session":name, "epoch":session.epoch, "tick":tick, "phase":phase,
            "stampMs":session.stamp_ms(tick), "cars":cars, "laps":session.finishes
        });
        if reports.lines {
            reply["crossings"] = json!(session.crossings);
        }
        if reports.timing_frames {
            let frames = session
                .timing
                .as_ref()
                .map_or(&[][..], TimingCollector::frames);
            reply["timingFrames"] = Value::Array(frames.iter().map(|f| json!({
                "number":f.entry.number, "slot":f.entry.slot, "sector":f.sector, "bytes":f.bytes()
            })).collect());
        }
        if let Some(closing) = &session.closing {
            if let Some(phase) = closing.phase(tick) {
                reply["phase"] = phase.into();
            }
            reply["results"] = json!(closing.results(tick, &session.entries));
        }
        if session.sampler.is_some() {
            let cars = session
                .entries
                .iter()
                .zip(samples)
                .map(|(e, car)| (e.number, car));
            reply["traffic"] = json!(Traffic::from_cars(tick, cars));
        }
        Reply {
            fields: reply,
            motion: session.sampler.as_ref().map(Sampler::frames),
            updates: None,
        }
    }
}

fn handle<'a, 'b>(
    course: &'a ClosedCourse,
    reports: Reports,
    field: &'b mut Option<Active<'a>>,
    locations: &mut updates::Locations,
    line: &[u8],
) -> Result<Response<'a, 'b>, String> {
    handle_input(course, reports, field, locations, line, &[])
}

fn handle_input<'a, 'b>(
    course: &'a ClosedCourse,
    reports: Reports,
    field: &'b mut Option<Active<'a>>,
    locations: &mut updates::Locations,
    line: &[u8],
    private: &[super::traffic::RelaySample],
) -> Result<Response<'a, 'b>, String> {
    // An internally tagged enum also accepts positional arrays. Check
    // the outer JSON type before the decoder can interpret the command.
    if line.trim_ascii_start().first() != Some(&b'{') {
        return Err("Send a JSON object for each command.".into());
    }
    let command: Command = serde_json::from_slice(line).map_err(|_| "Invalid field command.")?;
    // A confirmed green without a finish window cannot acquire one later.
    // Reject it before a signal can change the field. Earlier partial
    // schedules can still supply the window when they confirm green.
    if let Command::Race { schedule, .. } | Command::Signal { schedule, .. } = &command {
        if reports.timing_frames
            && crate::schedule::Schedule::decode(schedule)
                .is_some_and(|clock| clock.present == 0b1111)
        {
            return Err("Supply the flag and end times with green to use --timing-frames.".into());
        }
    }
    match command {
        Command::Grid { epoch, .. }
        | Command::Pits { epoch, .. }
        | Command::PitClock { epoch, .. }
        | Command::Race { epoch, .. }
            if field.as_ref().is_some_and(|w| w.session().epoch >= epoch) =>
        {
            return Err("Use a higher epoch for a new session.".into());
        }
        Command::Race {
            epoch,
            start_ms,
            local,
            grid,
            schedule,
            formation_m,
        } => {
            let mut worker = Worker::from_server(
                course,
                local.into_iter().map(|car| car.0).collect(),
                epoch,
                start_ms,
                &grid,
                &schedule,
                formation_m,
            )?;
            if let Some(ticks) = reports.motion {
                worker.sample_motion(ticks)?;
            }
            *field = Some(Active::Race(Box::new(worker)));
        }
        Command::Regrid { epoch, grid } => match field.as_mut() {
            Some(Active::Race(w)) => w.regrid(epoch, &grid)?,
            _ => return Err("Start a server race first.".into()),
        },
        Command::Signal { epoch, schedule } => match field.as_mut() {
            Some(Active::Race(w)) => w.signal(epoch, &schedule)?,
            _ => return Err("Start a server race first.".into()),
        },
        Command::Grid {
            epoch,
            cars,
            start_ms,
            release_ms,
            green_ms,
            formation_m,
            flag_ms,
            end_ms,
        } => {
            let closing = Closing::new(green_ms, flag_ms, end_ms, true)?;
            let mut worker = Worker::with_formation(
                course,
                cars.entries()?,
                epoch,
                start_ms,
                release_ms,
                green_ms,
                formation_m,
            )?;
            worker.session.closing = closing;
            if reports.timing_frames {
                let (flag, end) = timing_window(flag_ms, end_ms)?;
                worker.collect_timing(flag, end)?;
            }
            if let Some(ticks) = reports.motion {
                worker.sample_motion(ticks)?;
            }
            *field = Some(Active::Race(Box::new(worker)));
        }
        Command::PitClock {
            epoch,
            start_ms,
            index,
            cars,
            schedule,
        } => {
            let (name, mut worker) =
                Pits::from_server(course, cars.entries()?, epoch, start_ms, index, &schedule)?;
            if let Some(ticks) = reports.motion {
                worker.session.sampler = Some(Sampler::new(ticks, course.green_y_m())?);
            }
            *field = Some(Active::Pits(name.into(), Box::new(worker)));
        }
        Command::Pits {
            session,
            epoch,
            cars,
            start_ms,
            release_ms,
            flag_ms,
            end_ms,
        } => {
            if !matches!(session.as_str(), "practice" | "qualifying") {
                return Err("Use practice or qualifying for a pit session.".into());
            }
            let closing = Closing::new(release_ms, flag_ms, end_ms, false)?;
            let mut worker = Pits::new(course, cars.entries()?, epoch, start_ms, release_ms)?;
            worker.session.closing = closing;
            if reports.timing_frames {
                let (flag, end) = timing_window(flag_ms, end_ms)?;
                let kind = if session == "practice" { 0 } else { 4 };
                worker.session.timing = Some(TimingCollector::new(
                    start_ms,
                    kind,
                    release_ms,
                    flag,
                    end,
                    &worker.session.entries,
                )?);
            }
            if let Some(ticks) = reports.motion {
                worker.session.sampler = Some(Sampler::new(ticks, course.green_y_m())?);
            }
            *field = Some(Active::Pits(session, Box::new(worker)));
        }
        Command::Assign { epoch, cars } => match field.as_mut().ok_or(NEED_SESSION)? {
            Active::Race(w) => w.assign(epoch, cars.entries()?)?,
            Active::Pits(_, w) => w.assign(epoch, cars.entries()?)?,
        },
        Command::Join { epoch, car } => {
            field
                .as_mut()
                .ok_or(NEED_SESSION)?
                .pits()?
                .join(epoch, car)?;
        }
        Command::Leave { epoch, number } => {
            field
                .as_mut()
                .ok_or(NEED_SESSION)?
                .pits()?
                .leave(epoch, number)?;
        }
        Command::Advance {
            epoch,
            ticks,
            traffic,
            relay,
            updates,
        } => {
            let active = field.as_mut().ok_or(NEED_SESSION)?;
            let destinations = updates
                .map(|list| updates::validate(active, list, relay.as_ref().map(|r| &r.0)))
                .transpose()?;
            let decoded;
            let (snapshot, samples) = match (traffic, relay) {
                (Some(_), Some(_)) => return Err("Supply either traffic or relay.".into()),
                (None, Some(Named(input))) => {
                    let (snapshot, raw) = input.decode(active, ticks)?;
                    decoded = raw;
                    (Some(snapshot), decoded.as_slice())
                }
                (traffic, None) => (traffic, private),
            };
            match active {
                Active::Race(w) => w.advance_reports(epoch, ticks, snapshot.as_ref(), samples)?,
                Active::Pits(_, w) => w.advance_with_traffic(epoch, ticks, snapshot.as_ref())?,
            }
            let mut reply = active.reply(reports);
            if let Some(destinations) = destinations {
                if reports.location_frames {
                    reply.fields["locationFrames"] = locations.changes(active, &destinations);
                }
                reply.updates = Some(updates::encode(
                    course,
                    reply
                        .motion
                        .expect("The sampler was checked before the advance."),
                    &destinations,
                ));
            }
            return Ok(Response::Once(reply));
        }
        Command::Drive { epoch, ticks } => {
            let active = field.as_mut().ok_or(NEED_SESSION)?;
            let ticks = drive::validate(active, epoch, ticks)?;
            return Ok(Response::Drive { active, ticks });
        }
    }
    let active = field.as_ref().ok_or(NEED_SESSION)?;
    locations.retain(active);
    Ok(Response::Once(active.reply(reports)))
}

fn write_line(output: &mut impl Write, value: &impl serde::Serialize) -> io::Result<()> {
    serde_json::to_writer(&mut *output, value)?;
    output.write_all(b"\n")?;
    output.flush()
}

fn serve(
    course: &ClosedCourse,
    reports: Reports,
    mut input: impl BufRead,
    mut output: impl Write,
) -> io::Result<()> {
    let mut field = None;
    let mut locations = updates::Locations::default();
    let mut buf = Vec::new();
    loop {
        buf.clear();
        if input
            .by_ref()
            .take(LINE_BYTES + 1)
            .read_until(b'\n', &mut buf)?
            == 0
        {
            return Ok(());
        }
        let result = if buf.len() as u64 > LINE_BYTES {
            if !buf.ends_with(b"\n") {
                input.skip_until(b'\n')?;
            }
            Err("A command can contain at most 8192 bytes including its line ending.".into())
        } else {
            handle(course, reports, &mut field, &mut locations, &buf)
        };
        match result {
            Ok(Response::Once(reply)) => write_line(&mut output, &reply)?,
            Ok(Response::Drive { active, ticks }) => {
                drive::run(active, ticks, reports, &mut output)?;
            }
            Err(error) => write_line(&mut output, &json!({"ok":false,"error":error}))?,
        }
    }
}

fn positions(path: &OsStr) -> io::Result<Vec<[f64; 3]>> {
    const LIMIT: u64 = 24 * 1024 * 1024;
    let mut csv = String::new();
    File::open(path)?.take(LIMIT + 1).read_to_string(&mut csv)?;
    if csv.len() as u64 > LIMIT || csv.lines().nth(400_001).is_some() {
        return Err(io::Error::other(
            "Use at most 24 MiB and 400,000 positions.",
        ));
    }
    trajectory::positions(&csv).map_err(io::Error::other)
}

fn recording(path: &OsStr, crossing: f64, gates: Option<[f64; 3]>) -> io::Result<ClosedCourse> {
    let points = positions(path)?;
    ClosedCourse::from_recording_with_timing(&points, crossing, gates).map_err(io::Error::other)
}

fn course(args: &[OsString]) -> io::Result<(ClosedCourse, Reports)> {
    enum Pits<'a> {
        Relative(&'a OsStr),
        World(&'a OsStr),
        Drive(&'a OsStr, &'a OsStr),
    }
    enum Source<'a> {
        Recording(&'a OsStr, f64),
        Map(&'a OsStr),
        ServerTrack(&'a OsStr, &'a OsStr),
    }
    let usage = || {
        io::Error::new(
            io::ErrorKind::InvalidInput,
            "Use driver --field [positions.csv crossing_m | --map path | --server-track track_id folder] [--pits path.json | --pit-lane path.json | --pit-drive drive.csv markers.json] [--timing default | --timing start_m first_m second_m] [--timing-frames] [--motion ticks [--location-frames]] [--short-green fraction [--staggered-grid]]. With --server-track, omit all pit options. The driver reads the pit files from the same folder.",
        )
    };
    let metres = |s: &OsString| {
        s.to_str()
            .and_then(|s| s.parse::<f64>().ok())
            .filter(|s| s.is_finite() && *s >= 10.)
            .ok_or_else(usage)
    };
    let option = |s: &OsString| {
        s == "--pits"
            || s == "--pit-lane"
            || s == "--pit-drive"
            || s == "--timing"
            || s == "--motion"
            || s == "--map"
            || s == "--server-track"
            || s == "--short-green"
            || s == "--staggered-grid"
            || s == "--timing-frames"
            || s == "--location-frames"
    };
    let (mut source, mut rest) = match args {
        [path, crossing, tail @ ..] if !option(path) && !path.is_empty() => {
            (Some(Source::Recording(path, metres(crossing)?)), tail)
        }
        _ => (None, args),
    };
    let mut layout = None;
    let mut report_lines = false;
    let mut timing_frames = false;
    let mut location_frames = false;
    let mut motion = None;
    let mut gates = None;
    let mut short_green = None;
    let mut staggered = false;
    while !rest.is_empty() {
        rest = match rest {
            [flag, tail @ ..] if flag == "--location-frames" && !location_frames => {
                location_frames = true;
                tail
            }
            [flag, tail @ ..] if flag == "--timing-frames" && !timing_frames => {
                timing_frames = true;
                tail
            }
            [flag, path, tail @ ..]
                if flag == "--map" && source.is_none() && !option(path) && !path.is_empty() =>
            {
                source = Some(Source::Map(path));
                tail
            }
            [flag, id, folder, tail @ ..]
                if flag == "--server-track"
                    && source.is_none()
                    && !id.is_empty()
                    && !option(id)
                    && !folder.is_empty()
                    && !option(folder) =>
            {
                source = Some(Source::ServerTrack(id, folder));
                tail
            }
            [flag, tail @ ..] if flag == "--staggered-grid" && !staggered => {
                staggered = true;
                tail
            }
            [flag, fraction, tail @ ..] if flag == "--short-green" && short_green.is_none() => {
                short_green = Some(
                    fraction
                        .to_str()
                        .and_then(|v| v.parse::<f64>().ok())
                        .filter(|n| (0.0..1.).contains(n))
                        .ok_or_else(usage)?,
                );
                tail
            }
            [flag, interval, tail @ ..] if flag == "--motion" && motion.is_none() => {
                let ticks = interval
                    .to_str()
                    .and_then(|v| v.parse::<u32>().ok())
                    .filter(|n| (1..=HZ).contains(n))
                    .ok_or_else(usage)?;
                motion = Some(ticks);
                tail
            }
            [flag, path, tail @ ..]
                if (flag == "--pits" || flag == "--pit-lane")
                    && layout.is_none()
                    && !option(path)
                    && !path.is_empty() =>
            {
                layout = Some(if flag == "--pit-lane" {
                    Pits::World(path)
                } else {
                    Pits::Relative(path)
                });
                tail
            }
            [flag, csv, markers, tail @ ..]
                if flag == "--pit-drive"
                    && layout.is_none()
                    && !option(csv)
                    && !option(markers)
                    && !csv.is_empty()
                    && !markers.is_empty() =>
            {
                layout = Some(Pits::Drive(csv, markers));
                tail
            }
            [flag, name, tail @ ..] if flag == "--timing" && !report_lines && name == "default" => {
                report_lines = true;
                tail
            }
            [flag, a, b, c, tail @ ..] if flag == "--timing" && !report_lines => {
                report_lines = true;
                gates = Some([metres(a)?, metres(b)?, metres(c)?]);
                tail
            }
            _ => return Err(usage()),
        };
    }
    if location_frames && motion.is_none() {
        return Err(usage());
    }
    let mut course = match (source, gates) {
        (Some(Source::Recording(path, crossing)), gates) => recording(path, crossing, gates)?,
        (Some(Source::Map(path)), gates) => {
            track_outline::open(std::path::Path::new(path), gates).map_err(io::Error::other)?
        }
        (Some(Source::ServerTrack(id, folder)), gates) => {
            if layout.is_some() {
                return Err(usage());
            }
            server_track::load(id, folder.as_ref(), gates)?
        }
        (None, Some(lines)) => ClosedCourse::mixed()
            .and_then(|c| c.with_timing(lines))
            .map_err(io::Error::other)?,
        (None, None) => ClosedCourse::mixed().map_err(io::Error::other)?,
    };
    if let Some(fraction) = short_green {
        course = course
            .with_short_green(fraction)
            .map_err(io::Error::other)?;
        if staggered {
            course = course.with_staggered_short_grid();
        }
    } else if staggered {
        return Err(usage());
    }
    if let Some(layout) = layout {
        course = match layout {
            Pits::World(path) => course.with_pit_lane(pits::lane(File::open(path)?)?),
            Pits::Drive(csv, markers) => {
                course.with_pit_lane(pits::drive(File::open(markers)?, &positions(csv)?)?)
            }
            Pits::Relative(path) => {
                let (pits, limit) = pits::read(File::open(path)?)?;
                course.with_pit_layout_and_limit(pits, limit)
            }
        }
        .map_err(io::Error::other)?;
    }
    Ok((
        course,
        Reports {
            lines: report_lines,
            timing_frames,
            location_frames,
            motion,
        },
    ))
}

/// Read the same circuit as --field. Reject options that can change
/// the signal or supply a different source for the layout.
pub fn start_plan(args: &[OsString], welcome: &[u8]) -> io::Result<super::StartPlan> {
    let [id, folder, rest @ ..] = args else {
        return Err(io::Error::other(
            "Use driver --start-plan track_id folder [--timing start_m first_m second_m].",
        ));
    };
    if !rest.is_empty()
        && !matches!(rest, [flag, first, _, _] if flag=="--timing" && first!="default")
    {
        return Err(io::Error::other(
            "Supply only the three timing distances after --timing.",
        ));
    }
    let mut field = vec!["--server-track".into(), id.clone(), folder.clone()];
    field.extend_from_slice(rest);
    let (course, _) = course(&field)?;
    super::StartPlan::read(
        welcome,
        id.to_str()
            .ok_or_else(|| io::Error::other("Check the track ID."))?,
        course.length_m(),
    )
    .map_err(io::Error::other)
}

pub fn run() -> io::Result<()> {
    let (course, reports) = course(&std::env::args_os().skip(2).collect::<Vec<_>>())?;
    serve(
        &course,
        reports,
        io::stdin().lock(),
        io::BufWriter::new(io::stdout().lock()),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn use_the_short_grid_option_only_for_the_short_formation() {
        let (course, _) = course(&[
            "--short-green".into(),
            "0".into(),
            "--staggered-grid".into(),
        ])
        .unwrap();
        use server_bots_sim::race::AssignedField;
        let short = AssignedField::short_at(&course, &[1, 2, 3], 0, 250.).unwrap();
        let full = AssignedField::new(&course, &[1, 2, 3]).unwrap();
        for (cars, offsets) in [(short.cars(), [0., 4.5, 14.]), (full.cars(), [0., 0., 9.])] {
            for (car, offset) in cars.iter().zip(offsets) {
                assert!((cars[0].station_m - car.station_m - offset).abs() < 0.01);
            }
        }
    }

    #[test]
    fn reject_incomplete_or_repeated_field_arguments_before_opening_a_file() {
        for args in [
            &["--motion"][..],
            &["--location-frames"],
            &["--motion", "1", "--location-frames", "--location-frames"],
            &["--timing-frames", "--timing-frames"],
            &["--map", "--timing-frames"],
            &["--short-green"],
            &["--staggered-grid"],
            &[
                "--short-green",
                "0.045",
                "--staggered-grid",
                "--staggered-grid",
            ],
            &["--short-green", "NaN"],
            &["--short-green", "-0.1"],
            &["--short-green", "1"],
            &["--short-green", "0.96", "--short-green", "0.97"],
            &["--map", "--short-green", "0.5"],
            &["--map"],
            &["--map", ""],
            &["--map", "--motion", "1"],
            &["--map", "a.json", "--map", "b.json"],
            &["--server-track", "spa"],
            &["--server-track", "spa", "--timing"],
            &["--server-track", "spa", "folder", "--map", "a.json"],
            &["--map", "a.json", "--server-track", "spa", "folder"],
            &["--server-track", "spa", "a", "--server-track", "spa", "b"],
            &["--server-track", "spa", "a", "--pit-lane", "b"],
            &["--pit-drive", "a", "b", "--server-track", "spa", "c"],
            &["positions.csv", "600", "--map", "a.json"],
            &["--map", "a.json", "positions.csv", "600"],
            &["--motion", "0"],
            &["--motion", "-1"],
            &["--motion", "401"],
            &["--motion", "1.5"],
            &["--motion", "1", "--motion", "4"],
            &["--pits", "--motion", "1"],
            &["--pits"][..],
            &["--pits", ""],
            &["--pits", "--pits"],
            &["--pits", "a.json", "--pits", "b.json"],
            &["--pit-drive", "file.csv"],
            &["--pit-drive", "file.csv", "--timing", "default"],
            &["--pit-drive", "a.csv", "a.json", "--pits", "b.json"],
            &["--pit-lane", "a.json", "--pit-drive", "a.csv", "b.json"],
            &["--pits", "a.json", "positions.csv", "100"],
            &["positions.csv"],
            &["positions.csv", "--pits", "a.json"],
            &["positions.csv", "9", "--pits", "a.json"],
            &["positions.csv", "inf", "--pits", "a.json"],
            &["positions.csv", "100", "--pits"],
            &["positions.csv", "100", "--pits", "a.json", "extra"],
            &["--timing"],
            &["--timing", "100", "200"],
            &["--timing", "100", "NaN", "400"],
            &["--timing", "default", "--timing", "100", "200", "400"],
            &["--timing", "100", "200", "400", "--timing", "default"],
            &["--pits", "--timing", "default"],
            &[
                "--timing", "default", "--pits", "a.json", "--pits", "b.json",
            ],
        ] {
            let input: Vec<_> = args.iter().map(OsString::from).collect();
            assert!(
                matches!(course(&input), Err(e) if e.kind() == io::ErrorKind::InvalidInput),
                "{args:?}"
            );
        }
    }

    #[test]
    fn invalid_and_oversized_lines_do_not_consume_the_next_command() {
        let mut input = vec![b'x'; 2 * LINE_BYTES as usize];
        input.extend_from_slice(b"\n\xff\n");
        input.extend_from_slice(br#"{"op":"grid","epoch":1,"cars":[{"number":33,"slot":24}],"releaseMs":500,"greenMs":3000}"#);
        let mut out = Vec::new();
        serve(
            &ClosedCourse::mixed().unwrap(),
            Reports::default(),
            input.as_slice(),
            &mut out,
        )
        .unwrap();
        let results: Vec<Value> = out
            .lines()
            .map(|line| serde_json::from_str(&line.unwrap()).unwrap())
            .collect();
        assert_eq!(results.len(), 3);
        assert_eq!(results[0]["ok"], false);
        assert_eq!(results[1]["ok"], false);
        assert_eq!(results[2]["cars"][0]["slot"], 24);
    }
}
