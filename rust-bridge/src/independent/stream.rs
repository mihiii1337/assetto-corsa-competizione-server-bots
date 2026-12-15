//! Line-oriented transport for local controllers. A caller can advance
//! several ticks per message without losing lap events inside the batch.
use super::{Entry, Observation, Pits, Session, Traffic, Worker};
use serde::{
    de::{value::MapAccessDeserializer, MapAccess, Visitor},
    Deserialize, Deserializer,
};
use serde_json::{json, Value};
use server_bots_sim::{race::ClosedCourse, rolling::Phase, trajectory};
use std::{
    fs::File,
    io::{self, BufRead, Read, Write},
};

const LINE_BYTES: u64 = 8192;
const NEED_SESSION: &str = "Start a pit session or set the grid first.";

// A derived struct also accepts a positional array. Require field names
// for assignments, observations and their clock.
fn object<'de, D: Deserializer<'de>, T: Deserialize<'de>>(input: D) -> Result<T, D::Error> {
    struct Named<T>(std::marker::PhantomData<T>);
    impl<'de, T: Deserialize<'de>> Visitor<'de> for Named<T> {
        type Value = T;

        fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            f.write_str("an object with named fields")
        }

        fn visit_map<A: MapAccess<'de>>(self, map: A) -> Result<T, A::Error> {
            T::deserialize(MapAccessDeserializer::new(map))
        }
    }
    input.deserialize_map(Named(std::marker::PhantomData))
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

#[derive(Deserialize)]
#[serde(
    tag = "op",
    rename_all = "lowercase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum Command {
    Grid {
        epoch: u64,
        cars: Vec<Entry>,
        #[serde(default)]
        start_ms: u32,
        release_ms: u32,
        green_ms: u32,
    },
    Pits {
        session: String,
        epoch: u64,
        cars: Vec<Entry>,
        #[serde(default)]
        start_ms: u32,
        release_ms: u32,
    },
    Assign {
        epoch: u64,
        cars: Vec<Entry>,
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
    },
}

enum Active<'a> {
    Race(Box<Worker<'a>>),
    Pits(String, Box<Pits<'a>>),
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

    fn reply(&self) -> Value {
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
                report
            })
            .collect();
        json!({
            "ok":true, "session":name, "epoch":session.epoch, "tick":tick, "phase":phase,
            "stampMs":session.stamp_ms(tick), "cars":cars, "laps":session.finishes
        })
    }
}

fn handle<'a>(
    course: &'a ClosedCourse,
    field: &mut Option<Active<'a>>,
    line: &[u8],
) -> Result<Value, String> {
    // An internally tagged enum also accepts positional arrays. Check
    // the outer JSON type before the decoder can interpret the command.
    if line.trim_ascii_start().first() != Some(&b'{') {
        return Err("Send a JSON object for each command.".into());
    }
    let command: Command = serde_json::from_slice(line).map_err(|_| "Invalid field command.")?;
    match command {
        Command::Grid { epoch, .. } | Command::Pits { epoch, .. }
            if field.as_ref().is_some_and(|w| w.session().epoch >= epoch) =>
        {
            return Err("Use a higher epoch for a new session.".into());
        }
        Command::Grid {
            epoch,
            cars,
            start_ms,
            release_ms,
            green_ms,
        } => {
            let worker = Worker::new(course, cars, epoch, start_ms, release_ms, green_ms)?;
            *field = Some(Active::Race(Box::new(worker)));
        }
        Command::Pits {
            session,
            epoch,
            cars,
            start_ms,
            release_ms,
        } => {
            if !matches!(session.as_str(), "practice" | "qualifying") {
                return Err("Use practice or qualifying for a pit session.".into());
            }
            let worker = Pits::new(course, cars, epoch, start_ms, release_ms)?;
            *field = Some(Active::Pits(session, Box::new(worker)));
        }
        Command::Assign { epoch, cars } => match field.as_mut().ok_or(NEED_SESSION)? {
            Active::Race(w) => w.assign(epoch, cars)?,
            Active::Pits(_, w) => w.assign(epoch, cars)?,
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
        } => match field.as_mut().ok_or(NEED_SESSION)? {
            Active::Race(w) => w.advance_with_traffic(epoch, ticks, traffic.as_ref())?,
            Active::Pits(_, w) => w.advance_with_traffic(epoch, ticks, traffic.as_ref())?,
        },
    }
    Ok(field.as_ref().ok_or(NEED_SESSION)?.reply())
}

fn serve(course: &ClosedCourse, mut input: impl BufRead, mut output: impl Write) -> io::Result<()> {
    let mut field = None;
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
            handle(course, &mut field, &buf)
        };
        let reply = result.unwrap_or_else(|error| json!({"ok":false,"error":error}));
        serde_json::to_writer(&mut output, &reply)?;
        output.write_all(b"\n")?;
        output.flush()?;
    }
}

fn course() -> io::Result<ClosedCourse> {
    let mut args = std::env::args_os().skip(2);
    let Some(path) = args.next() else {
        return ClosedCourse::mixed().map_err(io::Error::other);
    };
    let crossing = args
        .next()
        .and_then(|s| s.to_str()?.parse::<f64>().ok())
        .filter(|s| s.is_finite() && *s >= 10. && args.next().is_none())
        .ok_or_else(|| io::Error::other("Use --field or --field positions.csv crossing_m."))?;
    const LIMIT: u64 = 24 * 1024 * 1024;
    let mut csv = String::new();
    File::open(path)?.take(LIMIT + 1).read_to_string(&mut csv)?;
    if csv.len() as u64 > LIMIT || csv.lines().nth(400_001).is_some() {
        return Err(io::Error::other(
            "Use at most 24 MiB and 400,000 positions.",
        ));
    }
    let points = trajectory::positions(&csv).map_err(io::Error::other)?;
    ClosedCourse::from_recording(&points, crossing).map_err(io::Error::other)
}

pub fn run() -> io::Result<()> {
    serve(&course()?, io::stdin().lock(), io::stdout().lock())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn invalid_and_oversized_lines_do_not_consume_the_next_command() {
        let mut input = vec![b'x'; 2 * LINE_BYTES as usize];
        input.extend_from_slice(b"\n\xff\n");
        input.extend_from_slice(br#"{"op":"grid","epoch":1,"cars":[{"number":33,"slot":24}],"releaseMs":500,"greenMs":3000}"#);
        let mut out = Vec::new();
        serve(&ClosedCourse::mixed().unwrap(), input.as_slice(), &mut out).unwrap();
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
