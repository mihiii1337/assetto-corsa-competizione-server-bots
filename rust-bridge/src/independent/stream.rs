//! Line-oriented transport for local controllers. A caller can advance
//! several ticks per message without losing lap events inside the batch.
use super::{Entry, Worker};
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

// A derived struct also accepts [number, slot]. Require names so that a
// pair of small integers cannot silently exchange the car and grid slot.
impl<'de> Deserialize<'de> for Entry {
    fn deserialize<D: Deserializer<'de>>(input: D) -> Result<Self, D::Error> {
        struct Car;
        impl<'de> Visitor<'de> for Car {
            type Value = Entry;

            fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
                f.write_str("a car with a number and a slot")
            }

            fn visit_map<A: MapAccess<'de>>(self, map: A) -> Result<Entry, A::Error> {
                #[derive(Deserialize)]
                #[serde(deny_unknown_fields)]
                struct Fields {
                    number: u16,
                    slot: u8,
                }
                let Fields { number, slot } = Fields::deserialize(MapAccessDeserializer::new(map))?;
                Ok(Entry { number, slot })
            }
        }
        input.deserialize_map(Car)
    }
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
    Assign {
        epoch: u64,
        cars: Vec<Entry>,
    },
    Advance {
        epoch: u64,
        ticks: u32,
    },
}

fn handle<'a>(
    course: &'a ClosedCourse,
    field: &mut Option<Worker<'a>>,
    line: &[u8],
) -> Result<Value, String> {
    // An internally tagged enum also accepts positional arrays. Check
    // the outer JSON type before the decoder can interpret the command.
    if line.trim_ascii_start().first() != Some(&b'{') {
        return Err("Send a JSON object for each command.".into());
    }
    let command: Command = serde_json::from_slice(line).map_err(|_| "Invalid field command.")?;
    match command {
        Command::Grid {
            epoch,
            cars,
            start_ms,
            release_ms,
            green_ms,
        } => {
            if field.as_ref().is_some_and(|w| w.epoch() >= epoch) {
                return Err("Use a higher epoch for a new grid.".into());
            }
            *field = Some(Worker::new(
                course, cars, epoch, start_ms, release_ms, green_ms,
            )?);
        }
        Command::Assign { epoch, cars } => {
            field
                .as_mut()
                .ok_or("Set the grid first.")?
                .assign(epoch, cars)?;
        }
        Command::Advance { epoch, ticks } => {
            field
                .as_mut()
                .ok_or("Set the grid first.")?
                .advance(epoch, ticks)?;
        }
    }
    let current = field.as_ref().ok_or("Set the grid first.")?;
    let cars: Vec<_> = current
        .cars()
        .map(|(number, car)| {
            let s = car.state;
            let motion = car.motion;
            json!({
                "number":number, "slot":motion.slot, "stationM":car.station_m,
                "xM":motion.center[0], "zM":motion.center[1], "yawRad":motion.yaw_rad,
                "speedKmh":motion.speed_mps*3.6, "wheelRad":motion.wheel_rad,
                "heightM":car.elevation_m, "grade":car.grade,
                "gear":s.gear, "rpm":s.rpm, "yawRateRps":s.yaw_rate_rps,
                "throttle":car.controls.throttle, "brake":car.controls.brake,
                "steer":car.controls.steer, "completed":car.completed,
                "bestMs":car.best.map(|lap| lap.elapsed_ms())
            })
        })
        .collect();
    let phase = match current.phase() {
        Phase::Hold => "hold",
        Phase::Formation => "formation",
        Phase::Green => "green",
    };
    Ok(json!({
        "ok":true, "epoch":current.epoch(), "tick":current.tick(), "phase":phase,
        "stampMs":current.stamp_ms(), "cars":cars, "laps":current.finishes()
    }))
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
