//! Use timed positions and split events from a local file or Windows capture.
//! Store one road profile and, on request, one local pit layout.
mod layout;
mod sectors;
mod setup;
use super::replay;
#[cfg(windows)]
pub use layout::record_layout;
#[cfg(windows)]
pub use sectors::record_sectors;
use server_bots_sim::race::ClosedCourse;
#[cfg(windows)]
pub use setup::record_missing;
pub use setup::{import_measurements, import_practice};
use std::{collections::BTreeMap, io};
#[cfg(windows)]
use std::{
    ffi::OsString,
    path::Path,
    thread,
    time::{Duration, Instant},
};

type Point = [f64; 3];
#[cfg(any(windows, test))]
const CARS: usize = 60;
#[cfg(any(windows, test))]
const COUNT: usize = 63;
#[cfg(any(windows, test))]
const XYZ: usize = COUNT + 1;
#[cfg(any(windows, test))]
const IDS: usize = XYZ + 3 * CARS;
#[cfg(any(windows, test))]
const PLAYER: usize = IDS + CARS;
#[cfg(any(windows, test))]
const WORDS: usize = PLAYER + 1;

#[derive(Clone)]
struct Frame {
    player: i32,
    remaining_ms: f64,
    cars: BTreeMap<i32, Point>,
}

#[cfg(any(windows, test))]
fn decode(words: &[i32; WORDS]) -> Option<Frame> {
    // Status 2 is a running session. Session 0 is practice.
    let count = usize::try_from(words[COUNT]).ok()?;
    let real = |i: usize| f64::from(f32::from_bits(words[i] as u32));
    let remaining_ms = real(38);
    if words[1] != 2
        || words[2] != 0
        || !(1..=CARS).contains(&count)
        || !remaining_ms.is_finite()
        || remaining_ms < 0.
    {
        return None;
    }
    let mut cars = BTreeMap::new();
    for i in 0..count {
        let id = words[IDS + i];
        let p: Point = std::array::from_fn(|j| real(XYZ + 3 * i + j));
        if id < 0 || !p.iter().all(|v| v.abs() <= 1e5) || cars.insert(id, p).is_some() {
            return None;
        }
    }
    Some(Frame {
        remaining_ms,
        cars,
        player: words[PLAYER],
    })
}

#[cfg(windows)]
fn snapshot() -> Option<Frame> {
    #[link(name = "kernel32")]
    extern "system" {
        fn OpenFileMappingW(access: u32, inherit: i32, name: *const u16) -> isize;
        fn MapViewOfFile(
            handle: isize,
            access: u32,
            high: u32,
            low: u32,
            size: usize,
        ) -> *const i32;
        fn CloseHandle(handle: isize) -> i32;
        fn UnmapViewOfFile(view: *const i32) -> i32;
    }
    const READ: u32 = 4;
    let name: Vec<_> = "Local\\acpmf_graphics\0".encode_utf16().collect();
    // SAFETY: The name is terminated. Map exactly WORDS aligned 32-bit
    // fields read-only. The view stays valid when the handle closes.
    let mut words = [0; WORDS];
    let stable = unsafe {
        let handle = OpenFileMappingW(READ, 0, name.as_ptr());
        if handle == 0 {
            return None;
        }
        let view = MapViewOfFile(handle, READ, 0, 0, size_of_val(&words));
        CloseHandle(handle);
        if view.is_null() {
            return None;
        }
        for i in (0..3).chain([38]).chain(COUNT..WORDS) {
            words[i] = view.add(i).read_volatile();
        }
        let same_packet = view.read_volatile() == words[0];
        UnmapViewOfFile(view);
        same_packet
    };
    if stable {
        decode(&words)
    } else {
        None
    }
}

#[derive(Default)]
struct Practice {
    // Store by car ID. The order on the graphics page can change.
    drives: BTreeMap<i32, Vec<(f64, Point)>>,
    // Event clock. Windows uses UTC. File input uses elapsed milliseconds.
    utc_ms: Vec<u64>,
    last_ms: Option<f64>,
    elapsed_ms: f64,
}

enum Update {
    Wait,
    Added,
    Stop,
}

impl Practice {
    fn observe(&mut self, frame: Frame) -> Update {
        if let Some(last) = self.last_ms {
            if last < frame.remaining_ms || self.drives.keys().ne(frame.cars.keys()) {
                return Update::Stop;
            }
            // Bound storage even if the frame rate is high.
            let delta = last - frame.remaining_ms;
            // The first graphics page can contain zero positions while
            // the garage loads. Keep the last parked sample for each car.
            if delta == 0. && self.elapsed_ms == 0. {
                for (id, position) in frame.cars {
                    if let Some(sample) = self.drives.get_mut(&id).and_then(|v| v.first_mut()) {
                        sample.1 = position;
                    }
                }
                return Update::Wait;
            }
            if delta < 32. {
                return Update::Wait;
            }
            self.elapsed_ms += delta;
        }
        self.last_ms = Some(frame.remaining_ms);
        for (id, p) in frame.cars {
            self.drives
                .entry(id)
                .or_default()
                .push((self.elapsed_ms / 1000., p));
        }
        Update::Added
    }

    fn select(&self, course: &ClosedCourse) -> io::Result<Vec<Point>> {
        let mut trials = 0;
        let mut grade = replay::GradeRetry::default();
        for samples in self.drives.values() {
            let mut part = samples.as_slice();
            while !part.is_empty() {
                let split = part
                    .windows(2)
                    .position(|pair| {
                        let [(a, p), (b, q)] = [pair[0], pair[1]];
                        let dt = b - a;
                        dt > 0.25 || (p[0] - q[0]).hypot(p[2] - q[2]).hypot(p[1] - q[1]) > 119. * dt
                    })
                    .map_or(part.len(), |i| i + 1);
                if let Some(points) =
                    replay::check(course, &part[..split], &mut trials, Some(&mut grade))
                        .map_err(io::Error::other)?
                {
                    return Ok(points);
                }
                part = &part[split..];
            }
        }
        grade.finish()
    }
}

#[cfg(windows)]
fn record(seconds: u32, parking: Option<&mut layout::Garage>) -> io::Result<Practice> {
    eprintln!("Start a timed practice session. Select Drive to start the clock.");
    capture(
        seconds,
        parking,
        |elapsed, cars| {
            if elapsed.is_multiple_of(30) {
                eprintln!("Practice time {elapsed} s. Cars {cars}.");
            }
        },
        &std::sync::atomic::AtomicBool::new(false),
    )
}

#[cfg(windows)]
fn capture(
    seconds: u32,
    mut parking: Option<&mut layout::Garage>,
    mut progress: impl FnMut(u32, usize),
    stop: &std::sync::atomic::AtomicBool,
) -> io::Result<Practice> {
    let begin = Instant::now();
    let mut last = begin;
    let mut practice = Practice::default();
    let mut report = 0.;
    // A long pause must not keep the recorder active indefinitely.
    while begin.elapsed().as_secs() < u64::from(seconds) + 300 {
        setup::check_stop(stop)?;
        thread::sleep(Duration::from_millis(12));
        let idle = last.elapsed().as_secs();
        if practice.elapsed_ms == 0. && begin.elapsed().as_secs() >= 300 {
            return Err(io::Error::other(
                "The practice clock did not start within five minutes.",
            ));
        }
        if practice.elapsed_ms > 0. && idle >= 10 {
            break;
        }
        let Some(frame) = snapshot() else { continue };
        if practice.elapsed_ms == 0. && frame.remaining_ms == 0. {
            continue;
        }
        if let Some(garage) = parking.as_mut() {
            garage.check(&frame, begin.elapsed())?;
        }
        match practice.observe(frame) {
            Update::Stop => break,
            Update::Wait => continue,
            Update::Added => {
                last = Instant::now();
                let utc = std::time::SystemTime::now()
                    .duration_since(std::time::UNIX_EPOCH)
                    .map_err(io::Error::other)?;
                practice.utc_ms.push(utc.as_millis() as u64);
            }
        }
        if practice.elapsed_ms >= report {
            progress((practice.elapsed_ms / 1000.) as u32, practice.drives.len());
            report = (practice.elapsed_ms / 1000.).floor() * 1000. + 1000.;
        }
        if practice.elapsed_ms >= f64::from(seconds) * 1000. || practice.last_ms == Some(0.) {
            break;
        }
    }
    Ok(practice)
}

#[cfg(windows)]
fn options<'a>(args: &'a [OsString], command: &str) -> io::Result<(&'a Path, u32)> {
    let usage = || {
        io::Error::other(format!(
            "Use driver {command} track-raceline.csv [seconds]. Use 60 to 1200 seconds."
        ))
    };
    let (map, seconds) = match args {
        [map] => (map, 300),
        [map, s] => (
            map,
            s.to_str()
                .and_then(|s| s.parse::<u32>().ok())
                .filter(|s| (60..=1200).contains(s))
                .ok_or_else(usage)?,
        ),
        _ => return Err(usage()),
    };
    Ok((Path::new(map), seconds))
}

#[cfg(windows)]
pub fn record_height(args: &[OsString]) -> io::Result<()> {
    let (map, seconds) = options(args, "--record-height")?;
    replay::write_height(map, |course| record(seconds, None)?.select(course))
}

#[cfg(test)]
mod tests {
    use super::*;
    use server_bots_sim::{driver::CircuitLine, mixed_course::mixed_loop};

    fn pair(ms: f32) -> [i32; WORDS] {
        let mut page = [0; WORDS];
        page[1] = 2;
        page[38] = ms.to_bits() as i32;
        page[COUNT] = 2;
        page[IDS] = 42;
        page[IDS + 1] = 5;
        page[XYZ] = 1f32.to_bits() as i32;
        page[XYZ + 3] = 2f32.to_bits() as i32;
        page
    }

    #[test]
    fn require_a_running_practice_with_unique_cars_and_finite_positions() {
        for (field, value) in [
            (1, 1),
            (1, 3),
            (2, 1),
            (2, 2),
            (38, (-1f32).to_bits() as i32),
            (38, f32::NAN.to_bits() as i32),
            (COUNT, 0),
            (COUNT, 61),
            (XYZ + 4, f32::INFINITY.to_bits() as i32),
            (IDS, 5),
            (IDS + 1, -1),
        ] {
            let mut page = pair(1234.);
            page[field] = value;
            assert!(decode(&page).is_none());
        }
    }

    #[test]
    fn use_car_ids_and_stop_before_a_new_session_or_roster() {
        let mut run = Practice::default();
        assert!(matches!(
            run.observe(decode(&pair(10000.)).unwrap()),
            Update::Added
        ));
        assert!(matches!(
            run.observe(decode(&pair(9990.)).unwrap()),
            Update::Wait
        ));
        let mut reversed = pair(9960.);
        reversed.swap(IDS, IDS + 1);
        assert!(matches!(
            run.observe(decode(&reversed).unwrap()),
            Update::Added
        ));
        assert_eq!(run.drives[&42], [(0., [1., 0., 0.]), (0.04, [2., 0., 0.])]);
        assert!(matches!(
            run.observe(decode(&pair(20000.)).unwrap()),
            Update::Stop
        ));
        let mut replacement = pair(9900.);
        replacement[IDS] = 7;
        assert!(matches!(
            run.observe(decode(&replacement).unwrap()),
            Update::Stop
        ));
        assert_eq!(run.drives[&42].len(), 2);
    }

    #[test]
    fn do_not_connect_a_gap_or_a_jump_but_keep_a_later_lap() {
        let points = mixed_loop();
        let map = serde_json::to_vec(&serde_json::json!({"points":points})).unwrap();
        let course = super::super::track_outline::read(&map[..], None).unwrap();
        let line = CircuitLine::new(&points).unwrap();
        let n = line.length_m().ceil() as usize;
        let drive = |count: usize, gap: f64| {
            let mut session = Practice::default();
            for i in 0..count {
                let [x, z] = line.point((i as f64).rem_euclid(line.length_m()));
                let skip = if i >= n / 2 { gap } else { 0. };
                let y = if i == n / 2 && gap == 0. {
                    300.
                } else {
                    10. + x * 0.01
                };
                let car = [x, y, z];
                session.observe(Frame {
                    player: 5,
                    remaining_ms: 300000. - 40. * i as f64 - skip,
                    cars: BTreeMap::from([(5, car)]),
                });
            }
            session.select(&course)
        };
        for gap in [0., 500.] {
            assert!(drive(n + 100, gap).is_err());
            let valid = drive(n * 3, gap).unwrap();
            assert!(valid
                .iter()
                .all(|[x, y, _]| (10. + x * 0.01 - y).abs() < 0.0001));
        }
    }

    #[cfg(windows)]
    #[test]
    fn reject_bad_arguments_before_waiting_for_a_session() {
        for s in ["0", "59", "1201", "1.5", "-75"] {
            assert!(record_height(&["track-raceline.csv".into(), s.into()])
                .unwrap_err()
                .to_string()
                .contains("seconds"));
        }
        assert!(record_height(&["road.json".into()]).is_err());
    }
}
