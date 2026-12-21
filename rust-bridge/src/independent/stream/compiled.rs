//! Store only the prepared road, timing lines and pit geometry.
//! All numbers are little-endian. The envelope (for example gzip) must
//! check the integrity of the bytes. This format is not encryption.
use super::{server_track, ClosedCourse};
use server_bots_sim::{gearing::Calibration, race::PitLane};
use std::{
    io::{self, Read},
    path::Path,
};

// The final byte specifies the format version. Change it if the order
// of track IDs changes. The app and compiler use the same table.
const HEADER: [u8; 4] = [0x89, b'S', b'B', 1];

fn invalid() -> io::Error {
    io::Error::new(
        io::ErrorKind::InvalidData,
        "Check the compiled circuit and its version.",
    )
}

fn track_number(id: &str) -> io::Result<u8> {
    server_track::CIRCUITS
        .iter()
        .position(|&(key, _)| key == id)
        .map(|i| i as u8)
        .ok_or_else(invalid)
}

/// Compile one set of measurements. Do not include the position recording,
/// file names, recording times, metadata or source documents.
pub fn compile_layout(id: &str, folder: &Path) -> io::Result<Vec<u8>> {
    let (course, timing, pits) = server_track::components(id.as_ref(), folder, None)?;
    let [s1, s2] = timing.ok_or_else(invalid)?;
    let heights = course.relative_heights().ok_or_else(invalid)?;
    let mut data = HEADER.to_vec();
    data.push(track_number(id)?);
    for n in [
        course.outline().len(),
        pits.lane.len(),
        pits.limit_end,
        pits.yield_at,
        pits.boxes.len(),
    ] {
        data.extend(u16::try_from(n).map_err(|_| invalid())?.to_le_bytes());
    }
    for value in [
        course.finish_m(),
        s1,
        s2,
        course.green_y_m(),
        pits.speed_limit_kmh,
    ] {
        data.extend(value.to_le_bytes());
    }
    for (&[x, z], height) in course.outline().iter().zip(heights) {
        data.extend([x, z, height].into_iter().flat_map(f64::to_le_bytes));
    }
    for &point in &pits.lane {
        data.extend(point.into_iter().flat_map(f64::to_le_bytes));
    }
    for &(slot, point) in &pits.boxes {
        data.push(slot);
        data.extend(point.into_iter().flat_map(f64::to_le_bytes));
    }
    validate_layout(id, &data)?;
    Ok(data)
}

struct Reader<'a>(&'a [u8]);

impl Reader<'_> {
    fn take<const N: usize>(&mut self) -> io::Result<[u8; N]> {
        let mut value = [0; N];
        self.0.read_exact(&mut value)?;
        Ok(value)
    }

    fn count(&mut self) -> io::Result<usize> {
        Ok(usize::from(u16::from_le_bytes(self.take()?)))
    }

    fn number(&mut self) -> io::Result<f64> {
        let n = f64::from_le_bytes(self.take()?);
        if !n.is_finite() {
            return Err(invalid());
        }
        Ok(n)
    }

    fn point(&mut self) -> io::Result<[f64; 3]> {
        Ok([self.number()?, self.number()?, self.number()?])
    }
}

struct Layout {
    points: Vec<[f64; 2]>,
    heights: Vec<f64>,
    green_y_m: f64,
    finish: f64,
    sectors: [f64; 2],
    pits: PitLane,
}

fn decode(id: &str, data: &[u8]) -> io::Result<Layout> {
    let mut input = Reader(data);
    if input.take()? != HEADER || input.take::<1>()?[0] != track_number(id)? {
        return Err(invalid());
    }
    let n = input.count()?;
    let m = input.count()?;
    let limit_end = input.count()?;
    let yield_at = input.count()?;
    let count = input.count()?;
    let finish = input.number()?;
    let sectors = [input.number()?, input.number()?];
    let green_y_m = input.number()?;
    let speed_limit_kmh = input.number()?;
    // Each road or lane vertex uses three doubles. A box has one extra byte.
    if !(501..=30_001).contains(&n)
        || !(3..=4096).contains(&m)
        || !(1..=24).contains(&count)
        || input.0.len() != (n + m) * 24 + count * 25
    {
        return Err(invalid());
    }
    let mut points = Vec::with_capacity(n);
    let mut heights = Vec::with_capacity(n);
    for _ in 0..n {
        let [x, z, y] = input.point()?;
        points.push([x, z]);
        heights.push(y);
    }
    if points.first() != points.last()
        || points
            .windows(2)
            .any(|w| !(0.8..=1.2).contains(&(w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])))
    {
        return Err(invalid());
    }
    let mut lane = Vec::with_capacity(m);
    for _ in 0..m {
        lane.push(input.point()?);
    }
    let mut boxes = Vec::with_capacity(count);
    for _ in 0..count {
        boxes.push((input.take::<1>()?[0], input.point()?));
    }
    let pits = PitLane {
        lane,
        boxes,
        limit_end,
        yield_at,
        speed_limit_kmh,
    };
    Ok(Layout {
        points,
        heights,
        green_y_m,
        finish,
        sectors,
        pits,
    })
}

/// Get the closed X/Z path for the map without a simulation or a pit trial.
/// Use validate_layout to check if a circuit is ready to drive.
pub fn layout_outline(id: &str, data: &[u8]) -> io::Result<Vec<[f64; 2]>> {
    Ok(decode(id, data)?.points)
}

/// Rebuild and check the circuit. Set the transmission before the pit trials.
pub fn layout_course(
    id: &str,
    data: &[u8],
    gearing: Option<Calibration>,
) -> io::Result<ClosedCourse> {
    let layout = decode(id, data)?;
    let course = ClosedCourse::from_sector_fractions(&layout.points, layout.finish, layout.sectors)
        .and_then(|c| c.with_height_profile(layout.green_y_m, &layout.heights))
        .map_err(io::Error::other)?;
    server_track::with_lane(course, layout.pits, gearing)
}

/// Check the road, heights, timing lines and pit routes with the default gearing.
pub fn validate_layout(id: &str, data: &[u8]) -> io::Result<()> {
    layout_course(id, data, None).map(drop)
}

#[test]
#[ignore = "requires local circuit measurements in BOT_TEST_LAYOUTS"]
fn compare_compiled_and_local_circuits() {
    use server_bots_sim::race::PracticeField;
    let path = std::env::var_os("BOT_TEST_LAYOUTS").unwrap();
    let folder = Path::new(&path);
    let slots: Vec<_> = (1..=24).collect();
    for &(id, _) in &server_track::CIRCUITS {
        let raw = server_track::load(id.as_ref(), folder, None).unwrap();
        let bytes = compile_layout(id, folder).unwrap();
        let restored = layout_course(id, &bytes, None).unwrap();
        assert_eq!(layout_outline(id, &bytes).unwrap(), raw.outline());
        assert_eq!(restored.outline(), raw.outline());
        assert_eq!(restored.green_y_m(), raw.green_y_m());
        assert_eq!(restored.relative_heights(), raw.relative_heights());
        assert_eq!(restored.finish_m(), raw.finish_m());
        assert_eq!(restored.length_m(), raw.length_m());
        let mut before = PracticeField::new_at(&raw, &slots, 0).unwrap();
        let mut after = PracticeField::new_at(&restored, &slots, 0).unwrap();
        assert_eq!(before.cars(), after.cars());
        for _ in 0..400 {
            assert_eq!(before.step(true).unwrap(), after.step(true).unwrap());
        }
        println!("{id}: {} bytes. All 24 cars agree.", bytes.len());
    }
}
