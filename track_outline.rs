//! Construct a local test circuit from one ordered lap in metres.
use serde::Deserialize;
use server_bots_sim::{driver::CircuitLine, race::ClosedCourse};
use std::{
    fs::File,
    io::{ErrorKind, Read},
    path::Path,
};

const LIMIT: u64 = 8 * 1024 * 1024;
const LINE_SUFFIX: &str = "-raceline.csv";

pub(super) fn line_name(path: &Path) -> Option<&str> {
    let name = path.file_name()?.to_str()?;
    let (prefix, suffix) = name.split_at_checked(name.len().checked_sub(LINE_SUFFIX.len())?)?;
    (!prefix.is_empty() && suffix.eq_ignore_ascii_case(LINE_SUFFIX)).then_some(prefix)
}

/// Only a racing line can select local sector and position files.
pub fn open(path: &Path, gates: Option<[f64; 3]>) -> Result<ClosedCourse, String> {
    open_map(path, gates, false)
}

/// A controller that selects a measured layout must not get a flat road
/// if the position file is absent when the reader opens it.
pub(super) fn open_map(
    path: &Path,
    gates: Option<[f64; 3]>,
    measured: bool,
) -> Result<ClosedCourse, String> {
    open_with_sectors(path, gates, measured).map(|(course, _)| course)
}

pub(super) fn open_with_sectors(
    path: &Path,
    gates: Option<[f64; 3]>,
    measured: bool,
) -> Result<(ClosedCourse, Option<[f64; 2]>), String> {
    let file = File::open(path).map_err(|_| "Cannot open the track file.")?;
    let Some(prefix) = line_name(path) else {
        if measured {
            return Err("Use a racing line with a position file.".into());
        }
        return read(file, gates).map(|course| (course, None));
    };
    let points = line_points(file)?;
    let timing = read_sectors(&path.with_file_name(format!("{prefix}-segments.json")))?;
    if measured && timing.is_none() && gates.is_none() {
        return Err(format!(
            "Set both sectors in {prefix}-segments.json or supply three timing distances."
        ));
    }
    let course = prepare(Outline { points, timing }, gates)?;
    let positions = path.with_file_name(format!("{prefix}-positions.csv"));
    let course = match File::open(&positions) {
        Ok(file) => {
            recorded_heights(course, file).map_err(|e| format!("Check {prefix}-positions.csv. {e}"))
        }
        Err(err) if !measured && err.kind() == ErrorKind::NotFound => Ok(course),
        Err(_) => Err(format!("Cannot open {prefix}-positions.csv.")),
    }?;
    Ok((course, timing))
}

fn recorded_heights(course: ClosedCourse, file: impl Read) -> Result<ClosedCourse, String> {
    const BYTES: u64 = 24 * 1024 * 1024;
    let mut data = Vec::new();
    file.take(BYTES + 1)
        .read_to_end(&mut data)
        .map_err(|_| "Cannot read the position file.")?;
    if data.len() as u64 > BYTES {
        return Err("Use at most 24 MiB for positions.".into());
    }
    let csv = std::str::from_utf8(&data).map_err(|_| "Use UTF-8 for positions.")?;
    if csv.lines().nth(400_001).is_some() {
        return Err("Use at most 400,000 positions.".into());
    }
    let positions = server_bots_sim::trajectory::positions(csv)?;
    course.with_recorded_heights(&positions)
}

pub(super) fn line_points(file: impl Read) -> Result<Vec<[f64; 2]>, String> {
    let data = text(file, "track")?;
    let mut rows = data.trim_start_matches('\u{feff}').lines();
    if rows.next().map(str::trim) != Some("x,z") {
        return Err("Use x,z as the first line of the CSV file.".into());
    }
    let mut points = Vec::new();
    for row in rows {
        if points.len() == 100_000 {
            return Err("Use at most 100,000 points.".into());
        }
        let error = || format!("Check x,z on line {}.", points.len() + 2);
        let (x, z) = row.split_once(',').ok_or_else(error)?;
        let parse = |s: &str| {
            s.trim()
                .parse::<f64>()
                .ok()
                .filter(|n| n.is_finite())
                .ok_or_else(error)
        };
        points.push([parse(x)?, parse(z)?]);
    }
    Ok(points)
}

/// An absent file or key permits a fallback. Invalid data does not.
pub fn read_sectors(path: &Path) -> Result<Option<[f64; 2]>, String> {
    match File::open(path) {
        Ok(file) => sector_ends(file),
        Err(err) if err.kind() == ErrorKind::NotFound => Ok(None),
        Err(_) => Err("Cannot open the sector file.".into()),
    }
}

fn sector_ends(file: impl Read) -> Result<Option<[f64; 2]>, String> {
    // Ignore other segment data without building a tree of the whole file.
    // An absent sectors object selects local timing. A null object is invalid.
    #[derive(Deserialize)]
    struct Segments {
        #[serde(default, deserialize_with = "ends")]
        sectors: Option<[f64; 2]>,
    }
    fn ends<'de, D: serde::Deserializer<'de>>(d: D) -> Result<Option<[f64; 2]>, D::Error> {
        // Demand a map. Derived structs also accept positional arrays.
        // Deserialize directly so a second value cannot replace the first.
        #[derive(Deserialize)]
        #[serde(rename_all = "camelCase")]
        struct Ends {
            s1_end: f64,
            s2_end: f64,
        }
        struct Object;
        impl<'de> serde::de::Visitor<'de> for Object {
            type Value = Ends;

            fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
                f.write_str("a sector object")
            }

            fn visit_map<A: serde::de::MapAccess<'de>>(self, map: A) -> Result<Ends, A::Error> {
                Ends::deserialize(serde::de::value::MapAccessDeserializer::new(map))
            }
        }
        let fields = d.deserialize_map(Object)?;
        Ok(Some([fields.s1_end, fields.s2_end]))
    }
    let data = text(file, "sector")?;
    let err = "Check sectors.s1End and sectors.s2End in the sector file.";
    let text = data.trim_start_matches('\u{feff}').trim_start();
    if !text.starts_with('{') {
        return Err(err.into());
    }
    let document: Segments = serde_json::from_str(text).map_err(|_| err)?;
    Ok(document.sectors)
}

#[derive(Deserialize)]
struct Outline {
    points: Vec<[f64; 2]>,
    #[serde(
        rename = "timingFromFirstPoint",
        default,
        deserialize_with = "fractions"
    )]
    timing: Option<[f64; 2]>,
}

// A missing field keeps the generated lines. A value of null is an error.
fn fractions<'de, D: serde::Deserializer<'de>>(d: D) -> Result<Option<[f64; 2]>, D::Error> {
    <[f64; 2]>::deserialize(d).map(Some)
}

fn distance([x, z]: [f64; 2], [u, v]: [f64; 2]) -> f64 {
    (x - u).hypot(z - v)
}

fn text(file: impl Read, kind: &str) -> Result<String, String> {
    let mut data = Vec::new();
    file.take(LIMIT + 1)
        .read_to_end(&mut data)
        .map_err(|_| format!("Cannot read the {kind} file."))?;
    if data.len() as u64 > LIMIT {
        return Err(format!("Use a {kind} file of at most 8 MiB."));
    }
    String::from_utf8(data).map_err(|_| format!("Use UTF-8 for the {kind} file."))
}

/// Accept an open or closed point list. Close only a short final segment.
pub fn read(file: impl Read, gates: Option<[f64; 3]>) -> Result<ClosedCourse, String> {
    let text = text(file, "track")?;
    // A derived struct also accepts a positional array. A track must
    // identify its coordinates with the points key.
    if !text.trim_start().starts_with('{') {
        return Err("Use a JSON object with a points array.".into());
    }
    let outline = serde_json::from_str(&text).map_err(|_| {
        "Use [x, z] points and two sector fractions if you supply timingFromFirstPoint."
    })?;
    prepare(outline, gates)
}

pub(super) fn smooth(mut points: Vec<[f64; 2]>) -> Result<Vec<[f64; 2]>, String> {
    if !(32..=100_000).contains(&points.len()) || points.iter().flatten().any(|v| v.abs() > 1e6) {
        return Err("Use 32 to 100,000 points within 1,000 km of the origin.".into());
    }
    if points.last() != points.first() {
        points.push(points[0]);
    }
    if points.windows(2).any(|p| distance(p[0], p[1]) > 25.) {
        return Err("Give one complete lap with no gap above 25 m.".into());
    }
    let line = CircuitLine::new(&points)?;
    let length = line.length_m();
    if !(500.0..=30_000.).contains(&length) {
        return Err("Use a circuit from 500 m to 30 km.".into());
    }
    let n = length.round() as usize;
    let mut lap: Vec<_> = (0..n)
        .map(|i| line.point(length * i as f64 / n as f64))
        .collect();
    // Filter the sampled line across the seam. Use distances, not the
    // input sample count, so the filter has the same width on every road.
    let mut next = vec![[0.; 2]; n];
    for _ in 0..2 {
        for (i, p) in next.iter_mut().enumerate() {
            let mut sum = [0.; 2];
            for j in 0..=8 {
                let [x, z] = lap[(i + n + j - 4) % n];
                sum[0] += x;
                sum[1] += z;
            }
            *p = [sum[0] / 9., sum[1] / 9.];
        }
        std::mem::swap(&mut next, &mut lap);
    }
    Ok(lap)
}

fn prepare(
    Outline { points, timing }: Outline,
    gates: Option<[f64; 3]>,
) -> Result<ClosedCourse, String> {
    prepare_lap(smooth(points)?, timing, gates)
}

pub(super) fn prepare_lap(
    mut lap: Vec<[f64; 2]>,
    timing: Option<[f64; 2]>,
    gates: Option<[f64; 3]>,
) -> Result<ClosedCourse, String> {
    let n = lap.len();
    // Put the signal 270 m into the straightest 330 m span. For a fixed
    // finish, keep the finish clear of the signal and the last grid row.
    // The pit boxes and the grid still need a straight section of road.
    let mut finish_m = vec![0.; n];
    let mut len = 0.;
    for i in (0..n).rev() {
        len += distance(lap[i], lap[(i + 1) % n]);
        finish_m[i] = len;
    }
    let chord = |i: usize| distance(lap[i], lap[(i + 330) % n]);
    let first = (0..n)
        .filter(|&i| timing.is_none() || (11.0..len - 110.).contains(&finish_m[(i + 270) % n]))
        .max_by(|&a, &b| chord(a).total_cmp(&chord(b)))
        .ok_or("No room for the grid near the finish.")?;
    let rotation = (first + 270) % n;
    lap.rotate_left(rotation);
    lap.push(lap[0]);
    if let Some(sectors) = timing {
        if gates.is_some() {
            return Err(
                "Select either sector fractions in the file or explicit timing distances.".into(),
            );
        }
        return ClosedCourse::from_sector_fractions(&lap, finish_m[rotation], sectors);
    }
    let len: f64 = lap.windows(2).map(|p| distance(p[0], p[1])).sum();
    ClosedCourse::new(&lap, gates.unwrap_or([100., len / 3., len * 2. / 3.]))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parse(points: &[[f64; 2]]) -> Result<ClosedCourse, String> {
        let data = serde_json::to_vec(&serde_json::json!({"points":points})).unwrap();
        read(&data[..], None)
    }

    #[test]
    fn a_racing_line_has_two_finite_values_per_row() {
        let csv = "\u{feff}x,z\r\n1.5, -2.0\r\n0,3\r\n";
        assert_eq!(line_points(csv.as_bytes()).unwrap(), [[1.5, -2.], [0., 3.]]);
        for row in ["1,2,3", "1,", "inf,1", "1,NaN", ",", " ", "a,b"] {
            assert!(line_points(format!("x,z\n{row}\n").as_bytes()).is_err());
        }
        assert!(line_points(&b"tick,x_m,y_m,z_m\n"[..]).is_err());
        assert!(line_points(format!("x,z\n{}", "0,1\n".repeat(100001)).as_bytes()).is_err());
        assert_eq!(line_name(Path::new("Übung-Raceline.CSV")), Some("Übung"));
        for name in [
            "lap.csv",
            "-raceline.csv",
            "a-raceline.csv.tmp",
            "ä12345678901",
        ] {
            assert_eq!(line_name(Path::new(name)), None);
        }
    }

    #[test]
    fn only_missing_sector_data_selects_automatic_lines() {
        let error = sector_ends(&[0xff][..]).unwrap_err();
        assert!(error.contains("sector file") && error.contains("UTF-8"));
        let error = sector_ends(std::io::repeat(0)).unwrap_err();
        assert!(error.contains("sector file") && error.contains("8 MiB"));
        assert_eq!(sector_ends(&br#"{"segments":[]}"#[..]).unwrap(), None);
        let valid = br#"{"sectors":{"s1End":0.33,"s2End":0.71,"source":"test"}}"#;
        assert_eq!(sector_ends(&valid[..]).unwrap(), Some([0.33, 0.71]));
        for data in [
            r#"{"sectors":null}"#,
            r#"{"sectors":{"s1End":0.25,"s1End":0.28,"s2End":0.7}}"#,
            r#"{"sectors":{"s1End":0.25,"s2End":0.7,"s2End":0.8}}"#,
            r#"{"sectors":[0.25,0.7]}"#,
            r#"{"sectors":{"s1End":0.26}}"#,
            r#"{"sectors":[0.26,0.71]}"#,
            r#"{"sectors":{"s1End":"0.3","s2End":0.71}}"#,
            "[]",
            "{",
        ] {
            assert!(sector_ends(data.as_bytes()).is_err(), "{data}");
        }
    }

    #[test]
    fn the_finish_follows_the_first_sample_even_when_the_grid_moves() {
        let mut points = server_bots_sim::mixed_course::mixed_loop();
        points.pop();
        for shift in [0, 41] {
            points.rotate_left(shift);
            let data = serde_json::to_vec(&serde_json::json!({
                "points":points, "timingFromFirstPoint":[0.26,0.71]
            }))
            .unwrap();
            let course = read(&data[..], None).unwrap();
            let line = CircuitLine::new(course.outline()).unwrap();
            assert!(distance(line.point(course.finish_m()), points[0]) < 0.001);
            assert!(read(&data[..], Some([100., 500., 750.])).is_err());
        }
    }

    #[test]
    fn explicit_bad_sector_positions_cannot_select_automatic_timing() {
        let points = server_bots_sim::mixed_course::mixed_loop();
        for pair in [
            "null",
            "[0.1]",
            "[0.1,0.2,0.3]",
            "[0.5,0.4]",
            "[0,0.5]",
            "[0.2,1]",
            "[0.1,0.1]",
        ] {
            let data = format!(
                r#"{{"points":{},"timingFromFirstPoint":{pair}}}"#,
                serde_json::to_string(&points).unwrap()
            );
            assert!(read(data.as_bytes(), None).is_err(), "{pair}");
        }
    }

    #[test]
    fn reject_positional_arrays_and_invalid_text_in_extra_fields() {
        let points = server_bots_sim::mixed_course::mixed_loop();
        let array = serde_json::to_vec(&[&points]).unwrap();
        assert!(read(&array[..], None).is_err());
        let mut data = serde_json::to_vec(&serde_json::json!({"points":points})).unwrap();
        data.pop();
        data.extend_from_slice(b",\"note\":\"\xff\"}");
        assert!(read(&data[..], None).is_err());
    }

    #[test]
    fn the_json_reader_preserves_a_gap_at_the_limit() {
        // Parse these coordinates with the same precision in both programs.
        let data = r#"{"points":[[75.00000000000003,0],[100.00000000000003,0]]}"#;
        let points = serde_json::from_str::<Outline>(data).unwrap().points;
        assert_eq!(distance(points[0], points[1]), 25.);
    }

    #[test]
    fn a_short_closing_gap_gives_the_same_course_as_a_closed_loop() {
        let points = server_bots_sim::mixed_course::mixed_loop();
        let complete = parse(&points).unwrap();
        let open = parse(&points[..points.len() - 1]).unwrap();
        assert_eq!(open.outline(), complete.outline());
        assert_eq!(open.length_m(), complete.length_m());
    }

    #[test]
    fn reject_large_files_incomplete_laps_and_invalid_coordinates() {
        assert!(read(std::io::repeat(b' '), None)
            .err()
            .unwrap()
            .contains("8 MiB"));
        assert!(read(&b"{\"points\":[[0,1,2]]}"[..], None).is_err());
        assert!(parse(&[[0., 0.]; 31]).is_err());
        let mut points = server_bots_sim::mixed_course::mixed_loop();
        assert!(parse(&points[..points.len() / 2]).is_err());
        let mut twice = points.clone();
        twice.extend_from_slice(&points);
        assert!(parse(&twice).is_err());
        points[2][0] = 1_000_001.;
        assert!(parse(&points).is_err());
    }
}
