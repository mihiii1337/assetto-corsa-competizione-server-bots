//! Construct a local, flat test circuit from one ordered lap in metres.
use serde::Deserialize;
use server_bots_sim::{driver::CircuitLine, race::ClosedCourse};
use std::io::Read;

#[derive(Deserialize)]
struct Outline {
    points: Vec<[f64; 2]>,
}

fn distance([x, z]: [f64; 2], [u, v]: [f64; 2]) -> f64 {
    (x - u).hypot(z - v)
}

/// Accept an open or closed point list. Close only a short final segment.
pub fn read(file: impl Read, gates: Option<[f64; 3]>) -> Result<ClosedCourse, String> {
    const LIMIT: u64 = 8 * 1024 * 1024;
    let mut data = Vec::new();
    file.take(LIMIT + 1)
        .read_to_end(&mut data)
        .map_err(|_| "Cannot read the track file.")?;
    if data.len() as u64 > LIMIT {
        return Err("Use a track file of at most 8 MiB.".into());
    }
    let text = std::str::from_utf8(&data).map_err(|_| "Use UTF-8 for the track file.")?;
    // A derived struct also accepts a positional array. A track must
    // identify its coordinates with the points key.
    if !text.trim_start().starts_with('{') {
        return Err("Use a JSON object with a points array.".into());
    }
    let Outline { mut points } = serde_json::from_str(text)
        .map_err(|_| "Use a JSON object with a points array of [x, z] pairs.")?;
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
    // Put the signal 270 m into the straightest 330 m span. This gives
    // the entire grid space to accelerate before the last 100 m.
    let chord = |i: usize| distance(lap[i], lap[(i + 330) % n]);
    let first = (0..n)
        .max_by(|&a, &b| chord(a).total_cmp(&chord(b)))
        .ok_or("Empty track.")?;
    lap.rotate_left((first + 270) % n);
    lap.push(lap[0]);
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
