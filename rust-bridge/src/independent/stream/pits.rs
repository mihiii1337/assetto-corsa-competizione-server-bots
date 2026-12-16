//! Load a local pit layout before the first field command.
use super::Named;
use serde::Deserialize;
use server_bots_sim::race::{PitLane, PitLayout, PitRoute};
use std::io::{self, Read};

const LIMIT: u64 = 8 * 1024 * 1024;

fn default_speed_limit_kmh() -> f64 {
    60.
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
struct Layout {
    #[serde(default = "default_speed_limit_kmh")]
    speed_limit_kmh: f64,
    limit_end_m: f64,
    yield_m: f64,
    join_m: f64,
    boxes: Vec<Named<Route>>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Route {
    slot: u8,
    points: Vec<[f64; 2]>,
}

fn bytes(input: impl Read) -> io::Result<Vec<u8>> {
    let mut bytes = Vec::new();
    input.take(LIMIT + 1).read_to_end(&mut bytes)?;
    if bytes.len() as u64 > LIMIT {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "Use a pit layout of at most 8 MiB.",
        ));
    }
    Ok(bytes)
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Parking {
    slot: u8,
    position: [f64; 3],
}

pub(super) fn lane(input: impl Read) -> io::Result<PitLane> {
    #[derive(Deserialize)]
    #[serde(deny_unknown_fields, rename_all = "camelCase")]
    struct World {
        lane: Vec<[f64; 3]>,
        boxes: Vec<Named<Parking>>,
        limit_end: usize,
        yield_at: usize,
        speed_limit_kmh: f64,
    }
    let Named(w): Named<World> = serde_json::from_slice(&bytes(input)?).map_err(|e| {
        io::Error::new(
            io::ErrorKind::InvalidData,
            format!("Invalid pit lane ({e})."),
        )
    })?;
    Ok(PitLane {
        lane: w.lane,
        boxes: w
            .boxes
            .into_iter()
            .map(|Named(b)| (b.slot, b.position))
            .collect(),
        limit_end: w.limit_end,
        yield_at: w.yield_at,
        speed_limit_kmh: w.speed_limit_kmh,
    })
}

/// Use a 400 Hz drive for geometry. Never replay the speed or steering.
/// Include both markers when sampling the lane at about 2 m.
pub(super) fn drive(input: impl Read, positions: &[[f64; 3]]) -> io::Result<PitLane> {
    #[derive(Deserialize)]
    #[serde(deny_unknown_fields, rename_all = "camelCase")]
    struct Markers {
        boxes: Vec<Named<Parking>>,
        start_tick: usize,
        limit_end_tick: usize,
        yield_tick: usize,
        join_tick: usize,
        #[serde(default)]
        extend_back_m: f64,
        speed_limit_kmh: f64,
    }
    let invalid = |msg: &str| io::Error::new(io::ErrorKind::InvalidData, msg);
    let Named(m): Named<Markers> = serde_json::from_slice(&bytes(input)?)
        .map_err(|e| invalid(&format!("Invalid pit markers ({e}).")))?;
    if !(m.start_tick < m.limit_end_tick
        && m.limit_end_tick < m.yield_tick
        && m.yield_tick < m.join_tick
        && m.join_tick < positions.len()
        && (0.0..=250.).contains(&m.extend_back_m))
    {
        return Err(invalid("Check the four pit ticks and the lane extension."));
    }
    let p = &positions[m.start_tick..=m.join_tick];
    let mut distances = vec![0.];
    for w in p.windows(2) {
        let step = (w[1][0] - w[0][0]).hypot(w[1][2] - w[0][2]);
        if step > 0.30000001
            || (w[1][1] - w[0][1]).abs() > 0.30000001
            || w[0].iter().any(|v| v.abs() > 1e6)
        {
            return Err(invalid(
                "Check the 400 Hz pit recording for position jumps.",
            ));
        }
        distances.push(distances.last().unwrap() + step);
    }
    let limit = distances[m.limit_end_tick - m.start_tick];
    let yield_m = distances[m.yield_tick - m.start_tick];
    let end = *distances.last().unwrap();
    if limit < 20. || yield_m - limit < 30. || end - yield_m < 50. || end + m.extend_back_m > 8000.
    {
        return Err(invalid("Check the distances between the pit markers."));
    }
    let sample = |s: f64| -> [f64; 3] {
        if s <= 0. {
            return p[0];
        }
        if s >= end {
            return p[p.len() - 1];
        }
        let i = distances.partition_point(|&d| d < s);
        let t = (s - distances[i - 1]) / (distances[i] - distances[i - 1]);
        std::array::from_fn(|k| p[i - 1][k] + t * (p[i][k] - p[i - 1][k]))
    };
    // Extend the straight only when the caller requests it. A measured
    // departure can start beyond some of the other boxes.
    let forward = sample(20.);
    let point = |s: f64| -> [f64; 3] {
        if s >= 0. {
            sample(s)
        } else {
            std::array::from_fn(|k| p[0][k] + s * (forward[k] - p[0][k]) / 20.)
        }
    };
    let mut lane = vec![point(-m.extend_back_m)];
    let mut append = |a: f64, b: f64| {
        let count = ((b - a) / 2.).ceil() as u32;
        for j in 1..=count {
            lane.push(point(a + (b - a) * f64::from(j) / f64::from(count)));
        }
        lane.len() - 1
    };
    let limit_end = append(-m.extend_back_m, limit);
    let yield_at = append(limit, yield_m);
    append(yield_m, end);
    Ok(PitLane {
        lane,
        limit_end,
        yield_at,
        speed_limit_kmh: m.speed_limit_kmh,
        boxes: m
            .boxes
            .into_iter()
            .map(|Named(b)| (b.slot, b.position))
            .collect(),
    })
}

pub(super) fn read(input: impl Read) -> io::Result<(PitLayout, f64)> {
    let Named(layout): Named<Layout> = serde_json::from_slice(&bytes(input)?).map_err(|e| {
        io::Error::new(
            io::ErrorKind::InvalidData,
            format!("Invalid pit layout ({e})."),
        )
    })?;
    let pits = PitLayout {
        limit_end_m: layout.limit_end_m,
        yield_m: layout.yield_m,
        join_m: layout.join_m,
        boxes: layout
            .boxes
            .into_iter()
            .map(|Named(Route { slot, points })| PitRoute { slot, points })
            .collect(),
    };
    Ok((pits, layout.speed_limit_kmh))
}

#[cfg(test)]
mod tests {
    use super::*;

    const LAYOUT: &str = r#"{
        "limitEndM":24.75,"yieldM":80,"joinM":185,
        "boxes":[{"slot":2,"points":[[-12.3,16],[80,10],[170,0],[185,0]]}]
    }"#;

    #[test]
    fn load_a_complete_layout_at_the_byte_limit() {
        let mut bytes = LAYOUT.as_bytes().to_vec();
        bytes.resize(LIMIT as usize, b' ');
        let (layout, limit) = read(&bytes[..]).unwrap();
        assert_eq!(limit, 60.);
        assert_eq!(layout.limit_end_m, 24.75);
        assert_eq!(layout.yield_m, 80.);
        assert_eq!(layout.join_m, 185.);
        assert_eq!(layout.boxes.len(), 1);
        assert_eq!(layout.boxes[0].slot, 2);
        assert_eq!(
            layout.boxes[0].points,
            [[-12.3, 16.], [80., 10.], [170., 0.], [185., 0.]]
        );
    }

    #[test]
    fn require_unique_names_and_numeric_pairs() {
        for (find, replace) in [
            (r#""yieldM":80"#, r#""yieldM":80,"speedLimitKmh":null"#),
            (r#""yieldM":80"#, r#""yieldM":80,"speedLimitKmh":"50""#),
            (
                r#""yieldM":80"#,
                r#""yieldM":80,"speedLimitKmh":50,"speedLimitKmh":60"#,
            ),
            (r#""yieldM":80"#, r#""yieldM":80,"yieldM":90"#),
            (r#""yieldM":80"#, r#""yieldM":80,"other":0"#),
            (r#""yieldM":80,"#, ""),
            ("24.75", r#""24.75""#),
            ("24.75", "1e999"),
            ("24.75", "null"),
            (r#""slot":2"#, r#""slot":2,"slot":1"#),
            (r#""slot":2"#, r#""slot":2,"number":1"#),
            (r#""slot":2,"#, ""),
            (r#""slot":2"#, r#""slot":"2""#),
            (r#""slot":2"#, r#""slot":2.5"#),
            (r#""slot":2"#, r#""slot":true"#),
            ("[-12.3,16]", "[-12.3]"),
            ("[-12.3,16]", "[-12.3,16,0]"),
            ("[-12.3,16]", r#"["-12.3",16]"#),
            (
                r#"{"slot":2,"points":[[-12.3,16],[80,10],[170,0],[185,0]]}"#,
                "[2,[[-12.3,16]]]",
            ),
            (LAYOUT, "[24.75,80,185,[]]"),
        ] {
            let invalid = LAYOUT.replace(find, replace);
            assert!(read(invalid.as_bytes()).is_err(), "{invalid}");
        }
        assert!(read(format!("{LAYOUT}{{}}").as_bytes()).is_err());
        assert!(read(&b"\xff"[..]).is_err());
    }

    #[test]
    fn stop_reading_after_the_first_excess_byte() {
        let mut input = io::repeat(b' ').take(LIMIT + 100);
        let error = read(&mut input).unwrap_err();
        assert!(error.to_string().contains("8 MiB"));
        assert_eq!(input.limit(), 99);
    }
}
