//! Load a local pit layout before the first field command.
use super::Named;
use serde::Deserialize;
use server_bots_sim::race::{PitLayout, PitRoute};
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

pub(super) fn read(input: impl Read) -> io::Result<(PitLayout, f64)> {
    let mut bytes = Vec::new();
    input.take(LIMIT + 1).read_to_end(&mut bytes)?;
    if bytes.len() as u64 > LIMIT {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "Use a pit layout of at most 8 MiB.",
        ));
    }
    let Named(layout): Named<Layout> = serde_json::from_slice(&bytes).map_err(|e| {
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
