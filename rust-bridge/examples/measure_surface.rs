//! Build an offline road survey from tyre measurements. Use a second drive
//! to measure error. This does not produce a complete physics scene.
#[path = "survey/fit.rs"]
mod fit;
#[path = "survey/input.rs"]
mod input;

use fit::{cell, Key, Surface};
use flate2::{write::GzEncoder, Compression};
use serde::Serialize;
use std::{
    collections::BTreeMap,
    fs::File,
    io::{self, BufWriter, Write},
    path::{Path, PathBuf},
};

#[derive(Clone, Copy, Serialize)]
#[serde(rename_all = "lowercase")]
enum Area {
    Road,
    Pit,
    Outside,
}

impl Area {
    fn flags(self) -> (u32, u32) {
        match self {
            Self::Road => (1, 0),
            Self::Pit => (1, 1),
            Self::Outside => (0, 0),
        }
    }
}

fn quad(s: &Surface, (x, z): Key) -> Option<[f64; 4]> {
    let h = [
        *s.get(&(x, z))?,
        *s.get(&(x, z + 1))?,
        *s.get(&(x + 1, z))?,
        *s.get(&(x + 1, z + 1))?,
    ];
    let [a, b, c, d] = h;
    // Do not connect points across a sudden change in level.
    ((a - b).hypot(a - c) < 0.4 && (d - b).hypot(d - c) < 0.4).then_some(h)
}

fn height(s: &Surface, x: f64, z: f64) -> Option<f64> {
    let (i, j) = cell(x, z);
    // A sample on an edge also belongs to the adjacent square.
    for a in [i, i - 1] {
        for b in [j, j - 1] {
            let (u, v) = (x - a as f64, z - b as f64);
            if u > 1. || v > 1. {
                continue;
            }
            if let Some([h0, h1, h2, h3]) = quad(s, (a, b)) {
                return Some(if u + v <= 1. {
                    h0 + (h1 - h0) * v + (h2 - h0) * u
                } else {
                    h3 + (h2 - h3) * (1. - v) + (h1 - h3) * (1. - u)
                });
            }
        }
    }
    None
}

#[derive(Default, Serialize)]
struct Tile {
    #[serde(skip)]
    ids: BTreeMap<Key, u16>,
    vertices: Vec<[f64; 3]>,
    indices: Vec<u16>,
}
impl Tile {
    fn add(&mut self, (i, j): Key, h: [f64; 4]) {
        let points = [(i, j), (i, j + 1), (i + 1, j), (i + 1, j + 1)];
        let ids: [u16; 4] = std::array::from_fn(|k| {
            let (x, z) = points[k];
            *self.ids.entry(points[k]).or_insert_with(|| {
                // The tile contains at most 129 x 129 points.
                let n = u16::try_from(self.vertices.len()).unwrap();
                self.vertices.push([x as f64, h[k], z as f64]);
                n
            })
        });
        let [a, b, c, d] = ids;
        self.indices.extend([a, b, c, b, d, c]);
    }
}

fn tiles(s: &Surface) -> Vec<Tile> {
    let mut map = BTreeMap::<Key, Tile>::new();
    for &key @ (i, j) in s.keys() {
        if let Some(h) = quad(s, key) {
            map.entry((i.div_euclid(128), j.div_euclid(128)))
                .or_default()
                .add(key, h);
        }
    }
    map.into_values().collect()
}

#[derive(Serialize)]
struct Report {
    area: Area,
    training: usize,
    checked: usize,
    missing: usize,
    median_mm: f64,
    p95_mm: f64,
    max_mm: f64,
}

fn percentiles(sorted: &[f64]) -> (f64, f64) {
    let n = sorted.len();
    let median = (sorted[(n - 1) / 2] + sorted[n / 2]) * 0.5;
    let p95 = sorted[(95 * n).div_ceil(100) - 1];
    (median, p95)
}

fn check(s: &Surface, area: Area, path: &Path, training: usize) -> io::Result<Report> {
    let mut errors = Vec::new();
    let mut missing = 0;
    input::contacts(path, area, |[x, y, z]| {
        if let Some(h) = height(s, x, z) {
            errors.push((y - h).abs() * 1000.);
        } else {
            missing += 1;
        }
    })?;
    if errors.is_empty() {
        return Err(io::Error::other("No common measurement area"));
    }
    errors.sort_unstable_by(f64::total_cmp);
    let n = errors.len();
    let (median_mm, p95_mm) = percentiles(&errors);
    Ok(Report {
        area,
        training,
        checked: n,
        missing,
        median_mm,
        p95_mm,
        max_mm: errors[n - 1],
    })
}

#[derive(Serialize)]
struct SurveyFile {
    report: Report,
    tiles: Vec<Tile>,
}

fn run(args: &[PathBuf]) -> io::Result<()> {
    let [mode, output, reference, measurements @ ..] = args else {
        return Err(io::Error::other(
            "Use road, pit or outside, output.private.json.gz, check.csv.gz and one or more training files.",
        ));
    };
    let area = match mode.to_str() {
        Some("road") => Area::Road,
        Some("pit") => Area::Pit,
        Some("outside") => Area::Outside,
        _ => return Err(io::Error::other("Select road, pit or outside")),
    };
    if measurements.is_empty() || !output.to_string_lossy().ends_with(".private.json.gz") {
        return Err(io::Error::other(
            "Supply a .private.json.gz output and at least one training file",
        ));
    }
    let mut survey = fit::Survey::default();
    let mut training = 0;
    let mut used = std::collections::BTreeSet::from([reference.canonicalize()?]);
    for path in measurements {
        if !used.insert(path.canonicalize()?) {
            return Err(io::Error::other("Select a different drive for each file"));
        }
        input::contacts(path, area, |point| {
            training += 1;
            survey.add(point);
        })?;
    }
    let mut s = survey.surface();
    if matches!(area, Area::Road) {
        survey.check_road_gaps(&mut s);
    }
    let report = check(&s, area, reference, training)?;
    let data = SurveyFile {
        report,
        tiles: tiles(&s),
    };
    let mut file = GzEncoder::new(
        BufWriter::new(File::create_new(output)?),
        Compression::fast(),
    );
    serde_json::to_writer(&mut file, &data)?;
    file.finish()?.flush()?;
    println!(
        "{} tiles. {}",
        data.tiles.len(),
        serde_json::to_string(&data.report)?
    );
    Ok(())
}

fn main() -> io::Result<()> {
    let paths = std::env::args_os()
        .skip(1)
        .map(PathBuf::from)
        .collect::<Vec<_>>();
    run(&paths)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn average_the_middle_pair_and_use_nearest_rank_for_p95() {
        assert_eq!(percentiles(&[3.]), (3., 3.));
        assert_eq!(percentiles(&[1., 9.]), (5., 9.));
        let mut sample = [0.; 20];
        sample[19] = 100.;
        assert_eq!(percentiles(&sample), (0., 0.));
    }
    #[test]
    fn measure_the_same_diagonal_as_the_output() {
        let mut s = Surface::from([((0, 0), 0.), ((0, 1), 0.), ((1, 0), 0.), ((1, 1), 0.25)]);
        assert_eq!(height(&s, 0.25, 0.25), Some(0.));
        assert_eq!(height(&s, 0.75, 0.75), Some(0.125));
        assert_eq!(tiles(&s)[0].indices, [0, 1, 2, 1, 3, 2]);
        assert_eq!(height(&s, 1., 1.), Some(0.25));
        assert_eq!(height(&s, 1., 0.5), Some(0.125));
        assert_eq!(height(&s, 1.01, 1.), None);
        s.insert((1, 1), 1.);
        assert!(tiles(&s).is_empty());
        s.remove(&(1, 1));
        assert!(height(&s, 0.25, 0.25).is_none());
    }
    #[test]
    fn tiles_share_the_edge_at_zero() {
        let mut s = Surface::new();
        for x in -1..=1 {
            for z in 0..=1 {
                s.insert((x, z), 0.);
            }
        }
        let t = tiles(&s);
        assert_eq!(t.len(), 2);
        assert_eq!(t[0].vertices[2..], t[1].vertices[..2]);
    }
}
