//! Create an offline, self-contained SVG from a private position recording.
use server_bots_sim::{dynamics::HZ, guidance, trajectory};
use std::fmt::Write as _;
use std::io::Write as _;
use std::{env, fs};

type Point = [f64; 2];

fn distance(a: Point, b: Point) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

fn polyline(data: &[Point], color: &str, width: u8) -> String {
    let mut coords = String::new();
    for [x, y] in data {
        write!(coords, "{x:.2},{y:.2} ").unwrap();
    }
    format!(
        r#"<polyline fill="none" stroke="{color}" stroke-width="{width}" stroke-linejoin="round" points="{coords}"/>"#
    )
}

fn speed(path: &[Point]) -> Vec<f64> {
    let mut s = vec![0.0];
    for pair in path.windows(2) {
        s.push(s.last().unwrap() + distance(pair[0], pair[1]));
    }
    let n = HZ as usize / 10;
    (n..s.len()).map(|i| (s[i] - s[i - n]) * 36.0).collect()
}

// Keep the extrema in each time bin so short error peaks stay visible.
fn curve(data: &[f64], start: usize, top: f64, ymax: f64, color: &str, width: u8) -> String {
    let bin = data.len().div_ceil(540);
    let mut indices = vec![0];
    for (k, group) in data.chunks(bin).enumerate() {
        let mut lo = 0;
        let mut hi = 0;
        for i in 1..group.len() {
            if group[i] < group[lo] {
                lo = i;
            }
            if group[i] > group[hi] {
                hi = i;
            }
        }
        for idx in [lo.min(hi), lo.max(hi)] {
            indices.push(k * bin + idx);
        }
    }
    // A flat last bin has both extrema at its first sample.
    indices.push(data.len() - 1);
    indices.dedup();
    let points: Vec<_> = indices
        .into_iter()
        .map(|i| {
            let t = (start + i) as f64 / (start + data.len() - 1) as f64;
            [610.0 + t * 584.0, top + 144.0 * (1.0 - data[i] / ymax)]
        })
        .collect();
    polyline(&points, color, width)
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args = env::args_os().skip(1).collect::<Vec<_>>();
    let [input, output] = args.as_slice() else {
        return Err("expected positions.csv report.private.svg".into());
    };
    let points = trajectory::positions(&fs::read_to_string(input)?)?;
    let (run, sim) = guidance::simulate_path(&points)?;
    let reference: Vec<_> = points.iter().map(|&[x, _, z]| [x, z]).collect();
    let mut svg = String::from(
        r##"<svg xmlns="http://www.w3.org/2000/svg" width="1280" height="772" viewBox="0 0 1280 772">
<title>Offline path-following test</title>
<style>text{font:16px 'Segoe UI',sans-serif;fill:#d7e3ea}.small{font-size:14px;fill:#99b1be}.bold{font-weight:700}.title{font-size:30px;font-weight:600;fill:white}.big{font-size:26px;fill:#e3f5ff}.grid{stroke:#37505e;stroke-width:1}</style>
<rect width="1280" height="772" fill="#0b1a23"/>
<text x="44" y="54" class="title">Offline path following</text>
<text x="44" y="83" class="small">Known route and measured target speed · steering, throttle and brake from the test controller</text>
<path stroke="#778fa6" stroke-width="7" d="M902 49h36"/><text x="950" y="54">Reference</text>
<path stroke="#53f4b8" stroke-width="3" d="M1072 49h36"/><text x="1120" y="54">Rust model</text>
<rect x="44" y="118" rx="16" width="484" height="486" fill="#142a37"/>
<rect x="548" y="118" rx="16" width="688" height="486" fill="#142a37"/>
<text class="bold" x="68" y="154">Horizontal path</text>
<text class="bold" x="574" y="154">Speed · km/h</text>
<text class="bold" x="574" y="388">Position error at the same time · m</text>
<text class="small" x="68" y="580">Blue dot · start     Orange dots · largest position error</text>"##,
    );
    let mut min = [f64::INFINITY; 2];
    let mut max = [f64::NEG_INFINITY; 2];
    for p in sim.iter().chain(&reference) {
        for j in 0..2 {
            min[j] = min[j].min(p[j]);
            max[j] = max[j].max(p[j]);
        }
    }
    // A straight path may have zero extent on one axis.
    let dx = max[0] - min[0];
    let dz = max[1] - min[1];
    let scale = (dx / 415.0).max(dz / 350.0).max(f64::EPSILON).recip();
    let map = |[x, z]: Point| {
        [
            286.0 + scale * (x - min[0] - 0.5 * dx),
            364.0 - scale * (z - min[1] - 0.5 * dz),
        ]
    };
    let errors: Vec<_> = reference
        .iter()
        .zip(&sim)
        .map(|(&a, &b)| distance(a, b))
        .collect();
    // max_by keeps the last tie. Reverse post-step samples to match segments.
    let peak = (1..errors.len())
        .rev()
        .max_by(|&i, &j| errors[i].total_cmp(&errors[j]))
        .unwrap();
    let a = speed(&reference);
    let b = speed(&sim);
    let vmax = (a.iter().chain(&b).copied().fold(1.0, f64::max) / 20.0).ceil() * 20.0;
    let emax = (run.position.peak.max(0.1) * 10.0).ceil() / 10.0;
    let time_digits = if run.duration_s < 1.0 { 3 } else { 1 };
    for (top, cap) in [(182.0, vmax), (416.0, emax)] {
        for i in 0..=2 {
            let y = top + 72.0 * i as f64;
            let v = cap * (1.0 - 0.5 * i as f64);
            write!(
                svg,
                r#"<path class="grid" d="M610 {y}h584"/><text class="small" x="600" y="{}" text-anchor="end">{v:.2}</text>"#,
                y + 4.0
            )?;
        }
        for i in 0..=4 {
            let x = 610 + 146 * i;
            write!(
                svg,
                r#"<text class="small" x="{x}" y="{}" text-anchor="middle">{:.time_digits$} s</text>"#,
                top + 167.0,
                run.duration_s * i as f64 / 4.0
            )?;
        }
    }
    for (raw, line, color, width) in [(&reference, &a, "#778fa6", 7), (&sim, &b, "#53f4b8", 2)] {
        let path: Vec<_> = raw
            .iter()
            .enumerate()
            .filter(|(i, _)| i % 8 == 0 || *i == raw.len() - 1)
            .map(|(_, &p)| map(p))
            .collect();
        svg.push_str(&polyline(&path, color, width));
        svg.push_str(&curve(line, HZ as usize / 10, 182.0, vmax, color, width));
    }
    svg.push_str(&curve(&errors, 0, 416.0, emax, "#ffac73", 2));
    for (p, c) in [
        (reference[0], "#63aaff"),
        (reference[peak], "#ffac73"),
        (sim[peak], "#ffac73"),
    ] {
        let [x, y] = map(p);
        write!(
            svg,
            r##"<circle cx="{x}" cy="{y}" r="5.5" fill="{c}" stroke="#0b1a23"/>"##
        )?;
    }
    for (i, (label, value)) in [
        ("Reference distance", format!("{:.1} m", run.length_m)),
        ("Position RMS", format!("{:.3} m", run.position.rms())),
        (
            "Peak position error",
            format!(
                "{:.3} m at {:.2} s",
                run.position.peak,
                peak as f64 / f64::from(HZ)
            ),
        ),
        ("Speed RMS", format!("{:.2} km/h", run.speed.rms() * 3.6)),
    ]
    .iter()
    .enumerate()
    {
        let x = 44 + 300 * i;
        write!(
            svg,
            r#"<text class="small" x="{x}" y="644">{label}</text><text class="big" x="{x}" y="680">{value}</text>"#
        )?;
    }
    write!(
        svg,
        r#"<text class="small" x="44" y="738">Private measurement · {HZ} Hz · speed over trailing 100 ms · single-car tracking only · no independent traffic or collision test</text></svg>"#
    )?;
    fs::File::create_new(output)?.write_all(svg.as_bytes())?;
    Ok(())
}
