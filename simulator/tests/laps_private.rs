//! Optional offline test. The three recordings share one coordinate system.
//! All distances and widths define test lines only.
use server_bots_sim::{
    driver::{Driver, Route},
    dynamics::HZ,
    motion::MotionSink,
    road::Road,
    timing::{Gate, Lap, LapClock},
    trajectory,
};
use std::{env, fs};

type TestResult<T = ()> = Result<T, Box<dyn std::error::Error>>;
const STATIONS_M: [f64; 3] = [640.0, 2100.0, 3400.0];
const GATE_HALF_WIDTH_M: f64 = 2.0;

struct Trace {
    slot: u8,
    variable: &'static str,
    positions: Vec<[f64; 3]>,
    route: Route,
}

fn recording(slot: u8, variable: &'static str) -> TestResult<Trace> {
    let path = env::var_os(variable).ok_or_else(|| format!("set {variable}"))?;
    let positions = trajectory::positions(&fs::read_to_string(path)?)?;
    let route = Route::from_positions(&positions, 18.0, 300.0)?;
    Ok(Trace {
        slot,
        variable,
        positions,
        route,
    })
}

// Build the perpendicular lines directly from chords of the reference route.
// Use vehicle positions for the check, independent of driver progress and clock state.
struct Line {
    center: [f64; 2],
    chord: [f64; 2],
}

impl Line {
    fn new(route: &Route, s: f64) -> Self {
        let [x, y] = route.point(s - 1.0);
        let [u, v] = route.point(s + 1.0);
        Self {
            center: route.point(s),
            chord: [u - x, v - y],
        }
    }

    fn crossing(&self, before: [f64; 2], after: [f64; 2]) -> Option<f64> {
        let [x, y] = self.center;
        let [u, v] = self.chord;
        let side = |p: [f64; 2]| (p[0] - x) * u + (p[1] - y) * v;
        let (a, b) = (side(before), side(after));
        if a >= 0.0 || b < 0.0 {
            return None;
        }
        let fraction = a / (a - b);
        let dx = before[0] + fraction * (after[0] - before[0]) - x;
        let dy = before[1] + fraction * (after[1] - before[1]) - y;
        (dx.hypot(dy) <= GATE_HALF_WIDTH_M).then_some(fraction)
    }
}

fn check_step(
    lines: &[Line; 3],
    times: &mut Vec<u64>,
    tick: u32,
    before: [f64; 2],
    after: [f64; 2],
) {
    for (i, line) in lines.iter().enumerate() {
        if let Some(fraction) = line.crossing(before, after) {
            assert_eq!([0, 1, 2, 0].get(times.len()), Some(&i), "tick {tick}");
            let step_ms = 1000.0 / f64::from(HZ);
            let ms = f64::from(tick - 1) * step_ms + fraction * step_ms;
            times.push(ms.round_ties_even() as u64);
        }
    }
}

fn drive(
    slot: u8,
    route: Route,
    road: &Road,
    gates: [Gate; 3],
    lines: &[Line; 3],
) -> TestResult<Lap> {
    let mut cars = [route.vehicle()];
    let mut driver = Driver::new(route);
    let mut sink = MotionSink::new(&[slot], &cars)?;
    let mut clock = LapClock::new(slot, gates)?;
    let mut times = Vec::new();
    for tick in 1..=360 * HZ {
        let before = cars[0].body().center;
        let controls = driver.controls(&cars, 0, true)?;
        cars[0].step(controls);
        let sample = &sink.record(u64::from(tick), &cars)?[0];
        let lap = clock.observe(sample, road.surface(sample)?)?;
        check_step(lines, &mut times, tick, before, cars[0].body().center);
        if let &[start, first, second, finish] = times.as_slice() {
            let lap = lap.ok_or("no lap at the finish")?;
            assert_eq!(lap.slot, slot);
            assert_eq!(lap.invalid, None);
            assert_eq!((lap.start_ms, lap.finish_ms), (start, finish));
            assert_eq!(
                lap.sectors_ms,
                [first - start, second - first, finish - second]
            );
            assert_eq!(lap.elapsed_ms(), finish - start);
            assert_eq!(clock.completed(), 1);
            assert_eq!(clock.last(), Some(lap));
            assert_eq!(clock.best(), Some(lap));
            return Ok(lap);
        }
        assert_eq!(lap, None, "early lap at tick {tick}");
    }
    Err(format!("slot {slot} missed a gate after {} crossings", times.len()).into())
}

#[test]
#[ignore = "requires Misano positions in ACC_BOT_TRACE_26, ACC_BOT_LONG_TRACE and ACC_BOT_TRACE_93"]
fn three_drivers_cross_the_same_lines() -> TestResult {
    let inputs = [
        recording(4, "ACC_BOT_TRACE_26")?,
        recording(6, "ACC_BOT_LONG_TRACE")?,
        recording(3, "ACC_BOT_TRACE_93")?,
    ];
    let reference = &inputs[0].route;
    // Extend the road past both crossings of the start line. Allow 2 m for
    // differences between the paths and 1 m for the wheel offsets.
    let points: Vec<_> = (620..=4820)
        .step_by(2)
        .map(|s| reference.point(f64::from(s)))
        .collect();
    let road = Road::new(&points, 3.0)?;
    let [start, first, second] =
        STATIONS_M.map(|s| Gate::on_route(reference, s, GATE_HALF_WIDTH_M));
    let gates = [start?, first?, second?];
    let lines = STATIONS_M.map(|s| Line::new(reference, s));

    for trace in inputs {
        let lap = drive(trace.slot, trace.route, &road, gates, &lines)?;
        // Compare times at the same lines. The driver receives no recorded times.
        let mut times = Vec::new();
        for (i, pair) in trace.positions.windows(2).enumerate() {
            let [x, _, z] = pair[0];
            let [u, _, v] = pair[1];
            check_step(&lines, &mut times, u32::try_from(i + 1)?, [x, z], [u, v]);
        }
        let &[start, first, second, finish] = times.as_slice() else {
            return Err(format!("{} missed a gate", trace.variable).into());
        };
        println!(
            "{} driver {} ms {:?}, recorded positions {} ms {:?}",
            trace.variable,
            lap.elapsed_ms(),
            lap.sectors_ms,
            finish - start,
            [first - start, second - first, finish - second]
        );
    }
    Ok(())
}
