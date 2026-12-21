//! Measure the horizontal gap to the supplied wall faces. These segments
//! do not apply forces to the cars or influence the driver's commands.
use super::{layout::LENGTH_TOLERANCE_M, Body, ClosedCourse, PracticeField, HZ};
use crate::road::segment_distance_squared;

#[cfg(test)]
mod tests;

type Segment = [[f64; 2]; 2];

#[derive(Debug, Clone, Copy)]
pub struct PitClearance {
    pub slot: u8,
    /// Index from zero in the supplied list. Keep the first minimum.
    pub segment: usize,
    pub tick: u64,
    pub centre: [f64; 2],
    pub gap_m: f64,
    /// Lower bound for linear interpolation between consecutive poses.
    pub lower_bound_m: f64,
    /// Last tick of the first interval with the smallest bound.
    pub bound_end_tick: u64,
    pub join_tick: u64,
}

struct Wall {
    ends: Segment,
    low: [f64; 2],
    high: [f64; 2],
}

impl Wall {
    fn new([a, b]: Segment) -> Result<Self, String> {
        if !a.into_iter().chain(b).all(|x| x.abs() <= 100_000.)
            || (a[0] - b[0]).hypot(a[1] - b[1]) < 0.001 - LENGTH_TOLERANCE_M
        {
            return Err("Supply wall segments at least 1 mm long with coordinates within 100 km of the origin.".into());
        }
        Ok(Self {
            ends: [a, b],
            low: [a[0].min(b[0]), a[1].min(b[1])],
            high: [a[0].max(b[0]), a[1].max(b[1])],
        })
    }

    fn outside(&self, centre: [f64; 2], radius: f64) -> bool {
        (0..2).any(|i| centre[i] + radius < self.low[i] || centre[i] - radius > self.high[i])
    }
}

// Transform the segment into the car frame. A separating axis must
// be a box axis or the segment normal. For disjoint shapes at least
// one closest point is a vertex of the box or an end of the segment.
fn gap_squared(body: &Body, (s, c): (f64, f64), ends: Segment) -> f64 {
    let [a, b] = ends.map(|[x, z]| {
        let x = x - body.center[0];
        let z = z - body.center[1];
        [x * c + z * s, z * c - x * s]
    });
    let (l, w) = (body.half_length, body.half_width);
    let dx = b[0] - a[0];
    let dz = b[1] - a[1];
    if a[0].min(b[0]) <= l
        && a[0].max(b[0]) >= -l
        && a[1].min(b[1]) <= w
        && a[1].max(b[1]) >= -w
        && (a[0] * dz - a[1] * dx).abs() <= l * dz.abs() + w * dx.abs()
    {
        return 0.;
    }
    let from_end = |[x, z]: [f64; 2]| (x.abs() - l).max(0.).powi(2) + (z.abs() - w).max(0.).powi(2);
    [[l, w], [l, -w], [-l, w], [-l, -w]]
        .into_iter()
        .map(|p| segment_distance_squared(p, a, b))
        .fold(from_end(a).min(from_end(b)), f64::min)
}

fn nearest(body: &Body, walls: &[Wall], start: usize) -> (usize, f64) {
    let heading = body.yaw.sin_cos();
    let radius = body.half_length.hypot(body.half_width);
    let mut best = (start, gap_squared(body, heading, walls[start].ends).sqrt());
    for (index, wall) in walls.iter().enumerate() {
        if index == start || wall.outside(body.center, radius + best.1) {
            continue;
        }
        let gap = gap_squared(body, heading, wall.ends).sqrt();
        if gap < best.1 || (gap == best.1 && index < best.0) {
            best = (index, gap);
        }
    }
    best
}

// A point on the body travels at most the centre displacement plus
// its rotation arc. Every interpolated pose is at most half a step
// from a sample. Use the smaller of the two gaps for that interval.
fn lower_bound(a: &Body, b: &Body, gap: f64) -> f64 {
    let travel = (a.center[0] - b.center[0]).hypot(a.center[1] - b.center[1]);
    let (s, c) = (a.yaw - b.yaw).sin_cos();
    let arc = s.atan2(c).abs() * a.half_length.hypot(a.half_width);
    (gap - 0.5 * (travel + arc) - 1e-8).max(0.)
}

impl ClosedCourse {
    /// Select slots in ascending order. The practice scheduler can
    /// skip a blocked box. Check each car from its parked pose
    /// through the first step on the circuit.
    pub fn check_pit_walls(&self, segments: &[Segment]) -> Result<Vec<PitClearance>, String> {
        self.check_pit_walls_until(segments, || false)
    }

    /// Check each departure. Return no partial report if the caller stops the check.
    pub fn check_pit_walls_until(
        &self,
        segments: &[Segment],
        stop: impl Fn() -> bool,
    ) -> Result<Vec<PitClearance>, String> {
        if !(1..=512).contains(&segments.len()) {
            return Err("Supply 1 to 512 wall segments.".into());
        }
        let walls = segments
            .iter()
            .copied()
            .map(Wall::new)
            .collect::<Result<Vec<_>, _>>()?;
        let pits = self.pits.as_ref().ok_or("Supply a pit layout.")?;
        let mut slots: Vec<_> = pits.routes.iter().map(|r| r.0).collect();
        slots.sort_unstable();
        let mut field = PracticeField::new_at(self, &slots, 0)?;
        let mut results = Vec::new();
        let mut previous = Vec::new();
        for (i, &slot) in slots.iter().enumerate() {
            let body = field.field.cars()[i].body();
            let (segment, gap_m) = nearest(&body, &walls, 0);
            results.push(PitClearance {
                slot,
                segment,
                tick: 0,
                centre: body.center,
                gap_m,
                lower_bound_m: f64::INFINITY,
                bound_end_tick: 0,
                join_tick: 0,
            });
            previous.push((body, segment, gap_m));
        }
        for _ in 0..300 * HZ {
            if stop() {
                return Err("Pit wall check stopped.".into());
            }
            field.step(true)?;
            for (i, r) in results.iter_mut().enumerate() {
                if r.join_tick != 0 {
                    continue;
                }
                let body = field.field.cars()[i].body();
                let (old, index, last_gap) = previous[i];
                let (segment, gap) = nearest(&body, &walls, index);
                let bound = lower_bound(&old, &body, last_gap.min(gap));
                if bound < r.lower_bound_m {
                    r.lower_bound_m = bound;
                    r.bound_end_tick = field.tick();
                }
                if gap < r.gap_m {
                    r.gap_m = gap;
                    r.segment = segment;
                    r.tick = field.tick();
                    r.centre = body.center;
                }
                previous[i] = (body, segment, gap);
                if field.runs[i].exit.is_none() {
                    r.join_tick = field.tick();
                }
            }
            if results.iter().all(|r| r.join_tick != 0) {
                return Ok(results);
            }
        }
        Err("At least one car did not join the circuit in 300 seconds.".into())
    }
}
