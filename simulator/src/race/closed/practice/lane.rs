//! A shared pit lane in world coordinates. It can bypass a circuit bend.
use super::layout::LENGTH_TOLERANCE_M;
use super::{CircuitLine, ClosedCourse, Exit, PreparedPits, Route, MAX_CARS, PREVIEW_M};

type Point = [f64; 3];

/// Supply absolute [X,Y,Z] positions in metres in the map frame.
/// The lane begins behind the last box and ends on the racing line.
/// Both markers are zero-based indices in the lane. The server supplies
/// the slot at run time. List the centre of each available box once.
#[derive(Debug)]
pub struct PitLane {
    pub lane: Vec<Point>,
    pub boxes: Vec<(u8, Point)>,
    pub limit_end: usize,
    pub yield_at: usize,
    pub speed_limit_kmh: f64,
}

fn distance(a: Point, b: Point) -> f64 {
    (a[0] - b[0]).hypot(a[2] - b[2])
}

fn mix(a: Point, b: Point, t: f64) -> Point {
    std::array::from_fn(|k| a[k] + (b[k] - a[k]) * t)
}

fn valid(p: Point) -> bool {
    p.into_iter().all(|v| v.abs() <= 1e6)
}

// The same distances select the lane, speed limit and handover for
// every box. Use horizontal distances as in the circuit controller.
struct Lane {
    points: Vec<Point>,
    distances: Vec<f64>,
    join: f64,
}

impl Lane {
    fn position(&self, d: f64) -> Point {
        let j = self
            .distances
            .partition_point(|&v| v < d)
            .clamp(1, self.points.len() - 1);
        let a = self.distances[j - 1];
        mix(
            self.points[j - 1],
            self.points[j],
            (d - a) / (self.distances[j] - a),
        )
    }

    fn project(&self, p: Point) -> f64 {
        self.points
            .windows(2)
            .enumerate()
            .map(|(i, w)| {
                let [a, b] = [w[0], w[1]];
                let span = self.distances[i + 1] - self.distances[i];
                let t = (((b[0] - a[0]) * (p[0] - a[0]) + (b[2] - a[2]) * (p[2] - a[2]))
                    / (span * span))
                    .clamp(0., 1.);
                (distance(p, mix(a, b, t)), self.distances[i] + t * span)
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .unwrap()
            .1
    }

    fn route(
        &self,
        course: &ClosedCourse,
        line: &CircuitLine,
        box_pos: Point,
        limit: f64,
        power: i32,
    ) -> Result<(Exit, Route), String> {
        let at = self.project(box_pos);
        let foot = self.position(at);
        let width = distance(box_pos, foot);
        let merge = at + 12.;
        if !(3.5 - LENGTH_TOLERANCE_M..=12. + LENGTH_TOLERANCE_M).contains(&width) {
            let reason = if width < 3.5 {
                "below the minimum of 3.5 m"
            } else {
                "above the maximum of 12 m"
            };
            return Err(format!(
                "The box offset is {width:.3} m (rounded). The measured offset is {reason}."
            ));
        }
        if at < 0.5 {
            return Err(format!(
                "The lane starts {at:.3} m before the box (rounded). The measured distance is below the minimum of 0.5 m."
            ));
        }
        if limit - merge < 6. {
            return Err(format!(
                "The distance from the box along the lane to the speed limit marker is {:.3} m (rounded). The measured distance is below the minimum of 18 m.",
                limit - at
            ));
        }
        // Start at the measured box. Turn towards the lane and reach
        // its direction before the end of the 18 m reservation.
        let mut points = Vec::new();
        for j in 0..=24 {
            let u = f64::from(j) / 24.;
            let lane = self.position(at + 12. * u);
            let p = if j == 0 {
                box_pos
            } else {
                // A steeper departure gives more space beside the next
                // parked car. All curves reach the lane with zero slope.
                let offset = (1. - u).powi(power);
                std::array::from_fn(|k| lane[k] + (box_pos[k] - foot[k]) * offset)
            };
            if course
                .road
                .near_centre([p[0], p[2]], 8. - LENGTH_TOLERANCE_M)
            {
                return Err("The departure turn is too close to the track.".into());
            }
            points.push(p);
        }
        let turn: f64 = points.windows(2).map(|p| distance(p[0], p[1])).sum();
        if turn > 18. {
            return Err("The departure turn is too long.".into());
        }
        let first = self.distances.partition_point(|&d| d <= merge + 1e-5);
        points.extend_from_slice(&self.points[first..]);
        let mut length = 0.;
        let mut samples = vec![[0., 0.]];
        for w in points.windows(2) {
            let step = distance(w[0], w[1]);
            if step < 1e-6 {
                return Err(format!(
                    "The departure path repeats a point at {length:.3} m."
                ));
            }
            let rise = (w[0][1] - w[1][1]).abs();
            if rise > 0.2 * step {
                return Err(format!(
                    "The departure grade is {:.2}% (rounded) at {length:.3} m. The grade is above the maximum of 20%. Check the heights.",
                    100. * rise / step
                ));
            }
            length += step;
            samples.push([length, 0.]);
        }
        let start = self.join - length;
        for value in &mut samples {
            value[1] = start + value[0];
        }
        samples.last_mut().unwrap()[1] = self.join;
        let mut ground: Vec<_> = points.iter().map(|p| [p[0], p[2]]).collect();
        let mut heights: Vec<_> = points.iter().map(|p| p[1] - course.green_y_m()).collect();
        let end = length - (self.distances.last().unwrap() - limit);
        for j in 1..=PREVIEW_M {
            let s = self.join + f64::from(j);
            let p = line.point(course.pole_m + course.lap_m + s);
            let prev = ground.last().unwrap();
            length += (p[0] - prev[0]).hypot(p[1] - prev[1]);
            ground.push(p);
            samples.push([length, s]);
            heights.push(course.profile_at(s).0);
        }
        let route = Route::new(&ground, 18., end)?;
        Ok((
            Exit {
                samples,
                merge: None,
                heights: Some(heights),
            },
            route,
        ))
    }
}

// A parallel section can pass near the road before the final merge.
// Keep its actual road stations separate from distances on the pit path.
#[derive(Clone, Copy)]
pub(super) struct Approach {
    // Distances on the exit path.
    pub(super) hold: f64,
    pub(super) end: f64,
    // Stations on the circuit.
    pub(super) first: f64,
    pub(super) last: f64,
}

impl ClosedCourse {
    /// Install and test a common lane. A world layout does not use
    /// offsets from the circuit until the handover.
    pub fn with_pit_lane(mut self, layout: PitLane) -> Result<Self, String> {
        let PitLane {
            mut lane,
            boxes,
            limit_end,
            yield_at,
            speed_limit_kmh,
        } = layout;
        if !(1..=MAX_CARS).contains(&boxes.len())
            || !(3..=4096).contains(&lane.len())
            || !matches!(speed_limit_kmh, 50. | 60.)
            || limit_end >= yield_at
            || yield_at >= lane.len() - 1
            || !lane.iter().copied().all(valid)
        {
            return Err("Check the pit lane, markers, speed limit and box count.".into());
        }
        let last = *lane.last().unwrap();
        let mut station = 0.;
        let mut nearest = f64::INFINITY;
        let mut join = 0.;
        let mut target = [0.; 3];
        for w in self.outline().windows(2) {
            let [x, z] = w[0];
            let dx = w[1][0] - x;
            let dz = w[1][1] - z;
            let len = dx.hypot(dz);
            if len < 1e-6 {
                continue;
            }
            let t = (((last[0] - x) * dx + (last[2] - z) * dz) / (len * len)).clamp(0., 1.);
            let p = [x + t * dx, 0., z + t * dz];
            let error = distance(last, p);
            if error < nearest {
                nearest = error;
                join = station + t * len;
                target = p;
            }
            station += len;
        }
        target[1] = self.green_y_m() + self.profile_at(join).0;
        if nearest > 1.5 || (target[1] - last[1]).abs() > 0.5 || join >= self.lap_m {
            return Err("End the pit lane on the circuit. Check the height at the join.".into());
        }
        // Spread the small measured end error over the last 15 m.
        let mut remaining = 0.;
        let mut prev = last;
        for p in lane.iter_mut().rev() {
            remaining += distance(*p, prev);
            if remaining >= 15. {
                break;
            }
            prev = *p;
            for k in 0..3 {
                p[k] += (target[k] - last[k]) * (1. - remaining / 15.);
            }
        }
        let mut distances = vec![0.];
        for (i, w) in lane.windows(2).enumerate() {
            let ds = distance(w[0], w[1]);
            if !(0.1..=6.).contains(&ds) || (w[0][1] - w[1][1]).abs() > ds * 0.2 {
                return Err(format!("Check the pit lane spacing or slope at point {i}."));
            }
            distances.push(distances[i] + ds);
        }
        let length = *distances.last().unwrap();
        let limit = distances[limit_end];
        let yield_d = distances[yield_at];
        if length - yield_d < 50. || length > self.lap_m {
            return Err("Leave 50 m to join within one lap.".into());
        }
        let line = CircuitLine::new(&self.centre)?;
        let base = self.pole_m + self.lap_m;
        // Allow 30 m to brake and 7 m from the hold to the first
        // approach. Keep the last 30 m before the final yield clear.
        let mut approach: Option<Approach> = None;
        for i in 0..yield_at {
            let span = distances[i + 1] - distances[i];
            let steps = (span * 2.).ceil() as u32;
            let angle = (lane[i + 1][2] - lane[i][2]).atan2(lane[i + 1][0] - lane[i][0]);
            for j in 0..=steps {
                let t = f64::from(j) / f64::from(steps);
                let [x, _, z] = mix(lane[i], lane[i + 1], t);
                if !self.road.near_centre([x, z], 8. - LENGTH_TOLERANCE_M) {
                    continue;
                }
                let d = distances[i] + span * t;
                let station = join - length + d;
                let (at, gap) = super::project_near(
                    line.path(),
                    super::State {
                        x_m: x,
                        y_m: z,
                        ..Default::default()
                    },
                    base + station,
                    85.,
                );
                let road = at - base;
                // Accept one separate, forward approach. Reject a crossing,
                // a second branch and any overlap with the final yield.
                if d < limit + 37.
                    || d > distances[yield_at] - 30.
                    || gap > 8.01
                    || (road - station).abs() > 80.
                    || self.road.near_centre([x, z], 3.75)
                    || (line.heading(at) - angle).cos() < 0.95
                    || approach.is_some_and(|a| {
                        station - a.end > 0.51 || !(-0.001..=2.).contains(&(road - a.last))
                    })
                {
                    return Err(format!("Check the lane near the track at point {i}."));
                }
                let a = approach.get_or_insert(Approach {
                    hold: station - 7.,
                    first: road,
                    last: road,
                    end: station,
                });
                a.last = road;
                a.end = station;
            }
        }
        // The traffic check uses distance remaining to the handover.
        // Reject a path that first meets a different section of the road.
        for i in yield_at..lane.len() - 1 {
            let span = distances[i + 1] - distances[i];
            let steps = (span * 2.).ceil() as u32;
            for j in 0..steps {
                let t = f64::from(j) / f64::from(steps);
                let [x, _, z] = mix(lane[i], lane[i + 1], t);
                let station = join - length + distances[i] + t * span;
                let [a, b] = line.point(self.pole_m + self.lap_m + station);
                if self.road.near_centre([x, z], 8.) && (x - a).hypot(z - b) > 10. {
                    return Err("Check the lane near the circuit crossing.".into());
                }
            }
        }
        let before = lane[lane.len() - 2];
        let angle = (target[2] - before[2]).atan2(target[0] - before[0]);
        if (angle - line.heading(self.pole_m + self.lap_m + join)).cos() < 0.98 {
            return Err("Follow the circuit direction at the end of the pit lane.".into());
        }
        let lane = Lane {
            points: lane,
            distances,
            join,
        };
        let mut pits = PreparedPits {
            speed_limit_kmh,
            limit_end_m: join - length + limit,
            yield_m: join - length + yield_d,
            join_m: join,
            approach,
            routes: vec![],
        };
        let build = |pits: &mut PreparedPits, power| -> Result<(), String> {
            pits.routes.clear();
            for &(slot, position) in &boxes {
                if !(1..=MAX_CARS as u8).contains(&slot)
                    || !valid(position)
                    || pits.routes.iter().any(|v| v.0 == slot)
                {
                    return Err(format!("Invalid or repeated pit box {slot}."));
                }
                let (exit, route) = lane
                    .route(&self, &line, position, limit, power)
                    .map_err(|e| format!("Pit box {slot}. {e}"))?;
                if pits.yield_m - pits.limit_end_m < 30.
                    && pits.yield_m - 30. - exit.samples[0][1] < 18.
                {
                    return Err(format!(
                        "Pit box {slot}. Leave 30 m to brake after the departure turn."
                    ));
                }
                pits.routes.push((slot, exit, route));
            }
            Ok(())
        };
        build(&mut pits, 2)?;
        if let Err(first) = pits.check_clearance() {
            // Keep existing departures if they work. Try one alternative
            // for the full field before rejecting closely spaced boxes.
            build(&mut pits, 4)
                .and_then(|()| pits.check_clearance())
                .map_err(|_| first)?;
        }
        // A valid sequence can still require a player to leave first.
        // Prefer a turn that clears all parked neighbours. Keep the
        // original routes if the alternative fails any test.
        let independent = |p: &PreparedPits| {
            p.routes.iter().all(|(slot, _, route)| {
                p.routes
                    .iter()
                    .all(|(other, _, parked)| slot == other || route.departure_clear_of_box(parked))
            })
        };
        if !independent(&pits) {
            let mut candidate = PreparedPits {
                routes: Vec::new(),
                ..pits
            };
            if build(&mut candidate, 6).is_ok()
                && independent(&candidate)
                && candidate.check_clearance().is_ok()
                && self.install_pit_routes(candidate).is_ok()
            {
                return Ok(self);
            }
        }
        self.check_pit_routes(pits)
    }
}
