//! A local pit layout uses the same origin and direction as the circuit.
use super::{CircuitLine, ClosedCourse, Exit, PracticeField, Route, HZ, MAX_CARS, PREVIEW_M};
use crate::pit::{Assignment, PitField};

// Decimal station differences and interpolated offsets can round
// down by a few trillionths of a metre at an inclusive limit.
pub(super) const LENGTH_TOLERANCE_M: f64 = 1e-9;

/// One departure path. Give [station, offset] in metres. The station is
/// the signed distance along the circuit from the green signal. Positive
/// offsets are to the left. The first point is the centre of the box.
/// The first metre of travel sets the heading. The driver follows the
/// path in order. Do not include a time axis or a car number.
///
/// Supply 3 to 4096 points. Increase the station by at least 0.1 m
/// per segment. Change the offset by at most 1 m per metre. Keep the
/// path on one side, within 100 m of the circuit centre and at least
/// 8 m from it through the yield point. Put the final two points on
/// the centre line, at least 10 m apart. End at the handover station.
/// After the first 18 m, follow one shared lane. Keep that lane clear
/// of all other pit boxes.
#[derive(Clone, Debug)]
pub struct PitRoute {
    pub slot: u8,
    pub points: Vec<[f64; 2]>,
}

/// All markers are circuit stations in metres. Include clearance in the
/// limiter station. The car stops at yield_m if traffic blocks the exit.
/// At join_m the circuit controller takes over the same moving car.
///
/// Supply 1 to 24 unique slots in the range 1 to 24. Leave more
/// than 18 m of travel before the limiter ends. Allow at least 30 m
/// from the limiter to the yield point and 50 m from there to the
/// handover. Put the handover on the first lap. Negative stations
/// select the previous lap. This model uses the circuit grade and
/// does not represent separate pit heights or pit walls. A car must
/// complete the exit without traffic in 120 simulated seconds.
#[derive(Clone, Debug)]
pub struct PitLayout {
    pub limit_end_m: f64,
    pub yield_m: f64,
    pub join_m: f64,
    pub boxes: Vec<PitRoute>,
}

pub(in crate::race::closed) struct PreparedPits {
    pub(super) speed_limit_kmh: f64,
    pub(super) limit_end_m: f64,
    pub(super) yield_m: f64,
    pub(super) join_m: f64,
    pub(super) approach: Option<super::lane::Approach>,
    pub(super) routes: Vec<(u8, Exit, Route)>,
}

impl PreparedPits {
    pub(in crate::race::closed) fn has_measured_heights(&self) -> bool {
        self.routes
            .iter()
            .any(|(_, exit, _)| exit.heights.is_some())
    }

    pub(super) fn check_clearance(&self) -> Result<bool, String> {
        let join_m = self.join_m;
        let mut field = PitField::empty(vec![], 0)?;
        for (slot, _, route) in &self.routes {
            field.append(Assignment {
                slot: *slot,
                route: route.clone(),
                stalled: false,
            })?;
        }
        let independent = field.check_release_order()?;
        // A driver can stop beyond the initial reservation and block a
        // parked car. Check the full lane even for an unassigned box.
        for (slot, exit, route) in &self.routes {
            let join = exit.samples.partition_point(|&[_, s]| s < join_m);
            let distance = exit.samples[join][0];
            for (other, _, parked) in &self.routes {
                if slot != other && !route.lane_clear_of_box(parked, distance) {
                    return Err(format!("path from pit box {slot} crosses pit box {other}"));
                }
            }
        }
        Ok(independent)
    }

    pub(super) fn exit(&self, slot: u8) -> Result<(Exit, Route), String> {
        self.routes
            .iter()
            .find(|(id, _, _)| *id == slot)
            .map(|(_, exit, route)| (exit.clone(), route.clone()))
            .ok_or_else(|| format!("no route for pit box {slot}"))
    }
}

impl ClosedCourse {
    /// Check every box before the first assignment. An explicit layout
    /// replaces all default boxes, including those used by later arrivals.
    pub fn with_pit_layout(self, layout: PitLayout) -> Result<Self, String> {
        self.with_pit_layout_and_limit(layout, 60.)
    }

    /// Apply the pit speed limit to all boxes, including the trial runs.
    /// Use 50 or 60 km/h. The default layout uses 60 km/h.
    pub fn with_pit_layout_and_limit(
        self,
        layout: PitLayout,
        speed_limit_kmh: f64,
    ) -> Result<Self, String> {
        if !matches!(speed_limit_kmh, 50. | 60.) {
            return Err("expected a pit speed limit of 50 or 60 km/h".into());
        }
        let PitLayout {
            limit_end_m,
            yield_m,
            join_m,
            boxes,
        } = layout;
        // Leave room to stop from pit speed and space to converge.
        if !(1..=MAX_CARS).contains(&boxes.len())
            || !(limit_end_m > -self.lap_m
                && yield_m - limit_end_m >= 30. - LENGTH_TOLERANCE_M
                && join_m - yield_m >= 50. - LENGTH_TOLERANCE_M
                && (0.0..self.lap_m).contains(&join_m))
        {
            return Err(
                "expected 1 to 24 boxes and ordered pit markers with room to stop and merge".into(),
            );
        }
        let mut pits = PreparedPits {
            speed_limit_kmh,
            limit_end_m,
            yield_m,
            join_m,
            approach: None,
            routes: Vec::new(),
        };
        let line = CircuitLine::new(&self.centre)?;
        for PitRoute { slot, points } in &boxes {
            let slot = *slot;
            if !(1..=MAX_CARS as u8).contains(&slot)
                || pits.routes.iter().any(|(id, _, _)| *id == slot)
            {
                return Err(format!("invalid or repeated pit slot {slot}"));
            }
            let (exit, route) = pits
                .build(&line, &self, points)
                .map_err(|e| format!("pit box {slot}: {e}"))?;
            pits.routes.push((slot, exit, route));
        }
        pits.check_clearance()?;
        pits.check_shared_lane(&boxes)?;
        self.check_pit_routes(pits)
    }

    pub(super) fn check_pit_routes(mut self, pits: PreparedPits) -> Result<Self, String> {
        self.install_pit_routes(pits)?;
        Ok(self)
    }

    pub(super) fn install_pit_routes(&mut self, pits: PreparedPits) -> Result<(), String> {
        let (join_m, yield_m) = (pits.join_m, pits.yield_m);
        let slots: Vec<_> = pits.routes.iter().map(|r| r.0).collect();
        self.pits = Some(pits);
        // Use the same driver, slope and steering as the actual session.
        // Reuse the circuit line. Keep all trial times out of the session.
        let mut trial = PracticeField::new_at(self, &slots[..1], 0)?;
        let mut plans = Vec::with_capacity(slots.len());
        for (index, slot) in slots.into_iter().enumerate() {
            if index > 0 {
                trial.join(slot)?;
            }
            let plan = trial
                .trial_exit(yield_m, join_m)
                .map_err(|e| format!("pit box {slot}: {e}"))?;
            plans.push(plan);
            trial.remove(slot)?;
        }
        if let Some(pits) = &mut self.pits {
            for ((_, exit, _), plan) in pits.routes.iter_mut().zip(plans) {
                exit.merge = Some(plan);
            }
        }
        Ok(())
    }
}

impl PracticeField<'_> {
    fn trial_exit(&mut self, yield_m: f64, join_m: f64) -> Result<Merge, String> {
        let world_lane = self.runs[0]
            .exit
            .as_ref()
            .is_some_and(|exit| exit.heights.is_some());
        let approach = self.course.pits.as_ref().and_then(|p| p.approach);
        let mut parallel_start = None;
        let mut parallel_s = 0.;
        let mut start = None;
        let mut overlap = None;
        for tick in 1..=120 * HZ {
            let car = self.step(true)?[0];
            let s = car.station_m;
            if let Some(p) = approach {
                if s >= p.hold && s < yield_m {
                    if self.course.road.near_centre(car.motion.center, 3.5) {
                        return Err("Check the clearance before the final yield point.".into());
                    }
                    if s <= p.end {
                        let start = *parallel_start.get_or_insert(tick);
                        parallel_s = f64::from(tick - start + 1) / f64::from(HZ);
                    }
                }
            }
            if s < yield_m {
                continue;
            }
            let first = *start.get_or_insert(tick);
            // Local traffic stays on the centre line. Other observations
            // can use the full width of the circuit.
            if overlap.is_none() {
                let [a, b] = car.motion.center;
                let close = if world_lane {
                    self.course.road.near_centre([a, b], 3.5)
                } else {
                    let [x, y] = self.line.point(self.course.pole_m + self.course.lap_m + s);
                    (a - x).hypot(b - y) <= 3.5
                };
                if close {
                    overlap = Some(s);
                }
            }
            if s >= join_m {
                return Ok(Merge {
                    yield_m,
                    overlap_m: overlap.unwrap_or(yield_m),
                    parallel_s,
                    duration_s: f64::from(tick - first) / f64::from(HZ),
                    speed_mps: car.motion.speed_mps,
                });
            }
        }
        Err("cannot join the circuit in 120 seconds".into())
    }
}

#[derive(Clone, Copy)]
pub(super) struct Merge {
    pub(super) yield_m: f64,
    pub(super) overlap_m: f64,
    pub(super) parallel_s: f64,
    pub(super) duration_s: f64,
    pub(super) speed_mps: f64,
}

impl PreparedPits {
    // The driver reserves space for the turn out of each box. After
    // that turn it follows the car ahead in one lane. Separate lanes
    // could let two cars reach the same point side by side.
    fn check_shared_lane(&self, boxes: &[PitRoute]) -> Result<(), String> {
        let paths = self
            .routes
            .iter()
            .zip(boxes)
            .map(|((_, exit, route), b)| (exit.station(route.merge_m()), b));
        let (_, reference) = paths.clone().min_by(|a, b| a.0.total_cmp(&b.0)).unwrap();
        for (from, path) in paths {
            if path.slot == reference.slot {
                continue;
            }
            // Between consecutive stations the offset is linear. Check
            // the start and every change of slope on either path.
            let stations = path
                .points
                .iter()
                .chain(&reference.points)
                .map(|p| p[0])
                .filter(|&s| s > from);
            for s in std::iter::once(from).chain(stations) {
                if (path.offset(s) - reference.offset(s)).abs() > LENGTH_TOLERANCE_M {
                    return Err(format!(
                        "pit boxes {} and {} must use one shared pit lane after the first 18 m",
                        reference.slot, path.slot
                    ));
                }
            }
        }
        Ok(())
    }

    fn build(
        &self,
        line: &CircuitLine,
        course: &ClosedCourse,
        path: &[[f64; 2]],
    ) -> Result<(Exit, Route), String> {
        if !(3..=4096).contains(&path.len())
            || !(path[0][0] > -course.lap_m && path[0][0] < self.limit_end_m)
            || path.last() != Some(&[self.join_m, 0.])
            || path[path.len() - 2][1] != 0.
            || self.join_m - path[path.len() - 2][0] < 10. - LENGTH_TOLERANCE_M
        {
            return Err("expected a forward path with a final 10 m on the circuit".into());
        }

        // Linear interpolation in the local road frame follows bends
        // even when two consecutive offsets describe a long straight.
        let side = path[0][1].signum();
        let mut samples = Vec::new();
        let mut points: Vec<[f64; 2]> = Vec::new();
        let mut length = 0.;
        let mut add = |s: f64, offset: f64| -> Result<(), String> {
            let at = course.pole_m + course.lap_m + s;
            let [x, z] = line.point(at);
            let (sin, cos) = line.heading(at).sin_cos();
            let point = [x - sin * offset, z + cos * offset];
            if let Some([px, pz]) = points.last() {
                let (dx, dz) = (point[0] - px, point[1] - pz);
                if dx * cos + dz * sin < 1e-6 {
                    return Err("pit path reverses on a bend".into());
                }
                length += dx.hypot(dz);
            }
            points.push(point);
            samples.push([length, s]);
            Ok(())
        };
        for pair in path.windows(2) {
            let [a, left] = pair[0];
            let [b, right] = pair[1];
            let span = b - a;
            if !(span >= 0.1 - LENGTH_TOLERANCE_M
                && b <= self.join_m
                && (0.0..=100.).contains(&(side * left))
                && (right - left).abs() <= span + LENGTH_TOLERANCE_M)
            {
                return Err("expected increasing stations and finite offsets on one side".into());
            }
            if a <= self.yield_m {
                let t = ((self.yield_m - a) / span).min(1.);
                let nearest = (side * left).min(side * (left + (right - left) * t));
                if nearest < 8. - LENGTH_TOLERANCE_M {
                    return Err(
                        "allow at least 8 m from the centre line through the yield point".into(),
                    );
                }
            }
            let n = span.ceil() as u32;
            for i in 0..n {
                let t = f64::from(i) / f64::from(n);
                add(a + span * t, left + (right - left) * t)?;
            }
        }
        // Keep enough road ahead for the current driver's brake plan.
        for d in 0..=PREVIEW_M {
            add(self.join_m + f64::from(d), 0.)?;
        }
        let i = samples.partition_point(|&[_, s]| s < self.limit_end_m);
        let [d, a] = samples[i - 1];
        let [e, b] = samples[i];
        let end = d + (e - d) * ((self.limit_end_m - a) / (b - a));
        let route = Route::new(&points, 18., end)?;
        Ok((
            Exit {
                samples,
                heights: None,
                merge: None,
            },
            route,
        ))
    }
}

impl PitRoute {
    fn offset(&self, station: f64) -> f64 {
        let i = self
            .points
            .partition_point(|p| p[0] < station)
            .clamp(1, self.points.len() - 1);
        let [a, left] = self.points[i - 1];
        let [b, right] = self.points[i];
        left + (right - left) * ((station - a) / (b - a))
    }
}
