//! Offline driver. The geometry has no time axis. Only the vehicle model
//! advances the car. The caller selects the box and grants the release.

use crate::contact::Body;
use crate::dynamics::{Controls, Vehicle, HZ};
use crate::guidance::{project, steering, Point};
use crate::traffic::clear_to_merge;

const SPACING: f64 = 0.5;
const MAX_LENGTH: f64 = 100_000.0;
const BOX_SPEED: f64 = 5.5;
const LANE_SPEED: f64 = 16.5;
const CRUISE: f64 = 65.0;
// Retain the larger stopping distance in the pit lane and behind traffic.
const DECEL: f64 = 7.0;
const CIRCUIT_DECEL: f64 = 9.0;
const BRAKE_PREVIEW_M: f64 = 4.0;
const HOLD: Controls = Controls {
    throttle: 0.0,
    brake: 1.0,
    steer: 0.0,
};

/// The first waypoint is the centre of the assigned box. Use a common
/// coordinate system for all cars and walls. Distances are in metres.
pub struct Route {
    path: Vec<Point>,
    speeds: Vec<f64>,
    merge_m: f64,
    pit_end_m: f64,
}

fn sample(path: &[Point], s: f64) -> [f64; 2] {
    let j = path.partition_point(|p| p.s < s).clamp(1, path.len() - 1);
    let (a, b) = (path[j - 1], path[j]);
    let t = ((s - a.s) / (b.s - a.s)).clamp(0.0, 1.0);
    [a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t]
}

impl Route {
    /// Use only the horizontal coordinates. Do not infer speed from the
    /// number of samples, the tick interval or the vertical displacement.
    /// Reject jumps in the 400 Hz recording before interpolating the path.
    pub fn from_positions(
        points: &[[f64; 3]],
        merge_m: f64,
        pit_end_m: f64,
    ) -> Result<Self, String> {
        if points
            .windows(2)
            .any(|p| (p[1][0] - p[0][0]).hypot(p[1][2] - p[0][2]) > 120. / f64::from(HZ) + 1e-8)
        {
            return Err("horizontal position jump in recording".into());
        }
        let xy: Vec<_> = points.iter().map(|&[x, _, z]| [x, z]).collect();
        Self::new(&xy, merge_m, pit_end_m)
    }

    pub fn new(points: &[[f64; 2]], merge_m: f64, pit_end_m: f64) -> Result<Self, String> {
        let mut raw: Vec<Point> = Vec::new();
        let mut length = 0.0;
        for &[x, y] in points {
            if !(x.abs() <= 1e7 && y.abs() <= 1e7) {
                return Err("invalid waypoint coordinate".into());
            }
            if let Some(last) = raw.last() {
                let ds = (x - last.x).hypot(y - last.y);
                if ds < 1e-6 {
                    continue;
                }
                length += ds;
            }
            raw.push(Point { x, y, s: length });
        }
        if !(length <= MAX_LENGTH
            && (10.0..=20.0).contains(&merge_m)
            && merge_m < pit_end_m
            && pit_end_m <= length)
        {
            return Err(
                "expected a merge at 10 to 20 m, then a pit exit within a route of at most 100 km"
                    .into(),
            );
        }
        // Equal distances remove all dwell samples. Include both endpoints.
        let n = (length / SPACING).ceil() as usize;
        let ds = length / n as f64;
        let path: Vec<_> = (0..=n)
            .map(|i| {
                let s = if i == n { length } else { i as f64 * ds };
                let [x, y] = sample(&raw, s);
                Point { x, y, s }
            })
            .collect();
        if path
            .windows(2)
            .any(|pair| (pair[1].x - pair[0].x).hypot(pair[1].y - pair[0].y) < 0.9 * ds)
        {
            return Err("route reverses direction within a sample".into());
        }
        let mut route = Self {
            path,
            speeds: vec![0.; n + 1],
            merge_m,
            pit_end_m,
        };
        // Set a corner speed from lateral acceleration.
        for i in 0..=n {
            let s = route.path[i].s;
            let in_lane = s <= pit_end_m;
            let radius = if in_lane { 3.0 } else { 10.0 };
            let [ax, ay] = route.point(s - radius);
            let [bx, by] = route.point(s);
            let [cx, cy] = route.point(s + radius);
            let twice_area = ((bx - ax) * (cy - ay) - (cx - ax) * (by - ay)).abs();
            let side_product =
                (bx - ax).hypot(by - ay) * (cx - ax).hypot(cy - ay) * (cx - bx).hypot(cy - by);
            let curve = 2.0 * twice_area / side_product.max(1e-9);
            let lateral = if in_lane { 4.0 } else { 12.0 };
            let corner = (lateral / curve.max(1e-6)).sqrt();
            let limit = if s <= merge_m.max(18.0) {
                BOX_SPEED
            } else if in_lane {
                LANE_SPEED
            } else {
                CRUISE
            };
            route.speeds[i] = limit.min(corner);
        }
        // Allow for the brake response. Work forwards so each window
        // contains only original limits. Never raise a limit on exit.
        let preview = (BRAKE_PREVIEW_M / ds).floor() as usize;
        let first = route.path.partition_point(|p| p.s <= pit_end_m);
        for i in first..=n {
            route.speeds[i] = route.speeds[i..=(i + preview).min(n)]
                .iter()
                .copied()
                .fold(f64::INFINITY, f64::min);
        }
        // Propagate each limit back through the braking zone. Include the
        // pit lane if a tight bend starts immediately after the exit.
        for i in (0..n).rev() {
            let decel = if i < first { DECEL } else { CIRCUIT_DECEL };
            let limit = (route.speeds[i + 1].powi(2) + 2.0 * decel * ds).sqrt();
            route.speeds[i] = route.speeds[i].min(limit);
        }
        Ok(route)
    }

    pub fn length_m(&self) -> f64 {
        self.path[self.path.len() - 1].s
    }

    pub fn point(&self, s: f64) -> [f64; 2] {
        sample(&self.path, s)
    }

    /// Radians from +X. At the box use the first metre of displacement.
    pub fn heading(&self, s: f64) -> f64 {
        let [x, y] = self.point(s - 1.);
        let [a, b] = self.point(s + 1.);
        (b - y).atan2(a - x)
    }

    pub fn vehicle(&self) -> Vehicle {
        let mut car = Vehicle::default();
        let [x, y] = self.point(0.);
        car.place(x, y, self.heading(0.));
        car
    }

    pub fn pit_end_m(&self) -> f64 {
        self.pit_end_m
    }

    pub fn merge_m(&self) -> f64 {
        self.merge_m
    }

    // The lane reservation alone misses a neighbouring box on the inside
    // of the turn. Project the other body on each local path frame.
    // Allow half a sample between centres and 0.75 m of tracking error.
    fn exit_clear(&self, car: Body, other: Body) -> bool {
        let margin = SPACING / 2. + 0.75;
        let reach = car.half_length.hypot(car.half_width)
            + other.half_length.hypot(other.half_width)
            + margin;
        for p in self
            .path
            .iter()
            .take_while(|p| p.s <= self.merge_m + SPACING)
        {
            let dx = p.x - other.center[0];
            let dy = p.y - other.center[1];
            if dx * dx + dy * dy > reach * reach {
                continue;
            }
            let heading = self.heading(p.s);
            let (sin, cos) = heading.sin_cos();
            let (s, c) = (other.yaw - heading).sin_cos();
            let length = other.half_length * c.abs() + other.half_width * s.abs();
            let width = other.half_length * s.abs() + other.half_width * c.abs();
            if (dx * cos + dy * sin).abs() <= car.half_length + length + margin
                && (dy * cos - dx * sin).abs() <= car.half_width + width + margin
            {
                return false;
            }
        }
        true
    }
}

pub struct Driver {
    route: Route,
    progress: f64,
    error: f64,
    launch_requested: bool,
    departed: bool,
}

impl Driver {
    pub fn new(route: Route) -> Self {
        Self {
            route,
            progress: 0.,
            error: 0.,
            launch_requested: false,
            departed: false,
        }
    }

    fn measure(&mut self, car: &Vehicle) -> Result<(), String> {
        let (progress, error) = project(&self.route.path, car.state(), self.progress);
        if !error.is_finite() || error > 2. {
            return Err("car is more than 2 m from the route".into());
        }
        self.progress = progress;
        self.error = error;
        Ok(())
    }

    pub fn progress_m(&self) -> f64 {
        self.progress
    }
    pub fn error_m(&self) -> f64 {
        self.error
    }
    /// True after the controller observes movement on a subsequent tick.
    pub fn departed(&self) -> bool {
        self.departed
    }

    /// Only one waiting car may receive a release in a shared lane at a
    /// time. Keep the grant until the car moves. Check for traffic again
    /// on each starter tick. Once moving, the car follows the lane.
    pub fn controls(
        &mut self,
        cars: &[Vehicle],
        index: usize,
        release: bool,
    ) -> Result<Controls, String> {
        let car = cars.get(index).ok_or("invalid driver index")?;
        let state = car.state();
        let traffic = || {
            cars.iter()
                .enumerate()
                .filter(|(i, _)| *i != index)
                .map(|(_, v)| v.body())
        };
        if self.launch_requested && state.speed_mps > 0. {
            self.departed = true;
        }
        if !self.departed {
            let [x, y] = self.route.point(0.);
            if !car.body().valid()
                || state.speed_mps != 0.0
                || state.yaw_rate_rps != 0.0
                || (state.x_m - x).hypot(state.y_m - y) > 0.25
                || (state.yaw_rad - self.route.heading(0.)).cos() < 0.98
            {
                return Err("car does not match assigned pit box".into());
            }
            let s = self.route.merge_m;
            let body = car.body();
            if !release
                || !clear_to_merge(self.route.point(s), self.route.heading(s), 5., traffic())
                || !traffic().all(|other| self.route.exit_clear(body, other))
            {
                self.launch_requested = false;
                return Ok(HOLD);
            }
        }
        self.measure(car)?;
        let path = &self.route.path;
        if self.progress >= self.route.length_m() {
            return Ok(HOLD);
        }
        let i = path
            .partition_point(|p| p.s <= self.progress)
            .saturating_sub(1);
        let mut target = self.route.speeds[i];

        // Apply the most restrictive limit from leaders on the next section.
        // Treat a stationary leader as a stop line with 6 m centre spacing.
        let horizon = 15. + state.speed_mps * 0.8 + state.speed_mps.powi(2) / (2. * DECEL);
        let end = path.partition_point(|p| p.s <= self.progress + horizon);
        for other in traffic() {
            let [x, y] = other.center;
            if (state.x_m - x).hypot(state.y_m - y) > horizon + 4. {
                continue;
            }
            let margin = car.body().half_width + 0.5;
            let mut nearest = other.half_length.hypot(other.half_width) + margin;
            let mut ahead = None;
            for p in &path[i..end] {
                let distance = (x - p.x).hypot(y - p.y);
                if distance < nearest {
                    nearest = distance;
                    ahead = Some(p.s);
                }
            }
            if let Some(s) = ahead {
                let gap = s - self.progress;
                if gap <= 0. {
                    continue;
                }
                let heading = self.route.heading(s);
                let (a, b) = (other.yaw - heading).sin_cos();
                let width = other.half_length * a.abs() + other.half_width * b.abs();
                if nearest > width + margin {
                    continue;
                }
                let (sin, cos) = heading.sin_cos();
                let lead = (other.velocity[0] * cos + other.velocity[1] * sin).max(0.);
                let allowed = (lead * lead + 2. * DECEL * (gap - 6.)).max(0.).sqrt();
                target = target.min(allowed).min(((gap - 6.) / 0.8).max(0.));
            }
        }
        // Do not creep towards a stopped leader with a tiny throttle demand.
        if target < 0.01 {
            return Ok(HOLD);
        }
        let delta = target - state.speed_mps;
        self.launch_requested = delta > 0.;
        // Increase the steering response as the car accelerates away
        // from pit speed. This also helps in short, alternating turns.
        let blend = if self.progress > self.route.pit_end_m {
            ((state.speed_mps - LANE_SPEED) / 5.).clamp(0., 1.)
        } else {
            0.
        };
        Ok(Controls {
            throttle: (delta * 1.4).clamp(0., 1.),
            brake: (-delta * 0.5).clamp(0., 1.),
            steer: steering(path, state, self.progress, blend),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn invalid_geometry_and_assignments_cannot_start_a_car() {
        let points = [[5., 0.], [5., 100.]];
        for merge in [0., 25., f64::NAN] {
            assert!(Route::new(&points, merge, 90.).is_err());
        }
        assert!(Route::new(&[[0., 0.], [1., f64::INFINITY]], 18., 90.).is_err());
        let route = Route::new(&points, 18., 90.).unwrap();
        let mut driver = Driver::new(route);
        assert!(driver.controls(&[], 0, true).is_err());
        let mut wrong = Vehicle::default();
        assert!(driver.controls(&[wrong.clone()], 0, true).is_err());
        wrong.place(5., 0., 0.);
        assert!(driver.controls(&[wrong], 0, true).is_err());
        let mut rolling = Vehicle::rolling(1., 1).unwrap();
        rolling.place(5., 0., std::f64::consts::FRAC_PI_2);
        assert!(driver.controls(&[rolling], 0, true).is_err());
        assert!(!driver.departed());
    }
}
