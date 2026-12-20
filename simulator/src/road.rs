//! Flat road and pit lane checks at a single pose. Each segment has round
//! ends. At a crossing a wheel can use either branch of the same ribbon.

use crate::motion::Sample;

type Point = [f64; 2];
const MAX_POINTS: usize = 1_000_000;
const LIMIT_M: f64 = 1_000_000.0;
// Allow for rounding when a wheel is on the edge at large world coordinates.
const EDGE_MARGIN_M: f64 = 1e-9;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Surface {
    Road,
    Cut,
    Pit,
}

pub struct Road {
    track: Ribbon,
    pit: Option<Ribbon>,
}

impl Road {
    /// All test roads lie in the same horizontal plane.
    pub const HEIGHT_M: f64 = 0.0;

    /// Supply a centre line in the motion sample's ground axes. Repeat the
    /// first point at the end to close the road. Consecutive repeats are OK.
    /// Each ribbon accepts up to one million points. Coordinates must be
    /// within ±1,000,000 m. The half-width must be in (0, 1,000,000] m.
    pub fn new(points: &[[f64; 2]], half_width_m: f64) -> Result<Self, String> {
        Ok(Self {
            track: Ribbon::new(points, half_width_m)?,
            pit: None,
        })
    }

    /// Set the pit lane. Use the same axes and limits as the road.
    pub fn with_pit(mut self, points: &[[f64; 2]], half_width_m: f64) -> Result<Self, String> {
        self.pit = Some(Ribbon::new(points, half_width_m)?);
        Ok(self)
    }

    /// One wheel centre in the pit lane takes priority. Otherwise, at least
    /// two wheel centres must be on the road. The edges count as inside,
    /// with a 1 nm tolerance for rounding.
    pub fn surface(&self, sample: &Sample) -> Result<Surface, String> {
        self.check_wheels(sample, 2)
    }

    /// A new car must start completely inside the pit lane. A single
    /// wheel in the pit lane is sufficient only for lap invalidation.
    pub(crate) fn pit_box(&self, sample: &Sample) -> bool {
        valid_point(sample.center)
            && self.pit.as_ref().is_some_and(|pit| {
                sample
                    .wheel_centers()
                    .into_iter()
                    .all(|wheel| pit.contains(wheel))
            })
    }

    /// Require all four wheels on the road for a standing grid.
    pub(crate) fn grid_surface(&self, sample: &Sample) -> Result<Surface, String> {
        self.check_wheels(sample, 4)
    }

    pub(crate) fn near_centre(&self, point: Point, distance: f64) -> bool {
        self.track.root.contains(point, distance * distance)
    }

    // The disk must fit inside a track segment. Reject the disk if
    // any part intersects a pit segment, even a very narrow one.
    pub(crate) fn clear_disk(&self, center: Point, radius: f64) -> bool {
        let inner = self.track.radius_squared.sqrt() - radius;
        inner >= 0.
            && self.track.root.contains(center, inner * inner)
            && self.pit.as_ref().is_none_or(|pit| {
                let outer = pit.radius_squared.sqrt() + radius;
                !pit.root.contains(center, outer * outer)
            })
    }

    fn check_wheels(&self, sample: &Sample, required: usize) -> Result<Surface, String> {
        if !valid_point(sample.center) || !sample.yaw_rad.is_finite() {
            return Err(format!("invalid road pose in slot {}", sample.slot));
        }
        let mut on_road = 0;
        for wheel in sample.wheel_centers() {
            if self.pit.as_ref().is_some_and(|pit| pit.contains(wheel)) {
                return Ok(Surface::Pit);
            }
            if self.track.contains(wheel) {
                on_road += 1;
            }
        }
        Ok(if on_road >= required {
            Surface::Road
        } else {
            Surface::Cut
        })
    }
}

fn valid_point([x, y]: Point) -> bool {
    x.abs() <= LIMIT_M && y.abs() <= LIMIT_M
}

struct Ribbon {
    root: Node,
    radius_squared: f64,
}

impl Ribbon {
    fn new(points: &[Point], half_width_m: f64) -> Result<Self, String> {
        if !(half_width_m > 0.0 && half_width_m <= LIMIT_M) {
            return Err(format!(
                "expected a half-width above 0 and up to {LIMIT_M} m"
            ));
        }
        if points.len() > MAX_POINTS {
            return Err(format!("expected at most {MAX_POINTS} ribbon points"));
        }
        if points.iter().any(|&p| !valid_point(p)) {
            return Err(format!("expected ribbon coordinates within ±{LIMIT_M} m"));
        }
        let mut path = points.to_vec();
        path.dedup();
        if path.len() < 2 {
            return Err("a ribbon needs at least two distinct points".into());
        }
        Ok(Self {
            root: Node::build(&path),
            radius_squared: (half_width_m + EDGE_MARGIN_M).powi(2),
        })
    }

    fn contains(&self, point: Point) -> bool {
        self.root.contains(point, self.radius_squared)
    }
}

// Split the path by segment count. The tree has bounded depth and linear
// storage, independent of segment length, orientation and ribbon width.
struct Node {
    min: Point,
    max: Point,
    contents: Contents,
}

enum Contents {
    Segments(Box<[Point]>),
    Branch(Box<[Node; 2]>),
}

impl Node {
    fn build(points: &[Point]) -> Self {
        const LEAF_SEGMENTS: usize = 8;
        if points.len() <= LEAF_SEGMENTS + 1 {
            let mut min = points[0];
            let mut max = points[0];
            for p in &points[1..] {
                for i in 0..2 {
                    min[i] = min[i].min(p[i]);
                    max[i] = max[i].max(p[i]);
                }
            }
            return Self {
                min,
                max,
                contents: Contents::Segments(points.into()),
            };
        }
        // Both children need the common endpoint.
        let mid = points.len() / 2;
        let a = Self::build(&points[..=mid]);
        let b = Self::build(&points[mid..]);
        Self {
            min: [0, 1].map(|i| a.min[i].min(b.min[i])),
            max: [0, 1].map(|i| a.max[i].max(b.max[i])),
            contents: Contents::Branch(Box::new([a, b])),
        }
    }

    fn contains(&self, p: Point, radius_squared: f64) -> bool {
        let nearest = [0, 1].map(|i| p[i].clamp(self.min[i], self.max[i]));
        if distance_squared(p, nearest) > radius_squared {
            return false;
        }
        match &self.contents {
            Contents::Branch(children) => children.iter().any(|c| c.contains(p, radius_squared)),
            Contents::Segments(points) => points
                .windows(2)
                .any(|pair| segment_distance_squared(p, pair[0], pair[1]) <= radius_squared),
        }
    }
}

fn distance_squared(a: Point, b: Point) -> f64 {
    (a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)
}

pub(crate) fn segment_distance_squared(p: Point, a: Point, b: Point) -> f64 {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let dot = (p[0] - a[0]) * dx + (p[1] - a[1]) * dy;
    let t = (dot / distance_squared(a, b).max(f64::MIN_POSITIVE)).clamp(0.0, 1.0);
    distance_squared(p, [a[0] + t * dx, a[1] + t * dy])
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    fn pose(x: f64, y: f64, yaw_rad: f64) -> Sample {
        Sample {
            slot: 1,
            tick: 0,
            center: [x, y],
            yaw_rad,
            speed_mps: 0.0,
            wheel_rad: [0.0; 4],
        }
    }

    #[test]
    fn two_wheels_on_the_edge_are_enough_but_one_is_a_cut() {
        let road = Road::new(&[[-20.0, 0.0], [0.0, 0.0]], 1.0).unwrap();
        for y in [-1.8, 1.8] {
            let edge = pose(-10.0, y, 0.0);
            assert_eq!(road.surface(&edge).unwrap(), Surface::Road);
            let outside = pose(-10.0, y * 1.000_001, 0.0);
            assert_eq!(road.surface(&outside).unwrap(), Surface::Cut);
            // At the end of the road only one rear wheel stays on the edge.
            let end = pose(1.35, y, 0.0);
            assert_eq!(road.surface(&end).unwrap(), Surface::Cut);
        }
    }

    #[test]
    fn turn_uses_yaw_and_keeps_round_ends_after_a_stop() {
        let points = [[-30.0, 0.0], [0.0, 0.0], [0.0, 0.0], [0.0, 30.0]];
        let road = Road::new(&points, 2.0).unwrap();
        let parallel = pose(3.1, 15.0, FRAC_PI_2);
        assert_eq!(road.surface(&parallel).unwrap(), Surface::Cut);
        let sideways = pose(3.1, 15.0, 0.0);
        assert_eq!(road.surface(&sideways).unwrap(), Surface::Road);
        assert!(road.track.contains([1.4, -1.4]));
        assert!(!road.track.contains([1.5, -1.5]));
        assert!(road.track.contains([0.0, 32.0]));
        assert!(!road.track.contains([0.0, 32.001]));
        assert!(!road.track.contains([-15.0, 15.0]));
    }

    #[test]
    fn one_rear_wheel_in_the_pit_overrides_road_and_cut() {
        let pit = [[-1.5, -0.8], [-1.2, -0.8]];
        for (y, expected) in [(0.0, Surface::Road), (10.0, Surface::Cut)] {
            let road = Road::new(&[[-10.0, y], [10.0, y]], 3.0).unwrap();
            let car = pose(0.0, 0.0, 0.0);
            assert_eq!(road.surface(&car).unwrap(), expected);
            let road = road.with_pit(&pit, 0.1).unwrap();
            assert_eq!(road.surface(&car).unwrap(), Surface::Pit);
            assert_eq!(road.surface(&pose(2.0, 0.0, 0.0)).unwrap(), expected);
        }
    }

    #[test]
    fn index_preserves_each_segment_across_splits_and_crossings() {
        let points: Vec<_> = (0..=128)
            .map(|i| {
                let a = f64::from(i) * std::f64::consts::TAU / 128.0;
                [40.0 * a.sin(), 20.0 * (2.0 * a).sin()]
            })
            .collect();
        let ribbon = Ribbon::new(&points, 0.1).unwrap();
        for pair in points.windows(2) {
            let middle = [0, 1].map(|i| 0.5 * (pair[0][i] + pair[1][i]));
            assert!(ribbon.contains(middle));
        }
        assert!(!ribbon.contains([0.0, 10.0]));
    }

    #[test]
    fn reject_invalid_ribbons_and_poses() {
        let line = [[-10.0, 0.0], [10.0, 0.0]];
        let road = Road::new(&line, 2.0).unwrap();
        assert!(Road::new(&[], 1.0).is_err());
        assert!(Road::new(&line[..1], 1.0).is_err());
        assert!(Road::new(&[[1.0, 0.0]; 4], 1.0).is_err());
        let mut too_many = vec![line[0]; MAX_POINTS + 1];
        too_many[MAX_POINTS] = line[1];
        assert!(Road::new(&too_many, 1.0).is_err());
        for width in [-1.0, 0.0, f64::NAN, f64::INFINITY, f64::MAX] {
            assert!(Road::new(&line, width).is_err());
        }
        for bad in [f64::NAN, f64::NEG_INFINITY, f64::MAX] {
            assert!(Road::new(&[line[0], [bad, 0.0]], 1.0).is_err());
            assert!(road.surface(&pose(0.0, bad, 0.0)).is_err());
        }
        assert!(road.surface(&pose(0.0, 0.0, f64::NAN)).is_err());
        assert!(road.with_pit(&line, 0.0).is_err());
    }
}
