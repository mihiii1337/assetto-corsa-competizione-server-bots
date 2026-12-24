//! Fit a local plane at each metre. Do not fill a gap with a flat surface.
use std::collections::{BTreeMap, BTreeSet};

pub(super) type Key = (i32, i32);
pub(super) type Surface = BTreeMap<Key, f64>;

#[derive(Default)]
pub(super) struct Survey {
    buckets: BTreeMap<Key, Vec<[f64; 3]>>,
}

pub(super) fn cell(x: f64, z: f64) -> Key {
    (x.floor() as i32, z.floor() as i32)
}

impl Survey {
    pub(super) fn add(&mut self, [x, y, z]: [f64; 3]) {
        self.buckets.entry(cell(x, z)).or_default().push([x, y, z]);
    }

    pub(super) fn surface(&self) -> Surface {
        let mut keys = BTreeSet::new();
        for &(i, j) in self.buckets.keys() {
            for x in i - 1..=i + 2 {
                for z in j - 1..=j + 2 {
                    keys.insert((x, z));
                }
            }
        }
        keys.into_iter()
            .filter_map(|key| self.fit(key).map(|h| (key, h)))
            .collect()
    }

    // A change in slope can prevent a fit even on a well measured road.
    // Use only the original neighbours. Never extend the edge of the survey.
    pub(super) fn check_road_gaps(&self, surface: &mut Surface) {
        let mut extra = Surface::new();
        for &key @ (i, j) in self.buckets.keys() {
            let neighbours = [(i - 1, j), (i + 1, j), (i, j - 1), (i, j + 1)];
            if surface.contains_key(&key) || !neighbours.iter().all(|p| surface.contains_key(p)) {
                continue;
            }
            if let Some(h) = self.local_height(key) {
                if neighbours.iter().all(|p| (surface[p] - h).abs() < 0.4) {
                    extra.insert(key, h);
                }
            }
        }
        surface.append(&mut extra);
    }

    fn local_height(&self, (i, j): Key) -> Option<f64> {
        let mut fit = Plane::default();
        let mut centre = false;
        for x in i - 1..=i {
            for z in j - 1..=j {
                let mut count = 0;
                for &[px, py, pz] in self.buckets.get(&(x, z))? {
                    let a = px - i as f64;
                    let b = pz - j as f64;
                    let r2 = a * a + b * b;
                    if r2 < 1. {
                        fit.add([a, py, b]);
                        centre |= r2 <= 0.25 * 0.25;
                        if a != 0. && b != 0. {
                            count += 1;
                        }
                    }
                }
                if count < 8 {
                    return None;
                }
            }
        }
        if !centre {
            return None;
        }
        fit.height()
    }

    fn fit(&self, (i, j): Key) -> Option<f64> {
        let mut fit = Plane::default();
        // Extend the radius if the first disc contains too few points.
        for (radius, inner2, outer2) in [(2, -1., 2.25), (2, 2.25, 4.), (3, 4., 9.), (4, 9., 16.)] {
            for x in i - radius..=i + radius {
                for z in j - radius..=j + radius {
                    let Some(points) = self.buckets.get(&(x, z)) else {
                        continue;
                    };
                    for &[px, py, pz] in points {
                        let a = px - i as f64;
                        let b = pz - j as f64;
                        let r2 = a * a + b * b;
                        if r2 > inner2 && r2 <= outer2 {
                            fit.add([a, py, b]);
                        }
                    }
                }
            }
            if fit.n == 0. {
                return None;
            }
            if let Some(h) = fit.height() {
                return Some(h);
            }
        }
        None
    }
}

#[derive(Default)]
struct Plane {
    n: f64,
    mean: [f64; 3],
    sum: [f64; 6],
}

impl Plane {
    fn add(&mut self, point: [f64; 3]) {
        let [x, y, z] = point;
        let [dx, dy, dz] = [x - self.mean[0], y - self.mean[1], z - self.mean[2]];
        self.n += 1.;
        for (m, d) in self.mean.iter_mut().zip([dx, dy, dz]) {
            *m += d / self.n;
        }
        // Maintain the centred sums to avoid a loss of precision on hills.
        let scale = (self.n - 1.) / self.n;
        for (s, d) in
            self.sum
                .iter_mut()
                .zip([dx * dx, dx * dz, dz * dz, dx * dy, dz * dy, dy * dy])
        {
            *s += scale * d;
        }
    }

    fn height(&self) -> Option<f64> {
        let [xx, xz, zz, xy, zy, yy] = self.sum;
        let det = xx * zz - xz * xz;
        if self.n < 8. || det < 0.005 * self.n * self.n {
            return None;
        }
        let a = (xy * zz - zy * xz) / det;
        let b = (zy * xx - xy * xz) / det;
        let variance = (yy - a * xy - b * zy) / self.n;
        let [x, y, z] = self.mean;
        // Exclude steps, walls and overlapping roads at different heights.
        (variance <= 0.02 * 0.02 && a.hypot(b) < 0.4).then_some(y - a * x - b * z)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn slope_at_negative_coordinates() {
        let mut survey = Survey::default();
        for i in -10..=10 {
            for j in -10..=10 {
                let (x, z) = (i as f64 / 5. - 6., j as f64 / 5. - 2.);
                survey.add([x, 1000. + x / 10. - z / 20., z]);
            }
        }
        let surface = survey.surface();
        assert!((surface[&(-6, -2)] - 999.5).abs() < 1e-9);
        assert!(!surface.contains_key(&(-6, 3)));
    }

    #[test]
    fn reject_one_line_and_two_levels() {
        let mut survey = Survey::default();
        for i in -10..=10 {
            survey.add([0., 2., i as f64 / 10.]);
        }
        assert!(survey.surface().is_empty());
        for i in -10..=10 {
            for level in [1., 2.] {
                survey.add([0.5, level, i as f64 / 10.]);
            }
        }
        assert!(survey.surface().is_empty());
    }

    fn dense_road() -> Survey {
        let mut survey = Survey::default();
        for i in -9..=9 {
            for j in -9..=9 {
                let (x, z) = (i as f64 / 10., j as f64 / 10.);
                survey.add([x, 2. + x / 10., z]);
            }
        }
        survey
    }

    fn neighbours() -> Surface {
        Surface::from([((-1, 0), 1.9), ((1, 0), 2.1), ((0, -1), 2.), ((0, 1), 2.)])
    }

    #[test]
    fn use_the_small_disc_only_inside_an_existing_road() {
        let mut survey = dense_road();
        // The larger discs also contain a different slope.
        for i in 0..32 {
            survey.add([1.3, 2.3, i as f64 / 100.]);
        }
        assert!(survey.fit((0, 0)).is_none());
        let mut s = neighbours();
        survey.check_road_gaps(&mut s);
        assert!((s[&(0, 0)] - 2.).abs() < 1e-9);
        s.remove(&(0, 0));
        assert_eq!(s, neighbours());
        s.remove(&(1, 0));
        survey.check_road_gaps(&mut s);
        assert!(!s.contains_key(&(0, 0)));
        s.insert((1, 0), 3.);
        survey.check_road_gaps(&mut s);
        assert!(!s.contains_key(&(0, 0)));
        s.insert((0, 0), 2.01);
        s.insert((1, 0), 2.1);
        survey.check_road_gaps(&mut s);
        assert_eq!(s[&(0, 0)], 2.01);
    }

    #[test]
    fn require_the_centre_and_all_four_quadrants_at_one_level() {
        let mut survey = dense_road();
        survey.buckets.remove(&(-1, -1));
        assert!(survey.local_height((0, 0)).is_none());
        let mut survey = dense_road();
        for points in survey.buckets.values_mut() {
            points.retain(|[x, _, z]| x.hypot(*z) > 0.25);
        }
        assert!(survey.local_height((0, 0)).is_none());
        let mut survey = dense_road();
        for points in survey.buckets.values_mut() {
            let upper: Vec<_> = points.iter().map(|&[x, y, z]| [x, y + 1., z]).collect();
            points.extend(upper);
        }
        assert!(survey.local_height((0, 0)).is_none());
    }

    #[test]
    fn exclude_the_axes_from_the_quadrant_count() {
        let mut survey = dense_road();
        let points = survey.buckets.get_mut(&(0, 0)).unwrap();
        points.retain(|&[x, _, z]| x == 0. || z == 0.);
        for i in 1..=7 {
            survey.add([0.1, 2.01, i as f64 / 10.]);
        }
        assert!(survey.local_height((0, 0)).is_none());
        survey.add([0.1, 2.01, 0.8]);
        assert!(survey.local_height((0, 0)).is_some());
    }
}
