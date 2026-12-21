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
}
