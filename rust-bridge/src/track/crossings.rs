//! Refine the checkpoint markers with independent practice crossings.
use super::{Result, INVALID};
use std::collections::{BTreeMap, BTreeSet};

/// The field can pass a sector in one group. A second qualifying observation
/// can then supply the missing sectors. It must agree with all other evidence.
#[derive(serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Supplement {
    track: String,
    observations: Vec<Observation>,
}

#[derive(serde::Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct Observation {
    car_id: i64,
    next_split_id: u8,
    last_split_npos: f64,
    split_ms: f64,
    lap_start_ms: Option<f64>,
    arm_lap: bool,
}

impl Supplement {
    pub(crate) fn check(self, track: &str, measured: Option<[f64; 3]>) -> Result<Self> {
        let lines = measured.ok_or(INVALID)?;
        if self.track != track || !(2..=24).contains(&self.observations.len()) {
            return Err(INVALID);
        }
        let mut ids = BTreeSet::new();
        let mut counts = [0; 3];
        for row in &self.observations {
            let (i, p) = row.marker()?;
            if !ids.insert(row.car_id)
                || !(1..=24).contains(&row.car_id)
                || !matches_line(i, p, lines[i])
            {
                return Err(INVALID);
            }
            counts[i] += 1;
        }
        if counts.contains(&1) {
            return Err(INVALID);
        }
        Ok(self)
    }

    pub(crate) fn combine(
        &self,
        points: &BTreeMap<i64, f64>,
        markers: &mut [Option<f64>; 3],
    ) -> Result<()> {
        if markers.iter().all(Option::is_none) {
            return Err(INVALID);
        }
        for row in &self.observations {
            let (i, p) = row.marker()?;
            if !points.contains_key(&row.car_id)
                || markers[i].replace(p).is_some_and(|old| old != p)
            {
                return Err(INVALID);
            }
        }
        Ok(())
    }
}

impl Observation {
    fn marker(&self) -> Result<(usize, f64)> {
        let p = self.last_split_npos;
        if self.next_split_id > 2
            || !self.split_ms.is_finite()
            || self.split_ms < 0.
            || !(0.0..=1.).contains(&p)
        {
            return Err(INVALID);
        }
        if self.next_split_id == 0 {
            if self.arm_lap || self.lap_start_ms != Some(self.split_ms) {
                return Err(INVALID);
            }
            return Ok((2, if p == 0. { 1. } else { p }));
        }
        Ok((usize::from(self.next_split_id - 1), p))
    }
}

#[derive(serde::Deserialize)]
pub(crate) struct Measurements([Vec<f64>; 3]);

impl Measurements {
    pub(crate) fn lines(mut self) -> Result<[f64; 3]> {
        let mut lines = [0.; 3];
        for (i, samples) in self.0.iter_mut().enumerate() {
            // An empty final list selects the exact position wrap.
            if i == 2 && samples.is_empty() {
                lines[i] = 1.;
                continue;
            }
            // Use one observation per driver. Reject a partial set or a wide spread.
            if !(5..=24).contains(&samples.len())
                || samples
                    .iter()
                    .any(|v| !v.is_finite() || !(0.0..=1.0).contains(v))
            {
                return Err(INVALID);
            }
            samples.sort_by(f64::total_cmp);
            let n = samples.len();
            // Allow for rounding at the decimal limit on the unit interval.
            if samples[n - 1] - samples[0] > 0.0005 + f64::EPSILON {
                return Err(INVALID);
            }
            lines[i] = (samples[(n - 1) / 2] + samples[n / 2]) / 2.;
        }
        if !(0. < lines[0] && lines[0] < lines[1] && lines[1] < lines[2]) {
            return Err(INVALID);
        }
        Ok(lines)
    }
}

fn matches_line(i: usize, marker: f64, line: f64) -> bool {
    // A finish at the position wrap must stay at the wrap.
    if i == 2 && (marker == 1. || line == 1.) {
        return marker == line;
    }
    // lastSplitNpos stores the lower hundredth as a single precision number.
    let bucket = (marker * 100.).round();
    let lower = bucket / 100.;
    let upper = (bucket + 1.) / 100.;
    (marker - lower).abs() <= 1e-6 && (lower..upper).contains(&line)
}

pub(crate) fn resolve(markers: [f64; 3], measured: Option<[f64; 3]>) -> Result<[f64; 3]> {
    let Some(lines) = measured else {
        return Ok(markers);
    };
    for (i, &marker) in markers.iter().enumerate() {
        if !matches_line(i, marker, lines[i]) {
            return Err(INVALID);
        }
    }
    Ok(lines)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn samples() -> [Vec<f64>; 3] {
        [
            vec![0.3124, 0.3121, 0.3123, 0.3122, 0.3121],
            vec![0.6761, 0.6762, 0.6762, 0.6763, 0.6763, 0.6764],
            vec![0.9825; 5],
        ]
    }

    #[test]
    fn use_each_median_and_keep_a_finish_before_the_wrap() {
        let old = [0.31_f32 as f64, 0.67_f32 as f64, 0.98_f32 as f64];
        let lines = Measurements(samples()).lines().unwrap();
        assert_eq!(lines[0], 0.3122);
        assert!((lines[1] - 0.67625).abs() < 1e-12);
        assert_eq!(
            resolve(old, Some(lines)).unwrap(),
            [lines[0], lines[1], 0.9825]
        );
        assert_eq!(resolve(old, None).unwrap(), old);
    }

    #[test]
    fn preserve_the_wrap_and_reject_another_sector_or_finish() {
        let old = [0.31, 0.67, 1.];
        let mut data = samples();
        data[2].clear();
        let measured = Measurements(data).lines().unwrap();
        assert_eq!(resolve(old, Some(measured)).unwrap()[2], 1.);
        assert!(resolve([0.31, 0.67, 0.99], Some(measured)).is_err());
        for observation in [[0.309, 0.678, 1.], [0.312, 0.68, 1.], [0.312, 0.678, 0.983]] {
            assert!(resolve(old, Some(observation)).is_err());
        }
    }

    #[test]
    fn reject_sparse_inconsistent_or_unordered_measurements() {
        for group in [
            vec![0.31; 4],
            vec![0.31; 25],
            vec![f64::NAN; 5],
            vec![1.1; 5],
            vec![0.9; 5],
            vec![0.31, 0.31, 0.31, 0.31, 0.312],
        ] {
            let mut data = samples();
            data[0] = group;
            assert!(Measurements(data).lines().is_err());
        }
    }
    #[test]
    fn accept_the_decimal_limit_and_reject_a_larger_range() {
        let mut data = samples();
        data[0] = vec![0.31, 0.3101, 0.3103, 0.3104, 0.3105];
        assert!(Measurements(data.clone()).lines().is_ok());
        data[0][4] += 1e-10;
        assert!(Measurements(data).lines().is_err());
    }

    #[test]
    fn read_optional_positions_from_the_scene_file() {
        use crate::track::scene::Cache;
        use serde_json::{from_value, json};
        let mut profile = json!({
            "identity": {"track":"test", "version":1, "build":"", "line":"",
                "install":"", "packages":[], "checkpoints":[]},
            "scene": {
                "lane":{"cacheSHA256":"", "length":1., "flag78":0},
                "routes":{}, "merge":{}, "pit_grid":[], "brakes":[],
                "environment":{"trackArgs":[0,0,0,0], "trackParameters":[0,0,0,0,0,0,0], "engine":{}},
                "surfaces":[], "models":{}
            }
        });
        assert!(from_value::<Cache>(profile.clone())
            .unwrap()
            .timing_samples
            .is_none());
        profile["timingSamples"] = json!(samples());
        let cache: Cache = from_value(profile).unwrap();
        let lines = cache.timing_samples.unwrap().lines().unwrap();
        let resolved = resolve([0.31, 0.67, 0.98], Some(lines)).unwrap();
        assert_eq!(resolved[0], 0.3122);
        assert_eq!(resolved[2], 0.9825);
    }
}
