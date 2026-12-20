//! Match a continuous pass to a different driving line on the same road.
//! Use the recording only for height. No speed or controls are replayed.

use super::{blend_weight, Elevation, BLEND_M, HZ, MAX_OVERLAP_M};
use crate::timing::Gate;
use std::collections::HashMap;

const MAX_OFFSET: f64 = 10.;
const MAX_STEP: f64 = 120. / HZ as f64 + 1e-8;
const OVERLAP: usize = 2 * BLEND_M as usize + 1;

fn cell(x: f64, z: f64) -> (i32, i32) {
    ((x / 12.).floor() as i32, (z / 12.).floor() as i32)
}

impl Elevation {
    pub(crate) fn align(trace: &[[f64; 3]], outline: &[[f64; 2]]) -> Result<Self, String> {
        Self::align_pass(trace, outline).map(|(profile, _)| profile)
    }

    pub(crate) fn align_pass(
        trace: &[[f64; 3]],
        outline: &[[f64; 2]],
    ) -> Result<(Self, std::ops::Range<usize>), String> {
        let n = outline.len().saturating_sub(1);
        if n <= OVERLAP
            || outline.windows(2).any(|v| {
                let ds = (v[1][0] - v[0][0]).hypot(v[1][1] - v[0][1]);
                !(0.8..=1.2).contains(&ds)
            })
        {
            return Err("Use a map with one sample per metre.".into());
        }
        if trace
            .iter()
            .flatten()
            .any(|x| !x.is_finite() || x.abs() > 1e7)
            || trace.windows(2).any(|v| {
                (v[1][1] - v[0][1]).abs() > MAX_STEP
                    || (v[1][0] - v[0][0]).hypot(v[1][2] - v[0][2]) > MAX_STEP
            })
        {
            return Err("Check the 400 Hz recording for position jumps.".into());
        }

        // Find a first crossing anywhere on the lap, including after a pit
        // exit. Only the first gate needs a spatial search. Thereafter require
        // every gate in order. A parallel straight cannot replace a missing bend.
        let mut starts = HashMap::<_, Vec<usize>>::new();
        let mut gates = Vec::with_capacity(n);
        for (i, &[x, z]) in outline[..n].iter().enumerate() {
            let [a, b] = outline[(i + n - 1) % n];
            let [u, v] = outline[i + 1];
            gates.push(Gate::new([x, z], (v - b).atan2(u - a), MAX_OFFSET)?);
            if i % 8 == 0 {
                let (k, l) = cell(x, z);
                for dx in -1..=1 {
                    for dz in -1..=1 {
                        starts.entry((k + dx, l + dz)).or_default().push(i);
                    }
                }
            }
        }

        let mut heights = vec![0.; n];
        let mut next = 0;
        let mut count = 0;
        let mut gap = 0.;
        let mut overlap = Vec::with_capacity(OVERLAP);
        let mut first = 0;
        let mut cursor = 0;
        let mut next_pass = 0;
        let mut profile_error = None;
        while cursor + 1 < trace.len() {
            let index = cursor;
            cursor += 1;
            let [x, y, z] = trace[index];
            let [u, h, v] = trace[cursor];
            let step = (u - x).hypot(v - z);
            if step == 0. {
                continue;
            }
            let hit = |i: usize| {
                let (forward, t) = gates[i].crossing([x, z], [u, v])?;
                forward.then_some((i, t))
            };
            if gap > 3. {
                count = 0;
                overlap.clear();
            }
            let crossing = if count == 0 {
                starts
                    .get(&cell(x, z))
                    .and_then(|list| list.iter().find_map(|&i| hit(i)))
            } else {
                hit(next)
            };
            let Some((i, t)) = crossing else {
                gap += step;
                continue;
            };
            if count == 0 {
                first = index;
            }
            let height = y + t * (h - y);
            gap = (1. - t) * step;
            next = (i + 1) % n;
            if count == n {
                next_pass = index;
            }
            if count >= n {
                let old = heights[i];
                if (height - old).abs() > MAX_OVERLAP_M {
                    overlap.clear();
                } else {
                    // The new pass supplies the end of the lap. The earlier
                    // pass supplies the beginning, after this overlap.
                    let offset = overlap.len() as f64 - f64::from(BLEND_M);
                    overlap.push((i, height + blend_weight(offset) * (old - height)));
                    if overlap.len() == OVERLAP {
                        for (j, y) in overlap.drain(..) {
                            heights[j] = y;
                        }
                        match Self::from_lap(&heights, outline, super::Profile::Map) {
                            Ok(road) => return Ok((road, first..index + 2)),
                            Err(error) => profile_error = Some(error),
                        }
                        // The positions matched but the grade failed. Try
                        // the next pass from its first crossing. All n
                        // heights must be set again before another blend.
                        cursor = next_pass;
                        count = 0;
                        gap = 0.;
                        continue;
                    }
                }
            }
            heights[i] = height;
            count += 1;
        }
        Err(profile_error.unwrap_or_else(|| {
            "Record one complete lap and at least 30 m more in the same direction as the map."
                .into()
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::TAU;

    fn field() -> (Vec<[f64; 2]>, Vec<[f64; 3]>) {
        // The map starts at zero. The car starts a quarter lap later
        // on a larger circle and crosses the start before the lap ends.
        let radius = 800. / TAU;
        let mut line: Vec<_> = (0..800)
            .map(|i| {
                let angle = TAU * f64::from(i) / 800.;
                [radius * angle.cos(), radius * angle.sin()]
            })
            .collect();
        line.push(line[0]);
        let trace = (0..=4200)
            .map(|tick| {
                let angle = TAU * (0.25 + f64::from(tick) / 4000.);
                [
                    (radius + 2.) * angle.cos(),
                    150. + 6. * angle.sin(),
                    (radius + 2.) * angle.sin(),
                ]
            })
            .collect();
        (line, trace)
    }

    #[test]
    fn follow_the_order_of_the_map_and_keep_absolute_height() {
        let (line, mut trace) = field();
        let at = trace[123];
        trace.splice(123..123, vec![at; 500]);
        let road = Elevation::align(&trace, &line).unwrap();
        assert!((road.green_y_m - 150.).abs() < 1e-5);
        for d in [-200., 0., 200., 400., 600., 800., 1000.] {
            let angle = TAU * d / 800.;
            let (h, g) = road.sample(d);
            assert!((h - 6. * angle.sin()).abs() < 0.01);
            assert!((g - 6. * TAU / 800. * angle.cos()).abs() < 0.001);
        }
    }

    #[test]
    fn reject_short_wrong_reverse_and_inconsistent_drives() {
        let (line, mut trace) = field();
        assert!(Elevation::align(&trace[..4000], &line).is_err());
        trace.reverse();
        assert!(Elevation::align(&trace, &line).is_err());
        trace.reverse();
        let mut shifted = trace.clone();
        for p in &mut shifted {
            p[2] += 50.;
        }
        assert!(Elevation::align(&shifted, &line).is_err());
        let mut jump = trace.clone();
        jump[4199][0] += 3.;
        assert!(Elevation::align(&jump, &line).is_err());
        for (i, p) in trace.iter_mut().enumerate() {
            p[1] += i as f64 / 4000.;
        }
        assert!(Elevation::align(&trace, &line).is_err());
    }
}
