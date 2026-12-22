//! Optional measured approach for each vehicle model. Store this in the same
//! checked scene as the racing line, surface and timing measurements.
use super::*;
use crate::approach::{Reference, SAMPLES, WIDTH};

#[derive(Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub(crate) struct Approach {
    version: u8,
    // The first and last fraction of a single forward interval.
    start: f64,
    end: f64,
    entry_kmh: f64,
    margin_kmh: f64,
    samples_kmh: [f64; SAMPLES],
}

impl Approach {
    pub(crate) fn reference(&self) -> Result<Reference> {
        let span = self.end - self.start;
        // Allow for rounding of decimal speeds before subtraction. The
        // maximum speed in the input is 360 km/h.
        const SPEED_ROUNDING: f64 = 360. * f64::EPSILON;
        if self.version != 1
            || !(0.0..1.).contains(&self.start)
            || !(0.0..=1.).contains(&self.end)
            // Subtracting two fractions can shift an inclusive boundary by
            // a rounding error. Both inputs are at most one.
            || !(0.01 - f64::EPSILON..=0.08 + f64::EPSILON).contains(&span)
            || !(120.0..=340.).contains(&self.entry_kmh)
            || !(0.0..=5.).contains(&self.margin_kmh)
            || !self.samples_kmh.iter().all(|s| (40.0..=360.).contains(s))
            || self.entry_kmh > self.samples_kmh[0]
            || self.samples_kmh[0] - self.samples_kmh[SAMPLES - 1] < 30. - SPEED_ROUNDING
            || self
                .samples_kmh
                .windows(2)
                .any(|w| (w[1] - w[0]).abs() > 25. + SPEED_ROUNDING)
        {
            return Err(INVALID);
        }
        let mut out = [0.; WIDTH];
        out[..4].copy_from_slice(&[
            self.start,
            (SAMPLES - 1) as f64 / span,
            self.entry_kmh,
            self.margin_kmh,
        ]);
        out[4..].copy_from_slice(&self.samples_kmh);
        Ok(out)
    }
}

#[test]
fn accept_exact_decimal_speed_differences_only_within_rounding_error() {
    let mut a = Approach {
        version: 1,
        start: 0.10,
        end: 0.11,
        entry_kmh: 120.,
        margin_kmh: 1.,
        samples_kmh: std::array::from_fn(|i| (1282 - 10 * i) as f64 / 10.),
    };
    assert!(a.reference().is_ok());
    a.samples_kmh[SAMPLES - 1] = 98.200001;
    assert!(a.reference().is_err());
    a.samples_kmh = std::array::from_fn(|i| (1043 - 10 * i) as f64 / 10.);
    a.samples_kmh[0] = 128.3;
    assert!(a.reference().is_ok());
    a.samples_kmh[0] = 128.300001;
    assert!(a.reference().is_err());
}

#[test]
fn reject_incomplete_or_abrupt_references() {
    let mut a = Approach {
        version: 1,
        start: 0.25,
        end: 0.28,
        entry_kmh: 185.,
        margin_kmh: 1.,
        samples_kmh: std::array::from_fn(|i| 200. - i as f64 * 3.),
    };
    assert_eq!(a.reference().unwrap()[WIDTH - 1], 110.);
    for (start, end) in [(0.10, 0.11), (0.12, 0.20)] {
        a.start = start;
        a.end = end;
        assert!(a.reference().is_ok());
    }
    a.end = 0.20000001;
    assert!(a.reference().is_err());
    a.end = 0.12999999;
    assert!(a.reference().is_err());
    a.start = 0.25;
    a.end = 0.25;
    assert!(a.reference().is_err());
    a.end = 0.28;
    a.samples_kmh[3] = f64::NAN;
    assert!(a.reference().is_err());
    a.samples_kmh[3] = 60.;
    assert!(a.reference().is_err());
}
