//! Optional measured approaches for each vehicle model. Store this in the same
//! checked scene as the racing line, surface and timing measurements.
use super::*;
use crate::approach::{Reference, Zones, EMPTY, MAX_ZONES, SAMPLES, WIDTH};

pub(crate) struct Approaches(Zones);

impl Approaches {
    pub(crate) fn zones(&self) -> Zones {
        self.0
    }
}

impl<'de> Deserialize<'de> for Approaches {
    fn deserialize<D: serde::Deserializer<'de>>(d: D) -> std::result::Result<Self, D::Error> {
        use serde::de::{Error, MapAccess, SeqAccess, Visitor};
        // A derived struct also accepts a sequence of field values. Require
        // a map for each list item, as for a single zone.
        struct Object(Approach);
        impl<'de> Deserialize<'de> for Object {
            fn deserialize<T: serde::Deserializer<'de>>(
                d: T,
            ) -> std::result::Result<Self, T::Error> {
                struct ReadObject;
                impl<'de> Visitor<'de> for ReadObject {
                    type Value = Object;
                    fn expecting(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
                        f.write_str("an approach object")
                    }
                    fn visit_map<M: MapAccess<'de>>(
                        self,
                        m: M,
                    ) -> std::result::Result<Object, M::Error> {
                        Approach::deserialize(serde::de::value::MapAccessDeserializer::new(m))
                            .map(Object)
                    }
                }
                d.deserialize_map(ReadObject)
            }
        }
        struct ReadZones;
        impl<'de> Visitor<'de> for ReadZones {
            type Value = Approaches;

            fn expecting(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
                f.write_str("one approach or an ordered list of up to eight approaches")
            }

            fn visit_map<M: MapAccess<'de>>(
                self,
                m: M,
            ) -> std::result::Result<Self::Value, M::Error> {
                let one = Approach::deserialize(serde::de::value::MapAccessDeserializer::new(m))?;
                let mut zones = EMPTY;
                zones[0] = one
                    .reference()
                    .map_err(|_| M::Error::custom("Invalid approach"))?;
                Ok(Approaches(zones))
            }

            fn visit_seq<A: SeqAccess<'de>>(
                self,
                mut list: A,
            ) -> std::result::Result<Self::Value, A::Error> {
                let mut zones = EMPTY;
                let mut end = None;
                let mut count = 0;
                while let Some(Object(zone)) = list.next_element::<Object>()? {
                    if count == MAX_ZONES || end.is_some_and(|last| last >= zone.start) {
                        return Err(A::Error::custom("Invalid number or order of approaches"));
                    }
                    zones[count] = zone
                        .reference()
                        .map_err(|_| A::Error::custom("Invalid approach"))?;
                    count += 1;
                    end = Some(zone.end);
                }
                if count == 0 {
                    return Err(A::Error::custom("Empty approach list"));
                }
                Ok(Approaches(zones))
            }
        }
        d.deserialize_any(ReadZones)
    }
}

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

#[cfg(test)]
mod zone_tests {
    use super::*;
    use serde_json::{from_value, json, Value};

    fn zone(start: f64) -> Value {
        json!({
            "version": 1,
            "start": start,
            "end": start + 0.03,
            "entryKmh": 160,
            "marginKmh": 1,
            "samplesKmh": (0..31).map(|n| 190 - 2*n).collect::<Vec<_>>()
        })
    }

    #[test]
    fn keep_single_zone_profiles_and_accept_eight_distinct_zones() {
        let one = zone(0.1);
        let legacy = from_value::<Approach>(one.clone())
            .unwrap()
            .reference()
            .unwrap();
        for input in [one.clone(), json!([one])] {
            let a = from_value::<Approaches>(input).unwrap().zones();
            assert_eq!(a[0], legacy);
            assert_eq!(&a[1..], &EMPTY[1..]);
        }
        let list = (1..=8).map(|i| zone(i as f64 / 10.)).collect::<Vec<_>>();
        let a = from_value::<Approaches>(json!(list)).unwrap().zones();
        for (i, curve) in a.iter().enumerate() {
            assert_eq!(curve[0], (i + 1) as f64 / 10.);
            assert_eq!(curve[1], 30. / ((curve[0] + 0.03) - curve[0]));
        }
    }

    #[test]
    fn reject_ambiguous_or_invalid_zones_before_simulation() {
        let mut invalid = zone(0.7);
        invalid["samplesKmh"][15] = json!(0);
        let list = (1..=9).map(|i| zone(i as f64 / 10.)).collect::<Vec<_>>();
        for input in [
            json!([]),
            json!(list),
            json!([zone(0.5), zone(0.3)]),
            json!([zone(0.1), zone(0.1)]),
            json!([zone(0.2), zone(0.21)]),
            json!([zone(0.2), zone(0.2 + 0.03)]),
            json!([zone(0.2), invalid]),
            json!([zone(0.2), null]),
            json!([zone(0.2), [1, 0.5, 0.53, 160, 1, zone(0.5)["samplesKmh"]]]),
            json!([zone(0.2), zone(0.99)]),
        ] {
            assert!(from_value::<Approaches>(input).is_err());
        }
    }
}
