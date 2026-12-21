//! Read the observed 55-channel MoTeC LD layout. This intentionally accepts
//! one export profile. No driver, venue or session metadata is decoded.

use std::collections::BTreeMap;

#[derive(Debug)]
pub struct Recording {
    // 60 Hz channels. Pedals are fractions of full travel.
    pub throttle: Vec<f64>,
    pub brake: Vec<f64>,
    pub clutch: Vec<f64>,
    /// Steering wheel degrees. The road-wheel ratio and sign need calibration.
    pub steer_deg: Vec<f64>,
    pub speed_mps: Vec<f64>,
    pub rpm: Vec<f64>,
    // 20 Hz channels. Preserve the two acceleration signals as recorded.
    // Their labels say m/s2 but physical units and axis signs need verification.
    pub gear: Vec<i8>,
    pub yaw_rate_rps: Vec<f64>,
    pub lateral_raw: Vec<f64>,
    pub longitudinal_raw: Vec<f64>,
}

const DIRECTORY: usize = 11_336;
const ENTRY: usize = 124;
const COUNT: usize = 55;
const DATA: usize = DIRECTORY + ENTRY * COUNT;
const REQUIRED: [(&str, &str, u16); 10] = [
    ("THROTTLE", "%", 60),
    ("BRAKE", "%", 60),
    ("CLUTCH", "%", 60),
    ("STEERANGLE", "deg", 60),
    ("SPEED", "m/s", 60),
    ("RPMS", "1/min", 60),
    ("GEAR", "no", 20),
    ("G_LAT", "m/s2", 20),
    ("G_LON", "m/s2", 20),
    ("ROTY", "rad/s", 20),
];

// Only called on the fixed-size header, directory entries and 4-byte
// samples after their boundaries have been checked.
fn word(bytes: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]])
}

fn label(bytes: &[u8]) -> &[u8] {
    let end = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
    &bytes[..end]
}

const WHEELS: [&[u8]; 4] = [
    b"WHEEL_SPEED_LF",
    b"WHEEL_SPEED_RF",
    b"WHEEL_SPEED_LR",
    b"WHEEL_SPEED_RR",
];
pub(crate) type WheelChannels<'a> = [&'a [[u8; 4]]; 4];
type Channels<'a> = BTreeMap<&'static str, &'a [u8]>;

fn directory(bytes: &[u8]) -> Result<(Channels<'_>, Option<WheelChannels<'_>>), String> {
    let mut wheels: WheelChannels<'_> = [&[]; 4];
    let mut valid = true;
    let header = bytes
        .get(..DATA)
        .ok_or("truncated LD header or channel directory")?;
    if word(header, 0) != 0x40
        || word(header, 8) as usize != DIRECTORY
        || word(header, 12) as usize != DATA
    {
        return Err("unsupported LD layout, expected the 55-channel export".into());
    }
    let mut selected = BTreeMap::new();
    let mut offset = DATA;
    // Validate both links against the contiguous directory. Never follow an
    // arbitrary offset or allocate based on an unchecked sample count.
    let (entries, _) = header[DIRECTORY..].as_chunks::<ENTRY>();
    for (i, row) in entries.iter().enumerate() {
        let here = DIRECTORY + i * ENTRY;
        let previous = if i == 0 { 0 } else { here - ENTRY };
        let next = if i + 1 == COUNT { 0 } else { here + ENTRY };
        if word(row, 0) as usize != previous || word(row, 4) as usize != next {
            return Err(format!("broken LD channel links at entry {i}"));
        }
        if row[18..22] != [7, 0, 4, 0] || row[24..32] != [0, 0, 1, 0, 1, 0, 0, 0] {
            return Err(format!(
                "entry {i} requires identity-scaled float32 samples"
            ));
        }
        if word(row, 8) as usize != offset {
            return Err(format!("noncontiguous LD sample data at entry {i}"));
        }
        let count = word(row, 12) as usize;
        if count > (bytes.len() - offset) / 4 {
            return Err(format!("truncated LD sample data at entry {i}"));
        }
        let samples = &bytes[offset..offset + 4 * count];
        offset += samples.len();
        let key = label(&row[32..64]);
        if let Some(index) = WHEELS.iter().position(|&name| name == key) {
            // A missing or invalid optional set must not change the gear fit.
            valid &= wheels[index].is_empty()
                && !samples.is_empty()
                && label(&row[72..84]) == b"m/s"
                && u16::from_le_bytes([row[22], row[23]]) == 200;
            wheels[index] = samples.as_chunks::<4>().0;
        }
        if let Some(&(name, unit, hz)) = REQUIRED.iter().find(|(n, _, _)| key == n.as_bytes()) {
            if label(&row[72..84]) != unit.as_bytes()
                || u16::from_le_bytes([row[22], row[23]]) != hz
            {
                return Err(format!("expected {name} in {unit} at {hz} Hz"));
            }
            if samples.is_empty() {
                return Err(format!("empty {name} channel"));
            }
            if selected.insert(name, samples).is_some() {
                return Err(format!("duplicate {name} channel"));
            }
        }
    }
    if offset != bytes.len() {
        return Err("unexpected trailing bytes after LD samples".into());
    }
    for (name, _, _) in REQUIRED {
        if !selected.contains_key(name) {
            return Err(format!("missing {name} channel"));
        }
    }
    let fast = selected["SPEED"].len() / 4;
    let slow = selected["GEAR"].len() / 4;
    for (name, _, hz) in REQUIRED {
        if selected[name].len() / 4 != if hz == 60 { fast } else { slow } {
            return Err(format!("unaligned {hz} Hz sample count for {name}"));
        }
    }
    // Observed exports can end up to one slow tick apart. Keep both
    // native time bases intact and leave alignment to the caller.
    if fast.abs_diff(3 * slow) > 3 {
        return Err("60 Hz and 20 Hz channel durations differ by more than 50 ms".into());
    }
    let count = wheels[0].len();
    valid &=
        count > 0 && count.abs_diff(slow * 10) <= 10 && wheels.iter().all(|w| w.len() == count);
    Ok((selected, valid.then_some(wheels)))
}

/// Decode only the supported telemetry channels, without resampling.
pub fn read(bytes: &[u8]) -> Result<Recording, String> {
    read_with_wheels(bytes).map(|(run, _)| run)
}

pub(crate) fn read_with_wheels(
    bytes: &[u8],
) -> Result<(Recording, Option<WheelChannels<'_>>), String> {
    let (data, wheels) = directory(bytes)?;
    let decode = |name: &str| -> Result<Vec<f64>, String> {
        let (samples, _) = data[name].as_chunks::<4>();
        samples
            .iter()
            .enumerate()
            .map(|(i, chunk)| {
                let x = f64::from(f32::from_le_bytes(*chunk));
                if !x.is_finite() {
                    return Err(format!("non-finite {name} at sample {i}"));
                }
                match name {
                    "THROTTLE" | "BRAKE" | "CLUTCH" if (0.0..=100.0).contains(&x) => Ok(x / 100.0),
                    "THROTTLE" | "BRAKE" | "CLUTCH" => {
                        Err(format!("{name} outside 0–100% at sample {i}"))
                    }
                    "SPEED" | "RPMS" if x < 0.0 => Err(format!("negative {name} at sample {i}")),
                    "GEAR" if x.fract() != 0.0 || !(-1.0..=8.0).contains(&x) => {
                        Err(format!("invalid gear at sample {i}"))
                    }
                    _ => Ok(x),
                }
            })
            .collect()
    };
    Ok((
        Recording {
            throttle: decode("THROTTLE")?,
            brake: decode("BRAKE")?,
            clutch: decode("CLUTCH")?,
            steer_deg: decode("STEERANGLE")?,
            speed_mps: decode("SPEED")?,
            rpm: decode("RPMS")?,
            gear: decode("GEAR")?.into_iter().map(|x| x as i8).collect(),
            lateral_raw: decode("G_LAT")?,
            longitudinal_raw: decode("G_LON")?,
            yaw_rate_rps: decode("ROTY")?,
        },
        wheels,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn put(bytes: &mut [u8], at: usize, x: u32) {
        bytes[at..at + 4].copy_from_slice(&x.to_le_bytes());
    }

    fn fixture() -> Vec<u8> {
        let mut bytes = vec![0; DATA];
        put(&mut bytes, 0, 0x40);
        put(&mut bytes, 8, DIRECTORY as u32);
        put(&mut bytes, 12, DATA as u32);
        let values: [f32; 10] = [75.0, 20.0, 0.0, -57.5, 15.0, 2250.0, 2.0, -3.0, 4.5, -0.25];
        for i in 0..COUNT {
            let offset = bytes.len() as u32;
            let start = DIRECTORY + i * ENTRY;
            let row = &mut bytes[start..start + ENTRY];
            if i > 0 {
                put(row, 0, (start - ENTRY) as u32);
            }
            if i + 1 < COUNT {
                put(row, 4, (start + ENTRY) as u32);
            }
            put(row, 8, offset);
            row[18..22].copy_from_slice(&[7, 0, 4, 0]);
            row[24..32].copy_from_slice(&[0, 0, 1, 0, 1, 0, 0, 0]);
            if let Some((&(name, unit, hz), value)) = REQUIRED.get(i).zip(values.get(i)) {
                let count = u32::from(hz) / 10;
                put(row, 12, count);
                row[22..24].copy_from_slice(&hz.to_le_bytes());
                row[32..32 + name.len()].copy_from_slice(name.as_bytes());
                row[72..72 + unit.len()].copy_from_slice(unit.as_bytes());
                for _ in 0..count {
                    bytes.extend_from_slice(&value.to_le_bytes());
                }
            }
        }
        bytes
    }

    #[test]
    fn preserves_native_rates_and_scales_only_pedals() {
        let data = read(&fixture()).unwrap();
        assert_eq!(data.throttle, [0.75; 6]);
        assert_eq!(data.brake, [0.20; 6]);
        assert_eq!(data.clutch, [0.0; 6]);
        assert_eq!(data.steer_deg, [-57.5; 6]);
        assert_eq!(data.speed_mps, [15.0; 6]);
        assert_eq!(data.rpm, [2250.0; 6]);
        assert_eq!(data.gear, [2; 2]);
        assert_eq!(data.lateral_raw, [-3.0; 2]);
        assert_eq!(data.longitudinal_raw, [4.5; 2]);
        assert_eq!(data.yaw_rate_rps, [-0.25; 2]);
    }

    #[test]
    fn rejects_bad_layout_links_scaling_units_and_rates() {
        let bytes = fixture();
        for size in [0, 16, DATA - 1, bytes.len() - 1] {
            assert!(read(&bytes[..size]).is_err());
        }
        for at in [
            0,
            8,
            12,
            DIRECTORY,
            DIRECTORY + 4,
            DIRECTORY + 8,
            DIRECTORY + 12,
        ] {
            let mut bad = bytes.clone();
            put(&mut bad, at, u32::MAX);
            assert!(read(&bad).is_err());
        }
        for field in [18, 20, 22, 24, 32, 72] {
            let mut bad = bytes.clone();
            bad[DIRECTORY + field] ^= 1;
            assert!(read(&bad).is_err());
        }
        let mut duplicate = bytes;
        let start = DIRECTORY + ENTRY;
        duplicate[start + 32..start + 40].copy_from_slice(b"THROTTLE");
        assert!(read(&duplicate).unwrap_err().contains("duplicate"));
    }

    #[test]
    fn rejects_invalid_values_with_channel_and_index() {
        for (i, value) in [
            (0, 101.0_f32),
            (4, -1.0),
            (6, 1.5),
            (7, f32::NAN),
            (8, f32::INFINITY),
        ] {
            let mut bytes = fixture();
            let position = word(&bytes, DIRECTORY + i * ENTRY + 8) as usize;
            put(&mut bytes, position + 4, value.to_bits());
            let error = read(&bytes).unwrap_err();
            assert!(error.to_uppercase().contains(REQUIRED[i].0));
            assert!(error.contains("sample 1"));
        }
    }

    // Each gear has two seconds of acceleration and two seconds of braking.
    // The four optional channels have a different rate from the speed channel.
    fn calibrated_drive() -> Vec<u8> {
        drive_with_counts([24 * 200; 4])
    }

    fn drive_with_counts(counts: [u32; 4]) -> Vec<u8> {
        let mut bytes = fixture();
        bytes.truncate(DATA);
        for i in 0..COUNT {
            let start = DIRECTORY + i * ENTRY;
            let offset = bytes.len() as u32;
            put(&mut bytes, start + 8, offset);
            if i >= REQUIRED.len() + WHEELS.len() {
                continue;
            }
            let hz = if i < REQUIRED.len() {
                REQUIRED[i].2
            } else {
                let name = WHEELS[i - REQUIRED.len()];
                bytes[start + 32..start + 32 + name.len()].copy_from_slice(name);
                bytes[start + 72..start + 75].copy_from_slice(b"m/s");
                bytes[start + 22..start + 24].copy_from_slice(&200_u16.to_le_bytes());
                200
            };
            let count = if i < REQUIRED.len() {
                u32::from(hz) * 24
            } else {
                counts[i - REQUIRED.len()]
            };
            put(&mut bytes, start + 12, count);
            for j in 0..count {
                // Hold the last value if a wheel channel ends later.
                let time = f64::from(j.min(u32::from(hz) * 24 - 1)) / f64::from(hz);
                let t = time % 4.;
                let gear = (time / 4.) as usize;
                let ratio = [9., 7., 5.5, 4.6, 3.9, 3.3][gear];
                let braking = t >= 2.;
                let speed = 23. + gear as f64 * 5. + 3. * t.min(2.) - 9. * (t - 2.).max(0.);
                let value = match i {
                    0 if !braking => 100.,
                    1 if braking => 100.,
                    4 => speed,
                    5 => speed * ratio * 60. / (std::f64::consts::TAU * 0.33),
                    6 => gear as f64 + 1.,
                    10 | 11 if braking => speed * 0.93,
                    10 | 11 => speed,
                    12 | 13 if braking => speed * 0.95,
                    12 | 13 => speed * (1. + 0.04 * crate::dynamics::drive_load(speed, 3.)),
                    _ => 0.,
                };
                bytes.extend_from_slice(&(value as f32).to_le_bytes());
            }
        }
        bytes
    }

    #[test]
    fn all_wheel_counts_must_agree_and_end_within_one_gear_sample() {
        use crate::gearing::Calibration;
        let n = 24 * 200;
        for (counts, accepted) in [
            ([n - 10; 4], true),
            ([n + 10; 4], true),
            ([n - 11; 4], false),
            ([n + 11; 4], false),
            ([n, n, n, n - 1], false),
        ] {
            let bytes = drive_with_counts(counts);
            let (run, fit) = Calibration::read_ld(&bytes).unwrap();
            assert_eq!(fit.wheel_response().is_some(), accepted, "{counts:?}");
            assert_eq!(
                fit.ratios(),
                Calibration::from_recording(&run).unwrap().ratios()
            );
        }
    }

    // Use the first 750 ms in each gear for a turn. Alternate
    // directions. Keep the rest of the acceleration for the gear fit.
    fn turn_drive(both: bool, front_sign: f32) -> Vec<u8> {
        let mut bytes = calibrated_drive();
        for channel in [3, 9, 10, 11, 12, 13] {
            let row = DIRECTORY + ENTRY * channel;
            let start = word(&bytes, row + 8) as usize;
            let hz = match channel {
                3 => 60,
                9 => 20,
                _ => 200,
            };
            for gear in 0..6 {
                let rate = if both && gear % 2 == 1 { -0.4_f32 } else { 0.4 };
                for frame in 0..3 * hz / 4 {
                    let pos = start + 4 * (gear * hz * 4 + frame);
                    let prior = f32::from_bits(word(&bytes, pos));
                    let value = match channel {
                        3 => rate * 100.,
                        9 => rate,
                        10 => prior - front_sign * rate * 0.8,
                        11 => prior + front_sign * rate * 0.8,
                        12 => prior + rate * 0.5,
                        _ => prior - rate * 0.5,
                    };
                    put(&mut bytes, pos, value.to_bits());
                }
            }
        }
        bytes
    }

    #[test]
    fn require_both_turn_directions_and_confirm_the_front_wheel_order() {
        use crate::gearing::Calibration;
        for (both, sign, accepted) in [(true, 1., true), (false, 1., false), (true, -1., false)] {
            let (_, fit) = Calibration::read_ld(&turn_drive(both, sign)).unwrap();
            let turn = fit.wheel_response().unwrap().rear_turn_m();
            assert_eq!(turn.is_some(), accepted);
            if let Some(k) = turn {
                assert!((k + 1.).abs() < 0.0001);
            }
        }
    }

    #[test]
    fn keep_the_same_body_motion_and_mean_rear_rotation_in_both_turns() {
        use crate::{
            dynamics::{Controls, Vehicle},
            gearing::Calibration,
            motion::MotionSink,
        };
        let (_, fit) = Calibration::read_ld(&turn_drive(true, 1.)).unwrap();
        let (_, plain) = Calibration::read_ld(&turn_drive(false, 1.)).unwrap();
        for sign in [-1., 1.] {
            let mut cars = [fit, plain].map(|c| Vehicle::with_calibration(25., 2, c).unwrap());
            let mut sink = MotionSink::new(&[1, 2], &cars).unwrap();
            let mut reversed = false;
            for tick in 1..=400 {
                let previous = sink.current()[0].wheel_rad;
                for car in &mut cars {
                    car.step(Controls {
                        throttle: 1.,
                        steer: sign * 0.14,
                        brake: 0.,
                    });
                }
                assert_eq!(cars[0].state(), cars[1].state());
                let samples = sink.record(tick, &cars).unwrap();
                let (a, b) = (samples[0].wheel_rad, samples[1].wheel_rad);
                assert_eq!(&a[..2], &b[..2]);
                assert!((a[2] + a[3] - b[2] - b[3]).abs() < 1e-10);
                reversed |= sign * ((a[2] - previous[2]) - (a[3] - previous[3])) > 0.001;
            }
            assert!(reversed);
        }
    }

    #[test]
    fn optional_wheels_require_four_consistent_channels() {
        use crate::gearing::Calibration;
        let data = calibrated_drive();
        let (run, fit) = Calibration::read_ld(&data).unwrap();
        let response = fit.wheel_response().unwrap();
        assert!((response.drive() - 0.04).abs() < 0.0001);
        assert!((response.braking()[0] - 0.07).abs() < 1e-6);
        assert!((response.braking()[1] - 0.05).abs() < 1e-6);
        let original = Calibration::from_recording(&run).unwrap();
        assert_eq!(original.wheel_response(), None);
        for case in 0..6 {
            let mut bad = data.clone();
            let h = DIRECTORY + 13 * ENTRY;
            let start = word(&bad, h + 8) as usize;
            match case {
                0 => bad[h + 22] = 60,
                1 => bad[h + 72] = b'k',
                2 => bad[h + 32] = 0,
                3 => bad[h + 32..h + 32 + WHEELS[0].len()].copy_from_slice(WHEELS[0]),
                4 => put(&mut bad, start, f32::NAN.to_bits()),
                _ => bad[start..].fill(0),
            }
            assert_eq!(
                Calibration::read_ld(&bad).unwrap().1,
                original,
                "case {case}"
            );
        }
    }

    #[test]
    fn use_the_response_for_a_late_arrival_and_on_the_grid() {
        use crate::{
            gearing::Calibration,
            race::{AssignedField, ClosedCourse, PracticeField},
            rolling::Phase,
        };
        let (_, fit) = Calibration::read_ld(&calibrated_drive()).unwrap();
        let course = ClosedCourse::mixed().unwrap().with_gearing(fit).unwrap();
        let mut practice = PracticeField::new_at(&course, &[1], 0).unwrap();
        for _ in 0..800 {
            practice.step(true).unwrap();
        }
        practice.join(24).unwrap();
        assert_eq!(practice.cars()[1].wheel_factors, [1.; 2]);
        assert!((0..8000).any(|_| practice.step(true).unwrap()[1].wheel_factors[1] > 1.01));

        let mut grid = AssignedField::short_at(&course, &[1], 0, 150.).unwrap();
        let still = grid.step(Phase::Hold).unwrap()[0];
        assert_eq!(still.wheel_factors, [1.; 2]);
        assert_eq!(still.motion.wheel_rad, [0.; 4]);
        assert!((0..1600).any(|_| grid.step(Phase::Formation).unwrap()[0].wheel_factors[1] > 1.01));
    }

    #[test]
    fn apply_the_wheel_response_without_changing_the_motion_of_the_body() {
        use crate::{
            dynamics::{Controls, Vehicle, WHEEL_RADIUS},
            gearing::Calibration,
            motion::MotionSink,
        };
        let (run, fit) = Calibration::read_ld(&calibrated_drive()).unwrap();
        let mut car = Vehicle::with_calibration(40., 4, fit).unwrap();
        let plain = Calibration::from_recording(&run).unwrap();
        let mut reference = Vehicle::with_calibration(40., 4, plain).unwrap();
        let mut sink = MotionSink::new(&[1], std::slice::from_ref(&car)).unwrap();
        for tick in 1..=400 {
            let input = if tick <= 200 {
                Controls {
                    throttle: 1.,
                    ..Default::default()
                }
            } else {
                Controls {
                    brake: 1.,
                    ..Default::default()
                }
            };
            let last = sink.current()[0];
            car.step(input);
            reference.step(input);
            assert_eq!(car.state(), reference.state());
            assert_eq!(reference.wheel_factors(), [1.; 2]);
            let now = sink.record(tick, std::slice::from_ref(&car)).unwrap()[0];
            let free = (now.center[0] - last.center[0]) / WHEEL_RADIUS;
            let [front, rear] = car.wheel_factors();
            if tick == 1 {
                assert_eq!(front, 1.);
                assert!(rear > 1.);
            } else if tick == 201 {
                assert!(front < 1. && rear < 1.);
            }
            for (i, factor) in [front, front, rear, rear].into_iter().enumerate() {
                assert!((now.wheel_rad[i] - last.wheel_rad[i] - free * factor).abs() < 1e-10);
            }
        }
    }
}
