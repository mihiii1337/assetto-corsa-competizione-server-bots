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

fn directory(bytes: &[u8]) -> Result<BTreeMap<&'static str, &[u8]>, String> {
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
    Ok(selected)
}

/// Decode only the supported telemetry channels, without resampling.
pub fn read(bytes: &[u8]) -> Result<Recording, String> {
    let data = directory(bytes)?;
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
    Ok(Recording {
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
    })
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
}
