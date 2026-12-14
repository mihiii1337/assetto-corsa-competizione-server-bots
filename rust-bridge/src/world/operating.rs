//! Restore measured operating inputs to the tyres, wings, steering and
//! drivetrain of a car already created by the stock model factory.
use super::*;
use serde::Deserialize;
use serde_json::Value as Json;
use std::collections::BTreeMap;
type Fields = BTreeMap<String, f64>;
fn as_data<'a, T: Deserialize<'a>>(j: &'a Json) -> Result<T> {
    T::deserialize(j).map_err(|_| INVALID)
}
fn offset(key: &str) -> Result<u64> {
    u64::from_str_radix(key.strip_prefix("0x").ok_or(INVALID)?, 16).map_err(|_| INVALID)
}
fn byte(x: f64) -> Result<u8> {
    if (0.0..=255.).contains(&x) && x.fract() == 0. {
        Ok(x as u8)
    } else {
        Err(INVALID)
    }
}
fn float(x: f64) -> Result<f32> {
    let x = x as f32;
    if x.is_finite() {
        Ok(x)
    } else {
        Err(INVALID)
    }
}
const CAR: &[u64] = &[
    0x80, 0xb8, 0x1554, 0x17e4, 0x2824, 0x35d4, 0x3864, 0x48a4, 0x5c1c, 0x601c, 0x6020, 0x6024,
    0x6028, 0x634c, 0x63a4, 0x63c8,
];
const WHEEL: &[u64] = &[
    0x14, 0x18, 0xb4, 0xe0, 0xe4, 0xe8, 0xec, 0x1f8, 0x1fc, 0x210, 0x214, 0x218, 0x21c, 0x240,
    0x25c, 0x298, 0x2a4, 0x2a8, 0x314, 0x35c, 0x360, 0x364, 0x36c, 0x37c, 0x4a0, 0x538, 0x5c0,
    0x5c8, 0x794, 0x798,
];
const VERTICAL: &[u64] = &[0x1c, 0x54, 0x64, 0x6c, 0x260, 0x2a4, 0x2b4, 0x328, 0x648];
const HEAT: &[u64] = &[
    8, 0xc, 0x10, 0x14, 0x18, 0x1c, 0x20, 0x34, 0x38, 0x3c, 0x40, 0x44, 0x48, 0x4c, 0x50, 0x54,
    0x58, 0x5c, 0x60, 0x64, 0x68, 0x6c, 0x70, 0x74, 0x78, 0x7c, 0x80, 0x84, 0x88, 0x8c, 0x90,
];
const HEAT_TYRE: &[u64] = &[
    0x308, 0x340, 0x344, 0x368, 0x370, 0x5f8, 0x5fc, 0xfec, 0xff0, 0xff4, 0xff8, 0xffc,
];
const AERO: &[u64] = &[
    0x2a0, 0x2a4, 0x2ac, 0x2c4, 0x2d4, 0x2f4, 0x2f8, 0x348, 0x358, 0x35c,
];
fn fields(
    g: &Guest,
    p: u64,
    data: &Fields,
    allowed: &[u64],
    bytes: &[u64],
    doubles: &[u64],
) -> Result<()> {
    for (key, &v) in data {
        let off = offset(key)?;
        if !allowed.contains(&off) || !v.is_finite() {
            return Err(INVALID);
        }
        if bytes.contains(&off) {
            g.write(p + off, byte(v)?)?;
        } else if doubles.contains(&off) {
            g.write(p + off, v)?;
        } else {
            g.write(p + off, float(v)?)?;
        }
    }
    Ok(())
}
#[derive(Deserialize)]
struct Curve {
    x: Vec<f32>,
    y: Vec<f32>,
}
#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Tyre {
    fields: Fields,
    curve: Curve,
    secondary_curve: Curve,
}
#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Vertical {
    fields: Fields,
    contact_point: [f64; 3],
}
#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Heat {
    fields: Fields,
    vtable_rva: String,
    tyre_fields: Fields,
}
#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct WheelSetup {
    #[serde(default)]
    compound_scalars: Option<[BTreeMap<String, u32>; 4]>,
    #[serde(default)]
    wheel_torque_reference: Option<[Fields; 4]>,
    #[serde(default)]
    sctm: Option<[Heat; 4]>,
    loaded_radii: [f32; 4],
    vertical_tyre_state: [Vertical; 4],
    brake_distribution: f32,
    active_engine_map: u32,
}
fn scalar(fields: &Fields, off: u64) -> Result<f32> {
    float(*fields.get(&format!("{off:#x}")).ok_or(INVALID)?)
}
impl WorldBuilder {
    pub(crate) fn fitted(
        &mut self,
        car: u64,
        observed: &Json,
        b4: [f32; 4],
        operating: &Json,
    ) -> Result<()> {
        let tyres: [Tyre; 4] = as_data(&observed["tyres"])?;
        fields(
            &self.g,
            car,
            &as_data(&observed["carFields"])?,
            CAR,
            &[],
            &[0x63c8],
        )?;
        let setup: Option<WheelSetup> = as_data(operating)?;
        for (i, mut tyre) in tyres.into_iter().enumerate() {
            let p = car + 0x1540 + i as u64 * 0x1040;
            if let Some(table) = setup.as_ref().and_then(|s| s.compound_scalars.as_ref()) {
                for (k, &v) in &table[i] {
                    let off = offset(k)?;
                    if !off.is_multiple_of(4)
                        || !matches!(off,0xb0..=0xf0|0x1f8..=0x238|0x240..=0x298)
                    {
                        return Err(INVALID);
                    }
                    self.g.write(p + off, v)?;
                }
            }
            tyre.fields.insert("0xb4".into(), f64::from(b4[i]));
            fields(
                &self.g,
                p,
                &tyre.fields,
                WHEEL,
                &[0x5c0],
                &[0x4a0, 0x538, 0x5c8],
            )?;
            for (off, c) in [(0xf8, tyre.curve), (0x178, tyre.secondary_curve)] {
                if c.x.len() != c.y.len() || c.x.len() > 4096 {
                    return Err(INVALID);
                }
                self.vector(p + off + 8, &c.x)?;
                self.vector(p + off + 0x20, &c.y)?;
            }
            if let Some(s) = &setup {
                if let Some(refs) = &s.wheel_torque_reference {
                    for off in [0x24, 0x28, 0x2c] {
                        self.g.write(p + off, scalar(&refs[i], off)?)?;
                    }
                }
                self.g.write(p + 0x304, s.loaded_radii[i])?;
                self.g
                    .write(p + 0x6d0, s.vertical_tyre_state[i].contact_point)?;
                fields(
                    &self.g,
                    p,
                    &s.vertical_tyre_state[i].fields,
                    VERTICAL,
                    &[0x648],
                    &[],
                )?;
                if let Some(heats) = &s.sctm {
                    let heat = &heats[i];
                    if self.g.read::<u64>(p + 0x740)? != self.g.base + 0x45cd6e8
                        || offset(&heat.vtable_rva)? != 0x45cd6e8
                    {
                        return Err(INVALID);
                    }
                    fields(&self.g, p + 0x740, &heat.fields, HEAT, &[], &[])?;
                    if self.g.read::<f32>(p + 0x758)? <= 0. {
                        return Err(INVALID);
                    }
                    fields(&self.g, p, &heat.tyre_fields, HEAT_TYRE, &[], &[])?;
                }
            }
        }
        if let Some(s) = setup {
            self.g.write(car + 0xbc, s.brake_distribution)?;
            self.g.write(car + 0x1240, s.active_engine_map)?;
        }
        Ok(())
    }
    pub(crate) fn active_aero(&mut self, car: u64, state: &Json) -> Result<()> {
        let start = self.g.read::<u64>(car + 0x1500)?;
        let [w, end] = self.g.read::<[u64; 2]>(car + 0x14e8)?;
        let wings = state["wings"].as_array().ok_or(INVALID)?;
        if start == 0 || end.checked_sub(w) != Some(wings.len() as u64 * 0xb8) {
            return Err(INVALID);
        }
        for (i, wing) in wings.iter().enumerate() {
            fields(
                &self.g,
                w + i as u64 * 0xb8,
                &as_data(&wing["runtime"])?,
                &[8, 0x14],
                &[],
                &[],
            )?;
        }
        if let Some(env) = state.get("engineEnvironment") {
            let mut engine = self.g.read::<u64>(car + 0xf48)?;
            if engine == 0 {
                engine = self.allocate(0x310)?;
                self.g.write(car + 0xf48, engine)?;
            }
            self.g.write(engine + 0x118, as_data::<f32>(env)?)?;
            self.g
                .write(car + 0x6278, as_data::<[f32; 4]>(&state["carAeroState"])?)?;
            let factors: [[f32; 2]; 4] = as_data(&state["wheelFactors"])?;
            for (i, [a, b]) in factors.into_iter().enumerate() {
                self.g.write(car + 0x5bfc + i as u64 * 4, a)?;
                self.g.write(car + 0x56a4 + i as u64 * 0xc8, b)?;
            }
            for (i, part) in as_data::<[Fields; 4]>(&state["activeAero"])?
                .iter()
                .enumerate()
            {
                fields(&self.g, start + i as u64 * 0x368, part, AERO, &[0x348], &[])?;
            }
        }
        Ok(())
    }
    pub(crate) fn mechanics(&self, car: u64, state: &Json) -> Result<()> {
        if let Some(steer) = state.get("steeringMechanics") {
            let f: Fields = as_data(&steer["fields"])?;
            if scalar(&f, 0x6450)? <= 0. || scalar(&f, 0x6038)? == 0. {
                return Err(INVALID);
            }
            for off in [0x6450, 0x6038] {
                self.g.write(car + off, scalar(&f, off)?)?;
            }
            self.g
                .write(car + 0x6048, byte(*f.get("0x6048").ok_or(INVALID)?)?)?;
        }
        if let Some(drive) = state.get("driveMechanics") {
            let f: Fields = as_data(&drive["drivetrainFields"])?;
            for off in [0x250, 0x254, 0x258] {
                self.g.write(car + 0x1060 + off, scalar(&f, off)?)?;
            }
            let values: [f32; 4] = as_data(&drive["wheelInertia"])?;
            if values.iter().any(|v| !v.is_finite() || *v <= 0.) {
                return Err(INVALID);
            }
            for (i, v) in values.into_iter().enumerate() {
                self.g.write(car + 0x1560 + i as u64 * 0x1040, v)?;
            }
            for (wheel, off) in [(0x2e0, 0x40), (0x2e8, 0x58)] {
                let t = self.g.read::<u64>(car + 0x1060 + wheel)?;
                self.g
                    .write(car + 0x1060 + off, f64::from(self.g.read::<f32>(t + 0x20)?))?;
            }
        }
        Ok(())
    }
}
/// # Safety
/// The fitted car and input record must belong to the same isolated world's model.
#[no_mangle]
pub unsafe extern "C" fn bridge_vehicle_operating(
    vm: *mut c_void,
    base: u64,
    h: *mut Heap,
    car: u64,
    kind: u8,
    input: *const u8,
    n: usize,
) -> i32 {
    status((|| {
        if car == 0 || input.is_null() || !(1..=128 * 1024 * 1024).contains(&n) {
            return Err(INVALID);
        }
        let data: Json =
            serde_json::from_slice(slice::from_raw_parts(input, n)).map_err(|_| INVALID)?;
        let mut b = WorldBuilder::new(vm, base, h)?;
        match kind {
            0 => b.fitted(
                car,
                &data["observed"],
                as_data(&data["b4"])?,
                &data["operating"],
            ),
            1 => b.active_aero(car, &data),
            2 => b.mechanics(car, &data),
            _ => Err(INVALID),
        }
    })())
}
