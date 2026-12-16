//! Load typed car geometry and engine curves for the original vehicle constructor.
use crate::{
    check,
    heap::{bridge_heap_alloc, Heap},
    status, uc_mem_write, Guest, Result, INVALID,
};
use serde::Deserialize;
use std::{collections::BTreeMap, ffi::c_void, slice};

#[derive(Deserialize)]
struct BoxShape {
    #[serde(alias = "positions", alias = "dimensions")]
    position: [f32; 3],
    #[serde(alias = "offset")]
    size: [f32; 3],
    flag: u8,
    pitch: f32,
}
#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Road {
    boxes: Vec<BoxShape>,
    box_basis_pitch: f32,
    shift_times: BTreeMap<String, f32>,
}
#[derive(Deserialize)]
struct Suspension {
    layout: BTreeMap<String, f32>,
    hardpoints: [[[f64; 3]; 8]; 2],
    #[serde(rename = "fuelTankPosition")]
    tank: Option<[f64; 3]>,
}
#[derive(Deserialize)]
struct Curve {
    x: Vec<f32>,
    y: Vec<f32>,
}
#[derive(Deserialize)]
struct EngineMap {
    initial: [f32; 3],
    #[serde(rename = "final")]
    end: [f32; 2],
    curve: Curve,
}
#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Maps {
    engine_maps: Vec<EngineMap>,
    active_engine_map: usize,
}
#[derive(Deserialize)]
struct Wing {
    position: [f64; 3],
    drag: Curve,
    downforce: Curve,
    tuning: BTreeMap<String, f32>,
}
#[derive(Deserialize)]
struct AeroController {
    kind: [u32; 2],
    curve: Curve,
    parameters: [f32; 3],
}
#[derive(Deserialize)]
struct Aero {
    id: u32,
    position: [f64; 3],
    state: u32,
    curves: BTreeMap<String, Curve>,
    controllers: Vec<AeroController>,
    fields: BTreeMap<String, serde_json::Number>,
}
#[derive(Deserialize)]
struct Axle {
    fields: BTreeMap<String, serde_json::Number>,
    damper: Curve,
}
#[derive(Deserialize)]
struct Aerodynamics {
    aero: [Aero; 4],
    suspension: Option<[Axle; 2]>,
}
#[derive(Deserialize)]
struct TurboControl {
    fields: BTreeMap<String, u32>,
    lut: Curve,
}
#[derive(Deserialize)]
struct Turbo {
    fields: BTreeMap<String, u32>,
    controllers: Vec<TurboControl>,
}
#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Descriptor {
    fields: BTreeMap<String, u32>,
    turbo: Vec<Turbo>,
    engine_curve578: Curve,
}
#[derive(Deserialize)]
struct Presets {
    #[serde(rename = "0xe20")]
    body: Vec<[u32; 7]>,
    #[serde(rename = "0xe48")]
    tyres: Vec<[u32; 5]>,
}
#[derive(Deserialize)]
struct ModelPreset {
    record: Descriptor,
    presets: Presets,
}

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Transmission {
    curves: BTreeMap<String, Curve>,
    gear_ratios: Vec<f32>,
    final_ratio: f32,
}
#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Brakes {
    fields: BTreeMap<String, f32>,
    limits_mode: i32,
}
#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct CarParameters {
    drivetrain: Transmission,
    mass: f32,
    inertia_box: [f64; 3],
    aero: Aerodynamics,
    road: Road,
    wings: Vec<Wing>,
    descriptor: ModelPreset,
    maps: Maps,
    suspension: Suspension,
    brake_scale: f32,
    brake_distribution: f32,
    brakes: Brakes,
    steering: BTreeMap<String, f32>,
    drive: BTreeMap<String, serde_json::Number>,
}

fn offset(key: &str) -> Result<u64> {
    u64::from_str_radix(key.strip_prefix("0x").ok_or(INVALID)?, 16).map_err(|_| INVALID)
}
fn integer(n: &serde_json::Number) -> Result<u32> {
    u32::try_from(n.as_u64().ok_or(INVALID)?).map_err(|_| INVALID)
}

struct Parameters<'a> {
    g: Guest,
    heap: &'a mut Heap,
    base: u64,
}
impl Parameters<'_> {
    fn car(&mut self, car: CarParameters) -> Result<()> {
        let p = self.base;
        let trans = car.drivetrain;
        for (name, offset) in [
            ("power", 0x430),
            ("coast", 0x4b0),
            ("blip", 0x6a0),
            ("upshift", 0x728),
            ("downshift", 0x7a8),
        ] {
            self.curve(p + offset, trans.curves.get(name).ok_or(INVALID)?)?;
        }
        self.floats(p + 0x648, &trans.gear_ratios)?;
        self.g.write(p + 0x660, trans.final_ratio)?;
        self.g.write(p + 0x20, car.mass)?;
        self.g.write(p + 0x30, car.inertia_box)?;
        self.aero(car.aero)?;
        self.road(car.road)?;
        self.wings(car.wings)?;
        self.descriptor(car.descriptor)?;
        self.maps(car.maps)?;
        // The constructor and the later operating-state restore read distinct blocks.
        self.suspension(car.suspension)?;
        self.g.write(p + 0x98, car.brake_scale)?;
        self.g.write(p + 0x9c, car.brake_distribution)?;
        for (key, value) in car.brakes.fields {
            let off = offset(&key)?;
            if !matches!(off, 0x18 | 0x1c | 0x20 | 0x24 | 0x28 | 0x34) {
                return Err(INVALID);
            }
            self.g.write(p + 0x80 + off, value)?;
        }
        self.g.write(p + 0xb0, car.brakes.limits_mode)?;
        for off in [0x68, 0x6c, 0x70] {
            self.g.write(
                p + off - 0x20,
                *car.steering.get(&format!("{off:#x}")).ok_or(INVALID)?,
            )?;
        }
        for (key, value) in car.drive {
            let off = offset(&key)?;
            match off {
                0x658 => self.g.write(
                    p + off - 0x20,
                    i32::try_from(value.as_i64().ok_or(INVALID)?).map_err(|_| INVALID)?,
                )?,
                0x660 | 0x684 | 0x688 | 0x68c | 0x698 | 0x6ac | 0x86c => self
                    .g
                    .write(p + off - 0x20, value.as_f64().ok_or(INVALID)? as f32)?,
                _ => return Err(INVALID),
            }
        }
        Ok(())
    }
    fn curve(&mut self, p: u64, c: &Curve) -> Result<()> {
        if c.x.len() != c.y.len() {
            return Err(INVALID);
        }
        self.floats(p + 8, &c.x)?;
        self.floats(p + 0x20, &c.y)
    }
    fn rows<const N: usize>(&mut self, header: u64, rows: &[[u32; N]]) -> Result<()> {
        if rows.is_empty() {
            return Ok(());
        }
        let p = self.array(header, rows.len(), 4 * N)?;
        for (i, row) in rows.iter().enumerate() {
            self.g.write(p + (i * N * 4) as u64, *row)?;
        }
        Ok(())
    }
    fn fields(
        &self,
        base: u64,
        fields: &BTreeMap<String, u32>,
        size: u64,
        bytes: &[u64],
        shorts: &[u64],
    ) -> Result<()> {
        for (key, &value) in fields {
            let off = offset(key)?;
            if bytes.contains(&off) && off < size {
                self.g
                    .write(base + off, u8::try_from(value).map_err(|_| INVALID)?)?;
            } else if shorts.contains(&off) && off <= size - 2 {
                self.g
                    .write(base + off, u16::try_from(value).map_err(|_| INVALID)?)?;
            } else if off.is_multiple_of(4) && off <= size - 4 {
                self.g.write(base + off, value)?;
            } else {
                return Err(INVALID);
            }
        }
        Ok(())
    }
    fn descriptor(&mut self, d: ModelPreset) -> Result<()> {
        self.rows(self.base + 0xe20, &d.presets.body)?;
        self.rows(self.base + 0xe48, &d.presets.tyres)?;
        let r = d.record;
        self.fields(
            self.base,
            &r.fields,
            0xe88,
            &[
                0xac, 0x3d8, 0x67c, 0x720, 0x828, 0x8b4, 0xde2, 0xe08, 0xe09, 0xe38,
            ],
            &[0xde0],
        )?;
        self.curve(self.base + 0x578, &r.engine_curve578)?;
        if r.turbo.is_empty() {
            return Ok(());
        }
        let start = self.array(self.base + 0x558, r.turbo.len(), 0x38)?;
        for (i, turbo) in r.turbo.iter().enumerate() {
            let t = start + i as u64 * 0x38;
            self.fields(t, &turbo.fields, 0x20, &[0x1c], &[])?;
            if turbo.controllers.is_empty() {
                continue;
            }
            let first = self.array(t + 0x20, turbo.controllers.len(), 0xa0)?;
            for (j, ctrl) in turbo.controllers.iter().enumerate() {
                let p = first + j as u64 * 0xa0;
                self.fields(p, &ctrl.fields, 0xa0, &[], &[])?;
                self.curve(p + 8, &ctrl.lut)?;
            }
        }
        Ok(())
    }
    fn aero(&mut self, model: Aerodynamics) -> Result<()> {
        let mut ids = model.aero.each_ref().map(|v| v.id);
        ids.sort();
        if ids != [0, 1, 2, 3] {
            return Err(INVALID);
        }
        let first = self.array(self.base + 0x898, 4, 0x298)?;
        for (i, item) in model.aero.iter().enumerate() {
            let p = first + i as u64 * 0x298;
            self.g.write(p, item.id)?;
            self.g.write(p + 8, item.position)?;
            self.g.write(p + 0x20, item.state)?;
            for off in [0x28, 0xa8, 0x128, 0x1a8] {
                let c = item.curves.get(&format!("{off:#x}")).ok_or(INVALID)?;
                if c.x.len() > 4096 {
                    return Err(INVALID);
                }
                self.curve(p + off, c)?;
            }
            if !item.controllers.is_empty() {
                let start = self.array(p + 0x228, item.controllers.len(), 0x98)?;
                for (j, ctrl) in item.controllers.iter().enumerate() {
                    let q = start + j as u64 * 0x98;
                    self.g.write(q, ctrl.kind)?;
                    self.curve(q + 8, &ctrl.curve)?;
                    self.g.write(q + 0x88, ctrl.parameters)?;
                }
            }
            for (key, value) in &item.fields {
                let off = offset(key)?;
                if !(0x240..=0x294).contains(&off) || !off.is_multiple_of(4) {
                    return Err(INVALID);
                }
                match off {
                    0x24c => self
                        .g
                        .write(p + off, u8::try_from(integer(value)?).map_err(|_| INVALID)?)?,
                    0x268..0x290 => self.g.write(p + off, integer(value)?)?,
                    _ => self
                        .g
                        .write(p + off, value.as_f64().ok_or(INVALID)? as f32)?,
                }
            }
        }
        if let Some(axles) = model.suspension {
            for (p, axle) in [self.base + 0x8d0, self.base + 0x9e0]
                .into_iter()
                .zip(axles)
            {
                for (key, value) in &axle.fields {
                    let off = offset(key)?;
                    match off {
                        0x70 | 0x78 => self.g.write(p + off, value.as_f64().ok_or(INVALID)?)?,
                        0..0x5c | 0x60..0x70 | 0x80 | 0x84 | 0x108 if off.is_multiple_of(4) => {
                            self.g.write(p + off, integer(value)?)?
                        }
                        _ => return Err(INVALID),
                    }
                }
                self.curve(p + 0x88, &axle.damper)?;
            }
        }
        Ok(())
    }
    fn wings(&mut self, wings: Vec<Wing>) -> Result<()> {
        if wings.is_empty() {
            return Ok(());
        }
        let start = self.array(self.base + 0x880, wings.len(), 0x2a0)?;
        for (i, w) in wings.iter().enumerate() {
            let p = start + i as u64 * 0x2a0;
            self.g.write(p + 0x18, 7u64)?;
            self.g.write(p + 0x28, w.position)?;
            self.curve(p + 0x40, &w.drag)?;
            self.curve(p + 0xc0, &w.downforce)?;
            for (key, &v) in &w.tuning {
                let off = offset(key)?;
                if !(0x140..=0x29c).contains(&off) || !off.is_multiple_of(4) {
                    return Err(INVALID);
                }
                self.g.write(p + off, v)?;
            }
        }
        Ok(())
    }
    fn array(&mut self, header: u64, n: usize, stride: usize) -> Result<u64> {
        if n == 0 {
            self.g.write(header, [0u64; 3])?;
            return Ok(0);
        }
        let size = n.checked_mul(stride).ok_or(INVALID)? as u64;
        let p = unsafe { bridge_heap_alloc(self.heap, self.g.vm, size, 32, 1) };
        if p == 0 {
            return Err(INVALID);
        }
        self.g.write(header, [p, p + size, p + size])?;
        Ok(p)
    }
    fn floats(&mut self, header: u64, row: &[f32]) -> Result<()> {
        if !row.iter().all(|v| v.is_finite()) {
            return Err(INVALID);
        }
        let address = self.array(header, row.len(), 4)?;
        if !row.is_empty() {
            unsafe {
                check(uc_mem_write(
                    self.g.vm,
                    address,
                    row.as_ptr().cast(),
                    std::mem::size_of_val(row),
                ))?;
            }
        }
        Ok(())
    }
    fn road(&mut self, r: Road) -> Result<()> {
        if !(1..=64).contains(&r.boxes.len()) {
            return Err(INVALID);
        }
        for (key, offset) in [("0x690", 0x670), ("0x694", 0x674)] {
            self.g
                .write(self.base + offset, *r.shift_times.get(key).ok_or(INVALID)?)?;
        }
        let start = self.array(self.base + 0xdc8, r.boxes.len(), 0x20)?;
        for (i, b) in r.boxes.iter().enumerate() {
            if !b.size.iter().all(|&s| s.is_finite() && s > 0.) {
                return Err(INVALID);
            }
            let p = start + i as u64 * 0x20;
            self.g.write(p, b.position)?;
            self.g.write(p + 0xc, b.size)?;
            self.g.write(p + 0x18, b.flag)?;
            self.g.write(p + 0x1c, b.pitch)?;
        }
        self.g.write(self.base + 0xe68, r.box_basis_pitch)
    }
    fn suspension(&mut self, s: Suspension) -> Result<()> {
        for offset in [0x8d0u64, 0x8d8, 0x8dc, 0x8e0, 0x8e4, 0x8e8] {
            self.g.write(
                self.base + offset - 0x20,
                *s.layout.get(&format!("{offset:#x}")).ok_or(INVALID)?,
            )?;
        }
        if let Some(tank) = s.tank {
            self.g.write(self.base + 0x70, tank)?;
        }
        for (offset, axle) in [0xaf0, 0xbb0].into_iter().zip(s.hardpoints) {
            self.g.write(self.base + offset, axle)?;
            if self.g.read::<[[f64; 3]; 8]>(self.base + offset)? != axle {
                return Err(INVALID);
            }
        }
        Ok(())
    }
    fn maps(&mut self, m: Maps) -> Result<()> {
        if m.active_engine_map >= m.engine_maps.len() || m.engine_maps.len() > 128 {
            return Err(INVALID);
        }
        let base = self.array(self.base + 0x530, m.engine_maps.len(), 0x98)?;
        for (index, m) in m.engine_maps.iter().enumerate() {
            if m.curve.x.len() != m.curve.y.len() {
                return Err(INVALID);
            }
            let p = base + index as u64 * 0x98;
            self.g.write(p, m.initial)?;
            self.g.write(p + 0x90, m.end)?;
            self.floats(p + 0x18, &m.curve.x)?;
            self.floats(p + 0x30, &m.curve.y)?;
        }
        Ok(())
    }
}
// All constituent groups are measurements from the same car. Later groups in
// the checkpoint override earlier groups, as in its Windows producer.
pub(crate) fn operating_state(record: &serde_json::Value) -> Result<serde_json::Value> {
    let mut state = serde_json::Map::new();
    for group in ["running", "assembly", "steering", "rolling", "descriptor"] {
        for (key, value) in record[group].as_object().ok_or(INVALID)? {
            state.insert(key.clone(), value.clone());
        }
    }
    Ok(serde_json::Value::Object(state))
}
fn record_parameters(record: &serde_json::Value) -> Result<CarParameters> {
    let state = operating_state(record)?;
    let compound = &record["compoundAero"];
    let input = serde_json::json!({
        "drivetrain":record["drivetrain"],"mass":record["carDataMass"],"inertiaBox":record["carDataInertiaBox"],
        "aero":{"aero":compound["aero"],"suspension":compound["suspension"]},"road":record["road"],
        "wings":state["wings"],"descriptor":{"record":state["modelDescriptor"],"presets":state["physicsPresets"]},
        "maps":{"engineMaps":state["engineMaps"],"activeEngineMap":state["activeEngineMap"]},
        "suspension":state["suspensionMounts"],"brakeScale":compound["carFields"]["0xb8"],"brakeDistribution":state["brakeDistribution"],
        "brakes":record["brakes"],"steering":state["steeringMechanics"]["fields"],"drive":state["driveMechanics"]["carFields"]
    });
    serde_json::from_value(input).map_err(|_| INVALID)
}

#[cfg(test)]
pub(crate) fn check_parameters(record: &serde_json::Value) -> Result<()> {
    record_parameters(record).map(drop)
}

pub(crate) fn apply_record(
    vm: *mut c_void,
    heap: &mut Heap,
    params: u64,
    record: &serde_json::Value,
) -> Result<()> {
    let parameters = record_parameters(record)?;
    Parameters {
        g: Guest::new(vm, crate::installation::GAME)?,
        heap,
        base: params,
    }
    .car(parameters)
}
/// # Safety
/// The original car parameter block and allocator belong to the same guest. Input
/// refers to a readable JSON buffer for the selected type of measured model data.
#[no_mangle]
pub unsafe extern "C" fn bridge_model_parameters(
    vm: *mut c_void,
    base: u64,
    heap: &mut Heap,
    params: u64,
    kind: u8,
    input: *const u8,
    len: usize,
) -> i32 {
    status((|| {
        if input.is_null() || params == 0 || !(1..=128 * 1024 * 1024).contains(&len) {
            return Err(INVALID);
        }
        let data = slice::from_raw_parts(input, len);
        if kind == 7 && base == crate::installation::GAME {
            return apply_record(
                vm,
                heap,
                params,
                &serde_json::from_slice(data).map_err(|_| INVALID)?,
            );
        }
        let mut writer = Parameters {
            g: Guest::new(vm, base)?,
            heap,
            base: params,
        };
        match kind {
            0 => writer.road(serde_json::from_slice(data).map_err(|_| INVALID)?),
            1 => writer.maps(serde_json::from_slice(data).map_err(|_| INVALID)?),
            2 => writer.suspension(serde_json::from_slice(data).map_err(|_| INVALID)?),
            3 => writer.wings(serde_json::from_slice(data).map_err(|_| INVALID)?),
            4 => writer.aero(serde_json::from_slice(data).map_err(|_| INVALID)?),
            5 => writer.descriptor(serde_json::from_slice(data).map_err(|_| INVALID)?),
            6 => writer.car(serde_json::from_slice(data).map_err(|_| INVALID)?),
            _ => Err(INVALID),
        }
    })())
}
