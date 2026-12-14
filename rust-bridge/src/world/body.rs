//! Install the captured chassis collision mesh and its measured body masses.
use super::*;
use serde::Deserialize;
use serde_json::{json, Value as Json};

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Chassis {
    vertices: Vec<[f64; 3]>,
    indices: Vec<u16>,
    transform: [f64; 16],
    primary_body_mass_kg: f64,
    center_of_mass: [f64; 3],
    inertia: [[f64; 3]; 3],
}
#[derive(Deserialize)]
struct Masses {
    primary: Option<[f64; 17]>,
    torsion: Option<[f64; 17]>,
    tank: Option<[f64; 17]>,
    wheels: [[f64; 17]; 4],
}
impl WorldBuilder {
    fn set_mass(&mut self, wrapper: u64, mass: Option<[f64; 17]>) -> Result<()> {
        let Some(mass) = mass else {
            return if wrapper == 0 { Ok(()) } else { Err(INVALID) };
        };
        if wrapper == 0 || !(mass[0] > 0. && mass.iter().all(|v| v.is_finite())) {
            return Err(INVALID);
        }
        let body = self.g.read::<u64>(wrapper + 8)?;
        if body == 0 {
            return Err(INVALID);
        }
        let src = self.allocate(136)?;
        let dest = self.allocate(136)?;
        self.g.write(src, mass)?;
        self.g.call(0x38d0580, &[body, src], &[], &[])?;
        self.g.call(0x38cfde0, &[body, dest], &[], &[])?;
        if mass.map(f64::to_bits) != self.g.read::<[u64; 17]>(dest)? {
            return Err(INVALID);
        }
        Ok(())
    }
    fn masses(&mut self, car: u64, t: Masses) -> Result<Json> {
        for (off, value) in [(0xf10, t.primary), (0xf18, t.torsion), (0xf20, t.tank)] {
            self.set_mass(self.g.read::<u64>(car + off)?, value)?;
        }
        let [start, end] = self.g.read::<[u64; 2]>(car + 0x5640)?;
        if end.checked_sub(start) != Some(32) {
            return Err(INVALID);
        }
        for (wheel, values) in self.g.read::<[u64; 4]>(start)?.into_iter().zip(t.wheels) {
            self.set_mass(self.g.read::<u64>(wheel + 0x198)?, Some(values))?;
        }
        Ok(
            json!({"primary":t.primary.map(|v|v[0]),"torsion":t.torsion.map(|v|v[0]),
            "tank":t.tank.map(|v|v[0]),"wheels":t.wheels.map(|v|v[0])}),
        )
    }
    pub(crate) fn remote_buffers(&mut self, data: Json) -> Result<[u64; 3]> {
        let shape: Chassis = serde_json::from_value(data).map_err(|_| INVALID)?;
        if !(3..=65536).contains(&shape.vertices.len())
            || !(3..=300000).contains(&shape.indices.len())
            || !shape.indices.len().is_multiple_of(3)
            || shape
                .indices
                .iter()
                .any(|&i| i as usize >= shape.vertices.len())
            || shape.transform.iter().any(|x| !x.is_finite())
        {
            return Err(INVALID);
        }
        Ok(self.mesh_buffers(&shape)?.0)
    }
    fn mesh_buffers(&mut self, shape: &Chassis) -> Result<([u64; 3], [[f64; 2]; 3])> {
        let mut bounds = [[f64::INFINITY, f64::NEG_INFINITY]; 3];
        let xf = shape.transform;
        let mut vertices = Vec::with_capacity(shape.vertices.len());
        for pt in &shape.vertices {
            let pos = pt.map(|v| v as f32);
            if !pos.iter().all(|n| n.is_finite()) {
                return Err(INVALID);
            }
            vertices.push(pos);
            for (j, b) in bounds.iter_mut().enumerate() {
                let x = (pt[0] * xf[j] + pt[1] * xf[j + 4] + pt[2] * xf[j + 8]) + xf[12 + j];
                b[0] = b[0].min(x);
                b[1] = b[1].max(x);
            }
        }
        if bounds
            .iter()
            .any(|[lo, hi]| lo >= hi || !lo.is_finite() || !hi.is_finite())
        {
            return Err(INVALID);
        }
        // Preserve the allocation order of the original parameter views.
        let vs = self.allocate(vertices.len() * 12)?;
        let ix = self.allocate(shape.indices.len() * 2)?;
        self.write(vs, &vertices)?;
        self.write(ix, &shape.indices)?;
        let vv = self.allocate(24)?;
        let iv = self.allocate(24)?;
        let matrix = self.allocate(64)?;
        let end = vs + 12 * vertices.len() as u64;
        self.g.write(vv, [vs, end, end])?;
        let end = ix + 2 * shape.indices.len() as u64;
        self.g.write(iv, [ix, end, end])?;
        self.g.write(matrix, xf.map(|v| v as f32))?;
        Ok(([vv, iv, matrix], bounds))
    }
    fn chassis(&mut self, car: u64, shape: Chassis) -> Result<Json> {
        if !(3..=65536).contains(&shape.vertices.len())
            || !(3..=300_000).contains(&shape.indices.len())
            || !shape.indices.len().is_multiple_of(3)
            || !shape
                .indices
                .iter()
                .all(|i| usize::from(*i) < shape.vertices.len())
            || !shape.transform.iter().all(|x| x.is_finite())
        {
            return Err(INVALID);
        }
        let mut mass = [0.; 17];
        mass[0] = shape.primary_body_mass_kg;
        mass[1..4].copy_from_slice(&shape.center_of_mass);
        for (i, row) in shape.inertia.iter().enumerate() {
            if row[i] <= 0.
                || row
                    .iter()
                    .enumerate()
                    .any(|(j, v)| (*v - shape.inertia[j][i]).abs() > 1e-8)
            {
                return Err(INVALID);
            }
            mass[5 + 4 * i..8 + 4 * i].copy_from_slice(row);
        }
        let wrapper = self.g.read::<u64>(car + 0xf10)?;
        self.set_mass(wrapper, Some(mass))?;
        let ([vv, iv, matrix], bounds) = self.mesh_buffers(&shape)?;
        self.g.call_limited(
            self.g.base + 0x347d300,
            &[car, vv, iv, matrix],
            &[],
            &[],
            10_000_000,
        )?;
        let end = self.g.read::<u64>(wrapper + 0x38)?;
        let installed = self.g.read::<u64>(end.checked_sub(8).ok_or(INVALID)?)?;
        let geom = self.g.read::<u64>(installed + 0x10)?;
        self.g.call(0x36ce110, &[geom], &[], &[])?;
        if self.g.reg_bits(35)? != self.g.read::<u64>(wrapper + 8)? {
            return Err(INVALID);
        }
        self.g.call(0x33f53e0, &[geom], &[], &[])?;
        if self.g.reg_bits(35)? != 8 {
            return Err(INVALID);
        }
        Ok(
            json!({"mass":mass[0],"bounds":bounds,"originalVertices":shape.vertices.len(),"originalTriangles":shape.indices.len()/3}),
        )
    }
    pub(crate) fn fit_body(&mut self, car: u64, kind: u8, data: Json) -> Result<Json> {
        if car == 0 {
            return Err(INVALID);
        }
        match kind {
            0 => self.chassis(car, serde_json::from_value(data).map_err(|_| INVALID)?),
            1 => self.masses(car, serde_json::from_value(data).map_err(|_| INVALID)?),
            _ => Err(INVALID),
        }
    }
}
/// # Safety
/// The car and allocator belong to this offline world. Output is the measured
/// geometry or mass report for exactly this car.
#[no_mangle]
pub unsafe extern "C" fn bridge_vehicle_body(
    vm: *mut c_void,
    base: u64,
    heap: *mut Heap,
    car: u64,
    kind: u8,
    input: *const u8,
    n: usize,
    out: *mut u8,
    capacity: usize,
    written: &mut usize,
) -> i32 {
    status((|| {
        if input.is_null()
            || !(1..=64 * 1024 * 1024).contains(&n)
            || out.is_null()
            || capacity < 2048
        {
            return Err(INVALID);
        }
        let spec = serde_json::from_slice(slice::from_raw_parts(input, n)).map_err(|_| INVALID)?;
        let report = WorldBuilder::new(vm, base, heap)?.fit_body(car, kind, spec)?;
        let bytes = serde_json::to_vec(&report).map_err(|_| INVALID)?;
        if bytes.len() > capacity {
            return Err(INVALID);
        }
        std::ptr::copy_nonoverlapping(bytes.as_ptr(), out, bytes.len());
        *written = bytes.len();
        Ok(())
    })())
}
