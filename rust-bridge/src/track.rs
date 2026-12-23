//! Populate the optional pit spline, its spatial index and circuit conditions
//! inside the same offline world that owns the loaded racing line.
use crate::{check, heap::Heap, status, uc_mem_write, Result, INVALID};
use serde::Deserialize;
mod approach;
pub(crate) mod crossings;
mod line;
mod meter;
pub(crate) mod scene;
mod surface;
pub(crate) mod traffic_spacing;
use serde_json::Value as Json;
use std::{collections::BTreeMap, ffi::c_void, mem::size_of_val, slice};

pub(crate) use crate::reference_files::circuit::Circuit;

type Node = (f64, f64, f64, f64, i32);
type Grid = Vec<Vec<Vec<i32>>>;

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Route {
    count: usize,
    metadata_count: usize,
    #[serde(default)]
    nodes: Vec<Node>,
    #[serde(rename = "metadataU32", default)]
    metadata: Vec<[u32; 27]>,
    length: Option<f64>,
    flag78: Option<u8>,
    index_fields: BTreeMap<String, Json>,
}
#[derive(Deserialize)]
struct Routes {
    routes: BTreeMap<String, Route>,
    merge: BTreeMap<String, f32>,
    pit_grid: Grid,
}
#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Conditions {
    track_args: [f32; 4],
    track_parameters: [f32; 7],
    engine: BTreeMap<String, f32>,
}
use crate::world::WorldBuilder;
fn header(address: u64, bytes: usize) -> [u64; 3] {
    [address, address + bytes as u64, address + bytes as u64]
}
fn dimensions(rows: &Grid, count: usize) -> Result<(usize, usize)> {
    let width = rows.first().map_or(0, Vec::len);
    if !(1..=2048).contains(&width) || !(1..=2048).contains(&rows.len()) {
        return Err(INVALID);
    }
    let mut indices = 0usize;
    for row in rows {
        if row.len() != width {
            return Err(INVALID);
        }
        for cell in row {
            if cell.iter().any(|&i| i < 0 || i as usize >= count) {
                return Err(INVALID);
            }
            indices = indices.checked_add(cell.len()).ok_or(INVALID)?;
        }
    }
    Ok((width, indices))
}
fn finite(field: Option<&f32>) -> Result<f32> {
    field.copied().filter(|v| v.is_finite()).ok_or(INVALID)
}
impl WorldBuilder {
    pub(crate) fn write<T: crate::Value>(&self, p: u64, data: &[T]) -> Result<()> {
        if data.is_empty() {
            return Ok(());
        }
        unsafe {
            check(uc_mem_write(
                self.g.vm,
                p,
                data.as_ptr().cast(),
                size_of_val(data),
            ))
        }
    }
    pub(crate) fn vector<T: crate::Value>(&mut self, p: u64, data: &[T]) -> Result<()> {
        if data.is_empty() {
            return self.g.write(p, [0u64; 3]);
        }
        let size = size_of_val(data);
        let buf = self.allocate(size)?;
        self.write(buf, data)?;
        self.g.write(p, header(buf, size))
    }
    fn grid(&mut self, route: u64, rows: &Grid, count: usize) -> Result<()> {
        let (width, total) = dimensions(rows, count)?;
        let row_table = self.allocate(rows.len() * 24)?;
        let cell_table = self.allocate(width * rows.len() * 24)?;
        let indices = self.allocate(total.checked_mul(4).ok_or(INVALID)?)?;
        let mut row_headers = Vec::with_capacity(rows.len());
        let mut cell_headers = Vec::with_capacity(width * rows.len());
        let mut values = Vec::with_capacity(total);
        for row in rows {
            row_headers.push(header(
                cell_table + 24 * cell_headers.len() as u64,
                width * 24,
            ));
            for cell in row {
                cell_headers.push(if cell.is_empty() {
                    [0; 3]
                } else {
                    header(indices + 4 * values.len() as u64, cell.len() * 4)
                });
                values.extend_from_slice(cell);
            }
        }
        self.write(row_table, &row_headers)?;
        self.write(cell_table, &cell_headers)?;
        self.write(indices, &values)?;
        self.g
            .write(route + 0x80, header(row_table, rows.len() * 24))
    }
    fn routes(&mut self, track: u64, scene: Routes) -> Result<()> {
        let manager = self.g.read::<u64>(track + 0x80)?;
        if manager == 0 {
            return Err(INVALID);
        }
        for offset in [0x10, 0xf8, 0x1e0, 0x2c8] {
            let route = manager + offset;
            let row = scene.routes.get(&format!("{offset:#x}")).ok_or(INVALID)?;
            let [first, last] = self.g.read::<[u64; 2]>(route + 0x58)?;
            let key = |i: u64| row.index_fields.get(&format!("{i:#x}")).ok_or(INVALID);
            let uint = |i| {
                key(i)?
                    .as_u64()
                    .and_then(|v| u32::try_from(v).ok())
                    .ok_or(INVALID)
            };
            if offset == 0xf8 || row.count == 0 {
                if row.count > 16384 || last.checked_sub(first) != Some(40 * row.count as u64) {
                    return Err(INVALID);
                }
            } else {
                if offset != 0x1e0
                    || first != 0
                    || last != 0
                    || !(2..=4096).contains(&row.count)
                    || row.nodes.len() != row.count
                    || row.metadata.len() != row.count
                    || row.metadata_count != row.count
                    || uint(0x98)? != 1
                {
                    return Err(INVALID);
                }
                let mut nodes = Vec::with_capacity(40 * row.count);
                for &(x, y, z, distance, index) in &row.nodes {
                    for v in [x, y, z, distance] {
                        if !v.is_finite() {
                            return Err(INVALID);
                        }
                        nodes.extend_from_slice(&v.to_le_bytes());
                    }
                    nodes.extend_from_slice(&index.to_le_bytes());
                    nodes.extend_from_slice(&[0; 4]);
                }
                self.vector(route + 0x58, &nodes)?;
                self.vector(route + 0xc8, &row.metadata)?;
                self.g.write(
                    route + 0x70,
                    row.length
                        .filter(|v| v.is_finite() && *v > 0.)
                        .ok_or(INVALID)?,
                )?;
                self.g
                    .write(route + 0x78, row.flag78.filter(|v| *v <= 1).ok_or(INVALID)?)?;
                self.grid(route, &scene.pit_grid, row.count)?;
                for i in (0x9c..0xbc).step_by(4) {
                    let value = key(i)?.as_f64().ok_or(INVALID)? as f32;
                    if !value.is_finite() {
                        return Err(INVALID);
                    }
                    self.g.write(route + i, value)?;
                }
                self.g.write(route + 0x98, 1u8)?;
                self.g.write(
                    route + 0xbc,
                    u8::try_from(uint(0xbc)?).map_err(|_| INVALID)?,
                )?;
            }
            for i in [8, 0x30, 0xc0, 0xe0] {
                self.g.write(route + i, uint(i)?)?;
            }
        }
        for i in [0x3d4, 0x3d8] {
            self.g
                .write(manager + i, finite(scene.merge.get(&format!("{i:#x}")))?)?;
        }
        Ok(())
    }
    fn environment(&self, engine: u64, track: u64, c: Conditions) -> Result<()> {
        if engine == 0
            || !c
                .track_args
                .iter()
                .chain(&c.track_parameters)
                .all(|v| v.is_finite())
        {
            return Err(INVALID);
        }
        self.g.write(track + 0xa4, c.track_args)?;
        self.g.write(track + 0xb4, c.track_parameters)?;
        for i in [0xd8, 0xdc, 0xe0, 0xe4, 0xe8, 0x110, 0x114, 0x118] {
            self.g
                .write(engine + i, finite(c.engine.get(&format!("{i:#x}")))?)?;
        }
        Ok(())
    }
}
/// # Safety
/// The input and heap must belong to the active offline world's construction thread.
#[no_mangle]
pub unsafe extern "C" fn bridge_track_data(
    vm: *mut c_void,
    base: u64,
    heap: *mut Heap,
    track: u64,
    engine: u64,
    kind: u32,
    input: *const u8,
    size: usize,
) -> i32 {
    status((|| {
        if track == 0 || input.is_null() || !(1..=256 * 1024 * 1024).contains(&size) {
            return Err(INVALID);
        }
        let bytes = slice::from_raw_parts(input, size);
        let mut loader = WorldBuilder::new(vm, base, heap)?;
        match kind {
            0 => loader.routes(track, serde_json::from_slice(bytes).map_err(|_| INVALID)?),
            1 => loader.environment(
                engine,
                track,
                serde_json::from_slice(bytes).map_err(|_| INVALID)?,
            ),
            2 => {
                let factors: Vec<f32> = serde_json::from_slice(bytes).map_err(|_| INVALID)?;
                if !(1..=65536).contains(&factors.len())
                    || factors.iter().any(|v| !v.is_finite() || *v <= 0.)
                {
                    return Err(INVALID);
                }
                loader.vector(track + 0x88, &factors)
            }
            _ => Err(INVALID),
        }
    })())
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn optional_pit_grid_validates_every_cell_and_index() {
        assert_eq!(dimensions(&vec![vec![vec![], vec![0, 3]]], 4), Ok((2, 2)));
        assert_eq!(dimensions(&vec![vec![vec![4]]], 4), Err(INVALID));
        assert_eq!(dimensions(&vec![vec![vec![]], vec![]], 4), Err(INVALID));
    }
}
