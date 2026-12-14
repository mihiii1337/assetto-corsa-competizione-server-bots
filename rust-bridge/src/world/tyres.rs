//! Each physical wheel owns its original compound table and selection. Verify
//! the stock copy constructors by reading back the scalars and all curve axes.
use super::*;
use crate::{uc_mem_read, Value};
use serde::Deserialize;
const STRIDE: u64 = 0x350;
const SCALARS: [(u64, usize); 4] = [(0, 17), (0x148, 41), (0x1f0, 41), (0x294, 14)];
const CURVES: [u64; 3] = [0x48, 0xc8, 0x2d0];
#[derive(Deserialize)]
struct Compounds {
    build: String,
    slot: i32,
    model: i32,
    wheels: [Wheel; 4],
}
#[derive(Deserialize)]
struct Wheel {
    selected: usize,
    records: Vec<Record>,
}
#[derive(Deserialize)]
struct Record {
    words: [Vec<u32>; 4],
    curves: [Curve; 3],
}
#[derive(Deserialize)]
struct Curve {
    x: Vec<u32>,
    y: Vec<u32>,
    scalar: u32,
    flag: u8,
    segments: Vec<[u32; 5]>,
}

fn vector(g: &Guest, p: u64, stride: u64, max: usize) -> Result<(u64, usize)> {
    let [start, end, capacity] = g.read::<[u64; 3]>(p)?;
    let size = end.checked_sub(start).ok_or(INVALID)?;
    if end > capacity || !size.is_multiple_of(stride) || size / stride > max as u64 {
        return Err(INVALID);
    }
    Ok((start, (size / stride) as usize))
}
fn same<T: Value + PartialEq + Default>(g: &Guest, p: u64, data: &[T]) -> Result<()> {
    if data.is_empty() {
        return Ok(());
    }
    let mut actual = vec![T::default(); data.len()];
    unsafe {
        check(uc_mem_read(
            g.vm,
            p,
            actual.as_mut_ptr().cast(),
            std::mem::size_of_val(data),
        ))?;
    }
    if data != actual.as_slice() {
        return Err(INVALID);
    }
    Ok(())
}
fn same_axis<T: Value + PartialEq + Default>(g: &Guest, p: u64, data: &[T]) -> Result<()> {
    let (start, n) = vector(g, p, std::mem::size_of::<T>() as u64, 4096)?;
    if n != data.len() {
        return Err(INVALID);
    }
    same(g, start, data)
}
impl Record {
    fn check(&self, g: &Guest, p: u64) -> Result<()> {
        for ((off, n), words) in SCALARS.into_iter().zip(&self.words) {
            if words.len() != n {
                return Err(INVALID);
            }
            same(g, p + off, words)?;
        }
        for (off, c) in CURVES.into_iter().zip(&self.curves) {
            let lut = p + off;
            same_axis(g, lut + 8, &c.x)?;
            same_axis(g, lut + 0x20, &c.y)?;
            same_axis(g, lut + 0x48, &c.segments)?;
            if g.read::<u32>(lut + 0x38)? != c.scalar || g.read::<u8>(lut + 0x3c)? != c.flag {
                return Err(INVALID);
            }
        }
        Ok(())
    }
    fn populate(&self, b: &mut WorldBuilder, p: u64) -> Result<()> {
        for ((off, n), words) in SCALARS.into_iter().zip(&self.words) {
            if words.len() != n {
                return Err(INVALID);
            }
            b.write(p + off, words)?;
        }
        for (off, c) in CURVES.into_iter().zip(&self.curves) {
            if c.x.len() != c.y.len() || c.x.len().max(c.segments.len()) > 4096 {
                return Err(INVALID);
            }
            let lut = p + off;
            b.g.call(0x34581e0, &[lut], &[], &[])?;
            if !c.x.is_empty() {
                b.vector(lut + 8, &c.x)?;
                b.vector(lut + 0x20, &c.y)?;
            }
            if !c.segments.is_empty() {
                b.vector(lut + 0x48, &c.segments)?;
            }
            b.g.write(lut + 0x38, c.scalar)?;
            b.g.write(lut + 0x3c, c.flag)?;
        }
        Ok(())
    }
}
impl Wheel {
    fn verify(&self, g: &Guest, head: u64) -> Result<()> {
        let (p, n) = vector(g, head, STRIDE, 64)?;
        if n != self.records.len() {
            return Err(INVALID);
        }
        for (i, r) in self.records.iter().enumerate() {
            r.check(g, p + i as u64 * STRIDE)?;
        }
        Ok(())
    }
}
impl WorldBuilder {
    pub(crate) fn fit_compounds(
        &mut self,
        car: u64,
        slot: i32,
        model: i32,
        data: &serde_json::Value,
    ) -> Result<[usize; 4]> {
        let sample = Compounds::deserialize(data).map_err(|_| INVALID)?;
        if car == 0
            || sample.build != crate::installation::GAME_HASH
            || (sample.slot, sample.model) != (slot, model)
        {
            return Err(INVALID);
        }
        let mut staged = [None; 4];
        for (i, w) in sample.wheels.iter().enumerate() {
            let p = car + 0x1540 + i as u64 * 0x1040;
            if w.selected >= w.records.len() || w.records.len() > 64 {
                return Err(INVALID);
            }
            let (_, n) = vector(&self.g, p + 0x5e0, STRIDE, 64)?;
            if n != 0 {
                w.verify(&self.g, p + 0x5e0)?;
                continue;
            }
            let header = self.allocate(24)?;
            self.g.write(header, [0u64; 3])?;
            for row in &w.records {
                let tmp = self.allocate(STRIDE as usize)?;
                row.populate(self, tmp)?;
                let [end, cap] = self.g.read::<[u64; 2]>(header + 8)?;
                if end == cap {
                    self.g.call(0x348efb0, &[header, end, tmp], &[], &[])?;
                } else {
                    self.g.call(0x10ba0c0, &[end, tmp], &[], &[])?;
                    self.g.write(header + 8, end + STRIDE)?;
                }
            }
            w.verify(&self.g, header)?;
            staged[i] = Some(self.g.read::<[u64; 3]>(header)?);
        }
        for (i, (w, table)) in sample.wheels.iter().zip(staged).enumerate() {
            let p = car + 0x1540 + i as u64 * 0x1040;
            if let Some(table) = table {
                self.g.write(p + 0x5e0, table)?;
            } else if self.g.read::<i32>(p + 0x738)? == w.selected as i32 {
                continue;
            }
            self.g.call(0x3493d50, &[p, w.selected as u64], &[], &[])?;
            if self.g.read::<i32>(p + 0x738)? != w.selected as i32 {
                return Err(INVALID);
            }
            w.verify(&self.g, p + 0x5e0)?;
        }
        Ok(sample.wheels.map(|w| w.records.len()))
    }
}
/// # Safety
/// The numerical car and allocator belong to the supplied world. The buffer
/// holds a checkpoint tyre record for this exact model and installation.
#[no_mangle]
pub unsafe extern "C" fn bridge_vehicle_compounds(
    vm: *mut c_void,
    base: u64,
    h: *mut Heap,
    car: u64,
    slot: i32,
    model: i32,
    data: *const u8,
    n: usize,
    out: &mut [usize; 4],
) -> i32 {
    status((|| {
        if data.is_null() || !(1..=64 * 1024 * 1024).contains(&n) {
            return Err(INVALID);
        }
        *out = WorldBuilder::new(vm, base, h)?.fit_compounds(
            car,
            slot,
            model,
            &serde_json::from_slice(slice::from_raw_parts(data, n)).map_err(|_| INVALID)?,
        )?;
        Ok(())
    })())
}
