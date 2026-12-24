//! Construct a collision mesh using the installed game's static track factory.
use super::*;
use crate::{uc_mem_read, INCOMPLETE};

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
pub(super) struct Surface {
    vertices: Vec<[f32; 3]>,
    indices: Vec<u16>,
    category: u32,
    collide_bits: u32,
    #[serde(default)]
    vertex_payload: Option<Vec<[f32; 4]>>,
    surface_data_hex: String,
}
impl Surface {
    pub(super) fn triangles(&self) -> usize {
        self.indices.len() / 3
    }

    fn descriptor(&self) -> Result<[u8; 80]> {
        if !(3..=65536).contains(&self.vertices.len())
            || self.indices.is_empty()
            || !self.indices.len().is_multiple_of(3)
            || self.collide_bits != 20
            || self
                .indices
                .iter()
                .any(|&i| i as usize >= self.vertices.len())
            || !self.vertices.iter().flatten().all(|v| v.is_finite())
        {
            return Err(INVALID);
        }
        if let Some(extra) = &self.vertex_payload {
            if !extra.is_empty()
                && (extra.len() != self.vertices.len()
                    || !extra.iter().flatten().all(|v| v.is_finite()))
            {
                return Err(INVALID);
            }
        }
        let mut bytes = [0u8; 80];
        let encoded = self.surface_data_hex.as_bytes();
        if encoded.len() != bytes.len() * 2 {
            return Err(INVALID);
        }
        for (out, pair) in bytes.iter_mut().zip(encoded.as_chunks::<2>().0) {
            let digit = |b: u8| (b as char).to_digit(16).ok_or(INVALID);
            *out = ((digit(pair[0])? << 4) | digit(pair[1])?) as u8;
        }
        if self.category != u32::from_le_bytes(bytes[32..36].try_into().unwrap()) {
            return Err(INVALID);
        }
        Ok(bytes)
    }
}
impl WorldBuilder {
    pub(super) fn surface(
        &mut self,
        core: u64,
        track: u64,
        s: Surface,
        stop: Option<fn() -> bool>,
    ) -> Result<Option<u64>> {
        let engine = self.g.read::<u64>(track + 8)?;
        if engine == 0 || self.g.read::<u64>(engine + 0x228)? != core {
            return Err(INVALID);
        }
        let descriptor = s.descriptor()?;
        let va = self.allocate(12 * s.vertices.len())?;
        let ia = self.allocate(2 * s.indices.len())?;
        self.write(va, &s.vertices)?;
        self.write(ia, &s.indices)?;
        let extra = s.vertex_payload.as_deref().unwrap_or_default();
        let payload = if extra.is_empty() {
            0
        } else {
            let p = self.allocate(16 * extra.len())?;
            self.write(p, extra)?;
            p
        };
        let tag = self.allocate(80)?;
        self.g.write(tag, descriptor)?;
        let target = self.g.base + 0x3475ed0;
        let args = [track, 0, va, s.vertices.len() as u64];
        let extra = [
            ia,
            s.indices.len() as u64,
            tag,
            0,
            payload,
            extra.len() as u64,
        ];
        let budget = s
            .indices
            .len()
            .checked_mul(18000)
            .ok_or(INVALID)?
            .max(10_000_000);
        // Use block accounting only in a new, disposable scene. Keep the
        // ordinary instruction limit for small parts and the standalone API.
        if let Some(stop) = stop.filter(|_| s.indices.len() / 3 >= 512) {
            self.g.prepare_call(&args, &[], &extra)?;
            if !meter::run(&self.g, target, budget, stop)? {
                return Ok(None);
            }
        } else {
            self.g.call_limited(target, &args, &[], &extra, budget)?;
        }
        let end = self.g.read::<u64>(track + 0x18)?;
        let wrapper = self.g.read::<u64>(end.checked_sub(8).ok_or(INVALID)?)?;
        if wrapper == 0
            || self
                .g
                .read::<[u8; 80]>(self.g.read::<u64>(wrapper + 0x30)?)?
                != descriptor
        {
            return Err(INVALID);
        }
        let geom = self.g.read::<u64>(wrapper + 0x10)?;
        for (method, expected) in [
            (0x33f53e0, 8),
            (0x36ce110, 0),
            (0x38d5690, s.category),
            (0x38d56a0, s.collide_bits),
        ] {
            self.g.call(method, &[geom], &[], &[])?;
            if self.g.reg_bits(35)? != expected as u64 {
                return Err(INVALID);
            }
        }
        let src = self.g.read::<u64>(wrapper + 0x18)?;
        let mut vertex_bits = vec![[0u32; 3]; s.vertices.len()];
        unsafe {
            check(uc_mem_read(
                self.g.vm,
                src,
                vertex_bits.as_mut_ptr().cast(),
                size_of_val(vertex_bits.as_slice()),
            ))?;
        }
        if !vertex_bits
            .iter()
            .zip(s.vertices)
            .all(|(actual, expected)| *actual == expected.map(f32::to_bits))
        {
            return Err(INVALID);
        }
        let src = self.g.read::<u64>(wrapper + 0x28)?;
        let mut indices = vec![0u32; s.indices.len()];
        unsafe {
            check(uc_mem_read(
                self.g.vm,
                src,
                indices.as_mut_ptr().cast(),
                size_of_val(indices.as_slice()),
            ))?;
        }
        if !indices.into_iter().eq(s.indices.into_iter().map(u32::from)) {
            return Err(INVALID);
        }
        Ok(Some(wrapper))
    }
}

/// # Safety
/// The heap, track and core belong to the same offline simulator. Input is one
/// captured surface and out points to storage for its original collision object.
#[no_mangle]
pub unsafe extern "C" fn bridge_track_surface(
    vm: *mut c_void,
    base: u64,
    heap: *mut Heap,
    track: u64,
    core: u64,
    input: *const u8,
    size: usize,
    out: *mut u64,
) -> i32 {
    status((|| {
        let out = out.as_mut().ok_or(INVALID)?;
        if track == 0 || core == 0 || input.is_null() || !(1..=128 * 1024 * 1024).contains(&size) {
            return Err(INVALID);
        }
        let surface =
            serde_json::from_slice(slice::from_raw_parts(input, size)).map_err(|_| INVALID)?;
        *out = WorldBuilder::new(vm, base, heap)?
            .surface(core, track, surface, None)?
            .ok_or(INCOMPLETE)?;
        Ok(())
    })())
}
