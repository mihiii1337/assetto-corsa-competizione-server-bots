//! Feed an installed v8 racing line to the original AISpline deserializer and
//! restore the per-node metadata sampled from the corresponding offline scene.
use super::*;
use crate::Guest;
use crate::{
    physics_cpu::{uc_emu_stop, uc_hook_add, uc_hook_del},
    uc_mem_read,
};
use serde_json::json;
use sha2::{Digest, Sha256};
struct Input<'a> {
    data: &'a [u8],
    pos: usize,
    stream: u64,
    reads: usize,
    error: i32,
}
unsafe extern "C" fn read_line(vm: *mut c_void, _: u64, _: u32, input: *mut Input<'_>) {
    let input = &mut *input;
    let result = (|| {
        let g = Guest::new(vm, crate::installation::GAME)?;
        if g.reg_bits(38)? != input.stream {
            return Err(INVALID);
        }
        let n = usize::try_from(g.reg_bits(106)?).map_err(|_| INVALID)?;
        let end = input.pos.checked_add(n).ok_or(INVALID)?;
        let data = input
            .data
            .get(input.pos..end)
            .filter(|b| !b.is_empty())
            .ok_or(INVALID)?;
        check(uc_mem_write(vm, g.reg_bits(40)?, data.as_ptr().cast(), n))?;
        input.pos = end;
        input.reads += 1;
        g.reg(35, &input.stream)
    })();
    if let Err(e) = result {
        input.error = e;
        uc_emu_stop(vm);
    }
}
#[derive(Deserialize)]
pub(super) struct Reference {
    #[serde(rename = "cacheSHA256")]
    pub(super) hash: String,
    #[serde(default)]
    nodes: Vec<Node>,
    #[serde(rename = "metadataU32", default)]
    metadata: Vec<[u32; 27]>,
    calibration: Option<Calibration>,
    length: f64,
    flag78: u8,
}
// A measured profile can use the geometry and the other fields from the
// installed line. The profile cannot select an arbitrary field to overwrite.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Calibration {
    columns: [Vec<f32>; 7],
}
impl Reference {
    fn materialize(&mut self, installed: &[[u32; 27]]) -> Result<()> {
        let Some(measured) = self.calibration.take() else {
            return if self.nodes.len() == installed.len() && self.metadata.len() == installed.len()
            {
                Ok(())
            } else {
                Err(INVALID)
            };
        };
        if !self.nodes.is_empty() || !self.metadata.is_empty() {
            return Err(INVALID);
        }
        let mut result = installed.to_vec();
        for (index, column) in [18, 19, 20, 22, 23, 25, 26]
            .into_iter()
            .zip(measured.columns)
        {
            if column.len() != installed.len() || column.iter().any(|x| !x.is_finite()) {
                return Err(INVALID);
            }
            for (node, value) in result.iter_mut().zip(column) {
                node[index] = value.to_bits();
            }
        }
        self.metadata = result;
        Ok(())
    }
}
fn digest(bytes: &[u8]) -> String {
    format!("{:x}", Sha256::digest(bytes))
}
fn as_bytes<T: crate::Value>(slice: &[T]) -> &[u8] {
    unsafe { std::slice::from_raw_parts(slice.as_ptr().cast(), size_of_val(slice)) }
}
#[derive(Default, serde::Serialize)]
#[serde(rename_all = "camelCase")]
struct Change {
    nodes: usize,
    maximum_absolute_change: f64,
    raw_example: Option<f32>,
    game_example: Option<f32>,
}

struct LoadedLine {
    a: u64,
    m: u64,
    length: f64,
    original_closed: u8,
    reads: usize,
    pos: usize,
    count: usize,
}

impl WorldBuilder {
    fn read_installed_line(&mut self, spline: u64, blob: &[u8]) -> Result<LoadedLine> {
        let count = blob
            .get(4..8)
            .map(|s| u32::from_le_bytes(s.try_into().unwrap()) as usize)
            .ok_or(INVALID)?;
        if blob.get(..4) != Some(&8u32.to_le_bytes()) || !(11..=16384).contains(&count) {
            return Err(INVALID);
        }
        let stream = self.allocate(0x150)?;
        let vt = self.allocate(16)?;
        let stub = self.allocate(16)?;
        self.g.write(stream, vt)?;
        self.g.write(vt + 4, 0x28i32)?;
        self.g.write(stub, 0xc3u8)?;
        let slot = self.g.base + 0x346e365 + 0x599c6b;
        let saved = self.g.read::<u64>(slot)?;
        let mut input = Input {
            data: blob,
            pos: 0,
            stream,
            reads: 0,
            error: 0,
        };
        let mut handle = 0usize;
        unsafe {
            check(uc_hook_add(
                self.g.vm,
                &mut handle,
                4,
                read_line as *const c_void,
                std::ptr::from_mut(&mut input).cast(),
                stub,
                stub,
            ))?;
        }
        let call = self.g.write(slot, stub).and_then(|()| {
            self.g.call_limited(
                self.g.base + 0x346e310,
                &[spline, stream],
                &[],
                &[],
                1_000_000_000,
            )
        });
        let detach = unsafe { uc_hook_del(self.g.vm, handle) };
        self.g.write(slot, saved)?;
        check(detach)?;
        check(input.error)?;
        call?;
        if input.pos != blob.len() {
            return Err(INVALID);
        }
        let [a, b] = self.g.read::<[u64; 2]>(spline + 0x58)?;
        let [m, end] = self.g.read::<[u64; 2]>(spline + 0xc8)?;
        let length = self.g.read::<f64>(spline + 0x70)?;
        let original_closed = self.g.read::<u8>(spline + 0x78)?;
        if b.checked_sub(a) != Some((40 * count) as u64)
            || end.checked_sub(m) != Some((108 * count) as u64)
            || !length.is_finite()
            || length <= 0.
        {
            return Err(INVALID);
        }
        Ok(LoadedLine {
            a,
            m,
            length,
            original_closed,
            reads: input.reads,
            pos: input.pos,
            count,
        })
    }

    #[cfg(test)]
    pub(crate) fn check_installed_line(
        &mut self,
        spline: u64,
        blob: &[u8],
    ) -> Result<(usize, f64)> {
        let line = self.read_installed_line(spline, blob)?;
        for i in 0..line.count {
            let values = self.g.read::<[f64; 4]>(line.a + (40 * i) as u64)?;
            if !values.into_iter().all(f64::is_finite) {
                return Err(INVALID);
            }
        }
        Ok((line.count, line.length))
    }

    pub(super) fn load_line(
        &mut self,
        spline: u64,
        blob: &[u8],
        mut reference: Reference,
    ) -> Result<Json> {
        let hash = digest(blob);
        let count = blob
            .get(4..8)
            .map(|s| u32::from_le_bytes(s.try_into().unwrap()) as usize)
            .ok_or(INVALID)?;
        if blob.get(..4) != Some(&8u32.to_le_bytes())
            || !(11..=16384).contains(&count)
            || hash != reference.hash
            || !reference.length.is_finite()
            || reference.flag78 > 1
        {
            return Err(INVALID);
        }
        let LoadedLine {
            a,
            m,
            length,
            original_closed,
            reads,
            pos,
            count: loaded_count,
        } = self.read_installed_line(spline, blob)?;
        if loaded_count != count || (reference.length - length).abs() >= 1e-7 {
            return Err(INVALID);
        }
        let mut original = vec![[0u32; 27]; count];
        unsafe {
            check(uc_mem_read(
                self.g.vm,
                m,
                original.as_mut_ptr().cast(),
                108 * count,
            ))?;
        }
        reference.materialize(&original)?;
        let mut changes = BTreeMap::<String, Change>::new();
        let mut max_height = 0f64;
        for (i, source) in original.iter().enumerate() {
            let p = a + 40 * i as u64;
            let [rx, ry, rz, rd] = self.g.read::<[f64; 4]>(p)?;
            if ![rx, ry, rz, rd].into_iter().all(f64::is_finite) {
                return Err(INVALID);
            }
            if let Some(&(x, y, z, d, id)) = reference.nodes.get(i) {
                if ![x, y, z, d].iter().all(|v| v.is_finite())
                    || x != rx
                    || z != rz
                    || id != self.g.read::<i32>(p + 32)?
                    || (rd - d).abs() >= 1e-6
                    || (ry - y).abs() >= 0.001
                {
                    return Err(INVALID);
                }
                max_height = max_height.max((ry - y).abs());
                self.g.write(p, [x, y, z, d])?;
                self.g.write(p + 32, [id, 0])?;
            }
            for (j, (&v, w)) in source.iter().zip(reference.metadata[i]).enumerate() {
                if v == w {
                    continue;
                }
                let info = changes.entry(format!("{:#x}", 4 * j)).or_default();
                info.nodes += 1;
                let (a, b) = (f32::from_bits(v), f32::from_bits(w));
                let delta = (a as f64 - b as f64).abs();
                if delta > info.maximum_absolute_change {
                    info.maximum_absolute_change = delta;
                    info.raw_example = Some(a);
                    info.game_example = Some(b);
                }
            }
        }
        self.write(m, &reference.metadata)?;
        self.g.write(spline + 0x78, reference.flag78)?;
        let mounted = digest(as_bytes(&reference.metadata));
        let before = digest(as_bytes(&original));
        let first = original[0].map(f32::from_bits);
        unsafe {
            check(uc_mem_read(
                self.g.vm,
                m,
                original.as_mut_ptr().cast(),
                108 * count,
            ))?;
        }
        if original != reference.metadata {
            return Err(INVALID);
        }
        Ok(
            json!({"stockNodes":count,"cacheSHA256":hash,"lengthMeters":length,"closed":reference.flag78,
            "stockReader":"0x346e310","fileBytes":blob.len(),"consumed":pos,"streamReads":reads,
            "metadataSHA256":before,"metadataFirst":first,"optionalPitRoutesLoaded":0,"sceneMetadataRestored":true,
            "referenceSHA256":hash,"loaderClosedFlag":original_closed,"largestSceneHeightAdjustmentMeters":max_height,
            "raceMetadataSHA256":mounted,"fieldsComputedOrChangedByRaceStartup":changes}),
        )
    }
}
/// # Safety
/// Both input buffers remain readable until the original synchronous parser
/// returns. All object addresses refer to one offline physics world.
#[no_mangle]
pub unsafe extern "C" fn bridge_track_line(
    vm: *mut c_void,
    base: u64,
    heap: *mut Heap,
    spline: u64,
    blob: *const u8,
    n: usize,
    reference: *const u8,
    reference_size: usize,
    out: *mut u8,
    capacity: usize,
    written: &mut usize,
) -> i32 {
    status((|| {
        if base != crate::installation::GAME
            || spline == 0
            || blob.is_null()
            || reference.is_null()
            || out.is_null()
            || !(16..=64 * 1024 * 1024).contains(&n)
            || !(1..=64 * 1024 * 1024).contains(&reference_size)
        {
            return Err(INVALID);
        }
        let ref_data = serde_json::from_slice(slice::from_raw_parts(reference, reference_size))
            .map_err(|_| INVALID)?;
        let report = WorldBuilder::new(vm, base, heap)?.load_line(
            spline,
            slice::from_raw_parts(blob, n),
            ref_data,
        )?;
        let json = serde_json::to_vec(&report).map_err(|_| INVALID)?;
        if json.len() > capacity {
            return Err(INVALID);
        }
        std::ptr::copy_nonoverlapping(json.as_ptr(), out, json.len());
        *written = json.len();
        Ok(())
    })())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn measured() -> Reference {
        serde_json::from_value(json!({
            "cacheSHA256":"test","length":100.0,"flag78":1,
            "calibration":{"columns":[[1.,2.],[3.,4.],[5.,6.],[0.1,-0.1],[0.,1.],[2.,3.],[4.,5.]]}
        }))
        .unwrap()
    }

    #[test]
    fn calibration_keeps_geometry_and_all_other_installed_fields() {
        let installed = [[71; 27], [79; 27]];
        let mut lane = measured();
        lane.materialize(&installed).unwrap();
        assert!(lane.nodes.is_empty());
        let mut expected = installed;
        for (i, values) in [
            (18, [1f32, 2.]),
            (19, [3., 4.]),
            (20, [5., 6.]),
            (22, [0.1, -0.1]),
            (23, [0., 1.]),
            (25, [2., 3.]),
            (26, [4., 5.]),
        ] {
            expected[0][i] = values[0].to_bits();
            expected[1][i] = values[1].to_bits();
        }
        assert_eq!(lane.metadata, expected);
    }

    #[test]
    fn reject_mixed_profiles_and_incomplete_measurements() {
        let installed = [[0; 27]; 2];
        for i in 0..5 {
            let mut lane = measured();
            match i {
                0 => lane.nodes.push((1., 2., 3., 4., 5)),
                1 => lane.metadata = installed.to_vec(),
                2 => lane.calibration.as_mut().unwrap().columns[6].clear(),
                3 => lane.calibration.as_mut().unwrap().columns[1][0] = f32::INFINITY,
                _ => lane.calibration = None,
            }
            assert!(lane.materialize(&installed).is_err());
        }
    }

    #[test]
    fn legacy_references_require_both_tables() {
        let installed = [[0; 27]; 2];
        let mut lane = measured();
        lane.calibration = None;
        lane.metadata = vec![[99; 27]; 2];
        assert!(lane.materialize(&installed).is_err());
        lane.nodes = vec![(0., 0., 0., 0., 0); 2];
        lane.materialize(&installed).unwrap();
        assert_eq!(lane.metadata, [[99; 27]; 2]);
        lane.metadata.pop();
        assert!(lane.materialize(&installed).is_err());
    }
}
