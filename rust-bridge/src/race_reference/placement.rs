//! Put the car, tank, and individual wheels into the road frame of the
//! starting slot supplied by the server. Preserve the saved suspension pose.
use super::*;
use serde::Deserialize;

#[cfg(test)]
mod survey;

type Vector = [f64; 3];
fn dot(a: Vector, b: Vector) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: Vector, b: Vector) -> Vector {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn unit(a: Vector) -> Result<Vector> {
    let len = a[0].hypot(a[1]).hypot(a[2]);
    if !len.is_finite() || len == 0. {
        return Err(INVALID);
    }
    Ok(a.map(|v| v / len))
}
fn sub(a: Vector, b: Vector) -> Vector {
    std::array::from_fn(|i| a[i] - b[i])
}
fn xyz(v: &Value) -> Result<Vector> {
    Ok([scalar(&v["x"])?, scalar(&v["y"])?, scalar(&v["z"])?])
}
#[repr(C)]
#[derive(Clone, Copy, Serialize)]
pub struct Frame {
    origin: Vector,
    axes: [Vector; 3],
}
impl Frame {
    pub(super) fn place_body(&self, target: &Frame, body: &mut Value) -> Result<()> {
        let matrix = &body["matrix"];
        let mut pose = [
            xyz(&matrix["position"])?,
            xyz(&matrix["up"])?,
            xyz(&matrix["forward"])?,
            xyz(&body["velocity"])?,
            xyz(&body["angularVelocity"])?,
        ];
        self.project(target, &mut pose);
        for (key, v) in ["position", "up", "forward", "velocity", "angularVelocity"]
            .into_iter()
            .zip(pose)
        {
            if !v.iter().all(|v| v.is_finite()) {
                return Err(INVALID);
            }
            let entry = if matches!(key, "velocity" | "angularVelocity") {
                &mut *body
            } else {
                &mut body["matrix"]
            };
            entry[key] = json!({"x":v[0],"y":v[1],"z":v[2]});
        }
        Ok(())
    }
    fn from_floor(point: Vector, forward: Vector, floor: f64, up: Vector) -> Result<Self> {
        let right = unit(cross(up, forward))?;
        Ok(Self {
            origin: [point[0], floor, point[2]],
            axes: [right, up, unit(cross(right, up))?],
        })
    }
    fn rotate_to(&self, dest: &Self, v: Vector) -> Vector {
        let local = self.axes.map(|axis| dot(v, axis));
        std::array::from_fn(|i| dot(local, dest.axes.map(|axis| axis[i])))
    }
    fn project(&self, dest: &Self, p: &mut [Vector; 5]) {
        let moved = self.rotate_to(dest, sub(p[0], self.origin));
        p[0] = std::array::from_fn(|i| dest.origin[i] + moved[i]);
        for v in &mut p[1..] {
            *v = self.rotate_to(dest, *v);
        }
    }
}
#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Mesh {
    surface_data_hex: String,
    category: u32,
    vertices: Vec<Vector>,
    indices: Vec<usize>,
}
#[derive(Deserialize)]
struct Road {
    surfaces: Vec<Mesh>,
}
#[derive(Deserialize)]
struct Cached {
    scene: Road,
}
fn floor_hit(p: Vector, a: Vector, b: Vector, c: Vector) -> Option<(f64, Vector)> {
    let [x, _, z] = sub(p, a);
    let b = sub(b, a);
    let c = sub(c, a);
    let det = b[0] * c[2] - b[2] * c[0];
    if det.abs() < 1e-10 {
        return None;
    }
    let u = (x * c[2] - z * c[0]) / det;
    let v = (b[0] * z - b[2] * x) / det;
    if u.min(v) < -1e-6 || u + v > 1.000001 {
        return None;
    }
    let floor = a[1] + u * b[1] + v * c[1];
    if !(0. < p[1] - floor && p[1] - floor < 2.) {
        return None;
    }
    let mut up = unit(cross(b, c)).ok()?;
    if up[1] < 0. {
        up = up.map(|v| -v);
    }
    (up[1] > 0.8).then_some((floor, up))
}
impl Reference {
    pub(super) fn road_frames(&self, path: &Path) -> Result<Vec<Frame>> {
        let file = reference_files::open(path).map_err(|_| INVALID)?;
        let input = BufReader::new(MultiGzDecoder::new(file).take(512 * 1024 * 1024));
        let road: Cached = serde_json::from_reader(input).map_err(|_| INVALID)?;
        let entries = rows(&self.race["officialTiming"], "entryList")?;
        let poses = self
            .order
            .iter()
            .map(|&[number, model]| {
                let e = entries
                    .iter()
                    .find(|v| v["raceNumber"] == number && v["carModel"] == model)
                    .ok_or(INVALID)?;
                let id = integer(&e["carId"])?;
                let body = &cars(&self.physics)?.get(id).ok_or(INVALID)?["body"];
                if !self.drivers.contains_key(&id) {
                    let v = xyz(&body["velocity"])?;
                    if v[0].hypot(v[1]).hypot(v[2]) > 0.03 {
                        return Err(INVALID);
                    }
                }
                Ok((
                    xyz(&body["matrix"]["position"])?,
                    xyz(&body["matrix"]["forward"])?,
                ))
            })
            .collect::<Result<Vec<_>>>()?;
        let mut hits = vec![None; poses.len()];
        for mesh in road.scene.surfaces {
            if mesh.category != 1 {
                continue;
            }
            let desc = mesh.surface_data_hex.as_bytes();
            if desc.len() != 160 {
                return Err(INVALID);
            }
            if &desc[0x24 * 2..0x24 * 2 + 2] != b"01" || &desc[0x38 * 2..0x38 * 2 + 2] != b"00" {
                continue;
            }
            let (mut min, mut max) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
            for &[x, _, z] in &mesh.vertices {
                min = [min[0].min(x), min[1].min(z)];
                max = [max[0].max(x), max[1].max(z)];
            }
            let (triangles, remainder) = mesh.indices.as_chunks::<3>();
            if !remainder.is_empty() {
                return Err(INVALID);
            }
            for (slot, &(p, _)) in poses.iter().enumerate() {
                if !(min[0]..=max[0]).contains(&p[0]) || !(min[1]..=max[1]).contains(&p[2]) {
                    continue;
                }
                for &[i, j, k] in triangles {
                    let get = |i| mesh.vertices.get(i).copied().ok_or(INVALID);
                    if let Some(hit) = floor_hit(p, get(i)?, get(j)?, get(k)?) {
                        if hits[slot].is_none_or(|old| hit > old) {
                            hits[slot] = Some(hit);
                        }
                    }
                }
            }
        }
        poses
            .into_iter()
            .zip(hits)
            .map(|((p, fwd), hit)| {
                let (floor, up) = hit.ok_or(INVALID)?;
                Frame::from_floor(p, fwd, floor, up)
            })
            .collect()
    }
}
/// # Safety
/// Both paths are readable UTF-16 slices. Supply one frame per measured slot.
#[no_mangle]
pub unsafe extern "C" fn bridge_grid_frames(
    directory: *const u16,
    n: usize,
    cache: *const u16,
    k: usize,
    frames: &mut [Frame; 25],
) -> i32 {
    crate::status((|| {
        if directory.is_null()
            || cache.is_null()
            || !(1..=32767).contains(&n)
            || !(1..=32767).contains(&k)
        {
            return Err(INVALID);
        }
        let path = |p, len| PathBuf::from(OsString::from_wide(slice::from_raw_parts(p, len)));
        let reference = Reference::open(&path(directory, n), crate::track::Circuit::Misano.name())?;
        let measured = reference.road_frames(&path(cache, k))?;
        frames.copy_from_slice(measured.as_slice().first_chunk::<25>().ok_or(INVALID)?);
        Ok(())
    })())
}
#[no_mangle]
pub extern "C" fn bridge_grid_place(
    source: &Frame,
    dest: &Frame,
    bodies: &mut [[Vector; 5]; 6],
) -> i32 {
    for body in bodies {
        source.project(dest, body);
        if !body.iter().flatten().all(|v| v.is_finite()) {
            return INVALID;
        }
    }
    0
}
