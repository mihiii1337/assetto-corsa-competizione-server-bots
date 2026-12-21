//! Check standing poses against measured tyre contact patches only.
//! These patches do not describe a driveable circuit.
use super::*;

#[derive(Deserialize)]
struct Survey {
    vertices: Vec<Vector>,
    indices: Vec<usize>,
}

// The two triangles must meet on a diagonal. Check the projection on
// the horizontal plane so a collapsed or inverted patch fails the test.
fn valid_patch(points: &[Vector], patch: &[usize; 6]) -> bool {
    let [a, b, c, d, e, f] = *patch;
    let side = |i: usize, j: usize, k: usize| {
        let u = sub(points[j], points[i]);
        let v = sub(points[k], points[i]);
        cross(u, v)[1]
    };
    if side(a, b, c) <= 0. || side(d, e, f) <= 0. {
        return false;
    }
    let left = [a, b, c];
    let right = [d, e, f];
    (0..3).any(|i| (0..3).any(|j| left[i] == right[(j + 1) % 3] && left[(i + 1) % 3] == right[j]))
}

#[test]
fn require_two_upward_faces_on_opposite_sides_of_the_diagonal() {
    let points = [[0., 0., 0.], [0., 0., 1.], [1., 0., 0.], [1., 0., 1.]];
    assert!(valid_patch(&points, &[0, 1, 2, 1, 3, 2]));
    assert!(!valid_patch(&points, &[0, 1, 2, 0, 1, 3]));
    assert!(!valid_patch(&points, &[0, 1, 2, 1, 2, 3]));
    assert!(!valid_patch(&points, &[0, 1, 2, 1, 2, 2]));
}

impl Survey {
    // Each entry has four contact points and two triangles. Entry IDs
    // follow the original field, even when qualifying changes the order.
    fn floor(&self, id: usize, point: Vector) -> Option<(f64, Vector)> {
        let indices = &self.indices[6 * id..6 * id + 6];
        let mut best = None;
        for &[i, j, k] in indices.as_chunks::<3>().0 {
            let [a, b, c] = [i, j, k].map(|n| self.vertices[n]);
            if let Some(hit) = floor_hit(point, a, b, c) {
                if best.is_none_or(|old| hit > old) {
                    best = Some(hit);
                }
            }
        }
        best
    }

    fn grid(&self, reference: Reference) -> Grid {
        assert_eq!(self.vertices.len(), 100);
        assert_eq!(self.indices.len(), 150);
        assert!(self.vertices.iter().flatten().all(|v| v.is_finite()));
        for (id, patch) in self.indices.as_chunks::<6>().0.iter().enumerate() {
            let contacts = patch.iter().copied().collect::<BTreeSet<_>>();
            assert!(contacts.into_iter().eq(4 * id..4 * id + 4));
            assert!(valid_patch(&self.vertices, patch), "Invalid patch {id}");
        }
        let mut entries = BTreeMap::new();
        for e in rows(&reference.race["officialTiming"], "entryList").unwrap() {
            let key = ["raceNumber", "carModel"].map(|k| integer(&e[k]).unwrap());
            let id = integer(&e["carId"]).unwrap();
            assert!(entries.insert(key, id).is_none());
        }
        let ids = entries.values().copied().collect::<BTreeSet<_>>();
        assert!(ids.into_iter().eq(0..25));
        let field = cars(&reference.physics).unwrap();
        let mut frames = Vec::new();
        for key in &reference.order {
            let id = entries[key];
            let matrix = &field[id]["body"]["matrix"];
            let point = xyz(&matrix["position"]).unwrap();
            let forward = xyz(&matrix["forward"]).unwrap();
            let (height, up) = self.floor(id, point).expect("Missing floor under grid car");
            assert!((0..25).all(|other| other == id || self.floor(other, point).is_none()));
            frames.push(Frame::from_floor(point, forward, height, up).unwrap());
        }
        assert_eq!(frames.len(), 25);
        Grid {
            reference,
            frames,
            entries,
        }
    }
}

// Compare each component in its own road frame. This checks the offsets,
// orientation and motion without calling the projection a second time.
fn local_pose(frame: &Frame, body: &Value) -> [Vector; 5] {
    let matrix = &body["matrix"];
    [
        sub(xyz(&matrix["position"]).unwrap(), frame.origin),
        xyz(&matrix["up"]).unwrap(),
        xyz(&matrix["forward"]).unwrap(),
        xyz(&body["velocity"]).unwrap(),
        xyz(&body["angularVelocity"]).unwrap(),
    ]
    .map(|v| frame.axes.map(|axis| dot(axis, v)))
}

#[test]
#[ignore = "Requires a local race reference and measured grid contact patches"]
fn measured_grid_floor_placements() {
    let dir = PathBuf::from(std::env::var_os("ACC_BOT_TEST_RACE").unwrap());
    let track = std::env::var("ACC_BOT_TEST_CIRCUIT").unwrap();
    let path = std::env::var_os("ACC_BOT_TEST_GRID_FLOOR").unwrap();
    let survey: Survey = serde_json::from_reader(std::fs::File::open(path).unwrap()).unwrap();
    let grid = survey.grid(Reference::open(&dir, &track).expect("Check the recorded start"));
    let field = cars(&grid.reference.physics).unwrap();
    let mut checked = 0;
    for (source, key) in grid.reference.order.iter().enumerate() {
        let id = grid.entries[key];
        if !grid.reference.drivers.contains_key(&id) {
            continue;
        }
        let original = &field[id];
        for (dest, target) in grid.reference.order.iter().enumerate() {
            let slot = dest + 1;
            let start = grid.starting_car(*key, slot).unwrap();
            assert_eq!(start.progress, grid.reference.progress[dest]);
            assert_eq!(start.side, grid.reference.slot_sides[dest]);
            let point = xyz(&start.saved["body"]["matrix"]["position"]).unwrap();
            assert!(
                survey.floor(grid.entries[target], point).is_some(),
                "Missed slot {slot}"
            );
            let check = |before, after| {
                let a = local_pose(&grid.frames[source], before);
                let b = local_pose(&grid.frames[dest], after);
                for (x, y) in a.iter().flatten().zip(b.iter().flatten()) {
                    assert!(
                        (x - y).abs() < 1e-7,
                        "Pose changed from {} to {slot}",
                        source + 1
                    );
                }
            };
            for body in ["body", "fuelTankBody"] {
                check(&original[body], &start.saved[body]);
            }
            for wheel in 0..4 {
                check(
                    &original["suspBodies"][wheel],
                    &start.saved["suspBodies"][wheel],
                );
            }
            checked += 1;
        }
    }
    assert_eq!(checked, 24 * 25);
    println!("{track} checked {checked} placements on 25 measured patches");
}
