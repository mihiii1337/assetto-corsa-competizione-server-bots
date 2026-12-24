//! Own collision masks and parked poses for one private simulation world.
use super::{status, Guest, Result, INVALID};
use std::{
    collections::{BTreeMap, BTreeSet},
    ffi::c_void,
    ptr, slice,
};

#[repr(C)]
pub struct Participant {
    pub(crate) car: u64,
    pub(crate) chassis: u64,
    pub(crate) number: u32,
}

struct Parts {
    bodies: [u64; 6],
    geometries: Vec<(u64, [u32; 2])>,
    parked: Option<[[f64; 3]; 6]>,
}

pub struct Fleet {
    members: BTreeMap<u32, Parts>,
}

fn unchanged_positions(current: [[f64; 3]; 6], expected: [[f64; 3]; 6]) -> bool {
    // A disconnected car can have a NaN. Check for a change to the stored
    // coordinates even in that case. Keep the two signs of zero equivalent.
    current
        .iter()
        .flatten()
        .zip(expected.iter().flatten())
        .all(|(a, b)| a == b || a.to_bits() == b.to_bits())
}

impl Parts {
    fn read(g: &Guest, car: &Participant) -> Result<Self> {
        if car.car == 0 || car.chassis == 0 {
            return Err(INVALID);
        }
        let mut wrappers = [0; 6];
        wrappers[0] = g.read(car.car + 0xf10)?;
        wrappers[1] = g.read(car.car + 0xf20)?;
        let suspension = g.read::<u64>(car.car + 0x5640)?;
        if suspension == 0 {
            return Err(INVALID);
        }
        for (dest, corner) in wrappers[2..]
            .iter_mut()
            .zip(g.read::<[u64; 4]>(suspension)?)
        {
            if corner == 0 {
                return Err(INVALID);
            }
            *dest = g.read(corner + 0x198)?;
        }
        let mut bodies = [0; 6];
        let mut geometries = vec![];
        let mut seen = BTreeSet::new();
        for (id, wrapper) in bodies.iter_mut().zip(wrappers) {
            if wrapper == 0 {
                return Err(INVALID);
            }
            *id = g.read(wrapper + 8)?;
            let [begin, end] = g.read::<[u64; 2]>(wrapper + 0x30)?;
            let size = end.checked_sub(begin).ok_or(INVALID)?;
            if !size.is_multiple_of(8) || size / 8 > 65536 {
                return Err(INVALID);
            }
            for slot in (begin..end).step_by(8) {
                let object = g.read::<u64>(slot)?;
                if object == 0 {
                    return Err(INVALID);
                }
                let geom = g.read::<u64>(object + 0x10)?;
                if geom == 0 {
                    return Err(INVALID);
                }
                if seen.insert(geom) {
                    geometries.push((geom, g.read(geom + 0x90)?));
                }
            }
        }
        if bodies.contains(&0) || bodies[0] != car.chassis || geometries.is_empty() {
            return Err(INVALID);
        }
        Ok(Self {
            bodies,
            geometries,
            parked: None,
        })
    }
    fn positions(&self, g: &Guest) -> Result<[[f64; 3]; 6]> {
        let mut positions = [[0.; 3]; 6];
        for (pos, body) in positions.iter_mut().zip(self.bodies) {
            *pos = g.read(body + 0x138)?;
        }
        Ok(positions)
    }
    fn switch(&mut self, g: &Guest, enabled: bool) -> Result<()> {
        if enabled && self.parked.is_none() {
            return Err(INVALID);
        }
        for &(geom, mask) in &self.geometries {
            let [category, collides_with] = if enabled { mask } else { [0, 0] };
            g.call(0x38d5950, &[geom, category.into()], &[], &[])?;
            g.call(0x38d5960, &[geom, collides_with.into()], &[], &[])?;
        }
        for body in self.bodies {
            g.call(
                if enabled { 0x38cfda0 } else { 0x38cfd90 },
                &[body],
                &[],
                &[],
            )?;
        }
        self.parked = if enabled {
            None
        } else {
            Some(self.positions(g)?)
        };
        Ok(())
    }
    fn check_parked(&self, g: &Guest) -> Result<()> {
        let expected = self.parked.ok_or(INVALID)?;
        if !unchanged_positions(self.positions(g)?, expected) {
            return Err(INVALID);
        }
        for body in self.bodies {
            if g.read::<u32>(body + 0x38)? & 4 == 0 {
                return Err(INVALID);
            }
        }
        for &(geom, _) in &self.geometries {
            if g.read::<[u32; 2]>(geom + 0x90)? != [0, 0] {
                return Err(INVALID);
            }
        }
        Ok(())
    }
}

/// # Safety
/// `rows` contains `count` valid descriptors from the live game world. The caller
/// releases the returned handle exactly once with `bridge_fleet_free`.
#[no_mangle]
pub unsafe extern "C" fn bridge_fleet_create(
    vm: *mut c_void,
    base: u64,
    rows: *const Participant,
    count: usize,
    out: &mut *mut Fleet,
) -> i32 {
    *out = ptr::null_mut();
    status((|| {
        if rows.is_null() || !(1..=24).contains(&count) {
            return Err(INVALID);
        }
        let g = Guest::new(vm, base)?;
        let (mut bodies, mut geoms) = (BTreeSet::new(), BTreeSet::new());
        let mut members = BTreeMap::new();
        for row in slice::from_raw_parts(rows, count) {
            let parts = Parts::read(&g, row)?;
            if !parts.bodies.iter().all(|&b| bodies.insert(b))
                || !parts.geometries.iter().all(|(p, _)| geoms.insert(*p))
                || members.insert(row.number, parts).is_some()
            {
                return Err(INVALID);
            }
        }
        *out = Box::into_raw(Box::new(Fleet { members }));
        Ok(())
    })())
}

/// # Safety
/// Supply a live handle produced by `bridge_fleet_create` exactly once.
#[no_mangle]
pub unsafe extern "C" fn bridge_fleet_free(fleet: *mut Fleet) {
    if !fleet.is_null() {
        drop(Box::from_raw(fleet));
    }
}
#[no_mangle]
pub extern "C" fn bridge_fleet_switch(
    vm: *mut c_void,
    base: u64,
    fleet: &mut Fleet,
    number: u32,
    enabled: u8,
) -> i32 {
    status((|| {
        let g = Guest::new(vm, base)?;
        if enabled > 1 {
            return Err(INVALID);
        }
        fleet
            .members
            .get_mut(&number)
            .ok_or(INVALID)?
            .switch(&g, enabled != 0)
    })())
}
#[no_mangle]
pub extern "C" fn bridge_fleet_check(
    vm: *mut c_void,
    base: u64,
    fleet: &Fleet,
    number: u32,
) -> i32 {
    status((|| {
        fleet
            .members
            .get(&number)
            .ok_or(INVALID)?
            .check_parked(&Guest::new(vm, base)?)
    })())
}

#[test]
fn check_all_parked_bodies_after_a_non_finite_position() {
    let mut parked = [[0.; 3]; 6];
    parked[0][0] = f64::NAN;
    assert!(unchanged_positions(parked, parked));
    let mut observed = parked;
    observed[5][2] = -0.;
    assert!(unchanged_positions(observed, parked));
    observed[5][2] = 0.01;
    assert!(!unchanged_positions(observed, parked));
    observed = parked;
    observed[0][0] = f64::from_bits(f64::NAN.to_bits() ^ 1);
    assert!(!unchanged_positions(observed, parked));
    observed[0][0] = 0.;
    assert!(!unchanged_positions(observed, parked));
}
