//! Prepare one saved car for the pit slot assigned by the game server.
use crate::{checkpoint_json::game_json, INVALID};
use serde_json::{Map, Value};
use std::{ptr, slice};

pub struct Garages {
    header: Map<String, Value>,
    cars: Vec<Value>,
    output: Vec<u8>,
}

pub(crate) fn position(body: &Value) -> Option<[f64; 3]> {
    let p = &body["matrix"]["position"];
    Some([p["x"].as_f64()?, p["y"].as_f64()?, p["z"].as_f64()?])
}

fn shift(body: &mut Value, delta: [f64; 3]) -> Option<()> {
    let old = position(body)?;
    let p = body
        .get_mut("matrix")?
        .get_mut("position")?
        .as_object_mut()?;
    for ((axis, start), delta) in ["x", "y", "z"].into_iter().zip(old).zip(delta) {
        let value = serde_json::Number::from_f64(start + delta)?;
        p.insert(axis.to_owned(), Value::Number(value));
    }
    Some(())
}

pub(crate) fn place(car: &mut Value, dest: [f64; 3]) -> Option<()> {
    let origin = position(car.get("body")?)?;
    let delta = std::array::from_fn(|i| dest[i] - origin[i]);
    shift(car.get_mut("body")?, delta)?;
    shift(car.get_mut("fuelTankBody")?, delta)?;
    let wheels = car.get_mut("suspBodies")?.as_array_mut()?;
    if wheels.len() != 4 {
        return None;
    }
    for wheel in wheels {
        shift(wheel, delta)?;
    }
    Some(())
}
impl Garages {
    fn load(bytes: &[u8]) -> Option<Self> {
        let Value::Object(mut header) = game_json(bytes).ok()? else {
            return None;
        };
        let Value::Array(cars) = header.remove("cars")? else {
            return None;
        };
        if cars.is_empty() {
            return None;
        }
        Some(Self {
            header,
            cars,
            output: Vec::new(),
        })
    }
    fn prepare(&mut self, index: usize, pit_slot: usize) -> Option<&[u8]> {
        let mut car = self.cars.get(index)?.clone();
        let dest = position(self.cars.get(pit_slot.checked_sub(1)?)?.get("body")?)?;
        place(&mut car, dest)?;
        self.output.clear();
        // The original restore expects the world header and just the car being restored.
        self.header
            .insert("cars".to_owned(), Value::Array(vec![car]));
        let result = serde_json::to_writer(&mut self.output, &self.header);
        self.header.remove("cars");
        result.ok()?;
        Some(&self.output)
    }
}

/// # Safety
/// The input is a readable save file of the given size for the duration of the call.
#[no_mangle]
pub unsafe extern "C" fn bridge_garages_open(data: *const u8, size: usize) -> *mut Garages {
    if data.is_null() {
        return ptr::null_mut();
    }
    Garages::load(slice::from_raw_parts(data, size))
        .map_or(ptr::null_mut(), |g| Box::into_raw(Box::new(g)))
}

/// # Safety
/// The handle is owned by this simulation thread. The returned buffer is borrowed
/// until the next request on the same handle or until it is released.
#[no_mangle]
pub unsafe extern "C" fn bridge_garage_save(
    garages: &mut Garages,
    index: usize,
    pit_slot: usize,
    output: &mut *const u8,
    size: &mut usize,
) -> i32 {
    *output = ptr::null();
    *size = 0;
    match garages.prepare(index, pit_slot) {
        Some(bytes) => {
            *output = bytes.as_ptr();
            *size = bytes.len();
            0
        }
        None => INVALID,
    }
}

/// # Safety
/// Pass each successful open handle back exactly once after its last use.
#[no_mangle]
pub unsafe extern "C" fn bridge_garages_close(garages: *mut Garages) {
    if !garages.is_null() {
        drop(Box::from_raw(garages));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;
    #[test]
    fn server_slot_is_one_based_and_all_six_bodies_move_together() {
        let body = |x| json!({"matrix":{"position":{"x":x,"y":4,"z":3}},"velocity":{"x":1}});
        let car = |x: i32| json!({"body":body(x),"fuelTankBody":body(x+1),"suspBodies":(2..6).map(|d|body(x+d)).collect::<Vec<_>>(),"gear":2});
        let data = json!({"cars":[car(1),car(30)],"weather":5});
        let mut garage = Garages::load(&serde_json::to_vec(&data).unwrap()).unwrap();
        assert!(garage.prepare(0, 0).is_none());
        assert!(garage.prepare(2, 1).is_none());
        for slot in [2, 1, 2] {
            let v: Value = serde_json::from_slice(garage.prepare(0, slot).unwrap()).unwrap();
            let x = if slot == 2 { 30. } else { 1. };
            let c = &v["cars"][0];
            assert_eq!(v["cars"].as_array().unwrap().len(), 1);
            assert_eq!(position(&c["body"]), Some([x, 4., 3.]));
            assert_eq!(position(&c["fuelTankBody"]).unwrap()[0], x + 1.);
            for (i, w) in c["suspBodies"].as_array().unwrap().iter().enumerate() {
                assert_eq!(position(w).unwrap()[0], x + 2. + i as f64);
                assert_eq!(w["velocity"]["x"], 1);
            }
            assert_eq!(v["weather"], 5);
            assert_eq!(c["gear"], 2);
        }
    }
}
