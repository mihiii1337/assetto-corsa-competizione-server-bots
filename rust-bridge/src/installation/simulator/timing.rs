//! Independently measure each owned entrant from the original sector lines
//! and the tyre contacts at the same physics step.
use super::*;
use crate::{
    checkpoint_json::game_json,
    clock::{bridge_clock_observe, Clock, Crossing, Sample},
    course::{bridge_course, Course, Material},
};
use serde_json::Value;
fn read(path: PathBuf) -> Result<Value> {
    game_json(&crate::reference_files::read(path).map_err(|_| INVALID)?).map_err(|_| INVALID)
}
pub(super) fn gates(file: &Path, expected: Option<Circuit>) -> Result<[f64; 3]> {
    let sequence = file
        .file_name()
        .and_then(|n| n.to_str())
        .and_then(|n| n.strip_suffix("P.json"))
        .filter(|n| !n.is_empty() && n.as_bytes().iter().all(u8::is_ascii_digit))
        .ok_or(INVALID)?;
    let load = |kind: char| read(file.with_file_name(format!("{sequence}{kind}.json")));
    let circuit = checkpoint::qualifying_circuit(&load('H')?)?;
    if expected.is_some_and(|track| track != circuit) {
        return Err(INVALID);
    }
    let race = load('R')?;
    if race["officialTiming"]["sectorCount"] != 3 {
        return Err(INVALID);
    }
    let user = load('U')?;
    let mut points = BTreeMap::new();
    for car in user["cars"].as_array().ok_or(INVALID)? {
        let id = car["carId"].as_i64().ok_or(INVALID)?;
        let pos = car["lastSplitNpos"]
            .as_f64()
            .filter(|v| v.is_finite())
            .ok_or(INVALID)?;
        if points.insert(id, pos).is_some() {
            return Err(INVALID);
        }
    }
    let mut values = [None; 3];
    for car in race["carStates"].as_array().ok_or(INVALID)? {
        let p = *points
            .get(&car["carId"].as_i64().ok_or(INVALID)?)
            .ok_or(INVALID)?;
        let t = &car["timingCache"];
        let split = &t["lastSplitTS"];
        if p < 0. || split["isSet"] != true || split["value"].as_f64().is_none_or(|v| v < 0.) {
            continue;
        }
        let next = t["nextSplitId"]
            .as_u64()
            .filter(|n| *n < 3)
            .ok_or(INVALID)? as usize;
        let sector = (next + 2) % 3;
        if sector == 2 && (t["armLap"] == true || &t["lapStartTS"] != split) {
            continue;
        }
        if values[sector].replace(p).is_some_and(|v| v != p) {
            return Err(INVALID);
        }
    }
    match values {
        [Some(a), Some(b), Some(c)] if 0. < a && a < b && b < c && c <= 1. => Ok([a, b, c]),
        _ => Err(INVALID),
    }
}
pub(super) struct Timing {
    gates: [f64; 3],
    length: f64,
    materials: Vec<Material>,
    cars: BTreeMap<i32, (Clock, Option<u64>)>,
}
impl Timing {
    fn new(s: &Simulator, path: &Path) -> Result<Self> {
        let g = &s.g;
        let manager = g.read::<u64>(s.track + 0x80)?;
        if manager == 0 {
            return Err(INVALID);
        }
        let length = g.read::<f64>(manager + 0xf8 + 0x70)?;
        let gates = gates(path, Some(s.circuit))?;
        let [start, end] = g.read::<[u64; 2]>(s.track + 0x10)?;
        let n = end
            .checked_sub(start)
            .filter(|n| *n > 0 && n % 8 == 0 && *n <= 4096 * 8)
            .ok_or(INVALID)?
            / 8;
        let mut materials = BTreeMap::new();
        for i in 0..n {
            let wrapper = g.read::<u64>(start + i * 8)?;
            let address = g.read::<u64>(wrapper + 0x30)?;
            let info = Material {
                address,
                category: g.read(address + 0x20)?,
                course: g.read(address + 0x24)?,
                pit: g.read(address + 0x38)?,
            };
            materials.insert(address, info);
        }
        let cars = s
            .drivers
            .keys()
            .map(|id| Ok((*id, (Clock::new(gates, length).ok_or(INVALID)?, None))))
            .collect::<Result<_>>()?;
        Ok(Self {
            gates,
            length,
            materials: materials.into_values().collect(),
            cars,
        })
    }
}
impl Simulator {
    #[cfg(test)]
    pub(in crate::installation) fn on_road(&self, id: i32, location: u32) -> bool {
        location == 1
            && self
                .timing
                .as_ref()
                .and_then(|t| t.cars.get(&id))
                .is_some_and(|(clock, _)| clock.eligible_at(self.tick))
    }

    pub(super) fn lap_issue(&self, id: i32, finish: Crossing) -> Option<crate::clock::LapIssue> {
        self.timing.as_ref()?.cars.get(&id)?.0.lap_issue(finish)
    }

    pub(in crate::installation) fn timing(&mut self, file: &Path) -> Result<()> {
        if self.epoch.is_none() {
            return Err(INVALID);
        }
        self.timing = Some(Timing::new(self, file)?);
        Ok(())
    }
    pub(in crate::installation) fn timing_sample(
        &mut self,
        id: i32,
        out: &mut [Crossing; 3],
        location: &mut u32,
    ) -> Result<usize> {
        let timing = self.timing.as_mut().ok_or(INVALID)?;
        let (clock, last) = timing.cars.get_mut(&id).ok_or(INVALID)?;
        if *last == Some(self.tick) {
            return Err(INVALID);
        }
        let &(car, driver) = self.drivers.get(&id).ok_or(INVALID)?;
        if !self.members.as_ref().is_some_and(|m| m.active(id)) {
            return Err(INVALID);
        }
        let mut sample = Course::default();
        unsafe {
            check(bridge_course(
                self.g.vm,
                GAME,
                car,
                driver,
                id,
                timing.materials.as_ptr(),
                timing.materials.len(),
                &mut sample,
            ))?;
            let s = Sample {
                time: self.epoch.ok_or(INVALID)? + self.tick as f64 * 2.5,
                position: sample.position.into(),
                serial: self.tick,
                reason: sample.reason,
                gap_ms: 0.,
            };
            let n = bridge_clock_observe(clock, &s, out);
            if n < 0 {
                return Err(n);
            }
            *last = Some(self.tick);
            *location = sample.location;
            Ok(n as usize)
        }
    }
}
/// # Safety
/// Supply the explicit path to the rolling qualifying save used to identify the sector lines.
#[no_mangle]
pub unsafe extern "C" fn bridge_simulator_timing_open(
    s: &mut Simulator,
    path: *const u16,
    n: usize,
) -> i32 {
    if path.is_null() || !(1..=32767).contains(&n) {
        return INVALID;
    }
    status(
        s.timing(&PathBuf::from(OsString::from_wide(slice::from_raw_parts(
            path, n,
        )))),
    )
}
#[no_mangle]
pub extern "C" fn bridge_simulator_timing_sample(
    s: &mut Simulator,
    id: i32,
    out: &mut [Crossing; 3],
    location: &mut u32,
) -> i32 {
    s.timing_sample(id, out, location)
        .map_or_else(|e| e, |n| n as i32)
}
#[no_mangle]
pub extern "C" fn bridge_simulator_timing_reset(s: &mut Simulator, id: i32) -> i32 {
    status((|| {
        let timing = s.timing.as_mut().ok_or(INVALID)?;
        *timing.cars.get_mut(&id).ok_or(INVALID)? = (
            Clock::new(timing.gates, timing.length).ok_or(INVALID)?,
            None,
        );
        Ok(())
    })())
}
/// # Safety
/// Supply a readable UTF-16 path to a locally owned qualifying checkpoint.
/// This standalone reader gets the circuit from the checkpoint header.
#[no_mangle]
pub unsafe extern "C" fn bridge_timing_lines(
    path: *const u16,
    n: usize,
    out: &mut [f64; 3],
) -> i32 {
    if path.is_null() || !(1..=32767).contains(&n) {
        return INVALID;
    }
    status(
        gates(
            &PathBuf::from(OsString::from_wide(slice::from_raw_parts(path, n))),
            None,
        )
        .map(|v| *out = v),
    )
}
