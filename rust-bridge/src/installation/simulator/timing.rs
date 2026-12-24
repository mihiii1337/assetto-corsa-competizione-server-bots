//! Independently measure each owned entrant from the original sector lines
//! and the tyre contacts at the same physics step.
use super::*;
use crate::{
    checkpoint_json::game_json,
    clock::{opening::Opening, support::Support, Clock, Crossing, Sample},
    course::{bridge_course, Course, Material},
};
use serde_json::Value;
mod limits;
pub(super) mod pit_exit;

fn approach_allowed(
    clock: &Clock,
    tick: u64,
    formation: Option<crate::schedule::Formation>,
) -> bool {
    // Enable the first corner control after green even if the car
    // crossed the timing line during formation.
    clock.eligible_at(tick)
        && clock.lap_start().is_some()
        && !clock.partial_lap()
        && formation.is_none_or(|f| f.mode == 1 && f.command == 2)
}

#[test]
fn enable_the_first_corner_after_green_if_the_field_crossed_in_formation() {
    use crate::{clock::bridge_clock_observe, schedule::Formation};
    let mut clock = Clock::new([0.33, 0.71, 0.99], 100.).unwrap();
    let mut events = [Crossing::default(); 3];
    let close = Formation::default().next(3, 20., 0., 0.95, 0.992).unwrap();
    let green = close.next(4, 30., 0., 0.95, 0.995).unwrap();
    assert_eq!(close.mode, 6);
    for (serial, position) in [(1, 0.988), (2, 0.992), (3, 0.995)] {
        let sample = Sample {
            serial,
            position,
            time: serial as f64 * 10.,
            reason: 1,
            ..Sample::default()
        };
        assert!(unsafe { bridge_clock_observe(&mut clock, &sample, &mut events) } >= 0);
        assert!(!approach_allowed(&clock, serial, Some(close)));
        assert_eq!(approach_allowed(&clock, serial, None), serial >= 2);
        if serial == 3 {
            assert!(clock.lap_start().unwrap() < 30);
            assert!(approach_allowed(&clock, serial, Some(green)));
            assert!(!approach_allowed(&clock, serial + 1, Some(green)));
        }
    }
}

fn read(path: PathBuf) -> Result<Value> {
    game_json(&crate::reference_files::read(path).map_err(|_| INVALID)?).map_err(|_| INVALID)
}
pub(super) fn gates(file: &Path, expected: Option<Circuit>) -> Result<[f64; 3]> {
    gates_with_extra(file, expected, None)
}

pub(super) fn gates_with_extra(
    file: &Path,
    expected: Option<Circuit>,
    extra: Option<&crate::track::crossings::Supplement>,
) -> Result<[f64; 3]> {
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
    checkpoint_gates(&load('R')?, &load('U')?, extra)
}

#[cfg(test)]
fn measured_gates(race: &Value, user: &Value) -> Result<[f64; 3]> {
    checkpoint_gates(race, user, None)
}

fn checkpoint_gates(
    race: &Value,
    user: &Value,
    extra: Option<&crate::track::crossings::Supplement>,
) -> Result<[f64; 3]> {
    if race["officialTiming"]["sectorCount"] != 3 {
        return Err(INVALID);
    }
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
        // A finish at the position wrap can have either endpoint in one save.
        // The clock uses 1.0 for that line. Do not round nearby measurements.
        let p = if sector == 2 && p == 0.0 {
            if t["armLap"] != false {
                return Err(INVALID);
            }
            1.0
        } else {
            p
        };
        if values[sector].replace(p).is_some_and(|v| v != p) {
            return Err(INVALID);
        }
    }
    if let Some(extra) = extra {
        extra.combine(&points, &mut values)?;
    }
    match values {
        [Some(a), Some(b), Some(c)] if 0. < a && a < b && b < c && c <= 1. => Ok([a, b, c]),
        _ => Err(INVALID),
    }
}
struct CarTiming {
    opening: Opening,
    clock: Clock,
    last: Option<u64>,
    support: Support,
    limits: limits::History,
    #[cfg(test)]
    outside: bool,
}

impl CarTiming {
    fn new(gates: [f64; 3], length: f64, circuit: Circuit) -> Result<Self> {
        Ok(Self {
            opening: Opening::default(),
            clock: Clock::new(gates, length).ok_or(INVALID)?,
            last: None,
            support: Support::for_circuit(circuit),
            limits: limits::History::default(),
            #[cfg(test)]
            outside: false,
        })
    }
}

pub(super) struct Timing {
    gates: [f64; 3],
    length: f64,
    materials: Vec<Material>,
    cars: BTreeMap<i32, CarTiming>,
}
impl Timing {
    pub(super) fn set_grid(&mut self, id: i32, position: f64) -> Result<()> {
        let timed = self.cars.get_mut(&id).ok_or(INVALID)?;
        timed.opening = Opening::for_slot(position, self.gates);
        Ok(())
    }

    fn new(s: &Simulator, path: &Path) -> Result<Self> {
        let g = &s.g;
        let manager = g.read::<u64>(s.track + 0x80)?;
        if manager == 0 {
            return Err(INVALID);
        }
        let length = g.read::<f64>(manager + 0xf8 + 0x70)?;
        let markers = gates_with_extra(path, Some(s.circuit), s.marker_supplement.as_ref())?;
        let gates = crate::track::crossings::resolve(markers, s.measured_lines)?;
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
            .map(|id| Ok((*id, CarTiming::new(gates, length, s.circuit)?)))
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
    pub(super) fn first_clock_reset(&self, id: i32) -> Option<&crate::clock::support::Reset> {
        self.timing
            .as_ref()?
            .cars
            .get(&id)?
            .support
            .first_reset
            .as_ref()
    }

    #[cfg(test)]
    pub(super) fn partial_lap(&self, id: i32) -> bool {
        self.timing.as_ref().unwrap().cars[&id].clock.partial_lap()
    }

    pub(in crate::installation) fn lap_start(&self, id: i32) -> Option<i64> {
        self.timing.as_ref()?.cars.get(&id)?.clock.lap_start()
    }

    #[cfg(test)]
    pub(in crate::installation) fn outside_race_width(&self, id: i32) -> bool {
        let car = &self.timing.as_ref().unwrap().cars[&id];
        assert_eq!(car.last, Some(self.tick));
        car.outside
    }

    #[cfg(test)]
    pub(in crate::installation) fn on_road(&self, id: i32, location: u32) -> bool {
        location == 1
            && self
                .timing
                .as_ref()
                .and_then(|t| t.cars.get(&id))
                .is_some_and(|car| car.clock.eligible_at(self.tick))
    }

    pub(super) fn lap_issue(&self, id: i32, finish: Crossing) -> Option<crate::clock::LapIssue> {
        let car = self.timing.as_ref()?.cars.get(&id)?;
        Some(car.limits.describe(car.clock.lap_issue(finish)?))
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
        self.session_sample(id, out, location, None)
    }

    pub(in crate::installation) fn session_sample(
        &mut self,
        id: i32,
        out: &mut [Crossing; 3],
        location: &mut u32,
        session: Option<&crate::schedule::Session>,
    ) -> Result<usize> {
        let timing = self.timing.as_mut().ok_or(INVALID)?;
        let CarTiming {
            opening,
            clock,
            last,
            support,
            limits,
            #[cfg(test)]
            outside,
        } = timing.cars.get_mut(&id).ok_or(INVALID)?;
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
            if let Some(session) = session {
                opening.observe(
                    clock,
                    s,
                    session,
                    self.grid_slots.contains_key(&id),
                    self.formation,
                );
            }
            let n = support.observe(
                clock,
                s,
                &sample,
                || Self::body_position(&self.g, car).ok(),
                out,
            );
            limits.record(
                clock,
                self.tick,
                limits::Detail::read(&sample),
                support.pending_load_tick(),
                &out[..n],
            );
            #[cfg(test)]
            {
                *outside = sample.outside_race_width();
            }
            *last = Some(self.tick);
            *location = sample.location;
            if let Some(state) = self.pit_exits.get_mut(&id) {
                let position = if sample.location == 1 && state.left_box() {
                    Some(Self::body_position(&self.g, car)?)
                } else {
                    None
                };
                if state.clear(sample.location, position) {
                    self.adapters
                        .as_ref()
                        .ok_or(INVALID)?
                        .pit_lane(&self.g, id, false)?;
                    self.pit_exits.remove(&id);
                }
            }
            if self.approaches.contains_key(&id) {
                if let Some(adapter) = &self.adapters {
                    // A legal sample can have unloaded tyres. The location code
                    // requires load on all four wheels. Use the current lap sample
                    // so a brief loss of load cannot cancel the brake request.
                    let on_lap = approach_allowed(clock, self.tick, self.formation);
                    adapter.approach(&self.g, id, on_lap)?;
                }
            }
            Ok(n)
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
        if s.approaches.contains_key(&id) {
            if let Some(adapter) = &s.adapters {
                adapter.approach(&s.g, id, false)?;
            }
        }
        let timing = s.timing.as_mut().ok_or(INVALID)?;
        *timing.cars.get_mut(&id).ok_or(INVALID)? =
            CarTiming::new(timing.gates, timing.length, s.circuit)?;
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

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn extra_rows() -> Value {
        json!({"track":"example","observations":[
            {"carId":1,"nextSplitId":2,"lastSplitNpos":0.68,"splitMs":200.,"armLap":true},
            {"carId":2,"nextSplitId":2,"lastSplitNpos":0.68,"splitMs":201.,"armLap":true},
            {"carId":3,"nextSplitId":0,"lastSplitNpos":0.,"splitMs":302.,"lapStartMs":302.,"armLap":false},
            {"carId":4,"nextSplitId":0,"lastSplitNpos":1.,"splitMs":303.,"lapStartMs":303.,"armLap":false}
        ]})
    }

    fn validate_extra(rows: Value) -> Result<crate::track::crossings::Supplement> {
        serde_json::from_value::<crate::track::crossings::Supplement>(rows)
            .map_err(|_| INVALID)?
            .check("example", Some([0.365, 0.684, 1.]))
    }

    #[test]
    fn require_both_qualifying_observations_and_check_each_car() {
        let (mut race, mut user) = observations(&[1., 1., 1.]);
        let extra = validate_extra(extra_rows()).unwrap();
        let expected = [0.36, 0.68, 1.];
        assert_eq!(
            checkpoint_gates(&race, &user, Some(&extra)).unwrap(),
            expected
        );
        // The checkpoint arrays have different orders. Select the split
        // by ID and verify that the checkpoint is valid on its own.
        let user_index = |id: i64| {
            user["cars"]
                .as_array()
                .unwrap()
                .iter()
                .position(|car| car["carId"] == id)
                .unwrap()
        };
        let second = user_index(1);
        let fourth = user_index(4);
        user["cars"][second]["lastSplitNpos"] = json!(0.69);
        assert_eq!(measured_gates(&race, &user).unwrap(), [0.36, 0.69, 1.]);
        assert!(checkpoint_gates(&race, &user, Some(&extra)).is_err());
        user["cars"][second]["lastSplitNpos"] = json!(0.68);
        for car in &mut race["carStates"].as_array_mut().unwrap()[1..] {
            car["timingCache"]["lastSplitTS"]["isSet"] = json!(false);
        }
        assert!(measured_gates(&race, &user).is_err());
        assert_eq!(
            checkpoint_gates(&race, &user, Some(&extra)).unwrap(),
            expected
        );
        user["cars"][fourth]["carId"] = json!(5);
        race["carStates"][4]["carId"] = json!(5);
        assert!(checkpoint_gates(&race, &user, Some(&extra)).is_err());
        user["cars"][fourth]["carId"] = json!(4);
        race["carStates"][4]["carId"] = json!(4);
        assert_eq!(
            checkpoint_gates(&race, &user, Some(&extra)).unwrap(),
            expected
        );
        race["carStates"][0]["timingCache"]["lastSplitTS"]["isSet"] = json!(false);
        assert!(checkpoint_gates(&race, &user, Some(&extra)).is_err());
    }

    #[test]
    fn a_complete_supplement_cannot_replace_the_original_observation() {
        let (mut race, user) = observations(&[1., 1., 1., 1., 1.]);
        let mut rows = extra_rows();
        for id in [5, 6] {
            rows["observations"].as_array_mut().unwrap().push(json!({
                "carId":id, "nextSplitId":1, "lastSplitNpos":0.36, "splitMs":135., "armLap":true
            }));
        }
        let extra = validate_extra(rows).unwrap();
        assert!(checkpoint_gates(&race, &user, Some(&extra)).is_ok());
        for row in race["carStates"].as_array_mut().unwrap() {
            row["timingCache"]["lastSplitTS"]["isSet"] = json!(false);
        }
        assert!(checkpoint_gates(&race, &user, Some(&extra)).is_err());
    }

    #[test]
    fn do_not_round_a_supplemental_finish_to_the_wrap() {
        let mut rows = extra_rows();
        for i in [2, 3] {
            rows["observations"][i]["lastSplitNpos"] = json!(0.9999995);
        }
        assert!(validate_extra(rows).is_err());
        assert!(crate::track::crossings::resolve(
            [0.36, 0.68, 0.9999995],
            Some([0.365, 0.684, 1.])
        )
        .is_err());
    }

    #[test]
    fn reject_unconfirmed_extra_markers() {
        for (key, value) in [
            ("carId", json!(4)),
            ("nextSplitId", json!(3)),
            ("lastSplitNpos", json!(0.99)),
            ("splitMs", json!(-1.)),
            ("lapStartMs", json!(301.)),
            ("armLap", json!(true)),
        ] {
            let mut rows = extra_rows();
            rows["observations"][2][key] = value;
            assert!(validate_extra(rows).is_err());
        }
        let mut rows = extra_rows();
        rows["observations"][0]["lastSplitNpos"] = json!(0.67);
        assert!(validate_extra(rows).is_err());
        let mut rows = extra_rows();
        rows["observations"].as_array_mut().unwrap().pop();
        assert!(validate_extra(rows).is_err());
        let mut rows = extra_rows();
        rows["track"] = json!("different");
        assert!(validate_extra(rows).is_err());
        let rows: crate::track::crossings::Supplement =
            serde_json::from_value(extra_rows()).unwrap();
        assert!(rows.check("example", None).is_err());
    }

    fn observations(finishes: &[f64]) -> (Value, Value) {
        let mut states = Vec::new();
        let mut points = Vec::new();
        for (id, position) in [0.36, 0.68].iter().chain(finishes).enumerate() {
            let stamp = json!({"isSet": true, "value": 100 + id});
            states.push(json!({
                "carId": id,
                "timingCache": {
                    "lastSplitTS": stamp, "lapStartTS": stamp, "armLap": false,
                    "nextSplitId": if id < 2 { id + 1 } else { 0 }
                }
            }));
            points.push(json!({"carId": id, "lastSplitNpos": position}));
        }
        points.reverse();
        (
            json!({"officialTiming": {"sectorCount": 3}, "carStates": states}),
            json!({"cars": points}),
        )
    }

    #[test]
    fn accept_both_ends_of_the_same_finish_line() {
        for finishes in [&[0.0][..], &[0.0, 1.0], &[1.0, 0.0], &[1.0]] {
            let (race, user) = observations(finishes);
            assert_eq!(measured_gates(&race, &user).unwrap(), [0.36, 0.68, 1.0]);
        }
    }

    #[test]
    fn preserve_other_finishes_and_reject_conflicting_lines() {
        let (race, user) = observations(&[0.99]);
        assert_eq!(measured_gates(&race, &user).unwrap(), [0.36, 0.68, 0.99]);
        for finishes in [&[0.0, 0.99], &[0.00001, 1.0], &[1.0, 0.99999]] {
            let (race, user) = observations(finishes);
            assert!(measured_gates(&race, &user).is_err());
        }
    }

    #[test]
    fn zero_needs_a_confirmed_lap_start() {
        let (race, user) = observations(&[0.0]);
        for (field, value) in [
            ("armLap", json!(true)),
            ("armLap", Value::Null),
            ("lapStartTS", json!({"isSet": true, "value": 101})),
            ("lastSplitTS", json!({"isSet": false, "value": 102})),
        ] {
            let mut bad = race.clone();
            bad["carStates"][2]["timingCache"][field] = value;
            assert!(measured_gates(&bad, &user).is_err());
        }
        let (race, mut user) = observations(&[1.0]);
        for index in [1, 2] {
            let old = user["cars"][index]["lastSplitNpos"].take();
            user["cars"][index]["lastSplitNpos"] = json!(0.0);
            assert!(measured_gates(&race, &user).is_err());
            user["cars"][index]["lastSplitNpos"] = old;
        }
    }

    #[test]
    #[ignore = "Set ACC_BOT_TEST_ROLLING to the physics file from a moving qualifying field"]
    fn read_measured_sector_lines() {
        let file = PathBuf::from(std::env::var_os("ACC_BOT_TEST_ROLLING").expect("Select a save"));
        let lines = gates(&file, None).expect("Check the three measured sector lines");
        eprintln!("Measured sector lines: {lines:?}");
    }
}
