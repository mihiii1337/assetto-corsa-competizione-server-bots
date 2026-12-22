//! Compare the two qualifying saves before use and before distribution.
use super::bad;
use serde_json::Value;
use std::{
    collections::{BTreeMap, BTreeSet},
    io,
};

pub(super) struct Field {
    pub entrants: BTreeMap<u64, (u64, u64)>,
    candidates: BTreeMap<u64, u64>,
    pub departures: BTreeMap<(u64, u64), f64>,
}
impl Field {
    pub fn select(&self, flying: &Self) -> io::Result<(u64, u64)> {
        if self.entrants != flying.entrants {
            return Err(bad("The qualifying saves have different driver assignments. Use two saves from the same session."));
        }
        if self.departures != flying.departures {
            return Err(bad("The qualifying saves have different pit departure times. Use two saves from the same session."));
        }
        flying
            .candidates
            .iter()
            .min_by(|(a, _), (b, _)| {
                // The worker receives entries in race number order and sorts by time.
                let left = flying.entrants[a];
                let right = flying.entrants[b];
                self.departures[&left]
                    .total_cmp(&self.departures[&right])
                    .then_with(|| left.cmp(&right))
            })
            .map(|(&id, &slot)| (id, slot))
            .ok_or_else(|| bad("Missing qualifying driver."))
    }
}

pub(super) fn rows<'a>(v: &'a Value, k: &str) -> io::Result<&'a Vec<Value>> {
    v[k].as_array()
        .ok_or_else(|| bad(format!("Missing {k} in the checkpoint")))
}
fn num(v: &Value, k: &str) -> io::Result<u64> {
    v[k].as_u64()
        .ok_or_else(|| bad(format!("Invalid {k} in the profile")))
}
fn time(v: &Value, k: &str) -> io::Result<f64> {
    v[k].as_f64()
        .filter(|f| f.is_finite())
        .ok_or_else(|| bad(format!("Invalid {k} in session clock")))
}

pub(super) fn field(
    race: &Value,
    phy: &Value,
    driver_doc: &Value,
    strategies: &Value,
) -> io::Result<Field> {
    let states = rows(race, "carStates")?;
    if rows(phy, "cars")?.len() != states.len() {
        return Err(bad("Unequal physical and timing car counts"));
    }
    let drivers = driver_doc["cars"]
        .as_object()
        .ok_or_else(|| bad("Missing driver samples"))?;
    let mut entries = BTreeMap::new();
    for car in rows(&race["officialTiming"], "entryList")? {
        if entries
            .insert(
                num(car, "carId")?,
                (num(car, "raceNumber")?, num(car, "carModel")?),
            )
            .is_some()
        {
            return Err(bad("Duplicate car ID in timing roster"));
        }
    }
    let mut entrants = BTreeMap::new();
    let mut candidates = BTreeMap::new();
    let cars = rows(phy, "cars")?;
    for (key, driver) in drivers {
        let id = num(driver, "carId")?;
        let model = num(driver, "carModel")?;
        let number = num(driver, "raceNumber")?;
        if key != &id.to_string() || entries.get(&id) != Some(&(number, model)) {
            return Err(bad("Driver identity differs from its timing entry"));
        }
        let physical_car = usize::try_from(id).ok().and_then(|index| cars.get(index));
        if physical_car.and_then(|car| car.get("ai")).is_none() {
            return Err(bad(
                "AI driver is missing from its physical checkpoint slot",
            ));
        }
        entrants.insert(id, (number, model));
        if let Some(slot) = driver["modelSlot"].as_u64() {
            if matches!((slot, model), (0, 6) | (1, 8)) {
                candidates.insert(id, slot);
            }
        }
    }
    let current = &race["sessionManager"]["currentSession"];
    let boundary = &current["racePreStartTimeEnd"];
    if boundary["isSet"] != true || current["sessionDefinition"]["sessionType"] != 4 {
        return Err(bad("Missing qualifying green boundary"));
    }
    let green = time(boundary, "endTimeMS")?;
    let physics_time = time(race, "physicsTime")?;
    let mut commands = BTreeMap::new();
    for state in states {
        if commands
            .insert(num(state, "carId")?, num(state, "aiCommand")?)
            .is_some()
        {
            return Err(bad("Duplicate car ID in qualifying state"));
        }
    }
    let mut departures = BTreeMap::new();
    let mut numbers = BTreeSet::new();
    for car in rows(strategies, "cars")? {
        let id = num(car, "carId")?;
        if let Some(entry) = entrants.get(&id) {
            let strategy = &car["strategy"];
            let start = time(strategy, "startTimeMs")?;
            let delay = start - green;
            if strategy["isStartTimeSet"] != true
                || !(0.0..1800000.0).contains(&delay)
                || commands.get(&id) != Some(&(if start <= physics_time { 2 } else { 4 }))
            {
                return Err(bad(format!("Invalid qualifying departure for car {id}")));
            }
            // Different drivers can get the same release time in one session.
            if !numbers.insert(entry.0) {
                return Err(bad("Duplicate race number in qualifying departures"));
            }
            departures.insert(*entry, delay);
        }
    }
    if entrants.len() != 24 || departures.len() != 24 || candidates.is_empty() {
        return Err(bad("Incomplete qualifying field"));
    }
    Ok(Field {
        entrants,
        candidates,
        departures,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn break_a_tie_by_race_number_instead_of_car_id() {
        let field = Field {
            entrants: BTreeMap::from([(1, (31, 6)), (2, (23, 8)), (3, (4, 8))]),
            candidates: BTreeMap::from([(1, 0), (2, 1), (3, 1)]),
            departures: BTreeMap::from([((31, 6), 10.), ((23, 8), 10.), ((4, 8), 11.)]),
        };
        assert_eq!(field.select(&field).unwrap(), (2, 1));
    }
}
