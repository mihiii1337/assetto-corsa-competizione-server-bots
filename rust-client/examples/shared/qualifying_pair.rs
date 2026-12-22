use super::{checkpoint_json::game_json, shared::invalid as bad};
use std::{collections::BTreeMap, io};

#[path = "../../src/profile/qualifying.rs"]
mod qualifying;

pub(super) fn check(files: &BTreeMap<String, Vec<u8>>, prefix: &str) -> io::Result<()> {
    let read = |folder: &str| -> io::Result<qualifying::Field> {
        let dir = format!("{prefix}{folder}checkpoint/");
        let stem = files
            .keys()
            .find(|s| s.starts_with(&dir) && s.ends_with("P.json"))
            .and_then(|s| s.strip_suffix("P.json"))
            .ok_or_else(|| bad("Missing qualifying checkpoint."))?;
        let parse = |name: String| {
            game_json(
                files
                    .get(&name)
                    .ok_or_else(|| bad(format!("Missing {name}.")))?,
            )
        };
        qualifying::field(
            &parse(format!("{stem}R.json"))?,
            &parse(format!("{stem}P.json"))?,
            &parse(format!("{prefix}{folder}drivers.private.json"))?,
            &parse(format!("{stem}U.json"))?,
        )
    };
    read("")?.select(&read("flying/")?)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    // Preserve the IDs and the relative release times. The absolute clock can change.
    fn sample(
        files: &mut BTreeMap<String, Vec<u8>>,
        dir: &str,
        green: f64,
        shift: f64,
        swap: bool,
    ) {
        let ids = 0..24;
        let cars: Vec<_> = ids.clone().map(|id| json!({"ai":{ "id":id }})).collect();
        let drivers: serde_json::Map<_, _> = ids
            .clone()
            .map(|id| {
                let number = if swap { (id + 1) % 24 } else { id };
                (
                    id.to_string(),
                    json!({"carId": id,"raceNumber": number+1,"carModel": 6,"modelSlot": 0}),
                )
            })
            .collect();
        let timing: Vec<_> = drivers.values().collect();
        let commands: Vec<_> = ids
            .clone()
            .map(|id| json!({"carId":id, "aiCommand":4}))
            .collect();
        let strategies: Vec<_> = ids.rev().map(|id| json!({"carId":id,
            "strategy":{"isStartTimeSet":true,"startTimeMs":green+1000.0+f64::from(id)+shift}
        })).collect();
        let race = json!({
            "physicsTime":green, "carStates":commands,
            "officialTiming":{"entryList":timing},
            "sessionManager":{"currentSession":{
                "racePreStartTimeEnd":{"isSet":true,"endTimeMS":green},
                "sessionDefinition":{"sessionType":4}
            }}
        });
        for (suffix, data) in [
            ("checkpoint/3P.json", json!({"cars":cars})),
            ("checkpoint/3R.json", race),
            ("checkpoint/3U.json", json!({"cars":strategies})),
            ("drivers.private.json", json!({"cars":drivers})),
        ] {
            files.insert(format!("{dir}{suffix}"), serde_json::to_vec(&data).unwrap());
        }
    }

    #[test]
    fn compare_assignments_and_delays_before_packaging() {
        for prefix in ["", "monza/"] {
            let mut files = BTreeMap::new();
            let path = format!("{prefix}flying/");
            sample(&mut files, prefix, 12.5, 0.0, false);
            sample(&mut files, &path, 42.0, 0.0, false);
            check(&files, prefix).unwrap();
            sample(&mut files, &path, 42.0, 0.5, false);
            assert!(check(&files, prefix)
                .unwrap_err()
                .to_string()
                .contains("pit departure times"));
            sample(&mut files, &path, 42.0, 0.0, true);
            assert!(check(&files, prefix)
                .unwrap_err()
                .to_string()
                .contains("driver assignments"));
            files.remove(&format!("{path}checkpoint/3U.json"));
            assert!(check(&files, prefix).is_err());
        }
    }

    #[test]
    fn accept_equal_times_but_reject_a_repeated_driver() {
        let mut files = BTreeMap::new();
        for dir in ["", "flying/"] {
            sample(&mut files, dir, 10.0, 0.0, false);
            let path = format!("{dir}checkpoint/3U.json");
            let mut data: serde_json::Value = serde_json::from_slice(&files[&path]).unwrap();
            data["cars"][0]["strategy"]["startTimeMs"] =
                data["cars"][1]["strategy"]["startTimeMs"].clone();
            files.insert(path, serde_json::to_vec(&data).unwrap());
        }
        check(&files, "").unwrap();
        let data = files.get_mut("flying/checkpoint/3U.json").unwrap();
        let mut doc: serde_json::Value = serde_json::from_slice(data).unwrap();
        let cars = doc["cars"].as_array_mut().unwrap();
        cars.push(cars[0].clone());
        *data = serde_json::to_vec(&doc).unwrap();
        assert!(check(&files, "")
            .unwrap_err()
            .to_string()
            .contains("Duplicate race number"));
    }
}
