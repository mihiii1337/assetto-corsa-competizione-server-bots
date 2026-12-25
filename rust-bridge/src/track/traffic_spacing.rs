//! Optional controls for short sections of a measured race line.
use crate::{
    spacing::{Windows, CLOSING, COUNT, FOLLOW, PAIRED, START},
    INVALID,
};
use serde::Deserialize;

#[derive(Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct Plan {
    version: u8,
    length_m: f64,
    windows: Vec<Section>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Section {
    start: f32,
    end: f32,
    mode: Mode,
}

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
enum Mode {
    RaceStart,
    Braking,
    SlowCorner,
    Closing,
    Paired,
    Follow,
    ReturnToLine,
}

impl Plan {
    /// Check the circuit length and each control section. Return the driver table.
    pub fn validate(self) -> Result<(f64, Windows), i32> {
        if self.version != 1
            || !(500.0..=50000.0).contains(&self.length_m)
            || !(1..=COUNT).contains(&self.windows.len())
        {
            return Err(INVALID);
        }
        let mut table = [[0.; 3]; COUNT];
        let mut previous = 0.;
        let mut last = 1.;
        for (index, (row, section)) in table.iter_mut().zip(self.windows).enumerate() {
            let Section { start, end, mode } = section;
            let kind = match mode {
                Mode::RaceStart => {
                    if index != 0
                        || !(0.92..=0.99).contains(&start)
                        || !(0.01..=0.08).contains(&end)
                    {
                        return Err(INVALID);
                    }
                    *row = [start, end, START];
                    previous = end;
                    last = start;
                    continue;
                }
                Mode::Braking => 1.,
                Mode::Closing => CLOSING,
                Mode::Paired => PAIRED,
                Mode::Follow => FOLLOW,
                Mode::SlowCorner => 3.,
                Mode::ReturnToLine => 2.,
            };
            if !(previous..=last).contains(&start)
                || !(0.0..=last).contains(&end)
                || !(0.0099999..=0.0800001).contains(&(end - start))
            {
                return Err(INVALID);
            }
            *row = [start, end, kind];
            previous = end;
        }
        Ok((self.length_m, table))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::spacing::{select, Mode as Behavior};
    use serde_json::{json, Value};

    fn read(input: Value) -> Option<Windows> {
        Some(
            serde_json::from_value::<Plan>(input)
                .ok()?
                .validate()
                .ok()?
                .1,
        )
    }
    fn plan() -> Value {
        json!({"version":1,"lengthM":5000,"windows":[
            {"start":0.2,"end":0.25,"mode":"returnToLine"},
            {"start":0.7,"end":0.76,"mode":"braking"}
        ]})
    }
    #[test]
    fn apply_each_section_until_its_end() {
        let table = read(plan()).unwrap();
        assert_eq!(select(&table, 0.2).unwrap().mode, Behavior::ReturnToLine);
        assert_eq!(select(&table, 0.75).unwrap().mode, Behavior::Braking);
        for pos in [0., 0.19, 0.25, 0.76, 1., f32::NAN] {
            assert!(select(&table, pos).is_none());
        }
    }
    #[test]
    fn select_paired_only_in_the_specified_section() {
        let mut p = plan();
        p["windows"][0]["mode"] = json!("paired");
        let table = read(p).unwrap();
        assert_eq!(select(&table, 0.2).unwrap().mode, Behavior::Paired);
        assert!(select(&table, 0.25).is_none());
        assert_eq!(select(&table, 0.7).unwrap().mode, Behavior::Braking);
    }
    #[test]
    fn use_closing_only_in_the_specified_section() {
        let mut p = plan();
        p["windows"][0]["mode"] = json!("closing");
        let table = read(p.clone()).unwrap();
        assert_eq!(select(&table, 0.2).unwrap().mode, Behavior::Closing);
        assert!(select(&table, 0.25).is_none());
        assert_eq!(select(&table, 0.7).unwrap().mode, Behavior::Braking);
        p["windows"][0]["end"] = json!(0.19);
        assert!(read(p).is_none());
    }

    #[test]
    fn select_follow_only_inside_the_configured_section() {
        let mut p = plan();
        p["windows"][1]["mode"] = json!("follow");
        let table = read(p).unwrap();
        assert_eq!(select(&table, 0.2).unwrap().mode, Behavior::ReturnToLine);
        assert_eq!(select(&table, 0.7).unwrap().mode, Behavior::Follow);
        assert!(select(&table, 0.76).is_none());
    }

    #[test]
    fn use_the_slow_corner_mode_only_in_the_selected_section() {
        let mut p = plan();
        p["windows"][1]["mode"] = json!("slowCorner");
        let table = read(p).unwrap();
        assert_eq!(select(&table, 0.2).unwrap().mode, Behavior::ReturnToLine);
        assert_eq!(select(&table, 0.7).unwrap().mode, Behavior::SlowCorner);
        assert!(select(&table, 0.76).is_none());
        let mut unknown = table;
        unknown[1][2] = 99.;
        assert!(select(&unknown, 0.75).is_none());
    }

    #[test]
    fn reserve_both_sides_of_the_line_for_one_start_section() {
        let mut p = plan();
        let opening = json!({"start":0.94,"end":0.055,"mode":"raceStart"});
        p["windows"]
            .as_array_mut()
            .unwrap()
            .insert(0, opening.clone());
        let table = read(p.clone()).unwrap();
        assert_eq!(table[0], [0.94, 0.055, START]);
        assert!(select(&table, 0.99).is_none());
        assert_eq!(select(&table, 0.22).unwrap().mode, Behavior::ReturnToLine);
        for (i, key, value) in [
            (0, "start", json!(0.91)),
            (0, "start", json!(1.0)),
            (0, "end", json!(0.0)),
            (0, "end", json!(0.081)),
            (1, "start", json!(0.05)),
        ] {
            let mut bad = p.clone();
            bad["windows"][i][key] = value;
            assert!(read(bad).is_none());
        }
        let mut bad = p.clone();
        bad["windows"][1] = json!({"start":0.05,"end":0.10,"mode":"braking"});
        assert!(read(bad).is_none());
        p["windows"][2] = json!({"start":0.90,"end":0.95,"mode":"slowCorner"});
        assert!(read(p.clone()).is_none());
        p["windows"][2] = opening.clone();
        assert!(read(p).is_none());
        let mut late = plan();
        late["windows"][1] = opening;
        assert!(read(late).is_none());
    }

    #[test]
    fn reject_invalid_sections() {
        for (key, value) in [
            ("mode", json!("other")),
            ("start", json!(0.23)),
            ("start", json!(0.78)),
            ("start", json!(0.759)),
            ("start", json!(0.4)),
            ("end", json!(1.01)),
            ("extra", json!(1)),
        ] {
            let mut p = plan();
            p["windows"][1][key] = value;
            assert!(read(p).is_none());
        }
        let mut overlap = plan();
        overlap["windows"][1] = json!({"start":0.24,"end":0.28,"mode":"braking"});
        assert!(read(overlap).is_none());
    }
    #[test]
    fn reject_unknown_versions_bad_lengths_and_invalid_counts() {
        for (key, value) in [
            ("version", json!(2)),
            ("lengthM", json!(-2)),
            ("lengthM", json!(50001)),
            ("windows", json!([])),
            (
                "windows",
                json!(vec![plan()["windows"][0].clone(); COUNT + 1]),
            ),
        ] {
            let mut p = plan();
            p[key] = value;
            assert!(read(p).is_none());
        }
    }
}
