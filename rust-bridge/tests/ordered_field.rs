//! Compare controller orders with explicit slots on the built-in circuit.
mod common;
use common::run;
use serde_json::{json, Value};

fn advance(ticks: u32) -> String {
    json!({"op":"advance","epoch":1,"ticks":ticks}).to_string()
}

fn reports(commands: &[String]) -> Vec<Value> {
    common::run_with(commands, &["--motion", "400", "--timing", "default"])
}

#[test]
fn external_cars_and_vacancies_keep_their_places_through_green_and_the_first_lap() {
    let local = json!([{"carId":4,"number":720},{"carId":41,"number":6}]);
    let mut order = vec![None; 24];
    order[0] = Some(9);
    order[2] = Some(41);
    order[23] = Some(4);
    let start = |cars: Value| {
        json!({"op":"grid","epoch":1,"startMs":u32::MAX - 44_999,
            "releaseMs":3000,"greenMs":7000,"cars":cars})
        .to_string()
    };
    let assign = |cars: Value| json!({"op":"assign","epoch":1,"cars":cars}).to_string();
    let mut commands = vec![
        start(json!({"order":[41,9,4],"local":local})),
        advance(400),
        assign(json!({"order":order,"local":local})),
        advance(400),
        advance(400),
        assign(json!({"order":[4,41],"local":local})),
    ];
    commands.extend(vec![advance(400); 92]);
    let ordered = reports(&commands);
    commands[0] = start(json!([{"number":720,"slot":3},{"number":6,"slot":1}]));
    commands[2] = assign(json!([{"number":720,"slot":24},{"number":6,"slot":3}]));
    commands[5] = assign(json!([{"number":720,"slot":1},{"number":6,"slot":2}]));
    for (i, (actual, manual)) in ordered.iter().zip(reports(&commands)).enumerate() {
        assert_eq!(actual["ok"], i != 5, "{actual}");
        assert_eq!(*actual, manual, "command {i}");
    }
    assert_eq!(ordered[2]["tick"], 400);
    assert_eq!(ordered[2]["motion"], json!([]));
    assert_eq!(ordered[4]["phase"], "hold");
    assert_eq!(ordered[6]["phase"], "formation");
    assert_eq!(ordered[10]["phase"], "green");
    for (i, (number, slot)) in [(720, 24), (6, 3)].into_iter().enumerate() {
        let sample = &ordered[6]["motion"][0]["cars"][i];
        assert_eq!(sample["number"], number);
        assert_eq!(sample["slot"], slot);
        assert!(ordered.iter().any(|reply| {
            reply["crossings"].as_array().is_some_and(|events| {
                events
                    .iter()
                    .any(|e| e["number"] == number && e["slot"] == slot && e["sector"] == 3)
            })
        }));
    }
}

#[test]
fn pit_replacement_and_later_roster_changes_match_explicit_slots() {
    for session in ["practice", "qualifying"] {
        let pits = |cars: Value| {
            json!({"op":"pits","session":session,"epoch":1,"releaseMs":1000,"cars":cars})
                .to_string()
        };
        let assign = |cars: Value| json!({"op":"assign","epoch":1,"cars":cars}).to_string();
        let first = json!({"order":[null,0,65535,null],"local":[{"carId":0,"number":999}]});
        let next = json!({"order":[0,9,null,65535],
            "local":[{"carId":65535,"number":1},{"carId":0,"number":999}]});
        let mut commands = vec![
            pits(first.clone()),
            advance(399),
            assign(next),
            advance(1),
            assign(first),
            advance(1),
            r#"{"op":"leave","epoch":1,"number":999}"#.into(),
            r#"{"op":"leave","epoch":1,"number":1}"#.into(),
            advance(400),
            r#"{"op":"join","epoch":1,"car":{"number":999,"slot":2}}"#.into(),
            advance(400),
        ];
        let ordered = run(&commands);
        commands[0] = pits(json!([{"number":999,"slot":2}]));
        commands[2] = assign(json!([{"number":1,"slot":4},{"number":999,"slot":1}]));
        commands[4] = assign(json!([{"number":999,"slot":2}]));
        for (i, (actual, manual)) in ordered.iter().zip(run(&commands)).enumerate() {
            assert_eq!(actual["ok"], i != 4, "{actual}");
            assert_eq!(*actual, manual, "{session} command {i}");
        }
        assert_eq!(ordered[2]["tick"], 399);
        assert_eq!(ordered[5]["phase"], "open");
        assert_eq!(ordered[8]["cars"], json!([]));
        assert_eq!(ordered[9]["cars"][0]["slot"], 2);
    }
}

#[test]
fn invalid_orders_leave_the_active_field_and_next_epoch_unchanged() {
    let start = json!({"op":"pits","session":"practice","epoch":1,"releaseMs":1000,
        "cars":[{"number":88,"slot":3}]})
    .to_string();
    let mut commands = vec![start.clone(), advance(23)];
    for cars in [
        r#"[[1],[{"carId":1,"number":2}]]"#,
        r#"{"order":[1],"local":[[1,2]]}"#,
        r#"{"order":[1],"local":[{"carId":1,"slot":1,"number":2}]}"#,
        r#"{"order":[1],"local":[{"carId":1,"carId":1,"number":2}]}"#,
        r#"{"order":[1],"order":[1],"local":[{"carId":1,"number":2}]}"#,
        r#"{"order":[1],"local":[{"carId":1,"number":2}],"extra":true}"#,
        r#"{"order":[1,9,9],"local":[{"carId":1,"number":2}]}"#,
        r#"{"order":[1],"local":[{"carId":1,"number":2},{"carId":1,"number":3}]}"#,
        r#"{"order":[0,null],"local":[{"carId":0,"number":2},{"carId":0,"number":3}]}"#,
        r#"{"order":[1],"local":[{"carId":null,"number":2}]}"#,
        r#"{"order":[1],"local":[{"carId":2,"number":1}]}"#,
        r#"{"order":[1,2],"local":[{"carId":1,"number":3},{"carId":2,"number":3}]}"#,
        r#"{"order":[null,1],"local":[{"carId":0,"number":2}]}"#,
        r#"{"order":[1,65536],"local":[{"carId":1,"number":2}]}"#,
        r#"{"order":[1],"local":[{"carId":1,"number":0}]}"#,
        r#"{"order":[1],"local":[{"carId":1,"number":1000}]}"#,
        r#"{"order":[1],"local":null}"#,
        r#"{"order":[1],"local":[]}"#,
        "[]",
    ] {
        commands.push(format!(r#"{{"op":"assign","epoch":1,"cars":{cars}}}"#));
    }
    let mut order = vec![None; 25];
    order[0] = Some(1);
    commands.push(
        json!({"op":"assign","epoch":1,"cars":{"order":order,
        "local":[{"carId":1,"number":2}]}})
        .to_string(),
    );
    for cars in [json!([]), json!({"order":[1],"local":[]})] {
        commands.push(
            json!({"op":"pits","session":"qualifying","epoch":2,
            "releaseMs":0,"cars":cars})
            .to_string(),
        );
        commands.push(
            json!({"op":"grid","epoch":2,"releaseMs":0,"greenMs":2000,
            "cars":cars})
            .to_string(),
        );
    }
    let reset =
        r#"{"op":"grid","epoch":2,"releaseMs":0,"greenMs":2000,"cars":[{"number":1,"slot":2}]}"#;
    let resume = commands.len();
    commands.extend([advance(400), reset.to_owned()]);
    let replies = run(&commands);
    for i in 2..resume {
        assert_eq!(replies[i]["ok"], false, "accepted {}", commands[i]);
    }
    let clean = run(&[start, advance(23), advance(400), reset.to_owned()]);
    assert!(clean.iter().all(|r| r["ok"] == true));
    assert_eq!(replies[resume..], clean[2..]);
}
