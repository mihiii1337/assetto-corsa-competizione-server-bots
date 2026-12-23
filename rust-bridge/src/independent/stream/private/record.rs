//! Keep scalar data only. Do not serialize server messages or driver data.
use super::{Closing, Value};
use serde::Serialize;

#[derive(Default, Serialize, PartialEq)]
#[serde(rename_all = "kebab-case")]
pub(super) enum Reason {
    #[default]
    WorkerFailure,
    ManualStop,
    AllConnectionsLost,
    ConnectionLoss,
    LocalDeadline,
    ConfirmedFinish,
}

/// The last observation before the worker releases the remaining sockets.
/// The two deadlines use milliseconds from the start of the local race.
#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
pub struct SessionRecord {
    pub(super) reason: Reason,
    session: Option<&'static str>,
    pub(super) phase: &'static str,
    pub(super) active: usize,
    pub(super) heartbeat_timeouts: u32,
    pub(super) initial_formation_type: Option<u8>,
    tick: Option<u64>,
    first_deadline_ms: Option<u64>,
    extended_deadline_ms: Option<u64>,
}

impl Default for SessionRecord {
    fn default() -> Self {
        Self {
            reason: Reason::WorkerFailure,
            session: None,
            phase: "loading",
            active: 0,
            heartbeat_timeouts: 0,
            initial_formation_type: None,
            tick: None,
            first_deadline_ms: None,
            extended_deadline_ms: None,
        }
    }
}

#[test]
fn keep_procedure_zero_when_the_session_changes() {
    let mut record = SessionRecord {
        initial_formation_type: Some(0),
        ..Default::default()
    };
    for session in ["qualifying", "race"] {
        record.sample(&serde_json::json!({"session":session}), 1);
        assert_eq!(
            serde_json::to_value(&record).unwrap()["initialFormationType"],
            0
        );
    }
}

#[test]
fn keep_free_text_and_car_details_out_of_the_stop_record() {
    let mut record = SessionRecord::default();
    record.sample(
        &serde_json::json!({
            "session": "private name",
            "phase":"private message",
            "cars":[{"name":"private driver"}],
            "path":"private path",
            "tick":42
        }),
        1,
    );
    let value = serde_json::to_value(record).unwrap();
    assert!(value["session"].is_null());
    assert_eq!(value.get("initialFormationType"), Some(&Value::Null));
    assert_eq!(value["phase"], "unknown");
    assert_eq!(value["tick"], 42);
    assert!(!value.to_string().contains("private"));
}

impl SessionRecord {
    pub(super) fn sample(&mut self, row: &Value, active: usize) {
        self.active = active;
        self.tick = row["tick"].as_u64();
        self.session = match row["session"].as_str() {
            Some("practice") => Some("practice"),
            Some("qualifying") => Some("qualifying"),
            Some("race") => Some("race"),
            _ => None,
        };
        self.phase = match row["phase"].as_str() {
            Some("hold") => "hold",
            Some("open") => "open",
            Some("formation") => "formation",
            Some("green") => "green",
            Some("flag") => "flag",
            Some("ended") => "ended",
            _ => "unknown",
        };
    }

    pub(super) fn deadline(&mut self, closing: Option<&Closing>) {
        if let Some(end) = closing.map(Closing::deadline_ms) {
            if end > *self.first_deadline_ms.get_or_insert(end) {
                self.extended_deadline_ms = Some(end);
            }
        }
    }

    pub(super) fn lost(&mut self, count: usize, lost: usize) {
        self.active = count - lost;
        self.reason = if self.active == 0 {
            Reason::AllConnectionsLost
        } else {
            Reason::ConnectionLoss
        };
    }

    /// Only the server can confirm the order of the cars.
    pub fn confirmed(&self) -> bool {
        self.reason == Reason::ConfirmedFinish
    }
}
