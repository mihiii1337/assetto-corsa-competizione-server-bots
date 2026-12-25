//! Keep scalar data only. Do not serialize server messages or driver data.
use super::{Closing, Peer, Value};
use serde::Serialize;
use std::time::{Duration, Instant};

/// Keep only the last request and the polls before the next request.
#[derive(Default)]
pub(super) struct Interval {
    pub start: Option<Instant>,
    pub process: Duration,
    pub send: Duration,
    pub report: Duration,
    pub poll: Duration,
}

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct LateBatch {
    delay_ms: u64,
    interval_ms: u64,
    process_ms: u64,
    send_ms: u64,
    report_ms: u64,
    poll_ms: u64,
}

#[derive(Default, Serialize)]
#[serde(rename_all = "camelCase")]
struct StartOrder {
    first_table_ms: Option<u64>,
    first_one_lap_gap_ms: Option<u64>,
    green_ms: Option<f64>,
}

impl StartOrder {
    fn earliest(
        value: &mut Option<u64>,
        sample: Option<&(u8, Instant)>,
        index: u8,
        origin: Instant,
    ) {
        if let Some(&(race, time)) = sample {
            if race == index && time >= origin {
                let ms = time.duration_since(origin).as_millis() as u64;
                *value = Some(value.map_or(ms, |previous| previous.min(ms)));
            }
        }
    }
}

#[derive(Default, Serialize, PartialEq)]
#[serde(rename_all = "kebab-case")]
pub(super) enum Reason {
    #[default]
    WorkerFailure,
    SimulationDelay,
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
    pub(super) initial_short_formation: Option<bool>,
    #[serde(skip_serializing_if = "Option::is_none")]
    start_order: Option<StartOrder>,
    #[serde(skip_serializing_if = "Option::is_none")]
    late_batch: Option<LateBatch>,
    #[serde(skip)]
    pub(super) interval: Interval,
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
            initial_short_formation: None,
            start_order: None,
            late_batch: None,
            interval: Interval::default(),
            tick: None,
            first_deadline_ms: None,
            extended_deadline_ms: None,
        }
    }
}

#[test]
fn keep_the_two_second_limit_and_measure_only_the_last_interval() {
    let start = Instant::now();
    let mut record = SessionRecord {
        interval: Interval {
            start: Some(start),
            process: Duration::from_millis(16),
            send: Duration::from_millis(3),
            report: Duration::ZERO,
            poll: Duration::from_millis(2011),
        },
        ..Default::default()
    };
    let target = start + Duration::from_millis(30);
    let limit = target + Duration::from_secs(2);
    record.check_delay(target, start).unwrap();
    record.check_delay(target, limit).unwrap();
    assert!(serde_json::to_value(&record)
        .unwrap()
        .get("lateBatch")
        .is_none());
    record
        .check_delay(target, limit + Duration::from_millis(1))
        .unwrap_err();
    assert!(!record.confirmed());
    let value = serde_json::to_value(&record).unwrap();
    assert_eq!(
        value["lateBatch"],
        serde_json::json!({
            "delayMs": 2001, "intervalMs": 2031, "processMs": 16,
            "sendMs": 3, "reportMs": 0, "pollMs": 2011
        })
    );
}

#[test]
fn keep_start_and_delay_data_in_the_app_stop_file() {
    // Use the envelope and the byte limit from rust-client/src/circuits/stops.rs.
    let record = SessionRecord {
        reason: Reason::SimulationDelay,
        session: Some("qualifying"),
        phase: "formation",
        active: 24,
        heartbeat_timeouts: u32::MAX,
        initial_formation_type: Some(u8::MAX),
        initial_short_formation: Some(false),
        tick: Some(u64::MAX),
        first_deadline_ms: Some(u64::MAX),
        extended_deadline_ms: Some(u64::MAX),
        start_order: Some(StartOrder {
            first_table_ms: Some(u64::MAX),
            first_one_lap_gap_ms: Some(u64::MAX),
            green_ms: Some(f64::MAX),
        }),
        late_batch: Some(LateBatch {
            delay_ms: u64::MAX,
            interval_ms: u64::MAX,
            process_ms: u64::MAX,
            send_ms: u64::MAX,
            report_ms: u64::MAX,
            poll_ms: u64::MAX,
        }),
        ..Default::default()
    };
    let snapshot = serde_json::json!({
        "startedUnixMs": u64::MAX,
        "elapsedMs": u64::MAX,
        "serverResults": record.confirmed(),
        "last": record,
    });
    let bytes = serde_json::to_vec_pretty(&snapshot).unwrap();
    assert!(bytes.len() <= 1024, "{} bytes", bytes.len());
}

#[test]
fn keep_procedure_zero_and_the_length_when_the_session_changes() {
    for short in [false, true] {
        let mut record = SessionRecord {
            initial_formation_type: Some(0),
            initial_short_formation: Some(short),
            ..Default::default()
        };
        for session in ["qualifying", "race"] {
            record.sample(&serde_json::json!({"session":session}), 1);
            let report = serde_json::to_value(&record).unwrap();
            assert_eq!(report["initialFormationType"], 0);
            assert_eq!(report["initialShortFormation"], short);
        }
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
    assert_eq!(value.get("initialShortFormation"), Some(&Value::Null));
    assert_eq!(value["phase"], "unknown");
    assert_eq!(value["tick"], 42);
    assert!(!value.to_string().contains("private"));
}

impl SessionRecord {
    pub(super) fn check_delay(&mut self, target: Instant, now: Instant) -> std::io::Result<()> {
        let delay = now.saturating_duration_since(target);
        if delay <= Duration::from_secs(2) {
            return Ok(());
        }
        let interval = &self.interval;
        self.reason = Reason::SimulationDelay;
        self.late_batch = Some(LateBatch {
            delay_ms: delay.as_millis() as u64,
            interval_ms: now
                .saturating_duration_since(interval.start.unwrap_or(now))
                .as_millis() as u64,
            process_ms: interval.process.as_millis() as u64,
            send_ms: interval.send.as_millis() as u64,
            report_ms: interval.report.as_millis() as u64,
            poll_ms: interval.poll.as_millis() as u64,
        });
        Err(std::io::Error::other(
            "The field is more than two seconds behind the server.",
        ))
    }

    // Use the same origin as the Native Engine group clock. A table can
    // arrive before the time for green. Keep the observations separate.
    pub(super) fn start_order(&mut self, peers: &[Peer], index: u8, origin: Instant) {
        let order = self.start_order.get_or_insert_with(StartOrder::default);
        for p in peers {
            StartOrder::earliest(
                &mut order.first_table_ms,
                p.start_tables.first.get(),
                index,
                origin,
            );
            StartOrder::earliest(
                &mut order.first_one_lap_gap_ms,
                p.start_tables.gap.get(),
                index,
                origin,
            );
        }
    }

    // The worker keeps the original release when a new projection moves
    // the clock. Use its accepted time, not the raw time from a connection.
    pub(super) fn accepted_green(&mut self, clock: crate::schedule::Schedule, origin: Instant) {
        if clock.present & 8 != 0 {
            let now = origin.elapsed().as_millis() as u64;
            let green =
                now as f64 + crate::schedule::relative(clock.bounds[3], f64::from(now as u32));
            self.start_order
                .get_or_insert_with(StartOrder::default)
                .green_ms = Some(green);
        }
    }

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
