//! Select only the local car from a complete server welcome.
use super::{Entry, LocalCar};
use crate::roster::Welcome;

/// The slot is a pit box. The race grid determines the starting position.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Assignment {
    pub udp_port: u16,
    pub connection_id: u16,
    pub car_id: u16,
    pub number: u16,
    pub slot: u8,
    pub model: u8,
}

impl Assignment {
    /// Supply the track ID selected by the controller. Include the welcome
    /// type byte. Remove the TCP length. Never return names or profiles.
    pub fn read(message: &[u8], expected_track: &str) -> Result<Self, String> {
        Self::parse(message, expected_track).map(|(assignment, _)| assignment)
    }

    pub(super) fn read_with_procedure(
        message: &[u8],
        expected_track: &str,
    ) -> Result<(Self, u8), String> {
        Self::parse(message, expected_track)
            .map(|(assignment, welcome)| (assignment, welcome.formation_type))
    }

    fn parse(message: &[u8], expected_track: &str) -> Result<(Self, Welcome), String> {
        if message.len() > usize::from(u16::MAX) {
            return Err("The welcome exceeds 65535 bytes.".into());
        }
        let welcome = Welcome::read(message).map_err(|_| "Invalid server welcome.")?;
        if welcome.consumed != message.len() || welcome.udp_port == 0 {
            return Err("Check the welcome length and UDP port.".into());
        }
        if expected_track.is_empty()
            || !expected_track
                .bytes()
                .all(|c| c.is_ascii_alphanumeric() || c == b'_')
            || welcome.track != expected_track
        {
            return Err("Check the selected track ID against the server track.".into());
        }
        let car_id = u16::try_from(welcome.car_index).map_err(|_| "Invalid local car ID.")?;
        let own = welcome
            .spawns
            .get(&car_id)
            .ok_or("The local car is missing from the welcome.")?;
        if !(1..=999).contains(&own.number) || !(1..=24).contains(&own.slots[0]) {
            return Err("Use a local race number from 1 to 999 and a pit box from 1 to 24.".into());
        }
        Ok((
            Self {
                udp_port: welcome.udp_port,
                connection_id: welcome.conn_id,
                car_id,
                number: own.number as u16,
                slot: own.slots[0],
                model: own.model,
            },
            welcome,
        ))
    }

    pub fn pit_entry(self) -> Entry {
        Entry {
            number: self.number,
            slot: self.slot,
        }
    }

    pub fn local_car(self) -> LocalCar {
        LocalCar {
            number: self.number,
            car_id: self.car_id,
        }
    }
}

/// Grid approach for an isolated server. The clock controls the start.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize)]
#[serde(rename_all = "camelCase")]
pub struct StartPlan {
    pub short_green: f64,
    pub formation_m: f64,
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub(super) staggered: bool,
    #[serde(skip)]
    pub(super) extra_lap_ms: f64,
    #[serde(skip)]
    pub(super) short: bool,
}

impl StartPlan {
    /// The private session uses the full grid when the distance is absent.
    pub(super) fn session_distance(self) -> Option<f64> {
        self.short.then_some(self.formation_m)
    }

    /// Apply the short grid and its signal together. Keep the full grid.
    pub fn apply(self, road: super::ClosedCourse) -> Result<super::ClosedCourse, String> {
        let course = road.with_short_green(self.short_green)?;
        Ok(if self.staggered {
            course.with_staggered_short_grid()
        } else {
            course
        })
    }

    /// Use the local centre line length. The car positions in motion
    /// packets and the formation distance must use the same lap length.
    pub fn read(message: &[u8], expected_track: &str, lap_m: f64) -> Result<Self, String> {
        let (_, welcome) = Assignment::parse(message, expected_track)?;
        let short = match welcome.fast_rolling_start {
            0 => false,
            1 => true,
            _ => return Err("Check the formation length in the server settings.".into()),
        };
        let [start, green, end] = welcome
            .zones
            .ok_or("Supply one event for the selected circuit.")?
            .map(f64::from);
        if ![start, green, end].iter().all(|v| (0.0..=1.).contains(v))
            || !lap_m.is_finite()
            || lap_m <= 0.
        {
            return Err("Check the start zones and the lap length.".into());
        }
        let approach = (green - start).rem_euclid(1.);
        let width = (end - green).rem_euclid(1.);
        if approach == 0. || width == 0. || approach + width >= 1. {
            return Err("Check the order of the formation and green zones.".into());
        }
        // The server checks for formation up to 5% of a lap before
        // green. Keep the leader inside that interval. For a wrapped
        // gate on a long course, start just after the formation marker.
        let margin = if approach > 0.05 {
            (approach - 0.05) * 0.5
        } else {
            approach * 0.02
        };
        // On the short COTA grid the formation marker is just behind
        // the last row. The signal is beyond the timing line. Keep the
        // same pole for a partial grid. The server still controls green.
        // Match the three standard server zones to four decimal places.
        let staggered = expected_track == "cota"
            && [start, green, end].map(|v| (v * 10_000.).round() as u32) == [8815, 454, 606]
            && (5300.0..5500.0).contains(&lap_m);
        let distance = if staggered {
            approach * lap_m - 169.5
        } else {
            (approach - margin).min(0.08) * lap_m
        };
        if distance < 1. || distance >= lap_m {
            return Err("Check the distance to the start signal.".into());
        }
        // Compare the position at the precision of a motion packet.
        // In a wrapped check, ACCD selects the side of the finish by
        // the half of the circuit that contains the leader.
        let pos = (green - distance / lap_m).rem_euclid(1.) as f32;
        let lower = start as f32;
        let upper = (green as f32 - 0.05).rem_euclid(1.);
        let inside = if upper > lower {
            (lower..upper).contains(&pos)
        } else if pos < 0.5 {
            pos < upper
        } else {
            pos >= lower
        };
        if !inside {
            return Err("The front row is outside the server formation zone.".into());
        }
        Ok(Self {
            short_green: green.rem_euclid(1.),
            short,
            formation_m: distance,
            staggered,
            // Allow time for a full lap. Keep the existing allowance for
            // procedure 0 if the server sets the short formation flag.
            extra_lap_ms: if !short || welcome.formation_type == 0 {
                lap_m * 3600. / super::TARGET_KMH
            } else {
                0.
            },
        })
    }
}
