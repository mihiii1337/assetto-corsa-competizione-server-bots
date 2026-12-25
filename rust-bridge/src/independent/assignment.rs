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

    pub(super) fn read_session(
        message: &[u8],
        expected_track: &str,
        lap_m: f64,
    ) -> Result<(Self, SessionPlan), String> {
        let (car, welcome) = Self::parse(message, expected_track)?;
        let rules = Formation::read(&welcome, lap_m)?;
        Ok((
            car,
            rules.session(expected_track, lap_m, welcome.formation_type)?,
        ))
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
    rules: Formation,
}

/// Compare the server settings even when no short approach is necessary.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct SessionPlan {
    pub(super) rules: Formation,
    pub(super) procedure: u8,
    pub(super) approach: Option<StartPlan>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Formation {
    pub(super) zones: [f64; 3],
    pub(super) short: bool,
    pub(super) extra_lap_ms: f64,
}

impl StartPlan {
    /// Apply the short grid and its signal together. Keep the full grid.
    pub fn apply(self, road: super::ClosedCourse) -> Result<super::ClosedCourse, String> {
        let course = road.with_short_green(self.short_green)?;
        Ok(if self.staggered {
            course.with_staggered_short_grid()
        } else {
            course
        })
    }

    /// Calculate a short approach for the standalone start plan command.
    pub fn read(message: &[u8], expected_track: &str, lap_m: f64) -> Result<Self, String> {
        let (_, welcome) = Assignment::parse(message, expected_track)?;
        Formation::read(&welcome, lap_m)?.approach(expected_track, lap_m)
    }
}

impl Formation {
    pub(super) fn session(
        self,
        track: &str,
        lap_m: f64,
        procedure: u8,
    ) -> Result<SessionPlan, String> {
        let approach = if self.short {
            Some(self.approach(track, lap_m)?)
        } else {
            None
        };
        Ok(SessionPlan {
            rules: self,
            procedure,
            approach,
        })
    }

    fn read(welcome: &Welcome, lap_m: f64) -> Result<Self, String> {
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
            || lap_m < 1.
        {
            return Err("Check the start zones and the lap length.".into());
        }
        let approach = (green - start).rem_euclid(1.);
        let width = (end - green).rem_euclid(1.);
        if approach == 0. || width == 0. || approach + width >= 1. {
            return Err("Check the order of the formation and green zones.".into());
        }
        let extra_lap_ms = if !short || welcome.formation_type == 0 {
            lap_m * 3600. / super::TARGET_KMH
        } else {
            0.
        };
        if !extra_lap_ms.is_finite() {
            return Err("Check the lap length.".into());
        }
        Ok(Self {
            zones: [start, green, end],
            short,
            extra_lap_ms,
        })
    }

    fn approach(self, expected_track: &str, lap_m: f64) -> Result<StartPlan, String> {
        let [start, green, end] = self.zones;
        let approach = (green - start).rem_euclid(1.);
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
        Ok(StartPlan {
            short_green: green.rem_euclid(1.),
            rules: self,
            formation_m: distance,
            staggered,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn plan(
        zones: Option<[f32; 3]>,
        flag: u8,
        procedure: u8,
        length: f64,
    ) -> Result<SessionPlan, String> {
        let welcome = Welcome {
            udp_port: 9231,
            conn_id: 1,
            car_index: 1,
            server_name: String::new(),
            track: "cota".into(),
            spawns: Default::default(),
            zones,
            formation_type: procedure,
            fast_rolling_start: flag,
            consumed: 0,
        };
        Formation::read(&welcome, length)?.session(&welcome.track, length, procedure)
    }

    #[test]
    fn only_the_short_formation_needs_a_front_row_in_the_approach_zone() {
        let zones = Some([0.40, 0.43, 0.46]);
        let full = plan(zones, 0, 0, 5400.).unwrap();
        assert!(full.approach.is_none());
        assert!(full.rules.extra_lap_ms > 0.);
        assert!(plan(zones, 1, 0, 5400.).is_err());
        assert!(full.rules.approach("cota", 5400.).is_err());
        assert_ne!(full, plan(Some([0.40, 0.43, 0.47]), 0, 0, 5400.).unwrap());
        assert_ne!(full, plan(zones, 0, 3, 5400.).unwrap());
    }

    #[test]
    fn require_valid_settings_for_both_formation_lengths() {
        let zones = Some([0.8815, 0.0454, 0.0606]);
        for flag in [0, 1] {
            for mode in [0, 3] {
                let p = plan(zones, flag, mode, 5400.).unwrap();
                assert_eq!(p.approach.is_some(), flag == 1);
                assert_eq!(p.rules.extra_lap_ms > 0., flag == 0 || mode == 0);
            }
            for bad in [
                None,
                Some([0.4, 0.4, 0.5]),
                Some([0.4, 0.5, 0.45]),
                Some([f32::NAN, 0.5, 0.6]),
            ] {
                assert!(plan(bad, flag, 0, 5400.).is_err());
            }
            for bad in [0., -1., f64::NAN, f64::INFINITY, f64::MAX] {
                assert!(plan(zones, flag, 0, bad).is_err());
            }
        }
    }
}
