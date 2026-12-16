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
        Ok(Self {
            udp_port: welcome.udp_port,
            connection_id: welcome.conn_id,
            car_id,
            number: own.number as u16,
            slot: own.slots[0],
            model: own.model,
        })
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
