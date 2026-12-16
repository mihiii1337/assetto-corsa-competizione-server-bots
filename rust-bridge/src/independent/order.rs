//! Convert a local controller's complete grid or pit order to occupied slots.
//! The controller supplies a new order for each assignment.
use super::{check_entry, Entry};

/// The controller identifies cars by ID. Timing reports use race numbers.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Deserialize)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct LocalCar {
    pub car_id: u16,
    pub number: u16,
}

/// Resolve a complete order before selecting the cars that this driver controls.
/// Each empty or external position still counts as one slot. Return the entries
/// in local order. A later pit join needs its own slot from the controller.
pub fn assigned_entries(order: &[Option<u16>], local: &[LocalCar]) -> Result<Vec<Entry>, String> {
    if !(1..=24).contains(&order.len()) || local.is_empty() || local.len() > order.len() {
        return Err("Supply 1 to 24 slots. Select at least one local car from this order.".into());
    }
    for (index, id) in order.iter().enumerate() {
        if id.is_some() && order[..index].contains(id) {
            return Err("Use each car ID only once in the order.".into());
        }
    }
    let mut entries = Vec::with_capacity(local.len());
    for car in local {
        let index = order
            .iter()
            .position(|&id| id == Some(car.car_id))
            .ok_or("Include every local car ID in the order.")?;
        let entry = Entry {
            number: car.number,
            slot: (index + 1) as u8,
        };
        check_entry(&entries, entry)?;
        entries.push(entry);
    }
    Ok(entries)
}
