//! Read the records after the race grid message type.
use crate::INVALID;
use serde::Serialize;
use std::collections::BTreeSet;

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
pub(crate) struct GridSlot {
    pub(crate) slot: u16,
    pub(crate) car_id: u16,
    pub(crate) driver: u8,
    pub(crate) qualifying_ms: u32,
    pub(crate) status: u8,
}
pub(crate) fn grid(payload: &[u8]) -> Result<Vec<GridSlot>, i32> {
    let (&count, bytes) = payload.split_first().ok_or(INVALID)?;
    if bytes.len() != usize::from(count) * 8 {
        return Err(INVALID);
    }
    let mut cars = BTreeSet::new();
    let mut rows = Vec::with_capacity(count.into());
    for (index, &[lo, hi, driver, a, b, c, d, status]) in
        bytes.as_chunks::<8>().0.iter().enumerate()
    {
        let car_id = u16::from_le_bytes([lo, hi]);
        if !cars.insert(car_id) {
            return Err(INVALID);
        }
        rows.push(GridSlot {
            slot: index as u16 + 1,
            car_id,
            driver,
            qualifying_ms: u32::from_le_bytes([a, b, c, d]),
            status,
        });
    }
    Ok(rows)
}
