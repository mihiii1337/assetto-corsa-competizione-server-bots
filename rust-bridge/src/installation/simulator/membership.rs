//! Update the complete physical participant set between fixed timesteps.
use super::*;
use crate::{fleet::*, world::WorldEntry};
use std::collections::BTreeSet;

pub(super) struct Members {
    bodies: Box<Fleet>,
    storage: u64,
    capacity: usize,
    inactive: BTreeSet<i32>,
}
impl Members {
    pub(super) fn new(s: &Simulator, field: &[WorldEntry]) -> Result<Self> {
        let [begin, end, cap] = s.g.read::<[u64; 3]>(s.engine + 8)?;
        if end != cap || end.checked_sub(begin) != Some((field.len() * 8) as u64) {
            return Err(INVALID);
        }
        let rows = field
            .iter()
            .map(|entry| {
                Ok(Participant {
                    car: entry.car,
                    chassis: entry.chassis,
                    number: u32::try_from(s.g.read::<i32>(entry.car + 0x5cd0)?)
                        .map_err(|_| INVALID)?,
                })
            })
            .collect::<Result<Vec<_>>>()?;
        let mut raw = ptr::null_mut();
        unsafe {
            check(bridge_fleet_create(
                s.g.vm,
                GAME,
                rows.as_ptr(),
                rows.len(),
                &mut raw,
            ))?;
            Ok(Self {
                bodies: Box::from_raw(raw),
                storage: begin,
                capacity: rows.len(),
                inactive: Default::default(),
            })
        }
    }
    pub(super) fn active(&self, id: i32) -> bool {
        !self.inactive.contains(&id)
    }
    pub(super) fn moving_field(&self) -> bool {
        self.inactive.len() < self.capacity
    }
}
impl Simulator {
    pub(in crate::installation) fn set_member(&mut self, id: i32, active: bool) -> Result<()> {
        let member = self.members.as_mut().ok_or(INVALID)?;
        if !self.drivers.contains_key(&id) {
            return Err(INVALID);
        }
        if member.active(id) == active {
            return Ok(());
        }
        let n = u32::try_from(id).map_err(|_| INVALID)?;
        check(bridge_fleet_switch(
            self.g.vm,
            GAME,
            &mut member.bodies,
            n,
            active.into(),
        ))?;
        if active {
            member.inactive.remove(&id);
        } else {
            member.inactive.insert(id);
            check(bridge_fleet_check(self.g.vm, GAME, &member.bodies, n))?;
        }
        let mut end = member.storage;
        for (&id, &(car, _)) in &self.drivers {
            if member.active(id) {
                self.g.write(end, car)?;
                end += 8;
            }
        }
        self.g.write(
            self.engine + 8,
            [
                member.storage,
                end,
                member.storage + 8 * member.capacity as u64,
            ],
        )?;
        if let Some(backend) = &mut self.adapters {
            backend.cancel_start(&self.g, id)?;
            // A command may complete on any tick, including one with no network poll.
            backend.sync_roster(&self.g, self.engine)?;
        }
        Ok(())
    }
}
#[no_mangle]
pub extern "C" fn bridge_simulator_set_active(world: &mut Simulator, id: i32, active: u8) -> i32 {
    if active > 1 {
        return INVALID;
    }
    status(world.set_member(id, active == 1))
}
