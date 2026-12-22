//! Keep the initial brake and steering state for the first assigned box.
use super::*;
use std::collections::BTreeSet;

type Drivers = BTreeMap<i32, (u64, u64)>;

#[derive(Default)]
pub(super) struct Preflight {
    session: Drivers,
}

fn check_pairs(rolling: &Drivers, session: &Drivers) -> Result<()> {
    if rolling.is_empty() || !rolling.keys().eq(session.keys()) {
        return Err(INVALID);
    }
    let mut objects = BTreeSet::new();
    for (&id, &(car, probe)) in rolling {
        let (target, fresh) = session[&id];
        if car != target
            || [car, probe, fresh]
                .iter()
                .any(|&p| p == 0 || !objects.insert(p))
        {
            return Err(INVALID);
        }
    }
    Ok(())
}

impl Preflight {
    pub(super) fn reserve(&mut self, id: i32, car: u64, driver: u64) -> Result<()> {
        if self.session.insert(id, (car, driver)).is_some() {
            return Err(INVALID);
        }
        Ok(())
    }

    // Call this once, before a peer can join. Both sets belong to the same
    // simulator heap. The session never allocates a new driver on a reconnect.
    pub(super) fn finish(self, world: &mut Simulator) -> Result<()> {
        check_pairs(&world.drivers, &self.session)?;
        for (&id, &(car, fresh)) in &self.session {
            let probe = world.drivers[&id].1;
            if world.g.read::<u64>(car + 0x6230)? != probe
                || world.g.read::<u64>(fresh + 0x218)? != car
                || world.g.read::<u64>(probe + 0x218)? != car
            {
                return Err(INVALID);
            }
        }
        for &id in self.session.keys() {
            world.set_member(id, false)?;
        }
        for &(car, fresh) in self.session.values() {
            world.g.write(car + 0x6230, fresh)?;
        }
        world.drivers = self.session;
        // The limiter and opponent view use the active driver's control table.
        world.prepare_governor()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn require_one_fresh_driver_for_each_car() {
        let rolling = Drivers::from([(2, (11, 12)), (5, (21, 22))]);
        assert!(check_pairs(&rolling, &Drivers::from([(2, (11, 13)), (5, (21, 23))])).is_ok());
        assert!(check_pairs(&Drivers::new(), &Drivers::new()).is_err());
        assert!(check_pairs(&rolling, &Drivers::from([(2, (11, 13))])).is_err());
        for pair in [(11, 23), (21, 0), (21, 12), (21, 13), (21, 21), (21, 22)] {
            assert!(check_pairs(&rolling, &Drivers::from([(2, (11, 13)), (5, pair)])).is_err());
        }
    }
}
