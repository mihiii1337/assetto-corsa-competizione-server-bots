//! Drive the existing starter from the simulation clock, only for released cars.
use super::*;
use crate::schedule::Session;

#[derive(Default)]
pub(super) struct Monitor {
    pub starters: Starters,
    pub errors: u64,
    sessions: BTreeMap<u16, (Instant, u64)>,
    next_tick: u64,
}

fn eligible(session: &Session, now: f64, released: bool, grid: bool) -> bool {
    released
        && session.initialized != 0
        && session.finished == 0
        && session.accepts(now, None, session.schedule.kind == 10 && grid)
}

// The motion report can show 1 rpm for an engine at rest. The report
// only selects candidates. Watch checks the actual shaft speed.
pub(super) fn low_rpm(packet: &[u8; 68]) -> bool {
    u16::from_le_bytes([packet[52], packet[53]]) <= 20
}

fn rolling_check(session: &Session, grid: bool, now: f64, low: bool) -> bool {
    low && grid
        && session.schedule.kind == 10
        && crate::schedule::relative(now, session.schedule.bounds[4]) < 0.
}

impl Monitor {
    pub fn due(&mut self, tick: u64, debt: f64) -> bool {
        if tick < self.next_tick || debt > 8. {
            return false;
        }
        self.next_tick = tick + 400;
        true
    }
    pub fn observe(&mut self, w: &Simulator, peers: &Peers, now: f64, wall: Instant) {
        self.sessions.retain(|n, _| peers.contains_key(n));
        let candidates: Vec<_> = peers
            .iter()
            .filter_map(|(&n, p)| {
                let grid = w.grid_slots.contains_key(&p.id);
                let rolling = rolling_check(
                    &p.session,
                    grid,
                    now,
                    self.starters.track_engine(n, p.low_rpm),
                );
                if !rolling && !stationary(p.stopped_since, wall) {
                    return None;
                }
                if !eligible(&p.session, now, p.release.is_none(), grid) {
                    return None;
                }
                Some((n, p.id, p.connected, p.session.epoch, rolling))
            })
            .collect();
        self.check(w, candidates.into_iter());
    }
    #[cfg(test)]
    pub(super) fn sample(
        &mut self,
        w: &Simulator,
        candidates: impl Iterator<Item = (u16, i32, Instant, u64)>,
    ) {
        self.check(
            w,
            candidates.map(|(n, id, connected, epoch)| (n, id, connected, epoch, false)),
        );
    }
    pub(super) fn check(
        &mut self,
        w: &Simulator,
        candidates: impl Iterator<Item = (u16, i32, Instant, u64, bool)>,
    ) {
        let mut rolling = std::collections::BTreeSet::new();
        let mut cars = Vec::new();
        for (n, id, connected, epoch, coasting) in candidates {
            if w.parked.contains(&id) || !w.members.as_ref().is_some_and(|m| m.active(id)) {
                continue;
            }
            let key = (connected, epoch);
            if self.sessions.insert(n, key) != Some(key) {
                self.starters.forget(n);
            }
            match w
                .drivers
                .get(&id)
                .and_then(|&(car, _)| Car::owned(&w.g, n, car).ok())
            {
                Some(car) => {
                    if coasting {
                        rolling.insert(n.into());
                    }
                    cars.push(car);
                }
                None => self.errors += 1,
            }
        }
        // A bad optional read must never disconnect the field.
        if self
            .starters
            .update_with_rolling(&w.g, w.tick as f64 * 2.5, &cars, &rolling)
            .is_err()
        {
            self.errors += 1;
            for n in self.sessions.keys() {
                self.starters.forget(*n);
            }
        }
    }
}

fn stationary(since: Option<Instant>, now: Instant) -> bool {
    since.is_some_and(|t| now.saturating_duration_since(t) >= Duration::from_millis(500))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::schedule::Schedule;
    #[test]
    fn check_the_motion_hint_only_during_a_grid_race() {
        let mut p = [0; 68];
        for n in [0_u16, 1, 20, 21, 256, 7500] {
            p[52..54].copy_from_slice(&n.to_le_bytes());
            assert_eq!(low_rpm(&p), n <= 20);
        }
        let mut session = Session::default();
        for kind in [0, 4, 10] {
            session.update(Schedule {
                kind,
                index: 1,
                present: 0x7f,
                bounds: [0., 1000., 2000., 4000., 10000., 12000., 13000.],
            });
            for now in [3500., 4000., 8000., 10000., 11000.] {
                for grid in [false, true] {
                    for low in [false, true] {
                        assert_eq!(
                            eligible(&session, now, true, grid)
                                && rolling_check(&session, grid, now, low),
                            grid && low && kind == 10 && (4000.0..10000.0).contains(&now)
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn skips_moving_cars_and_defers_when_busy() {
        let now = Instant::now();
        assert!(!stationary(None, now));
        assert!(!stationary(Some(now), now + Duration::from_millis(499)));
        assert!(stationary(Some(now), now + Duration::from_millis(500)));
        let mut m = Monitor::default();
        assert!(m.due(0, 1.));
        for tick in 1..400 {
            assert!(!m.due(tick, 1.));
        }
        assert!(!m.due(400, 10.));
        assert!(m.due(401, 1.));
        assert!(!m.due(402, 1.));
    }
    #[test]
    fn only_active_sessions_and_released_owned_cars() {
        let mut session = Session::default();
        assert!(!eligible(&session, 5000., true, true));
        for kind in [0, 4, 10] {
            session.update(Schedule {
                kind,
                index: 1,
                present: 0x7f,
                bounds: [0., 1000., 2000., 4000., 10000., 12000., 13000.],
            });
            assert!(!eligible(&session, 3500., true, true));
            assert!(!eligible(&session, 5000., false, true));
            assert_eq!(eligible(&session, 5000., true, false), kind != 10);
            assert!(eligible(&session, 5000., true, true));
            assert!(!eligible(&session, 12000., true, true));
            session.reset(true);
            assert!(!eligible(&session, 5000., true, true));
        }
    }
}
