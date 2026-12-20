//! Accept one change between two batches. Only the new connection
//! waits for its welcome message, UDP heartbeat and session clock.
use super::{Active, Outside, Peer, PrivateSession, Run};
use serde_json::Value;
use std::{
    io,
    sync::{
        atomic::{AtomicBool, Ordering},
        mpsc::Receiver,
    },
    thread::{self, Scope, ScopedJoinHandle},
    time::{Duration, Instant},
};

/// Use the epoch and assigned race number from the displayed report.
#[derive(Clone, Copy)]
pub enum RosterChange {
    Add { epoch: u64 },
    Remove { epoch: u64, number: u16 },
}

pub(super) struct Roster<'a, 'env> {
    scope: &'a Scope<'a, 'env>,
    config: &'env PrivateSession,
    stop: &'env AtomicBool,
    changes: &'env Receiver<RosterChange>,
    pending: Option<(u64, ScopedJoinHandle<'a, io::Result<Peer>>)>,
    group: u64,
    origin: Instant,
    revision: u64,
    result: Result<String, String>,
}

impl<'a, 'env> Roster<'a, 'env> {
    pub fn new(
        scope: &'a Scope<'a, 'env>,
        config: &'env PrivateSession,
        stop: &'env AtomicBool,
        changes: &'env Receiver<RosterChange>,
        group: u64,
        origin: Instant,
    ) -> Self {
        Self {
            scope,
            config,
            stop,
            changes,
            pending: None,
            group,
            origin,
            revision: 0,
            result: Ok(String::new()),
        }
    }

    pub fn status(&self, row: &mut Value) {
        row["rosterRevision"] = self.revision.into();
        row["rosterError"] = self.result.is_err().into();
        row["rosterMessage"] = match &self.result {
            Ok(s) | Err(s) => s.as_str().into(),
        };
    }

    pub fn poll(
        &mut self,
        state: &Run,
        active: &mut Active<'_>,
        peers: &mut Vec<Peer>,
        outside: &mut Outside,
    ) -> bool {
        let (change, ready) = match self.pending.take() {
            Some((epoch, task)) if task.is_finished() => {
                (RosterChange::Add { epoch }, Some(task.join()))
            }
            Some(task) => {
                self.pending = Some(task);
                return false;
            }
            None => {
                let Ok(request) = self.changes.try_recv() else {
                    return false;
                };
                (request, None)
            }
        };
        self.result = match self.apply(change, ready, state, active, peers) {
            Ok(None) => return false,
            Ok(Some(message)) => {
                outside.set_local(peers.iter().map(|p| p.car.local_car()).collect());
                Ok(message)
            }
            Err(message) => Err(message),
        };
        self.revision += 1;
        true
    }

    fn apply(
        &mut self,
        request: RosterChange,
        ready: Option<thread::Result<io::Result<Peer>>>,
        state: &Run,
        active: &mut Active<'_>,
        peers: &mut Vec<Peer>,
    ) -> Result<Option<String>, String> {
        let epoch = match request {
            RosterChange::Add { epoch } | RosterChange::Remove { epoch, .. } => epoch,
        };
        let pits = active.pits()?;
        if epoch != state.epoch
            || state.finished
            || pits.phase() != "open"
            || peers
                .iter()
                .any(|p| !same_session(p, state.index, state.kind))
        {
            return Err("The session changed. Check the driver list.".into());
        }
        if let Some(limit) = &pits.session.closing {
            limit.check_roster(state.tick)?;
        }
        if let Some(task) = ready {
            let mut peer = task
                .map_err(|_| "The connection task stopped.")?
                .map_err(|e| e.to_string())?;
            peer.poll(false, self.origin, None)
                .map_err(|e| e.to_string())?;
            if peer.plan != peers[0].plan || !same_session(&peer, state.index, state.kind) {
                return Err("The server changed the start zone or session.".into());
            }
            let entry = peer.car.pit_entry();
            pits.join(epoch, entry)?;
            peers.push(peer);
            return Ok(Some(format!(
                "Added car #{} in pit box {}.",
                entry.number, entry.slot
            )));
        }
        if let RosterChange::Remove { number, .. } = request {
            if peers.len() == 1 {
                return Err("Use Stop bots to remove the last car.".into());
            }
            let i = peers
                .iter()
                .position(|p| p.car.number == number)
                .ok_or("Unknown car number.")?;
            pits.leave(epoch, number)?;
            peers.remove(i);
            return Ok(Some(format!("Removed car #{number}.")));
        }

        let n = (101..=124)
            .find(|&n| peers.iter().all(|p| p.requested != n))
            .ok_or("The field has 24 cars.")?;
        let previous: Vec<_> = peers.iter().map(|p| p.car).collect();
        let (config, stop, origin, group) = (self.config, self.stop, self.origin, self.group);
        let (index, kind) = (state.index, state.kind);
        let lap = pits.course.length_m();
        let task = thread::Builder::new()
            .name("pit-join".into())
            .spawn_scoped(self.scope, move || {
                let mut peer = Peer::open(config, n, lap, group, previous.into_iter(), stop)?;
                let start = Instant::now();
                let mut ping = start;
                while !stop.load(Ordering::Relaxed) && start.elapsed() < Duration::from_secs(12) {
                    let heartbeat = Instant::now() >= ping;
                    let online = peer.poll(heartbeat, origin, None)?;
                    if heartbeat {
                        ping = Instant::now() + Duration::from_secs(1);
                    }
                    if peer.grid.is_some()
                        || peer.schedule.is_some() && !same_session(&peer, index, kind)
                    {
                        return Err(io::Error::other(
                            "The session changed during the connection.",
                        ));
                    }
                    if online && peer.schedule.is_some() {
                        return Ok(peer);
                    }
                    thread::sleep(Duration::from_millis(10));
                }
                Err(io::Error::other(
                    "No clock or UDP heartbeat for the new car.",
                ))
            })
            .map_err(|e| e.to_string())?;
        self.pending = Some((epoch, task));
        Ok(None)
    }
}

fn same_session(peer: &Peer, index: u8, kind: u8) -> bool {
    peer.grid.is_none()
        && peer
            .schedule
            .as_ref()
            .is_some_and(|(c, _)| c.index == index && c.kind == kind && c.present == 63)
}

#[cfg(test)]
mod trials;
