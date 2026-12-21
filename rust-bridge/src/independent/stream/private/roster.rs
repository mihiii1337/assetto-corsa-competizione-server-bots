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
    last_loss: String,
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
            last_loss: String::new(),
        }
    }

    pub fn status(&self, row: &mut Value) {
        if !self.last_loss.is_empty() {
            row["lastDisconnect"] = self.last_loss.as_str().into();
        }
        row["rosterRevision"] = self.revision.into();
        row["rosterError"] = self.result.is_err().into();
        row["rosterMessage"] = match &self.result {
            Ok(s) | Err(s) => s.as_str().into(),
        };
    }

    /// A lost connection does not acknowledge a pending operator request.
    /// Retire a racing car only between green and the flag. A manual
    /// request cannot change the race grid.
    pub fn disconnect(
        &mut self,
        state: &Run,
        active: &mut Active<'_>,
        peers: &mut Vec<Peer>,
        outside: &mut Outside,
        lost: Vec<(usize, io::Error)>,
    ) -> io::Result<()> {
        if !can_change(state, active, peers) && !can_retire(state, active, peers) {
            return Err(lost.into_iter().next().unwrap().1);
        }
        // Keep the list readable for a group loss. Show one sample with its car number.
        let detail = lost
            .iter()
            .find_map(|(_, e)| super::peer::timeout_report(e))
            .map(str::to_owned);
        let mut messages = Vec::new();
        for (i, error) in lost.into_iter().rev() {
            let number = peers[i].car.number;
            match active {
                Active::Pits(_, pits) => pits.leave(state.epoch, number),
                Active::Race(race) => race.retire(state.epoch, number),
            }
            .map_err(io::Error::other)?;
            peers.remove(i);
            let reason = if error.kind() == io::ErrorKind::TimedOut {
                "connection timeout"
            } else {
                "connection closed"
            };
            messages.push(format!("#{number} ({reason})"));
        }
        outside.set_local(peers.iter().map(|p| p.car.local_car()).collect());
        self.last_loss = format!(
            "Last disconnect at step {}: {}.",
            state.tick,
            messages.join(", ")
        );
        if let Some(detail) = detail {
            self.last_loss.push(' ');
            self.last_loss.push_str(&detail);
        }
        Ok(())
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
        if epoch != state.epoch || !can_change(state, active, peers) {
            return Err("The session changed. Check the driver list.".into());
        }
        let pits = active.pits()?;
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

fn can_retire(state: &Run, active: &Active<'_>, peers: &[Peer]) -> bool {
    let Active::Race(race) = active else {
        return false;
    };
    !state.finished
        && state.kind == 10
        && state.seen == 63
        && state.grid.is_some()
        && race.phase() == super::Phase::Green
        && race
            .session
            .closing
            .as_ref()
            .is_some_and(|limit| limit.check_roster(state.tick).is_ok())
        && peers.iter().all(|peer| {
            !peer.pit_ended
                && peer.grid == state.grid
                && peer.schedule.as_ref().is_some_and(|(c, _)| {
                    c.index == state.index && c.kind == state.kind && c.present == state.seen
                })
        })
}

fn can_change(state: &Run, active: &Active<'_>, peers: &[Peer]) -> bool {
    let Active::Pits(_, pits) = active else {
        return false;
    };
    !state.finished
        && matches!(state.kind, 0 | 4)
        && pits.phase() == "open"
        && pits
            .session
            .closing
            .as_ref()
            .is_none_or(|limit| limit.check_roster(state.tick).is_ok())
        && peers
            .iter()
            .all(|p| same_session(p, state.index, state.kind))
}

fn same_session(peer: &Peer, index: u8, kind: u8) -> bool {
    !peer.pit_ended
        && peer.grid.is_none()
        && peer
            .schedule
            .as_ref()
            .is_some_and(|(c, _)| c.index == index && c.kind == kind && c.present == 63)
}

#[cfg(test)]
mod trials;
