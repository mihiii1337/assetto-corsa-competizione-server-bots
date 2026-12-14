//! Leave the server-assigned pit only when the merge has a clear approach.
//! Keep the driver in the normal garage state while waiting, with no pose edits.
use super::*;
const CHECK_AGAIN: u64 = 40;
const GAP: u64 = 1200;
#[derive(Default)]
pub(super) struct Queue {
    last: Option<u64>,
    pub holds: u64,
}

fn approaching(target: [f64; 3], position: [f64; 3], velocity: [f64; 3]) -> bool {
    let speed2 = velocity.iter().map(|v| v * v).sum::<f64>();
    let gap = std::array::from_fn::<_, 3, _>(|i| target[i] - position[i]);
    let closing = velocity.iter().zip(gap).map(|(v, d)| v * d).sum::<f64>();
    if speed2 < 0.25 {
        return dist(target, position) < 5.5;
    }
    if closing <= 0. {
        return dist(target, position) < 9.;
    }
    let t = (closing / speed2).min(6.5);
    let future = std::array::from_fn(|i| position[i] + velocity[i] * t);
    dist(future, target) < 13.
}
impl Queue {
    pub fn update(
        &mut self,
        w: &mut Simulator,
        peers: &mut Peers,
        traffic: &super::super::traffic::Traffic,
    ) -> io::Result<()> {
        if self.last.is_some_and(|t| w.tick < t + GAP) {
            return Ok(());
        }
        let Some((&n, p)) = peers
            .iter()
            .filter(|(_, p)| p.release.is_some_and(|tick| w.tick >= tick))
            .min_by_key(|(_, p)| p.release)
        else {
            return Ok(());
        };
        let target = w.position(p.id).at("departure location")?;
        let g = &w.g;
        let unsafe_gap = |body: u64| -> io::Result<bool> {
            let position = g
                .read::<[f64; 3]>(body + 0x138)
                .at("pit traffic position")?;
            let velocity = g.read::<[f64; 3]>(body + 0x1d8).at("pit traffic speed")?;
            Ok(approaching(target, position, velocity))
        };
        let mut blocked = false;
        // Our field is already staggered. Keep its fixed order instead of
        // repeatedly postponing the next driver behind a later departure.
        // Independent players have no release timer, so yield to their approach.
        for body in traffic.bodies() {
            if unsafe_gap(body)? {
                blocked = true;
                break;
            }
        }
        let p = peers.get_mut(&n).unwrap();
        if blocked {
            p.release = Some(w.tick + CHECK_AGAIN);
            self.holds += 1;
        } else {
            w.depart(p.id).at("box release")?;
            p.release = None;
            self.last = Some(w.tick);
        }
        Ok(())
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn waits_for_closing_traffic_and_releases_after_it_passes() {
        assert!(approaching([0.; 3], [6., 0., 74.], [0., 0., -13.]));
        assert!(!approaching([0.; 3], [6., 0., -20.], [0., 0., -13.]));
        assert!(!approaching([0.; 3], [26., 0., 75.], [0., 0., -13.]));
        assert!(approaching([0.; 3], [3., 0., 0.], [0.; 3]));
        assert!(!approaching([0.; 3], [7., 0., 0.], [0.; 3]));
    }
}
