//! Keep a gap when the car in the preceding slot takes a different line.
//! Use the current positions of both cars in the same simulation.
use super::{Peers, Simulator};
use crate::{Guest, Result, INVALID};

struct Motion {
    position: [f64; 3],
    velocity: [f64; 3],
}

impl Motion {
    fn read(g: &Guest, body: u64) -> Result<Self> {
        Ok(Self {
            position: g.read(body + 0x138)?,
            velocity: g.read(body + 0x1d8)?,
        })
    }

    // The first fifth of the demand limits the throttle. The remaining
    // demand increases the brake pressure to a maximum of 14.4 percent.
    fn demand(&self, ahead: &Self) -> f32 {
        let [vx, _, vz] = self.velocity;
        let speed = vx.hypot(vz);
        if !(5.0..=22.).contains(&speed) {
            return 0.;
        }
        let [x, y, z] = self.position;
        let [ox, oy, oz] = ahead.position;
        let [ux, _, uz] = ahead.velocity;
        let (c, s) = (vx / speed, vz / speed);
        let gap = (ox - x) * c + (oz - z) * s;
        let side = (oz - z) * c - (ox - x) * s;
        let along = ux * c + uz * s;
        if !(0.0..=1.5).contains(&(oy - y).abs())
            || !(1.5..9.).contains(&gap)
            || !(0.0..=7.).contains(&side.abs())
            || !(3.0..=22.).contains(&along)
        {
            return 0.;
        }

        // On the last bend the two columns can converge before the
        // longitudinal distance becomes too small. Check the next 0.95 s.
        // Do not slow a parallel column or a car that passes a stopped car.
        let towards = -side.signum() * (uz * c - ux * s);
        if !towards.is_finite() || (side.abs() >= 2.2 && towards <= 0.5) {
            return 0.;
        }
        let lateral = side.abs() - towards.max(0.) * 0.95;
        let forward = gap + (along - speed) * 0.85;
        let entry = ((3.2 - lateral) * 0.8).clamp(0., 1.);
        let close = ((7.0 - forward) * 0.68).clamp(0., 1.);
        (entry * close) as f32
    }
}

// A correction to the schedule can restore a formation mode after green.
// Only a new grid can clear the record of the first green signal.
fn before_green(mode: Option<u8>, green_seen: bool) -> bool {
    !green_seen && matches!(mode, Some(5 | 6))
}

pub(super) fn update(
    w: &Simulator,
    peers: &Peers,
    traffic: &super::super::traffic::Traffic,
    stamp: f64,
    was_active: bool,
) -> Result<bool> {
    let mut limits = [0f32; 25];
    if before_green(w.formation.map(|f| f.mode), w.green_seen) && traffic.active() {
        for p in peers.values() {
            if !(1..=24).contains(&p.id)
                || p.grid.is_none()
                || w.grid_slots.get(&p.id).copied() != p.grid
            {
                continue;
            }
            let Some(other) = p
                .preceding
                .and_then(|id| traffic.recent_body(id, w.tick, stamp))
            else {
                continue;
            };
            let car = w.drivers.get(&p.id).ok_or(INVALID)?.0;
            let wrapper = w.g.read::<u64>(car + 0xf10)?;
            let body = w.g.read::<u64>(wrapper + 8)?;
            let own = Motion::read(&w.g, body)?;
            limits[p.id as usize] = own.demand(&Motion::read(&w.g, other)?);
        }
    }
    // Clear all previous limits on a change of phase, grid or roster.
    let active = limits.iter().any(|&v| v > 0.);
    if active || was_active {
        w.adapters
            .as_ref()
            .ok_or(INVALID)?
            .formation_gap(&w.g, limits)?;
    }
    Ok(active)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keep_the_limit_off_after_a_schedule_correction() {
        for mode in [5, 6] {
            assert!(before_green(Some(mode), false));
            assert!(!before_green(Some(1), true));
            assert!(!before_green(Some(mode), true));
        }
        assert!(!before_green(None, false));
        assert!(!before_green(Some(1), false));
    }

    fn car(x: f64, z: f64, vx: f64, vz: f64) -> Motion {
        Motion {
            position: [x, 0., z],
            velocity: [vx, 0., vz],
        }
    }

    #[test]
    fn limit_the_throttle_before_the_lines_cross() {
        let own = car(0., 0., 10., 0.);
        for side in [-1., 1.] {
            let early = own.demand(&car(6.9, 5.8 * side, 9.2, -3. * side));
            assert!(early > 0. && early < 0.2);
            assert!(own.demand(&car(6., 4. * side, 9., -4. * side)) > 0.8);
            assert_eq!(own.demand(&car(6., 4. * side, 9., 4. * side)), 0.);
        }
        assert_eq!(car(0., 0., 0., 10.).demand(&car(-1., 5., 0., 10.)), 1.);
    }

    #[test]
    fn ignore_other_columns_and_invalid_positions() {
        let own = car(0., 0., 10., 0.);
        for other in [
            car(4., 3., 10., 0.),
            car(-5., 0., 10., 0.),
            car(6., 0., 12., 0.),
            car(4., 0., 0., 0.),
            car(5., 0., -9., 0.),
            car(f64::NAN, 1., 10., 0.),
            car(4., 1., 10., f64::NAN),
            Motion {
                position: [5., 3., 0.],
                ..car(5., 0., 9., 0.)
            },
        ] {
            assert_eq!(own.demand(&other), 0.);
        }
        assert_eq!(car(0., 0., 0., 0.).demand(&car(4., 0., 5., 0.)), 0.);
    }
}
