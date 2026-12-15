//! Validate a standing grid on a flat road before the first motion step.

use crate::{
    contact::resolve,
    dynamics::Vehicle,
    field::Field,
    motion::MotionSink,
    road::{Road, Surface},
};

/// Keep the caller's slot order and poses. All cars must be stationary
/// with all wheel centres on the road and none in the pit lane.
/// The road checks placement only. It does not constrain later motion.
pub fn start_grid(
    road: &Road,
    slots: &[u8],
    cars: Vec<Vehicle>,
) -> Result<(Field, MotionSink), String> {
    let motion = MotionSink::new(slots, &cars)?;
    for (i, (car, sample)) in cars.iter().zip(motion.current()).enumerate() {
        let slot = sample.slot;
        if sample.speed_mps != 0.0 || car.state().yaw_rate_rps != 0.0 {
            return Err(format!("slot {slot} is moving before the start"));
        }
        match road.grid_surface(sample)? {
            Surface::Road => {}
            Surface::Pit => return Err(format!("slot {slot} starts in the pit lane")),
            Surface::Cut => return Err(format!("slot {slot} has a wheel off the road")),
        }
        // Check disposable copies. A rejected grid cannot shift a start.
        for (other, other_slot) in cars[..i].iter().zip(slots) {
            if resolve(&mut car.body(), &mut other.body())?.is_some() {
                return Err(format!("slots {other_slot} and {slot} overlap"));
            }
        }
    }
    Ok((Field::new(cars, vec![])?, motion))
}
