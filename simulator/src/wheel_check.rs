//! Check free rolling from the two measured poses and the applied steering.
//! This check uses the positions in world coordinates for each wheel.
use server_bots_sim::{
    dynamics::{MAX_STEER_RAD, WHEEL_RADIUS},
    motion::Sample,
};

pub fn free_roll(last: &Sample, car: &Sample, steer: f64) -> bool {
    let from = last.wheel_centers();
    let to = car.wheel_centers();
    let (a, b) = last.yaw_rad.sin_cos();
    let (c, d) = car.yaw_rad.sin_cos();
    let heading = (a + c).atan2(b + d);
    let front = (heading + steer.clamp(-1., 1.) * MAX_STEER_RAD).sin_cos();
    let rear = heading.sin_cos();
    (0..4).all(|i| {
        let (sin, cos) = if i < 2 { front } else { rear };
        let distance = (to[i][0] - from[i][0]) * cos + (to[i][1] - from[i][1]) * sin;
        let rolled = (car.wheel_rad[i] - last.wheel_rad[i]) * WHEEL_RADIUS;
        (rolled - distance).abs() < 1e-8
    })
}

pub fn forward(last: &Sample, car: &Sample, steer: f64, moving: bool) -> bool {
    free_roll(last, car, steer)
        && (0..4).all(|i| {
            let angle = car.wheel_rad[i] - last.wheel_rad[i];
            if moving {
                angle > 0.
            } else {
                angle >= 0.
            }
        })
}
