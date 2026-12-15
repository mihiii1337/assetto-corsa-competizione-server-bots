//! Flat stadium geometry for the offline race and driving tests.
const RADIUS_M: f64 = 60.0;
const TURN_M: f64 = std::f64::consts::PI * RADIUS_M;
pub const LAP_M: f64 = 2.0 * (600.0 + TURN_M);

/// Start 140 m before the line. Continue 200 m past the second lap.
/// The car crosses the line at the origin in the +X direction.
/// Use +1 for left turns and -1 for right turns.
pub fn course(side: f64) -> Vec<[f64; 2]> {
    course_with_laps(side, 2)
}

/// Use +1 for left turns and -1 for right turns. Include 140 m before
/// the first lap and 200 m after the last lap.
pub fn course_with_laps(side: f64, laps: u32) -> Vec<[f64; 2]> {
    assert!(side.abs() == 1.0);
    let mut points: Vec<_> = (-140..0).map(|x| [f64::from(x), 0.0]).collect();
    // Use one sample interval for the full run so the laps do not repeat vertices.
    let distance = f64::from(laps) * LAP_M + 200.0;
    let steps = distance.ceil() as u32;
    for i in 0..=steps {
        let s = (distance * f64::from(i) / f64::from(steps)) % LAP_M;
        points.push(point(s, side));
    }
    points
}

pub(crate) fn point(s: f64, side: f64) -> [f64; 2] {
    let (x, y) = if s < 260.0 {
        (s, 0.0)
    } else if s < 260.0 + TURN_M {
        let angle = (s - 260.0) / RADIUS_M;
        (
            260.0 + RADIUS_M * angle.sin(),
            RADIUS_M * (1.0 - angle.cos()),
        )
    } else if s < 860.0 + TURN_M {
        (260.0 - (s - 260.0 - TURN_M), 2.0 * RADIUS_M)
    } else if s < 860.0 + 2.0 * TURN_M {
        let angle = (s - 860.0 - TURN_M) / RADIUS_M;
        (
            -340.0 - RADIUS_M * angle.sin(),
            RADIUS_M * (1.0 + angle.cos()),
        )
    } else {
        (s - LAP_M, 0.0)
    };
    [x, side * y]
}

/// Return the distance from the line in this lap and the lateral offset in metres.
/// Positive offset is to the driver's left. Use the exact lines and circles.
pub fn station(x: f64, y: f64, side: f64) -> (f64, f64) {
    assert!(side.abs() == 1.0);
    let dy = side * y - RADIUS_M;
    if x > 260.0 {
        let dx = x - 260.0;
        let s = 260.0 + RADIUS_M * dx.atan2(-dy);
        (s, side * (RADIUS_M - dx.hypot(dy)))
    } else if x < -340.0 {
        let dx = -340.0 - x;
        let s = 860.0 + TURN_M + RADIUS_M * dx.atan2(dy);
        (s, side * (RADIUS_M - dx.hypot(dy)))
    } else if dy > 0.0 {
        (520.0 + TURN_M - x, side * 2.0 * RADIUS_M - y)
    } else {
        (x.rem_euclid(LAP_M), y)
    }
}
