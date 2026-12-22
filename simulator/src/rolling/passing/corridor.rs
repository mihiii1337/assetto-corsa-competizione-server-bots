//! A gentle bend can have several metres of drift from the initial
//! tangent. Measure both lanes at the same distance along the road.
use super::{progress, Body, Frame, Rival, Road, RollingField};

pub(super) struct Projection {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
}

impl Frame {
    pub(super) fn project(&self, f: &RollingField, i: usize, center: [f64; 2]) -> Projection {
        let (x, y) = self.relative(center);
        let tangent = Projection {
            x,
            y,
            yaw: self.yaw,
        };
        // Restrict the search to this branch of the road. A car in
        // another turn can be close in the horizontal plane.
        if y.abs() > 12. + 0.15 * x.abs() {
            return tangent;
        }
        let pos = &f.positions[i];
        let lane = &f.lanes[pos.lane];
        let end = lane.path.last().unwrap().s;
        let mut s = pos.s + x;
        for _ in 0..3 {
            if !(0.0..=end).contains(&s) {
                return tangent;
            }
            let at = Self::at_station(f, i, s);
            if (at.yaw - self.yaw).cos() < 0.3_f64.cos() {
                return tangent;
            }
            let (along, side) = at.relative(center);
            s += along;
            if along.abs() < 0.05 {
                return Projection {
                    x: s - pos.s,
                    y: side,
                    yaw: at.yaw,
                };
            }
        }
        tangent
    }
}

fn lane_point(f: &RollingField, lane: usize, s: f64) -> [f64; 2] {
    let lane = &f.lanes[lane];
    lane.line.point(lane.distance(s))
}

pub(super) fn blend(f: &RollingField, i: usize, delta: f64, fraction: f64) -> [f64; 2] {
    let pos = &f.positions[i];
    let s = pos.s + delta;
    let a = lane_point(f, pos.lane, s);
    let b = lane_point(f, 1 - pos.lane, s);
    [
        a[0] + (b[0] - a[0]) * fraction,
        a[1] + (b[1] - a[1]) * fraction,
    ]
}

// A car can go straight through a bend and cross the planned path.
// At each metre of the change, find the time interval in which the
// approaching car can overlap the driver along the initial heading.
// Check lateral clearance over that entire interval.
pub(super) fn crosses_change(
    f: &RollingField,
    i: usize,
    frame: &Frame,
    other: &Body,
    distance: f64,
    horizon: f64,
) -> bool {
    let (x, y) = frame.relative(other.center);
    let [vx, vy] = other.velocity;
    let along = vx * frame.cos + vy * frame.sin;
    let across = vy * frame.cos - vx * frame.sin;
    let (sin, cos) = (other.yaw - frame.yaw).sin_cos();
    // Include half a metre between samples and the heading change
    // of the driver as it moves across both lanes.
    let length = 3.1 + other.half_length * cos.abs() + other.half_width * sin.abs();
    let width = 1.9 + other.half_width * cos.abs() + other.half_length * sin.abs();
    if x < 0. {
        if along <= 0. || x + horizon * along + length < distance {
            return false;
        }
    } else {
        if along >= 0. {
            return false;
        }
        // A straight approach can cross an S-bend between two
        // parallel sections. Check the destination lane throughout
        // the planned pass, even after the first change ends.
        let reach = super::passing_distance(distance, 70.).min(x + length);
        for k in (0..=reach.ceil() as u32).step_by(2) {
            let (px, py) = frame.relative(blend(f, i, f64::from(k), 1.));
            let middle = (px - x) / along;
            let half = (length + 1.) / -along;
            let enter = (middle - half).max(0.);
            let leave = middle + half;
            let a = y + enter * across;
            let b = y + leave * across;
            if enter <= leave && a.min(b) <= py + width && a.max(b) >= py - width {
                return true;
            }
        }
        if x + horizon * along - length > distance {
            return false;
        }
    }
    (0..=distance.ceil() as u32).any(|step| {
        let d = f64::from(step).min(distance);
        let (px, py) = frame.relative(blend(f, i, d, progress(d / distance)));
        let middle = (px - x) / along;
        let half = length / along.abs();
        let enter = (middle - half).max(d / super::CRUISE);
        let leave = (middle + half).min(horizon * d / distance);
        if enter > leave {
            return false;
        }
        let a = y + enter * across;
        let b = y + leave * across;
        if a.min(b) > py + width || a.max(b) < py - width {
            return false;
        }
        if x < 0. {
            // Do not trap the driver in front of a faster car in
            // its own lane. Allow the move away only if that car
            // stays in the original lane throughout this interval.
            let (_, original) = frame.relative(blend(f, i, d, 0.));
            let moving_away = |side: f64| {
                (side - original).abs() < 1. && (side - py).abs() >= (side - original).abs()
            };
            if moving_away(a) && moving_away(b) {
                return false;
            }
        }
        true
    })
}

pub(super) fn room(
    f: &RollingField,
    i: usize,
    frame: &Frame,
    road: &Road,
    distance: f64,
    rival: Rival,
) -> bool {
    if matches!(rival, Rival::Local { .. }) {
        return super::straight(f, i, frame, road, distance);
    }
    let pos = &f.positions[i];
    let sample = f.samples()[i];
    if (sample.yaw_rad - frame.yaw).cos() < 0.999
        || frame.relative(sample.center).1.abs() > 0.3
        || pos.s < 2.
        || pos.s + distance + 4. > f.lanes[pos.lane].path.last().unwrap().s
    {
        return false;
    }

    // Check a disk every 2 m along the road. Limit the total change
    // of direction and also the change over each 10 m window. The
    // latter excludes a tight turn followed by a turn the other way.
    let mut headings = [0.; 5];
    for (index, k) in (-2..=distance.ceil() as i32 + 4).step_by(2).enumerate() {
        let d = f64::from(k);
        let at = Frame::at_station(f, i, pos.s + d);
        let j = index % headings.len();
        if (at.yaw - frame.yaw).cos() < 0.10_f64.cos()
            || (index >= headings.len() && (at.yaw - headings[j]).cos() < 0.02_f64.cos())
            || !road.clear_disk(blend(f, i, d, 0.5), 3.4)
        {
            return false;
        }
        headings[j] = at.yaw;
    }
    true
}
