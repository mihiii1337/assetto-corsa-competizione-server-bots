//! Frictionless, discrete contact between two planar rectangles. SI units.
//! The field can solve several contacts together. No sweep between samples.

type Vec2 = [f64; 2];

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Body {
    pub center: [f64; 2],
    pub velocity: [f64; 2],
    /// Radians counterclockwise from +X.
    pub yaw: f64,
    /// Radians per second.
    pub yaw_rate: f64,
    pub half_length: f64,
    pub half_width: f64,
    /// Set both inverse properties to zero for an immovable obstacle.
    pub inv_mass: f64,
    pub inv_inertia: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Contact {
    /// World point before correcting overlap.
    pub point: [f64; 2],
    /// Unit normal from A towards B.
    pub normal: [f64; 2],
    /// Initial overlap in metres.
    pub penetration: f64,
    /// Normal impulse magnitude in N·s.
    pub impulse: f64,
}

fn dot(a: Vec2, b: Vec2) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

fn along(p: Vec2, v: Vec2, scale: f64) -> Vec2 {
    [p[0] + v[0] * scale, p[1] + v[1] * scale]
}

fn negate(v: Vec2) -> Vec2 {
    [-v[0], -v[1]]
}

struct Rect {
    axes: [Vec2; 2],
    half: [f64; 2],
}

impl Body {
    // Distance from the centre to the farthest corner along the road.
    pub(crate) fn extent_along(&self, heading: f64) -> f64 {
        let (sin, cos) = (self.yaw - heading).sin_cos();
        self.half_length * cos.abs() + self.half_width * sin.abs()
    }

    pub(crate) fn valid(&self) -> bool {
        self.center
            .into_iter()
            .chain(self.velocity)
            .chain([
                self.yaw,
                self.yaw_rate,
                self.half_length,
                self.half_width,
                self.inv_mass,
                self.inv_inertia,
            ])
            .all(f64::is_finite)
            && self.half_length > 0.0
            && self.half_width > 0.0
            && self.inv_mass >= 0.0
            && self.inv_inertia >= 0.0
            && (self.inv_mass != 0.0 || self.inv_inertia == 0.0)
    }
}

impl Rect {
    fn new(body: &Body) -> Result<Self, String> {
        if !body.valid() {
            return Err("invalid contact body".into());
        }
        let (s, c) = body.yaw.sin_cos();
        Ok(Self {
            axes: [[c, s], [-s, c]],
            half: [body.half_length, body.half_width],
        })
    }

    fn radius(&self, n: Vec2) -> f64 {
        self.half[0] * dot(self.axes[0], n).abs() + self.half[1] * dot(self.axes[1], n).abs()
    }

    // Clip one convex polygon against all four planes of the other
    // rectangle. This counts every edge of the overlap exactly once,
    // including edges shared by cars with opposite headings.
    fn contact_point(&self, other: &Self, delta: Vec2) -> Result<Vec2, String> {
        let corner = |x, y| {
            let base = along([0.0; 2], self.axes[0], x * self.half[0]);
            along(base, self.axes[1], y * self.half[1])
        };
        // Each plane adds at most one vertex to a convex polygon.
        let mut vertices = [[0.0; 2]; 8];
        let mut clipped = [[0.0; 2]; 8];
        vertices[..4].copy_from_slice(&[
            corner(-1.0, -1.0),
            corner(1.0, -1.0),
            corner(1.0, 1.0),
            corner(-1.0, 1.0),
        ]);
        let mut count = 4;
        for (axis, extent) in other.axes.into_iter().zip(other.half) {
            for sign in [-1.0, 1.0] {
                let distance = |p| extent - sign * dot(axis, along(p, delta, -1.0));
                let input = &vertices[..count];
                let mut previous = input[count - 1];
                let mut start = distance(previous);
                count = 0;
                let mut append = |p| -> Result<(), String> {
                    *clipped.get_mut(count).ok_or("invalid contact polygon")? = p;
                    count += 1;
                    Ok(())
                };
                for &current in input {
                    let end = distance(current);
                    // Keep a vertex on the plane just once.
                    if (start < 0.0 && end > 0.0) || (start > 0.0 && end < 0.0) {
                        let t = start / (start - end);
                        append(along(previous, along(current, previous, -1.0), t))?;
                    }
                    if end >= 0.0 {
                        append(current)?;
                    }
                    previous = current;
                    start = end;
                }
                if count == 0 {
                    return Err("unrepresentable contact polygon".into());
                }
                std::mem::swap(&mut clipped, &mut vertices);
            }
        }

        // Weight each midpoint by its edge length. This also works for
        // thin overlaps where the area is close to zero.
        let mut sum = [0.0; 2];
        let mut length = 0.0;
        let mut previous = vertices[count - 1];
        for &p in &vertices[..count] {
            let edge = along(p, previous, -1.0);
            let weight = edge[0].hypot(edge[1]);
            sum = along(sum, along(previous, edge, 0.5), weight);
            length += weight;
            previous = p;
        }
        if length <= 0.0 || !length.is_finite() {
            return Err("unrepresentable contact perimeter".into());
        }
        Ok(along([0.0; 2], sum, length.recip()))
    }
}

/// Resolve a positive overlap. A gap, exact touch or two fixed bodies produce
/// no contact. Separating bodies only receive geometric correction.
pub fn resolve(a: &mut Body, b: &mut Body) -> Result<Option<Contact>, String> {
    let Some(mut pair) = Constraint::new(a, b)? else {
        return Ok(None);
    };
    let (mut first, mut second) = (*a, *b);
    pair.separate(&mut first, &mut second)?;
    pair.impulse(&mut first, &mut second)?;
    (*a, *b) = (first, second);
    Ok(Some(pair.contact))
}

// Keep one contact plane per pair during this step. Measure restitution
// before the first impulse. A push from a neighbour must not add a bounce.
pub(crate) struct Constraint {
    pub(crate) contact: Contact,
    delta: Vec2,
    correction: f64,
    ma: f64,
    mb: f64,
    effective: f64,
    target: f64,
}

impl Constraint {
    // A correction on one plane can leave a gap on another plane.
    // Include exact touch and allow for the position solver tolerance.
    pub(crate) fn still_touching(a: &Body, b: &Body) -> Result<bool, String> {
        let ra = Rect::new(a)?;
        let rb = Rect::new(b)?;
        let delta = along(b.center, a.center, -1.);
        for axis in ra.axes.into_iter().chain(rb.axes) {
            let gap = dot(delta, axis).abs() - (ra.radius(axis) + rb.radius(axis));
            if !gap.is_finite() {
                return Err("unrepresentable contact gap".into());
            }
            if gap > 1e-9 {
                return Ok(false);
            }
        }
        Ok(true)
    }

    pub(crate) fn new(a: &Body, b: &Body) -> Result<Option<Self>, String> {
        let ra = Rect::new(a)?;
        let rb = Rect::new(b)?;
        let inv_mass = a.inv_mass + b.inv_mass;
        if inv_mass == 0.0 {
            return Ok(None);
        }
        let delta = along(b.center, a.center, -1.0);
        let magnitude = a
            .center
            .into_iter()
            .chain(b.center)
            .map(f64::abs)
            .fold(0.0, f64::max);
        let mut depth = f64::INFINITY;
        let mut n = [0.0; 2];
        for axis in ra.axes.into_iter().chain(rb.axes) {
            let span = ra.radius(axis) + rb.radius(axis);
            let offset = dot(delta, axis);
            let overlap = span - offset.abs();
            if !overlap.is_finite() {
                return Err("unrepresentable rectangle projection".into());
            }
            if overlap <= 8.0 * f64::EPSILON * span.max(magnitude) {
                return Ok(None);
            }
            if overlap < depth {
                depth = overlap;
                n = if offset < 0.0 { negate(axis) } else { axis };
            }
        }
        let pa = ra.contact_point(&rb, delta)?;
        let pb = along(pa, delta, -1.0);
        let point = along(a.center, pa, 1.0);
        // Each signed arm is r × n. It contributes to both the speed at the
        // contact point and the effective inverse mass along the normal.
        let arm = |p: Vec2| p[0] * n[1] - p[1] * n[0];
        let (ma, mb) = (arm(pa), arm(pb));
        let relative =
            dot(along(b.velocity, a.velocity, -1.0), n) + mb * b.yaw_rate - ma * a.yaw_rate;
        let effective = inv_mass + ma * ma * a.inv_inertia + mb * mb * b.inv_inertia;
        if !effective.is_finite() || !relative.is_finite() || !point.into_iter().all(f64::is_finite)
        {
            return Err("unrepresentable contact".into());
        }
        // Suppress bounce on slow contact. Retain 10% of closing speed otherwise.
        let target = if relative < -0.5 {
            -relative * 0.10
        } else {
            0.0
        };
        Ok(Some(Self {
            contact: Contact {
                point,
                normal: n,
                penetration: depth,
                impulse: 0.,
            },
            delta,
            correction: 0.,
            ma,
            mb,
            effective,
            target,
        }))
    }

    // Project the total correction onto the positive half-line. A later
    // constraint can reduce an earlier correction but cannot pull cars together.
    pub(crate) fn separate(&mut self, a: &mut Body, b: &mut Body) -> Result<f64, String> {
        let n = self.contact.normal;
        let travel = along(along(b.center, a.center, -1.), self.delta, -1.);
        let error = self.contact.penetration - dot(travel, n);
        let change = error.max(-self.correction);
        let mass = a.inv_mass + b.inv_mass;
        a.center = along(a.center, n, -change * (a.inv_mass / mass));
        b.center = along(b.center, n, change * (b.inv_mass / mass));
        self.correction += change;
        if !error.is_finite() || !self.correction.is_finite() || !a.valid() || !b.valid() {
            return Err("unrepresentable overlap correction".into());
        }
        Ok(change.abs())
    }

    // Apply only the change to the cumulative impulse at this contact.
    pub(crate) fn impulse(&mut self, a: &mut Body, b: &mut Body) -> Result<f64, String> {
        let n = self.contact.normal;
        let speed = dot(along(b.velocity, a.velocity, -1.), n) + self.mb * b.yaw_rate
            - self.ma * a.yaw_rate;
        let error = self.target - speed;
        let change = (error / self.effective).max(-self.contact.impulse);
        a.velocity = along(a.velocity, n, -change * a.inv_mass);
        b.velocity = along(b.velocity, n, change * b.inv_mass);
        a.yaw_rate -= change * self.ma * a.inv_inertia;
        b.yaw_rate += change * self.mb * b.inv_inertia;
        self.contact.impulse += change;
        if !error.is_finite() || !self.contact.impulse.is_finite() || !a.valid() || !b.valid() {
            return Err("unrepresentable contact response".into());
        }
        Ok(change.abs() * self.effective)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_4};

    fn body(x: f64, y: f64) -> Body {
        Body {
            center: [x, y],
            velocity: [0.0; 2],
            yaw: 0.0,
            yaw_rate: 0.0,
            half_length: 2.0,
            half_width: 1.0,
            inv_mass: 1.0,
            inv_inertia: 0.6,
        }
    }

    fn close(actual: f64, expected: f64) {
        assert!((actual - expected).abs() < 1e-10, "{actual} vs {expected}");
    }

    #[test]
    fn rotated_near_miss_and_exact_touch_are_unchanged() {
        let mut a = body(0.0, 0.0);
        a.velocity = [10.0, 0.0];
        let mut tilted = body(2.3, -2.3);
        tilted.yaw = FRAC_PI_4; // Only a face of B separates the rectangles.
        for mut b in [tilted, body(4.0, 0.0), body(0.0, 2.000001)] {
            let old = (a, b);
            assert_eq!(resolve(&mut a, &mut b).unwrap(), None);
            assert_eq!((a, b), old);
        }
    }

    #[test]
    fn centered_impact_conserves_momentum_without_spin() {
        let mut a = body(0.0, 0.0);
        let mut b = body(3.9, 0.0);
        a.velocity[0] = 10.0;
        b.inv_mass = 0.5;
        let hit = resolve(&mut a, &mut b).unwrap().unwrap();
        close(hit.point[0], 1.95);
        close(hit.point[1], 0.0);
        close(hit.penetration, 0.1);
        close(a.velocity[0] + 2.0 * b.velocity[0], 10.0);
        close(b.velocity[0] - a.velocity[0], 1.0);
        close(a.yaw_rate.abs() + b.yaw_rate.abs(), 0.0);
        close(b.center[0] - a.center[0], 4.0);
        assert!(resolve(&mut a, &mut b).unwrap().is_none());
    }

    #[test]
    fn glancing_impact_preserves_tangential_velocity_and_angular_momentum() {
        let mut a = body(0.0, 0.0);
        let mut b = body(3.9, 1.8);
        a.velocity = [5.0, 7.0];
        b.velocity[1] = 7.0;
        let hit = resolve(&mut a, &mut b).unwrap().unwrap();
        close(hit.point[1], 0.9);
        assert!(a.yaw_rate > 0.0 && b.yaw_rate > 0.0);
        close(a.velocity[1], 7.0);
        close(b.velocity[1], 7.0);
        close(
            a.yaw_rate / a.inv_inertia + b.yaw_rate / b.inv_inertia,
            1.8 * hit.impulse,
        );
        let opening = b.velocity[0] - a.velocity[0] + 0.9 * (a.yaw_rate + b.yaw_rate);
        close(opening, 0.5);
    }

    #[test]
    fn rotated_wall_stays_fixed_in_either_order() {
        let mut wall = body(2.1, -2.1);
        wall.yaw = FRAC_PI_4;
        wall.inv_mass = 0.0;
        wall.inv_inertia = 0.0;
        let mut car = body(0.0, 0.0);
        car.velocity = [1.0, 0.0];
        let (mut a, mut b) = (car, wall);
        let h = resolve(&mut a, &mut b).unwrap().unwrap();
        assert_eq!(b, wall);
        let reverse = resolve(&mut wall, &mut car).unwrap().unwrap();
        assert_eq!(wall, b);
        close(h.normal[0], FRAC_1_SQRT_2);
        close(h.normal[1], -FRAC_1_SQRT_2);
        close(reverse.impulse, h.impulse);
        assert!(h.impulse > 0.0);
        close(a.yaw_rate, car.yaw_rate);
        for i in 0..2 {
            close(reverse.normal[i], -h.normal[i]);
            close(reverse.point[i], h.point[i]);
            close(a.velocity[i], car.velocity[i]);
        }
    }

    #[test]
    fn relative_speed_includes_rotation_and_never_pulls_bodies_together() {
        for spin in [-1.0, 1.0] {
            let mut a = body(0.0, 0.0);
            let mut b = body(3.9, 1.0);
            a.yaw_rate = spin;
            let hit = resolve(&mut a, &mut b).unwrap().unwrap();
            if spin < 0.0 {
                assert!(hit.impulse > 0.0);
            } else {
                close(hit.impulse, 0.0);
                close(a.yaw_rate, spin);
                close(a.velocity[0], 0.0);
                close(b.center[0] - a.center[0], 4.0);
            }
        }
    }

    #[test]
    fn deeply_overlapping_rotated_rectangles_share_their_center() {
        let mut a = body(0.0, 0.0);
        let mut b = body(0.0, 0.0);
        b.half_width = 0.7;
        b.yaw = FRAC_PI_4;
        let hit = resolve(&mut a, &mut b).unwrap().unwrap();
        close(hit.point[0], 0.0);
        close(hit.point[1], 0.0);
        close(hit.impulse, 0.0);
        assert!(resolve(&mut a, &mut b).unwrap().is_none());
    }

    #[test]
    fn invalid_input_leaves_other_body_untouched() {
        let mut a = body(0.0, 0.0);
        let before = a;
        let mut b = body(0.0, 0.0);
        b.half_width = f64::NAN;
        assert!(resolve(&mut a, &mut b).is_err());
        assert_eq!(a, before);
    }
}
