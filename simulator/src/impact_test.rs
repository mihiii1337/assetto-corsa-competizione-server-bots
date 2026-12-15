//! Repeat two simultaneous impacts in different world frames and input orders.
use server_bots_sim::{
    contact::Body,
    dynamics::{Controls, Vehicle},
    field::{Field, Target},
};
use std::f64::consts::PI;

const TOL: f64 = 1e-7;

#[derive(Default)]
struct Peaks {
    speed: f64,
    overlap: f64,
}

fn energy(body: Body) -> f64 {
    let [vx, vy] = body.velocity;
    0.5 * ((vx * vx + vy * vy) / body.inv_mass + body.yaw_rate.powi(2) / body.inv_inertia)
}

// In physical order, 0 and 1 are the incoming and stationary cars.
// Body 2 is the opposite car or a wall that touches car 1.
fn check(order: &[usize], [x, y]: [f64; 2], yaw: f64, peaks: &mut Peaks) -> Result<(), String> {
    let (sin, cos) = yaw.sin_cos();
    let wall = order.len() == 2;
    let mut left = Vehicle::rolling(20., 1)?;
    let mut right = left.clone();
    let mut middle = Vehicle::default();
    left.place(x - 4.82 * cos, y - 4.82 * sin, yaw);
    middle.place(x, y, yaw);
    right.place(x + 4.82 * cos, y + 4.82 * sin, yaw + PI);
    let mut free = left.clone();
    free.step(Controls::default());
    let cars = [left, middle, right];
    let barriers = if wall {
        vec![Body {
            center: [x + 2.65 * cos, y + 2.65 * sin],
            half_length: 0.25,
            half_width: 6.,
            inv_mass: 0.,
            inv_inertia: 0.,
            ..cars[1].body()
        }]
    } else {
        vec![]
    };
    let mut field = Field::new(order.iter().map(|&i| cars[i].clone()).collect(), barriers)?;
    let mut commands = vec![Controls::default(); order.len()];
    let mut pairs = Vec::new();
    for hit in field.step(&commands)? {
        let a = *order.get(hit.car).ok_or("unknown car")?;
        let b = match hit.other {
            Target::Car(j) => *order.get(j).ok_or("unknown second car")?,
            Target::Wall(0) if wall => 2,
            _ => return Err("unexpected wall".into()),
        };
        // Each moving car reverses at 10% of its approach speed.
        // In the wall case the same impulse reaches the wall.
        let expected = 1.10 * free.state().speed_mps / free.body().inv_mass;
        if !hit.contact.impulse.is_finite()
            || (hit.contact.impulse - expected).abs() > TOL * expected
        {
            return Err("invalid impulse".into());
        }
        pairs.push((a.min(b), a.max(b)));
    }
    pairs.sort_unstable();
    if pairs != [(0, 1), (1, 2)] {
        return Err(format!("incorrect contact pairs {pairs:?}"));
    }
    let after = field.cars().iter().map(|v| energy(v.body())).sum::<f64>();
    if !after.is_finite() || after > (order.len() - 1) as f64 * energy(free.body()) {
        return Err("incorrect kinetic energy after impact".into());
    }

    // Use the closing speed before the first impulse. The wall has no
    // initial closing speed, so the middle car must stay at rest.
    let rebound = 0.10 * free.state().speed_mps;
    let mut positions = [0., 0., 4.8];
    for (&id, car) in order.iter().zip(field.cars()) {
        let b = car.body();
        let dx = b.center[0] - x;
        let dy = b.center[1] - y;
        positions[id] = dx * cos + dy * sin;
        let speed = [-rebound, 0., rebound][id];
        if (b.velocity[0] - speed * cos).hypot(b.velocity[1] - speed * sin) >= TOL
            || b.yaw_rate.abs() >= TOL
            || (dy * cos - dx * sin).abs() >= TOL
        {
            return Err(format!("incorrect motion of car {id}"));
        }
        if id == 1 {
            if dx.hypot(dy) >= TOL {
                return Err("middle car left the initial position".into());
            }
            peaks.speed = peaks.speed.max(b.velocity[0].hypot(b.velocity[1]));
        }
    }
    for pair in positions.windows(2) {
        let overlap = 4.8 - (pair[1] - pair[0]);
        peaks.overlap = peaks.overlap.max(overlap);
        if overlap.abs() >= TOL {
            return Err(format!("incorrect separation by {overlap} m"));
        }
    }
    if wall {
        let front = order
            .iter()
            .position(|&i| i == 1)
            .ok_or("missing front car")?;
        commands[front].throttle = 1.;
        for _ in 0..12 {
            let [hit] = field.step(&commands)? else {
                return Err("expected one wall contact under pressure".into());
            };
            if hit.car != front
                || hit.other != Target::Wall(0)
                || !hit.contact.impulse.is_finite()
                || hit.contact.impulse <= 0.
            {
                return Err("incorrect wall contact under pressure".into());
            }
            let b = field.cars()[front].body();
            let dx = b.center[0] - x;
            let dy = b.center[1] - y;
            let speed = b.velocity[0].hypot(b.velocity[1]);
            peaks.speed = peaks.speed.max(speed);
            peaks.overlap = peaks.overlap.max(dx * cos + dy * sin);
            if dx.hypot(dy) >= TOL || speed >= TOL {
                return Err("front car moved under pressure against the wall".into());
            }
        }
    }
    Ok(())
}

pub fn run() -> Result<(), String> {
    let orders: [&[usize]; 8] = [
        &[0, 1, 2],
        &[0, 2, 1],
        &[1, 0, 2],
        &[1, 2, 0],
        &[2, 0, 1],
        &[2, 1, 0],
        &[0, 1],
        &[1, 0],
    ];
    let frames = [
        ([0., 0.], 0.),
        ([1500., -850.], 0.73),
        ([1000., -700.], -1.13),
        ([1250., -3540.], PI),
    ];
    let mut peaks = Peaks::default();
    for (origin, yaw) in frames {
        for order in orders {
            check(order, origin, yaw, &mut peaks)
                .map_err(|e| format!("order {order:?} at {yaw} rad, {e}"))?;
        }
    }
    println!(
        "Synthetic impact | {} cases, 1 report per pair",
        orders.len() * frames.len()
    );
    println!(
        "Peak middle car speed {:.3e} m/s | peak residual overlap {:.3e} m",
        peaks.speed, peaks.overlap
    );
    Ok(())
}
