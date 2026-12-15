//! Exercise world and body coordinates across the public field boundary.
use server_bots_sim::{
    contact::Body,
    dynamics::{Controls, Vehicle},
    field::{Field, Target},
};

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-7, "{a} vs {b}");
}

fn rotate([x, y]: [f64; 2], yaw: f64) -> [f64; 2] {
    let (s, c) = yaw.sin_cos();
    [c * x - s * y, s * x + c * y]
}

#[test]
fn centered_head_on_impact_has_no_spin_in_any_orientation() {
    use std::f64::consts::PI;
    for [x, y] in [[0.0, 0.0], [1250.0, -3540.0]] {
        // A vehicle can accumulate many turns before an impact. Test
        // those headings directly, as well as minute lateral offsets.
        for (yaw, offset) in [
            (0.0, 0.0),
            (0.1, 0.0),
            (PI / 3.0, 0.0),
            (PI / 2.0, 0.0),
            (-2.4, 0.0),
            (PI, 0.0),
            (10.0 * PI, 0.0),
            (-100.0 * PI, 0.0),
            (0.0, 1.67e-14),
            (PI, -1.67e-14),
        ] {
            let [dx, dy] = rotate([4.85, offset], yaw);
            let mut a = Vehicle::rolling(50.0, 5).unwrap();
            let mut b = a.clone();
            a.place(x, y, yaw);
            b.place(x + dx, y + dy, yaw + PI);
            for pair in [[a.clone(), b.clone()], [b, a]] {
                let mut field = Field::new(pair.into(), vec![]).unwrap();
                let hits = field.step(&[Controls::default(); 2]).unwrap();
                assert_eq!(hits.len(), 1);
                let hit = hits[0].contact;
                assert!(hit.impulse > 0.0);
                close(hit.point[0], x + dx * 0.5);
                close(hit.point[1], y + dy * 0.5);
                for car in field.cars() {
                    close(car.body().yaw_rate, 0.0);
                }
            }
        }
    }
}

#[test]
fn glancing_hit_and_recovery_follow_a_change_of_world_frame() {
    let yaw = 1.13;
    let translate = |p| {
        let [x, y] = rotate(p, yaw);
        [1000.0 + x, -700.0 + y]
    };
    let a = Vehicle::rolling(22.0, 1).unwrap();
    let mut b = Vehicle::rolling(4.0, 1).unwrap();
    b.place(4.97, 0.85, -0.2);
    let cars = vec![a, b];
    let mut moved = cars.clone();
    for car in &mut moved {
        let body = car.body();
        let [x, y] = translate(body.center);
        car.place(x, y, body.yaw + yaw);
    }
    let mut field = Field::new(cars, vec![]).unwrap();
    let mut shifted = Field::new(moved, vec![]).unwrap();
    for tick in 0..40 {
        let events = field.step(&[Controls::default(); 2]).unwrap();
        let other = shifted.step(&[Controls::default(); 2]).unwrap();
        if tick == 0 {
            assert_eq!(events.len(), 1);
            assert!(events[0].contact.impulse > 0.0);
        }
        assert_eq!(events.len(), other.len());
        for (x, y) in events.iter().zip(other) {
            close(x.contact.impulse, y.contact.impulse);
            for i in 0..2 {
                close(rotate(x.contact.normal, yaw)[i], y.contact.normal[i]);
                close(translate(x.contact.point)[i], y.contact.point[i]);
            }
        }
        for (x, y) in field.cars().iter().zip(shifted.cars()) {
            close(x.state().rpm, y.state().rpm);
            close(x.body().yaw_rate, y.body().yaw_rate);
            for i in 0..2 {
                close(rotate(x.body().velocity, yaw)[i], y.body().velocity[i]);
                close(translate(x.body().center)[i], y.body().center[i]);
            }
        }
    }
}

#[test]
fn rotated_wall_rebound_moves_away_without_stale_contacts() {
    let yaw = 0.73;
    let mut car = Vehicle::rolling(14.0, 1).unwrap();
    car.place(1500.0, -850.0, yaw);
    let [dx, dy] = rotate([car.body().half_length + 0.12, 0.0], yaw);
    let wall = Body {
        center: [1500.0 + dx, -850.0 + dy],
        yaw,
        half_length: 0.1,
        half_width: 10.0,
        inv_mass: 0.0,
        inv_inertia: 0.0,
        ..Vehicle::default().body()
    };
    let mut field = Field::new(vec![car], vec![wall]).unwrap();
    let hits = field.step(&[Controls::default()]).unwrap();
    assert_eq!(hits.len(), 1);
    assert_eq!(hits[0].other, Target::Wall(0));
    let after = field.cars()[0].body();
    assert!(rotate(after.velocity, -yaw)[0] < -1.0);
    close(after.yaw_rate, 0.0);
    for _ in 0..100 {
        assert!(field.step(&[Controls::default()]).unwrap().is_empty());
    }
    let end = field.cars()[0].body();
    let [x, y] = rotate(
        [
            end.center[0] - after.center[0],
            end.center[1] - after.center[1],
        ],
        -yaw,
    );
    assert!(x < -0.25);
    close(y, 0.0);
}

#[test]
fn a_late_geometry_error_cannot_commit_a_partial_step() {
    let mut a = Vehicle::rolling(12.0, 1).unwrap();
    let mut b = Vehicle::default();
    a.place(-2.41, 0.0, 0.0);
    b.place(2.41, 0.0, 0.0);
    let before = [a.state(), b.state()];
    // Both dimensions are finite, but the diagonal projection overflows.
    // Wall processing follows the car-to-car impact within this same tick.
    let wall = Body {
        half_length: f64::MAX,
        half_width: f64::MAX,
        yaw: std::f64::consts::FRAC_PI_4,
        inv_mass: 0.0,
        inv_inertia: 0.0,
        ..Vehicle::default().body()
    };
    let mut field = Field::new(vec![a, b], vec![wall]).unwrap();
    for _ in 0..2 {
        assert!(field.step(&[Controls::default(); 2]).is_err());
        assert_eq!(field.cars()[0].state(), before[0]);
        assert_eq!(field.cars()[1].state(), before[1]);
    }
}
