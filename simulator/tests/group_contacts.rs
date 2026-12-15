//! Collision chains and secondary contacts in the same field step.
use server_bots_sim::{
    contact::{resolve, Body},
    dynamics::{Controls, Vehicle},
    field::{Field, Target},
};

fn wall(x: f64) -> Body {
    Body {
        center: [x, 0.],
        half_length: 0.25,
        half_width: 6.,
        inv_mass: 0.,
        inv_inertia: 0.,
        ..Vehicle::default().body()
    }
}

#[test]
fn a_push_reaches_the_wall_in_one_step_and_preserves_each_contact_normal() {
    let mut cars = vec![Vehicle::default(); 4];
    cars[0] = Vehicle::rolling(30., 1).unwrap();
    for (i, car) in cars.iter_mut().enumerate() {
        car.place(i as f64 * 4.8, 0., 0.);
    }
    let mut free = cars[0].clone();
    free.step(Controls::default());
    let rebound = -0.1 * free.state().speed_mps;
    for reversed in [false, true] {
        let mut field = Field::new(cars.clone(), vec![wall(17.05)]).unwrap();
        let hits = field.step(&[Controls::default(); 4]).unwrap();
        assert_eq!(hits.len(), 4);
        let direction = if reversed { -1. } else { 1. };
        for (i, hit) in hits[..3].iter().enumerate() {
            assert_eq!((hit.car, hit.other), (i, Target::Car(i + 1)));
            assert_eq!(hit.contact.normal, [direction, 0.]);
            assert!(hit.contact.impulse.is_finite() && hit.contact.impulse > 0.);
        }
        let front = if reversed { 0 } else { 3 };
        assert_eq!((hits[3].car, hits[3].other), (front, Target::Wall(0)));
        assert_eq!(hits[3].contact.normal, [1., 0.]);
        for (i, car) in field.cars().iter().enumerate() {
            let id = if reversed { 3 - i } else { i };
            let expected = if id == 0 { rebound } else { 0. };
            assert!((car.body().velocity[0] - expected).abs() < 1e-6);
            assert!((car.body().center[0] - 4.8 * id as f64).abs() < 1e-7);
        }
        cars.reverse();
    }
}

fn energy(b: Body) -> f64 {
    0.5 * ((b.velocity[0].powi(2) + b.velocity[1].powi(2)) / b.inv_mass
        + b.yaw_rate.powi(2) / b.inv_inertia)
}

#[test]
fn temporary_overlap_with_a_second_wall_cannot_cancel_rotation() {
    let mut rear = Vehicle::rolling(20., 1).unwrap();
    rear.place(-4.82, 0., 0.);
    let short = |x, y| Body {
        center: [x, y],
        half_width: 0.25,
        ..wall(x)
    };
    let near = short(2.65, -0.75);
    let far = short(2.66, 0.75);
    let run = |walls, near_index| {
        let mut field = Field::new(vec![rear.clone(), Vehicle::default()], walls).unwrap();
        let hits = field.step(&[Controls::default(); 2]).unwrap();
        assert_eq!(hits.len(), 2, "{hits:?}");
        assert_eq!(hits[1].other, Target::Wall(near_index));
        field.cars()[1].body()
    };
    let reference = run(vec![near], 0);
    assert!(reference.yaw_rate.abs() > 0.1);
    for result in [run(vec![near, far], 0), run(vec![far, near], 1)] {
        assert!((result.yaw_rate - reference.yaw_rate).abs() < 1e-8);
        for j in 0..2 {
            assert!((result.velocity[j] - reference.velocity[j]).abs() < 1e-8);
            assert!((result.center[j] - reference.center[j]).abs() < 1e-8);
        }
    }
}

#[test]
fn a_wall_clear_before_and_after_the_step_cannot_change_the_rebound() {
    use std::f64::consts::{FRAC_PI_3, FRAC_PI_6, PI};
    let mut car = Vehicle::rolling(19.4, 1).unwrap();
    car.place(0.042, 0.042 / 3_f64.sqrt(), PI + FRAC_PI_6);
    let half = 2.4 * FRAC_PI_6.cos() + FRAC_PI_6.sin();
    let d = half + 0.25 - 0.04;
    let a = wall(-d);
    let b = Body {
        center: [-d * FRAC_PI_3.cos(), -d * FRAC_PI_3.sin()],
        yaw: FRAC_PI_3,
        ..a
    };
    let c = wall(half + 0.25 + 0.045);
    for mut w in [a, b, c] {
        assert!(resolve(&mut car.body(), &mut w).unwrap().is_none());
    }
    let run = |walls| {
        let mut field = Field::new(vec![car.clone()], walls).unwrap();
        let hits = field.step(&[Controls::default()]).unwrap();
        assert_eq!(hits.len(), 2, "{hits:?}");
        let after = field.cars()[0].body();
        assert!((after.center[0] - 0.04).abs() < 1e-8);
        after
    };
    let reference = run(vec![a, b]);
    for response in [run(vec![a, b, c]), run(vec![b, a, c])] {
        assert!((response.yaw_rate - reference.yaw_rate).abs() < 1e-8);
        for j in 0..2 {
            assert!((response.velocity[j] - reference.velocity[j]).abs() < 1e-8);
        }
    }
}

#[test]
fn angled_contacts_preserve_motion_when_the_field_order_changes() {
    let mut cars = [
        (0., 0.83, -0.015, 80., 3),
        (4.84, 0.05, 0.024, 11., 1),
        (9.68, -0.8, -0.018, 41., 3),
        (14.5, -0.94, -0.006, 33., 3),
    ]
    .map(|(x, y, yaw, speed, gear)| {
        let mut car = Vehicle::rolling(speed, gear).unwrap();
        car.place(x, y, yaw);
        car
    });
    let barrier = wall(17.16);
    let mut forward = Field::new(cars.to_vec(), vec![barrier]).unwrap();
    cars.reverse();
    let mut reverse = Field::new(cars.to_vec(), vec![barrier]).unwrap();
    let mut group_steps = 0;
    for _ in 0..120 {
        let before: f64 = forward
            .cars()
            .iter()
            .cloned()
            .map(|mut car| {
                car.step(Controls::default());
                energy(car.body())
            })
            .sum();
        let count = forward.step(&[Controls::default(); 4]).unwrap().len();
        assert_eq!(
            count,
            reverse.step(&[Controls::default(); 4]).unwrap().len()
        );
        if count > 1 {
            group_steps += 1;
        }
        let after: f64 = forward.cars().iter().map(|c| energy(c.body())).sum();
        assert!(after <= before + 1e-6);
        for (i, car) in forward.cars().iter().enumerate() {
            assert_eq!(car.body(), reverse.cars()[3 - i].body());
            for mut other in forward.cars()[i + 1..]
                .iter()
                .map(Vehicle::body)
                .chain([barrier])
            {
                if let Some(hit) = resolve(&mut car.body(), &mut other).unwrap() {
                    assert!(hit.penetration < 1e-7, "remaining overlap {hit:?}");
                }
            }
        }
    }
    assert!(group_steps >= 2);
}
