use super::*;
use crate::{
    dynamics::{Controls, Vehicle},
    field::Field,
};

fn report(stamp_ms: u32) -> RemoteReport {
    RemoteReport {
        id: 1,
        stamp_ms,
        age_s: 0.01,
        height_m: 0.,
    }
}

fn observed(x: f64, z: f64, speed: f64) -> Body {
    Body {
        center: [x, z],
        velocity: [speed, 0.],
        inv_mass: 0.,
        inv_inertia: 0.,
        ..Vehicle::default().body()
    }
}

#[test]
fn rear_impact_moves_the_braked_car_only_once_per_report() {
    let mut field = Field::new(vec![Vehicle::default()], vec![]).unwrap();
    let brake = [Controls {
        brake: 1.,
        ..Default::default()
    }];
    let road = RoadSamples::default();
    let rear = observed(-4.85, 0., 20.);
    let step = |field: &mut Field, other: Body, stamp| {
        assert!(field
            .step_with_launch(&brake, &road, false, (&[other], &[report(stamp)]))
            .unwrap()
            .is_empty());
        field.cars()[0].body()
    };
    let before = step(&mut field, rear, u32::MAX - 9);
    assert_eq!(before.velocity, [0., 0.]);
    let peer = observed(-4.8, 0., 20.);
    let after = step(&mut field, peer, 20);
    assert!((after.velocity[0] - 11.).abs() < 1e-6);
    assert!(after.center[0] > before.center[0]);
    assert_eq!(peer, observed(-4.8, 0., 20.));
    let repeat = step(&mut field, observed(-4.75, 0., 20.), 20);
    assert!(repeat.velocity[0] <= after.velocity[0] + 1e-6);
    assert!(repeat.velocity[0] > 10.);
}

#[test]
fn side_impact_follows_the_source_id_when_the_order_changes() {
    let mut contacts = Contacts::default();
    let mut cars = [Vehicle::default().body()];
    let road = RoadSamples::default();
    let mut side = observed(0., -2.03, 0.);
    side.velocity = [0., 8.];
    let other = observed(40., 0., 0.);
    let spare = RemoteReport {
        id: 2,
        ..report(100)
    };
    contacts
        .apply(&mut cars, &road, &[other, side], &[spare, report(100)])
        .unwrap();
    side.center[1] = -2.;
    assert_eq!(
        contacts
            .apply(&mut cars, &road, &[side, other], &[report(130), spare])
            .unwrap(),
        1
    );
    assert!(cars[0].velocity[1] > 4.);
    assert_eq!(cars[0].velocity[0], 0.);
    assert!(cars[0].center[1] > 0.);
    assert_eq!(side.velocity, [0., 8.]);
}

#[test]
fn no_impact_from_a_gap_a_different_level_or_an_old_source() {
    for (other, r) in [
        (
            observed(-4.8, 0., 10.),
            RemoteReport {
                height_m: 5.,
                ..report(130)
            },
        ),
        (
            observed(-4.8, 0., 10.),
            RemoteReport {
                height_m: f64::NAN,
                ..report(130)
            },
        ),
        (
            observed(-4.8, 0., 10.),
            RemoteReport {
                age_s: 0.101,
                ..report(130)
            },
        ),
        (observed(-4.8, 0., 10.), report(90)),
        (observed(-4.8, 0., 10.), report(201)),
        (
            observed(-4.8, 0., 10.),
            RemoteReport {
                id: 2,
                ..report(130)
            },
        ),
        (observed(-4.8, 2.01, 10.), report(130)),
        (observed(-1., 0., 10.), report(130)),
    ] {
        let mut contacts = Contacts::default();
        let mut cars = [Vehicle::default().body()];
        let road = RoadSamples::default();
        let before = cars;
        let previous = RemoteReport {
            id: 1,
            stamp_ms: 100,
            age_s: 0.,
            ..r
        };
        contacts
            .apply(&mut cars, &road, &[other], &[previous])
            .unwrap();
        assert_eq!(
            contacts.apply(&mut cars, &road, &[other], &[r]).unwrap(),
            0,
            "{r:?} {other:?}"
        );
        assert_eq!(before, cars);
    }
}

#[test]
fn a_missing_car_must_have_two_new_reports_before_contact() {
    let mut contacts = Contacts::default();
    let mut cars = [Vehicle::default().body()];
    let road = RoadSamples::default();
    let other = observed(-4.8, 0., 10.);
    let before = cars;
    contacts
        .apply(&mut cars, &road, &[other], &[report(100)])
        .unwrap();
    contacts.apply(&mut cars, &road, &[], &[]).unwrap();
    contacts
        .apply(&mut cars, &road, &[other], &[report(130)])
        .unwrap();
    assert_eq!(before, cars);
    assert_eq!(
        contacts
            .apply(&mut cars, &road, &[other], &[report(160)])
            .unwrap(),
        1
    );
}
