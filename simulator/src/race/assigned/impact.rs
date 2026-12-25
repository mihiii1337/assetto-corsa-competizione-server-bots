use super::*;
use crate::{
    dynamics::{Vehicle, HZ},
    field::RemoteReport,
    timing::Invalidation,
};

fn circuit() -> ClosedCourse {
    let course = ClosedCourse::mixed().unwrap();
    let heights = vec![0.; course.outline().len()];
    course.with_height_profile(100., &heights).unwrap()
}

fn report(stamp_ms: u32) -> RemoteReport {
    RemoteReport {
        id: 1001,
        stamp_ms,
        height_m: 0.,
        age_s: 0.0025,
    }
}

#[test]
fn a_large_contact_correction_keeps_the_clock_running() {
    let course = circuit();
    let mut field = AssignedField::new(&course, &[1]).unwrap();
    field.step(Phase::Formation).unwrap();
    let before = field.cars()[0].motion;
    let (s, c) = before.yaw_rad.sin_cos();
    let mut peer = Vehicle::default().body();
    peer.yaw = before.yaw_rad;
    peer.velocity = [20. * c, 20. * s];
    for (stamp, distance) in [(100, 4.90), (130, 4.20)] {
        peer.center = [
            before.center[0] - distance * c,
            before.center[1] - distance * s,
        ];
        field
            .step_with_race_reports(&[peer], &[901], &[report(stamp)])
            .unwrap();
    }
    let car = field.cars()[0];
    let dx = car.motion.center[0] - before.center[0];
    let dy = car.motion.center[1] - before.center[1];
    assert!((0.29..0.301).contains(&dx.hypot(dy)));
    assert!(car.motion.speed_mps > 10.);
    for _ in 0..HZ {
        field.step(Phase::Green).unwrap();
    }
}

fn push(field: &mut AssignedField<'_>, speed: f64) {
    let host = field.cars()[0];
    let (s, c) = host.motion.yaw_rad.sin_cos();
    let [x, z] = host.motion.center;
    let mut peer = Vehicle::default().body();
    peer.yaw = host.motion.yaw_rad;
    peer.velocity = [
        host.velocity_mps[0] - s * speed,
        host.velocity_mps[1] + c * speed,
    ];
    let offset = speed.signum() * 2. + speed * 0.04;
    for tick in 0..36 {
        let dt = f64::from(tick) / f64::from(HZ);
        peer.center = [
            x + s * offset + peer.velocity[0] * dt,
            z - c * offset + peer.velocity[1] * dt,
        ];
        let mut r = report(1000 + 30 * (tick / 12));
        r.age_s = f64::from(tick % 12 + 1) / f64::from(HZ);
        field.step_with_race_reports(&[peer], &[901], &[r]).unwrap();
    }
}

#[test]
fn recover_after_a_side_impact_pushes_one_car_into_the_other() {
    let course = circuit();
    let mut field = AssignedField::new(&course, &[1, 2]).unwrap();
    for _ in 0..HZ {
        field.step(Phase::Formation).unwrap();
    }
    push(&mut field, -20.);
    let mut deflected = false;
    for _ in 0..12 * HZ {
        field.step(Phase::Green).unwrap();
        deflected |= field.field.recovering(1);
    }
    assert!(deflected);
    for (i, car) in field.cars().iter().enumerate() {
        assert!(!field.field.recovering(i));
        assert!(car.station_m > 300.);
        assert!(car.motion.speed_mps > 20.);
    }
}

#[test]
fn a_cut_after_an_external_impact_invalidates_the_lap() {
    let course = circuit();
    let mut field = AssignedField::new(&course, &[1]).unwrap();
    for _ in 0..HZ {
        field.step(Phase::Formation).unwrap();
    }
    for _ in 0..20 * HZ {
        if field.step(Phase::Green).unwrap()[0].station_m >= 110. {
            break;
        }
    }
    assert!(field.cars()[0].station_m >= 110.);
    push(&mut field, 20.);
    let mut cut = false;
    for _ in 0..120 * HZ {
        let car = field.step(Phase::Green).unwrap()[0];
        cut |= field.field.surface(0) == Surface::Cut;
        if let Some(lap) = car.lap {
            assert!(cut);
            assert_eq!(lap.invalid, Some(Invalidation::Cut));
            assert!(car.best.is_none());
            return;
        }
    }
    panic!("The car did not complete the lap after the impact.");
}
