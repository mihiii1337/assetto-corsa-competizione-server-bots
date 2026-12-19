use super::*;
use server_bots_sim::race::ClosedCourse;
use std::collections::BTreeMap;

fn page(ms: f64) -> Frame {
    Frame {
        player: 77,
        remaining_ms: ms,
        cars: BTreeMap::from([(77, [1., 0., 0.]), (15, [7., 0., 0.])]),
    }
}

#[test]
fn require_a_stable_garage_and_the_same_cars() {
    let mut garage = Garage::default();
    garage.check(&page(10000.), Duration::ZERO).unwrap();
    assert!(garage
        .check(&page(9970.), Duration::from_millis(40))
        .is_err());
    let mut shifted = page(10000.);
    shifted.cars.get_mut(&15).unwrap()[0] += 1.;
    garage.check(&shifted, Duration::from_secs(1)).unwrap();
    assert!(garage
        .check(&page(9970.), Duration::from_millis(1200))
        .is_err());
    garage.check(&page(9970.), Duration::from_secs(2)).unwrap();
    assert!(garage.started);
    let mut changed = page(9900.);
    changed.player = 15;
    assert!(garage.check(&changed, Duration::from_secs(3)).is_err());
    changed.player = 77;
    changed.cars.insert(8, [10., 0., 1.]);
    assert!(garage.check(&changed, Duration::from_secs(3)).is_err());
}

#[test]
fn discard_samples_after_a_gap_or_a_jump() {
    let a = [0.; 3];
    let b = [1., 0., 0.];
    for bad in [(0.32, b), (0.08, [8., 0., 0.])] {
        let d = Drive::new(a, &[(0., a), (0.04, b), bad, (0.36, b)]);
        assert_eq!(d.0.len(), 2);
        assert_eq!(d.at(0.5), [0.5, 0., 0.]);
        assert!(candidate(&d, &[], &[a]).is_none());
    }
}

// The start straight on Mixed has a heading of 0.37 rad.
fn point(s: f64, offset: f64) -> Point {
    let (sin, cos) = 0.37_f64.sin_cos();
    let u = ((s - 60.) / 100.).clamp(0., 1.);
    let ratio = 1. - u * u * (3. - 2. * u);
    [
        140. + s * cos - offset * ratio * sin,
        ratio,
        -230. + s * sin + offset * ratio * cos,
    ]
}

#[test]
fn read_the_estimated_lane_and_check_the_order_and_clearance() {
    let boxes = [point(-80., 18.), point(-45., 18.)];
    let course = ClosedCourse::mixed().unwrap();
    let mut trace = vec![];
    for i in 0..=360 {
        let s = f64::from(i);
        let t = s.min(80.) / 13.6 + (s - 80.).max(0.) / 23.;
        trace.push((t, point(s - 80., 12. + 6. * (1. - s / 15.).max(0.))));
    }
    let d = Drive::new(boxes[0], &trace);
    let (_, _, bytes) = candidate(&d, course.outline(), &boxes).unwrap();
    let result = pits::lane(&bytes[..]).unwrap();
    assert_eq!(result.speed_limit_kmh, 50.);
    for (i, p) in boxes.into_iter().rev().enumerate() {
        assert_eq!(result.boxes[i].0, i as u8 + 1);
        assert!(distance(result.boxes[i].1, p) < 1e-6);
    }
    course.with_pit_lane(result).unwrap();

    // With the same speed trace, an early merge leaves no room to stop.
    let early: Vec<_> = trace
        .iter()
        .enumerate()
        .map(|(i, &(t, p))| (t, blend(point(i as f64 - 80., 0.), p, 0.5)))
        .collect();
    let short = Drive::new(early[0].1, &early);
    assert!(candidate(&short, ClosedCourse::mixed().unwrap().outline(), &boxes).is_none());
    for (i, row) in trace.iter_mut().enumerate() {
        row.0 = i as f64 / 13.6;
    }
    let slow = Drive::new(boxes[0], &trace);
    assert!(candidate(&slow, ClosedCourse::mixed().unwrap().outline(), &boxes).is_none());
}

#[test]
fn keep_the_existing_layout() {
    let folder = std::env::temp_dir().join(format!("practice-layout-{}", std::process::id()));
    std::fs::create_dir(&folder).unwrap();
    let path = folder.join("test.private.lane.json");
    save_layout(&path, b"first").unwrap();
    assert_eq!(
        save_layout(&path, b"second").unwrap_err().kind(),
        io::ErrorKind::AlreadyExists
    );
    assert_eq!(std::fs::read(&path).unwrap(), b"first");
    std::fs::remove_file(path).unwrap();
    std::fs::remove_dir(folder).unwrap();
}

#[test]
fn reject_bad_arguments_before_capture() {
    for args in [
        vec!["map.json".into()],
        vec!["map-raceline.csv".into(), "0".into()],
    ] {
        assert!(record_layout(&args).is_err());
    }
}
