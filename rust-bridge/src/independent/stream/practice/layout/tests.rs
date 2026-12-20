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
        assert!(candidate(&d, &[], &[a], Estimate::Standard).is_none());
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
    let (_, _, bytes) = candidate(&d, course.outline(), &boxes, Estimate::Standard).unwrap();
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
    assert!(candidate(
        &short,
        ClosedCourse::mixed().unwrap().outline(),
        &boxes,
        Estimate::Standard
    )
    .is_none());
    for (i, row) in trace.iter_mut().enumerate() {
        row.0 = i as f64 / 13.6;
    }
    let slow = Drive::new(boxes[0], &trace);
    assert!(candidate(
        &slow,
        ClosedCourse::mixed().unwrap().outline(),
        &boxes,
        Estimate::Standard
    )
    .is_none());
}

#[test]
fn exclude_the_player_box_from_the_graphics_page() {
    use super::super::{decode, COUNT, IDS, WORDS, XYZ};
    use std::fmt::Write;

    let mut words = [0; WORDS];
    words[1] = 2;
    words[38] = 300000f32.to_bits() as i32;
    words[COUNT] = 3;
    words[IDS..IDS + 3].copy_from_slice(&[42, 77, 5]);
    words[304] = 77;
    for (i, station) in [-80., -62., -45.].into_iter().enumerate() {
        for (j, value) in point(station, 18.).into_iter().enumerate() {
            words[XYZ + 3 * i + j] = (value as f32).to_bits() as i32;
        }
    }
    let first = decode(&words).unwrap();
    assert_eq!(first.player, 77);
    let mut practice = Practice::default();
    practice.observe(first.clone());
    for i in 1..=360 {
        let s = f64::from(i);
        let t = s.min(80.) / 13.6 + (s - 80.).max(0.) / 23.;
        let mut next = first.clone();
        next.remaining_ms -= t * 1000.;
        next.cars
            .insert(42, point(s - 80., 12. + 6. * (1. - s / 15.).max(0.)));
        practice.observe(next);
    }

    let folder = std::env::temp_dir().join(format!("practice-page-{}", std::process::id()));
    std::fs::create_dir(&folder).unwrap();
    let map = folder.join("mixed-raceline.csv");
    let mut csv = String::from("x,z\n");
    for [x, z] in server_bots_sim::mixed_course::mixed_loop() {
        writeln!(csv, "{x},{z}").unwrap();
    }
    std::fs::write(&map, csv).unwrap();
    let mut garage = Garage::default();
    let mut early = first.clone();
    early.cars.get_mut(&42).unwrap()[0] -= 0.14;
    garage.check(&early, Duration::ZERO).unwrap();
    garage.check(&first, Duration::from_millis(600)).unwrap();
    let mut next = first.clone();
    next.remaining_ms -= 400.;
    next.cars.get_mut(&42).unwrap()[0] += 0.02;
    garage.check(&next, Duration::from_secs(1)).unwrap();
    let parked = garage.first().unwrap();
    let after_gap = Drive::new(parked.cars[&42], &[(0.4, next.cars[&42])]);
    assert_eq!(after_gap.0[0].0, 0.4);
    let result = estimate(parked, &practice, &map);
    std::fs::remove_file(map).unwrap();
    std::fs::remove_dir(folder).unwrap();
    let (data, mode) = result.unwrap();
    assert_eq!(mode, Estimate::Standard);
    let layout = pits::lane(&data[..]).unwrap();
    assert_eq!(layout.boxes, [(1, first.cars[&5]), (2, first.cars[&42])]);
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

#[cfg(windows)]
#[test]
fn reject_bad_arguments_before_capture() {
    for args in [
        vec!["map.json".into()],
        vec!["map-raceline.csv".into(), "0".into()],
    ] {
        assert!(record_layout(&args).is_err());
    }
}

#[test]
fn keep_the_final_box_position_until_the_clock_starts() {
    let mut practice = Practice::default();
    let mut initial = page(10000.);
    initial.cars.insert(15, [0.; 3]);
    practice.observe(initial);
    practice.observe(page(10000.));
    let mut moving = page(9900.);
    moving.cars.insert(15, [8., 0., 0.]);
    practice.observe(moving);
    practice.observe(page(9900.));
    assert_eq!(
        practice.drives[&15],
        [(0., [7., 0., 0.]), (0.1, [8., 0., 0.])]
    );
}

#[test]
fn ignore_only_gaps_before_departure() {
    let a = [0.; 3];
    let b = [1., 0., 0.];
    let samples = [(0.4, a), (0.5, b), (0.6, a), (1.2, a), (1.3, b)];
    let drive = Drive::new(a, &samples);
    assert_eq!(drive.0.first().unwrap().0, 0.4);
    assert_eq!(drive.0.last().unwrap().0, 0.6);
    assert_eq!(drive.0.len(), 3);
}

#[test]
fn keep_the_merge_and_reject_paths_across_the_track() {
    let line = [[0., 0.], [300., 0.]];
    let mut lane: Vec<_> = (0..100).map(|i| [f64::from(i) * 1.7, 1., 7.5]).collect();
    let boxes = [[5., 1., 13.]];
    let end = *lane.last().unwrap();
    assert_eq!(
        adjust_lane(&mut lane, &boxes, &line, 32, 60, Estimate::Offset),
        Some(32)
    );
    assert!(lane[..=60]
        .iter()
        .all(|p| p[2] >= 8. && p[2] < 8.3 && p[1] == 1.));
    assert_eq!(lane.last(), Some(&end));
    lane[15][2] = 3.8;
    assert!(adjust_lane(&mut lane, &boxes, &line, 32, 60, Estimate::Offset).is_none());
}

#[test]
fn slow_drift_must_reset_the_stability_timer() {
    let mut garage = Garage::default();
    for i in 0..=2 {
        let mut frame = page(10000.);
        frame.cars.get_mut(&15).unwrap()[0] += i as f64 * 0.1;
        garage
            .check(&frame, Duration::from_millis(i * 300))
            .unwrap();
    }
    assert!(garage
        .check(&page(9900.), Duration::from_millis(700))
        .is_err());
}

#[test]
fn reject_a_crossing_between_samples_in_the_taper() {
    let line = [[0., 0.], [300., 0.]];
    let mut lane: Vec<_> = (0..100).map(|i| [f64::from(i), 1., 9.]).collect();
    for (i, z) in [7., 5.72, 4.44, 3.16, 1.88, 0.60, -0.68]
        .into_iter()
        .enumerate()
    {
        lane[60 + i][2] = z;
    }
    assert!(adjust_lane(&mut lane, &[], &line, 32, 60, Estimate::Offset).is_none());
}

#[test]
fn adjust_the_lane_but_keep_the_measured_merge() {
    let line = [[-200., 0.], [400., 0.]];
    let boxes = [[0., 0., 15.], [20., 0., 15.]];
    let trace: Vec<_> = (0..=360)
        .map(|i| {
            let s = f64::from(i);
            let t = s.min(80.) / 13.6 + (s - 80.).max(0.) / 23.;
            let u = ((s - 120.) / 135.).clamp(0., 1.);
            let z = 12. * (1. - u * u * (3. - 2. * u));
            (t, [s, 0., z + 3. * (1. - s / 15.).max(0.)])
        })
        .collect();
    let drive = Drive::new(boxes[0], &trace);
    let route = |mode| {
        let (_, _, bytes) = candidate(&drive, &line, &boxes, mode).unwrap();
        pits::lane(&bytes[..]).unwrap()
    };
    let original = route(Estimate::Offset);
    let measured = route(Estimate::OffsetWithMeasuredMerge);
    assert_eq!(measured.boxes, original.boxes);
    assert_eq!(measured.limit_end, original.limit_end);
    assert_eq!(measured.yield_at, original.yield_at);
    let wait = measured.yield_at;
    assert_eq!(measured.lane[..=wait], original.lane[..=wait]);
    assert!(measured.lane.last().unwrap()[0] > original.lane.last().unwrap()[0]);
    assert!(measured.lane.last().unwrap()[2] < 0.10);
    for &p in &measured.lane[wait..] {
        let i = p[0] as usize;
        let sample = blend(trace[i].1, trace[i + 1].1, p[0].fract());
        assert!(distance(p, sample) < 1e-6);
    }
}

#[test]
fn require_a_continuous_approach_to_the_recorded_merge() {
    let gap = |s| if s == 150 { 0.09 } else { 1.7 };
    assert_eq!(measured_merge(100, 163, gap), Some(150));
    assert_eq!(measured_merge(100, 162, gap), None);
    assert_eq!(measured_merge(99, 200, gap), None);
    for split in [101, 149, 152, 162] {
        let separate = |s| if s == split { 1.8 } else { gap(s) };
        assert_eq!(measured_merge(100, 200, separate), None);
    }
}

#[test]
fn keep_the_recorded_exit_after_the_limiter() {
    let line = [[0., 0.], [300., 0.]];
    let boxes = [[5., 1., 10.5]];
    let mut lane: Vec<_> = (0..100).map(|i| [f64::from(i) * 1.7, 1., 7.5]).collect();
    let measured = lane.clone();
    let limit = adjust_lane(&mut lane, &boxes, &line, 32, 60, Estimate::Measured).unwrap();
    assert!(lane[3][2] < measured[3][2]);
    assert_eq!(lane[limit..], measured[limit..]);
}
