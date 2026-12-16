//! Each controller has the same clock but drives only its assigned slots.
use misano_bridge::independent::{Entry, Observation, Traffic, Worker};
use server_bots_sim::{
    dynamics::HZ,
    race::{outline, ClosedCourse},
    rolling::Phase,
};

fn snapshot(worker: &Worker<'_>) -> Traffic {
    Traffic {
        tick: worker.tick(),
        cars: worker
            .cars()
            .map(|(number, car)| Observation {
                number,
                x_m: car.motion.center[0],
                z_m: car.motion.center[1],
                yaw_rad: car.motion.yaw_rad,
                vx_mps: car.velocity_mps[0],
                vz_mps: car.velocity_mps[1],
                yaw_rate_rps: car.state.yaw_rate_rps,
            })
            .collect(),
    }
}

fn without_yaw_rate(worker: &Worker<'_>) -> Traffic {
    let mut report = snapshot(worker);
    for car in &mut report.cars {
        // Use the same decoder as the field command. Omit yawRateRps.
        *car = serde_json::from_value(serde_json::json!({
            "number":car.number, "xM":car.x_m, "zM":car.z_m,
            "vxMps":car.vx_mps, "vzMps":car.vz_mps, "yawRad":car.yaw_rad
        }))
        .unwrap();
    }
    report
}

fn oval(side: f64) -> ClosedCourse {
    // Reduce the turn radius from 60 m to 40 m. The last turn limits
    // the time available to close a gap before green.
    let points: Vec<_> = outline()
        .into_iter()
        .map(|[x, y]| [x * 2. / 3., side * y * 2. / 3.])
        .collect();
    ClosedCourse::new(&points, [100., 350., 700.]).unwrap()
}

fn formation(
    course: &ClosedCourse,
    groups: u8,
    report: impl Fn(&Worker<'_>) -> Traffic,
    owner: impl Fn(u8) -> u8,
) {
    run_formation(course, groups, |w, _| report(w), owner, &[40])
}

fn run_formation(
    course: &ClosedCourse,
    groups: u8,
    report: impl Fn(&Worker<'_>, u32) -> Traffic,
    owner: impl Fn(u8) -> u8,
    batches: &[u32],
) {
    let start = if batches.contains(&1) {
        u32::MAX - 1500
    } else {
        0
    };
    let mut commands = batches.iter().copied().cycle();
    let slots = std::array::from_fn(|i| i as u8 + 1);
    // A single controller sets the signal when the pole car completes a lap.
    let mut green = None;
    course
        .run(&slots, |frame| {
            green = frame.green_tick;
            green.is_none()
        })
        .unwrap();
    let green_tick = green.unwrap();
    let green_ms = (green_tick * 1000 / u64::from(HZ)).try_into().unwrap();
    let mut fields: Vec<_> = (0..groups)
        .map(|group| {
            let entries = slots
                .iter()
                .copied()
                .filter(|&s| owner(s) == group)
                .map(|slot| Entry {
                    slot,
                    number: 700 + u16::from(slot),
                })
                .collect();
            Worker::new(course, entries, 1, start, 3000, green_ms).unwrap()
        })
        .collect();

    let mut approach = false;
    let release = 3 * u64::from(HZ);
    while fields[0].tick() < green_tick {
        let tick = fields[0].tick();
        // Split a long command so every schedule loses a report at release.
        let boundary = if tick < release { release } else { green_tick };
        let ticks = commands.next().unwrap().min((boundary - tick) as u32);
        let before: Vec<_> = fields.iter().map(|w| report(w, ticks)).collect();
        for (index, field) in fields.iter_mut().enumerate() {
            let mut cars: Vec<_> = before
                .iter()
                .enumerate()
                .filter(|(i, _)| *i != index)
                .flat_map(|(_, t)| t.cars.iter().copied())
                .collect();
            // Lose the first report at release. Change the order on each
            // update so a driver must identify the other cars by number.
            if tick == release {
                cars.clear();
            } else if tick % 80 == 0 {
                cars.reverse();
            }
            field
                .advance_with_traffic(1, ticks, Some(&Traffic { tick, cars }))
                .unwrap();
        }
        let mut low = f64::INFINITY;
        let mut high = f64::NEG_INFINITY;
        for (_, car) in fields.iter().flat_map(Worker::cars) {
            let slot = car.motion.slot;
            let row = f64::from((slot - 1) / 2);
            let error = car.station_m + row * 9. - course.length_m();
            let speed = car.motion.speed_mps * 3.6;
            low = low.min(error);
            high = high.max(error);
            assert!(speed <= 70.);
            if error >= -100. {
                approach = true;
                assert!(speed > 69.8, "slot {slot} at {error:.2} m, {speed:.3} km/h");
            }
            if car.motion.tick == green_tick {
                assert!(error.abs() < 2., "slot {slot} at green, error {error:.2} m");
            }
        }
        assert!(high - low < 1., "tick {tick}, spread {:.2} m", high - low);
    }
    assert!(approach);
    for field in fields {
        assert_eq!(
            (field.tick(), field.phase()),
            (green_tick, Phase::Formation)
        );
    }
}

#[test]
fn all_rows_reach_green_with_a_separate_pole_car() {
    formation(&oval(1.), 2, snapshot, |slot| u8::from(slot == 1));
}

#[test]
fn left_turns_without_yaw_rate_keep_all_rows_on_time() {
    formation(&oval(1.), 2, without_yaw_rate, |slot| u8::from(slot == 1));
}

#[test]
fn right_turns_without_yaw_rate_keep_all_rows_on_time() {
    // Mirror the assignment too. The inside front car is now in slot 2.
    formation(&oval(-1.), 2, without_yaw_rate, |slot| u8::from(slot == 2));
}

#[test]
fn each_lane_reaches_green_when_reports_understate_the_turn_rate() {
    lanes_on_time(40);
}

#[test]
fn one_tick_commands_keep_both_lanes_on_time() {
    lanes_on_time(1);
    run_formation(
        &oval(-1.),
        2,
        |field, _| scaled_turn(field, 0.),
        |slot| slot % 2,
        &[1],
    );
}

#[test]
fn a_short_gap_between_low_readings_does_not_split_the_rows() {
    for commands in [&[1, 40][..], &[1, 1, 40]] {
        run_formation(
            &oval(-1.),
            3,
            |field, steps| scaled_turn(field, if steps == 1 { 0. } else { 0.1 }),
            |slot| (slot - 1) % 3,
            commands,
        );
    }
}

fn scaled_turn(field: &Worker<'_>, scale: f64) -> Traffic {
    let mut report = snapshot(field);
    for car in &mut report.cars {
        car.yaw_rate_rps *= scale;
    }
    report
}

fn lanes_on_time(batch: u32) {
    for (side, scale) in [(1., 0.1), (-1., 0.25)] {
        run_formation(
            &oval(side),
            2,
            |field, _| scaled_turn(field, scale),
            |slot| slot % 2,
            &[batch],
        );
    }
}

#[test]
fn a_command_across_green_restores_the_measured_rate() {
    let course = oval(1.);
    // Put the signal in a turn at tick 5380, halfway through a command.
    let worker = |slot| {
        let entry = Entry {
            slot,
            number: u16::from(slot),
        };
        Worker::new(&course, vec![entry], 1, 0, 3000, 13_450).unwrap()
    };
    let mut inside = worker(1);
    let mut whole = worker(2);
    let mut split = worker(2);
    for car in [&mut inside, &mut whole, &mut split] {
        for _ in 0..13 {
            car.advance(1, 400).unwrap();
        }
    }
    for _ in 0..4 {
        let mut report = snapshot(&inside);
        report.cars[0].yaw_rate_rps *= 0.1;
        inside.advance(1, 40).unwrap();
        whole.advance_with_traffic(1, 40, Some(&report)).unwrap();
        split.advance_with_traffic(1, 40, Some(&report)).unwrap();
    }
    let mut report = snapshot(&inside);
    assert_eq!(report.tick, 5360);
    report.cars[0].yaw_rate_rps *= 0.1;
    whole.advance_with_traffic(1, 40, Some(&report)).unwrap();
    split.advance_with_traffic(1, 20, Some(&report)).unwrap();
    assert_eq!(split.phase(), Phase::Formation);

    // The reference controller sends the original observation at green,
    // advanced by 20 steps with the reported velocities.
    let car = &mut report.cars[0];
    for _ in 0..20 {
        let dt = 1. / f64::from(HZ);
        car.x_m += car.vx_mps * dt;
        car.z_m += car.vz_mps * dt;
        car.yaw_rad += car.yaw_rate_rps * dt;
    }
    report.tick += 20;
    split.advance_with_traffic(1, 20, Some(&report)).unwrap();
    assert_eq!(whole.phase(), Phase::Green);
    assert_eq!(split.phase(), Phase::Green);
    assert!(whole.cars().eq(split.cars()));
}

#[test]
fn leave_room_when_the_inside_car_widens_its_turn() {
    use server_bots_sim::{contact::resolve, dynamics::Vehicle};
    for (side, inside, outside) in [(1., 1, 2), (-1., 2, 1)] {
        let course = oval(side);
        let entry = |slot| Entry {
            slot,
            number: u16::from(slot),
        };
        let worker = |cars| Worker::new(&course, cars, 1, 0, 3000, 60_692).unwrap();
        let mut pair = worker(vec![entry(inside), entry(outside)]);
        let mut driver = worker(vec![entry(outside)]);
        let report = |pair: &Worker<'_>| {
            let mut traffic = snapshot(pair);
            traffic.cars.retain(|c| c.number == u16::from(inside));
            traffic
        };
        while pair.tick() < 6400 {
            driver
                .advance_with_traffic(1, 40, Some(&report(&pair)))
                .unwrap();
            pair.advance(1, 40).unwrap();
        }
        // Reduce the turn rate over 300 ms. Keep the speed constant.
        // Check both rectangles after each 2.5 ms step.
        let mut traffic = report(&pair);
        let initial = traffic.cars[0].yaw_rate_rps;
        let mut braked = false;
        for i in 1..=800 {
            driver.advance_with_traffic(1, 1, Some(&traffic)).unwrap();
            traffic.tick += 1;
            let other = &mut traffic.cars[0];
            let rate = initial + (0.28 * side - initial) * (f64::from(i) / 120.).min(1.);
            let angle = (rate + other.yaw_rate_rps) * 0.5 / f64::from(HZ);
            let (sin, cos) = angle.sin_cos();
            let vx = other.vx_mps * cos - other.vz_mps * sin;
            let vz = other.vx_mps * sin + other.vz_mps * cos;
            other.x_m += (other.vx_mps + vx) * 0.5 / f64::from(HZ);
            other.z_m += (other.vz_mps + vz) * 0.5 / f64::from(HZ);
            other.vx_mps = vx;
            other.vz_mps = vz;
            other.yaw_rate_rps = rate;
            other.yaw_rad += angle;

            let car = driver.cars().next().unwrap().1;
            braked |= car.controls.brake == 1.;
            let mut a = Vehicle::default().body();
            let mut b = a;
            a.center = car.motion.center;
            a.yaw = car.motion.yaw_rad;
            b.center = [other.x_m, other.z_m];
            b.yaw = other.yaw_rad;
            assert!(
                resolve(&mut a, &mut b).unwrap().is_none(),
                "side {side}, step {i}"
            );
        }
        assert!(braked);
    }
}

#[test]
fn allow_for_the_last_turn_when_the_pole_slot_is_empty() {
    // Only group zero runs. There are no observations for the missing car.
    formation(&oval(1.), 1, snapshot, |slot| u8::from(slot == 1));
}

#[test]
fn three_controllers_keep_their_rows_through_the_chicane() {
    formation(&ClosedCourse::mixed().unwrap(), 3, snapshot, |slot| {
        (slot - 1) % 3
    });
}

#[test]
fn three_controllers_keep_their_rows_without_turn_rates_in_the_chicane() {
    formation(
        &ClosedCourse::mixed().unwrap(),
        3,
        without_yaw_rate,
        |slot| (slot - 1) % 3,
    );
}

#[test]
fn separate_lanes_reach_green_without_turn_rates_in_the_chicane() {
    formation(
        &ClosedCourse::mixed().unwrap(),
        2,
        without_yaw_rate,
        |slot| slot % 2,
    );
}

#[test]
fn keep_the_brakes_on_when_a_car_turns_into_the_local_lane() {
    // On the straight the other car moves 30 cm ahead. It then turns
    // across our lane at 0.18 rad/s. Report only every 100 ms.
    let course = ClosedCourse::mixed().unwrap();
    let start = |slot| {
        Worker::new(
            &course,
            vec![Entry {
                slot,
                number: 700 + u16::from(slot),
            }],
            1,
            0,
            0,
            106_800,
        )
        .unwrap()
    };
    for (side, slot) in [(1., 1), (-1., 2)] {
        let mut other = start(slot);
        let mut driver = start(3 - slot);
        let yaw = other.cars().next().unwrap().1.motion.yaw_rad;
        let (sin, cos) = yaw.sin_cos();
        while driver.tick() < 1200 {
            let mut report = without_yaw_rate(&other);
            let car = &mut report.cars[0];
            let t = report.tick as f64 / 1200.;
            let lead = 0.3 * t * t * (3. - 2. * t);
            let speed = 0.6 * t * (1. - t);
            car.x_m += cos * lead;
            car.z_m += sin * lead;
            car.vx_mps += cos * speed;
            car.vz_mps += sin * speed;
            driver.advance_with_traffic(1, 40, Some(&report)).unwrap();
            other.advance(1, 40).unwrap();
        }
        let origin = other.cars().next().unwrap().1.motion;
        let rate = -side * 0.18;
        let radius = origin.speed_mps / rate;
        for i in 0..4 {
            let mut report = without_yaw_rate(&other);
            report.tick = driver.tick();
            let car = &mut report.cars[0];
            car.yaw_rad = yaw + rate * 0.1 * f64::from(i);
            let (s, c) = car.yaw_rad.sin_cos();
            car.x_m += cos * 0.3 + radius * (s - sin);
            car.z_m += sin * 0.3 + radius * (cos - c);
            car.vx_mps = origin.speed_mps * c;
            car.vz_mps = origin.speed_mps * s;
            driver.advance_with_traffic(1, 40, Some(&report)).unwrap();
            if i >= 2 {
                assert_eq!(driver.cars().next().unwrap().1.controls.brake, 1.);
            }
        }
    }
}

#[test]
fn a_new_report_of_a_lane_change_must_still_cause_braking() {
    // At tick 5400 the inside car is on the first bend of the oval.
    // Give both observers the same positions. Only one receives new
    // measurements that confirm the inside car continues straight.
    for (side, inside, outside) in [(1., 1, 2), (-1., 2, 1)] {
        let course = oval(side);
        let entry = |slot| Entry {
            slot,
            number: 700 + u16::from(slot),
        };
        let worker = |cars| Worker::new(&course, cars, 1, 0, 3000, 60_692).unwrap();
        let mut reference = worker((1..=24).map(entry).collect());
        let mut projected = worker(vec![entry(outside)]);
        let mut measured = worker(vec![entry(outside)]);
        let report = |source: &Worker<'_>| {
            let mut traffic = without_yaw_rate(source);
            traffic.cars.retain(|c| c.number == entry(inside).number);
            traffic
        };
        while reference.tick() < 5400 {
            let traffic = report(&reference);
            reference.advance(1, 40).unwrap();
            projected
                .advance_with_traffic(1, 40, Some(&traffic))
                .unwrap();
            measured
                .advance_with_traffic(1, 40, Some(&traffic))
                .unwrap();
        }
        let mut traffic = report(&reference);
        projected
            .advance_with_traffic(1, 40, Some(&traffic))
            .unwrap();
        assert!(projected.cars().next().unwrap().1.controls.brake < 1.);
        let mut first = None;
        for tick in 1..=40 {
            measured.advance_with_traffic(1, 1, Some(&traffic)).unwrap();
            if measured.cars().next().unwrap().1.controls.brake == 1. {
                first.get_or_insert(tick);
            }
            let car = &mut traffic.cars[0];
            car.x_m += car.vx_mps / f64::from(HZ);
            car.z_m += car.vz_mps / f64::from(HZ);
            traffic.tick += 1;
        }
        assert!(
            matches!(first, Some(1..=25)),
            "side {side}, first brake at {first:?}"
        );
    }
}
