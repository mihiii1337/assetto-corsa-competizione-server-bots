//! A change to the start clock must preserve the cars identified at release.
use misano_bridge::independent::{Entry, LocalCar, Worker};
use server_bots_sim::{race::ClosedCourse, rolling::Phase};

fn schedule(bounds: &[u32]) -> Vec<u8> {
    let mut body = vec![40, 7];
    for &ms in bounds {
        body.push(1);
        body.extend((ms as f32).to_le_bytes());
    }
    body.extend(std::iter::repeat_n(0, 7 - bounds.len()));
    let mut tail = [0; 23];
    tail[18] = 10;
    body.extend(tail);
    body
}

fn exchange([left, right]: &mut [Worker<'_>; 2], ticks: u32) {
    let a = left.snapshot();
    let b = right.snapshot();
    left.advance_with_traffic(1, ticks, Some(&b)).unwrap();
    right.advance_with_traffic(1, ticks, Some(&a)).unwrap();
}

#[test]
fn the_same_schedule_before_release_gives_the_same_response_to_a_leader() {
    let course = ClosedCourse::new(&server_bots_sim::race::outline(), [100., 600., 1100.]).unwrap();
    let local = vec![LocalCar {
        car_id: 4,
        number: 6,
    }];
    let mut grid = vec![63, 4];
    for id in 1..=4 {
        grid.extend([id, 0, 0, 0, 0, 0, 0, 0]);
    }
    let first = schedule(&[0, 1000]);
    let full = schedule(&[0, 1000, 2000, 12000]);
    let mut group = [&full, &first, &first].map(|clock| {
        Worker::from_server(&course, local.clone(), 1, 0, &grid, clock, None).unwrap()
    });
    for worker in &mut group {
        worker.advance(1, 399).unwrap();
    }
    group[1].signal(1, &full).unwrap();
    group[2].signal(1, &full).unwrap();
    group[2].regrid(1, &grid).unwrap();
    let leader = Worker::new(
        &course,
        vec![Entry {
            number: 76,
            slot: 1,
        }],
        1,
        0,
        1000,
        12000,
    )
    .unwrap();
    for worker in &mut group {
        let mut traffic = leader.snapshot();
        worker.advance(1, 1).unwrap();
        traffic.tick = worker.tick();
        worker.advance_with_traffic(1, 1, Some(&traffic)).unwrap();
        traffic.cars.clear();
        traffic.tick = worker.tick();
        worker.advance_with_traffic(1, 399, Some(&traffic)).unwrap();
        for _ in 0..3 {
            worker.advance(1, 400).unwrap();
        }
        traffic = leader.snapshot();
        let car = worker.cars().next().unwrap().1;
        traffic.cars[0].x_m = car.station_m + 7.5;
        traffic.cars[0].vx_mps = car.velocity_mps[0];
        traffic.tick = worker.tick();
        worker.advance_with_traffic(1, 1, Some(&traffic)).unwrap();
    }
    let states = group.each_ref().map(|w| *w.cars().next().unwrap().1);
    assert_eq!(states[0], states[1]);
    assert_eq!(states[0], states[2]);
}

#[test]
fn repeated_signals_keep_both_columns_together_through_the_last_bend() {
    let course = ClosedCourse::mixed().unwrap();
    let id = |slot: u8| 900 - u16::from(slot);
    let mut grid = vec![63, 24];
    for slot in 1..=24 {
        grid.extend(id(slot).to_le_bytes());
        grid.extend([0; 6]);
    }
    // The 300 m approach takes 16.610 s after the three-second hold.
    let columns = [1, 2].map(|first| {
        (first..=24)
            .step_by(2)
            .map(|slot| Entry {
                slot,
                number: 100 + u16::from(slot),
            })
            .collect::<Vec<_>>()
    });
    let release = schedule(&[0, 3000]);
    let formation = schedule(&[0, 3000, 5100]);
    let green = schedule(&[0, 3000, 5100, 19610, 95000, 115000]);
    let mut drivers = columns.each_ref().map(|cars| {
        let local = cars
            .iter()
            .map(|entry| LocalCar {
                car_id: id(entry.slot),
                number: entry.number,
            })
            .collect();
        Worker::from_server(&course, local, 1, 0, &grid, &release, Some(300.)).unwrap()
    });
    let mut reference = columns
        .map(|cars| Worker::with_formation(&course, cars, 1, 0, 3000, 19610, Some(300.)).unwrap());

    let mut updates = 0;
    // Exchange traffic every 100 ms. Stop at tick 7844 and then take the
    // first green step separately to check both sides of the transition.
    for ticks in std::iter::repeat_n(40, 196).chain([4, 1, 39]) {
        let pole = drivers[0].cars().next().unwrap().1.station_m;
        if updates < 2 && pole >= -285. {
            // The cars are too far from the grid to identify partners again.
            for driver in &mut drivers {
                driver.signal(1, &formation).unwrap();
            }
            updates += 1;
        }
        if drivers[0].tick() == 7440 {
            assert_eq!(updates, 2);
            for driver in &mut drivers {
                driver.signal(1, &green).unwrap();
            }
        }
        exchange(&mut drivers, ticks);
        exchange(&mut reference, ticks);
        for (actual, expected) in drivers.iter().zip(&reference) {
            let tick = expected.tick();
            assert_eq!(actual.tick(), tick);
            assert_eq!(actual.phase(), expected.phase());
            assert_eq!(actual.cars().len(), 12);
            for (car, other) in actual.cars().zip(expected.cars()) {
                assert_eq!(car, other, "tick {tick}, car {}", car.0);
                if actual.phase() == Phase::Formation {
                    assert!(car.1.motion.speed_mps * 3.6 <= 70.);
                }
            }
        }
        if drivers[0].tick() == 7844 {
            assert_eq!(drivers[0].phase(), Phase::Formation);
            assert!(drivers[0].cars().next().unwrap().1.station_m.abs() < 0.1);
        }
    }
    assert!(drivers.iter().all(|w| w.phase() == Phase::Green));
}
