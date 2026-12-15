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

fn oval() -> ClosedCourse {
    // Reduce the turn radius from 60 m to 40 m. The last turn limits
    // the time available to close a gap before green.
    let points: Vec<_> = outline()
        .into_iter()
        .map(|[x, y]| [x * 2. / 3., y * 2. / 3.])
        .collect();
    ClosedCourse::new(&points, [100., 350., 700.]).unwrap()
}

fn formation(course: &ClosedCourse, groups: u8, owner: impl Fn(u8) -> u8) {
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
            Worker::new(course, entries, 1, 0, 3000, green_ms).unwrap()
        })
        .collect();

    let mut approach = false;
    while fields[0].tick() < green_tick {
        let tick = fields[0].tick();
        let ticks = (green_tick - tick).min(40) as u32;
        let before: Vec<_> = fields.iter().map(snapshot).collect();
        for (index, field) in fields.iter_mut().enumerate() {
            let mut cars: Vec<_> = before
                .iter()
                .enumerate()
                .filter(|(i, _)| *i != index)
                .flat_map(|(_, t)| t.cars.iter().copied())
                .collect();
            // Lose the first report at release. Change the order on each
            // update so a driver must identify the other cars by number.
            if tick == 3 * u64::from(HZ) {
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
    formation(&oval(), 2, |slot| u8::from(slot == 1));
}

#[test]
fn allow_for_the_last_turn_when_the_pole_slot_is_empty() {
    // Only group zero runs. There are no observations for the missing car.
    formation(&oval(), 1, |slot| u8::from(slot == 1));
}

#[test]
fn three_controllers_keep_their_rows_through_the_chicane() {
    formation(&ClosedCourse::mixed().unwrap(), 3, |slot| (slot - 1) % 3);
}
