use server_bots_sim::{
    formation::{Formation, Start},
    road::Road,
    scene::start_grid,
};

#[test]
fn motion_follows_the_stalled_slot_in_both_grid_orders() -> Result<(), String> {
    const START_TICKS: u64 = 160; // 400 ms at 400 Hz
    for slots in [[24_u8, 3, 15], [3, 15, 24]] {
        let mut grid = Formation::new(&slots.map(usize::from))?;
        let mut cars = grid.cars(Start::Standing)?;
        let initial = slots.map(|slot| match slot {
            24 => [-99.0, -1.75],
            3 => [-9.0, 1.75],
            15 => [-63.0, 1.75],
            _ => unreachable!(),
        });
        for (i, car) in cars.iter_mut().enumerate() {
            assert_eq!(car.body().center, initial[i]);
            if slots[i] == 3 {
                car.stall();
            }
        }
        let road = Road::new(&[[-110., 0.], [100., 0.]], 3.)?;
        let (mut field, mut sink) = start_grid(&road, &slots, cars)?;
        for tick in 1..=START_TICKS + 1 {
            let controls = grid.controls(field.cars(), true)?;
            assert!(field.step(controls)?.is_empty());
            let samples = sink.record(tick, field.cars())?;
            assert_eq!(samples.len(), slots.len());
            for (i, &slot) in slots.iter().enumerate() {
                let car = &field.cars()[i];
                let sample = samples[i];
                assert_eq!((sample.slot, sample.tick), (slot, tick));
                assert_eq!(sample.center, car.body().center);
                assert_eq!(sample.speed_mps, car.state().speed_mps);
                assert_eq!(field.restart_count(i), Some(u64::from(slot == 3)));
                assert_eq!(car.engine_running(), slot != 3 || tick >= START_TICKS);
                if slot == 3 && tick <= START_TICKS {
                    assert_eq!(sample.center, initial[i]);
                    assert_eq!(sample.speed_mps, 0.0);
                    assert_eq!(sample.wheel_rad, [0.0; 4]);
                } else {
                    assert!(sample.center[0] > initial[i][0]);
                    assert!(sample.speed_mps > 0.0);
                    assert!(sample.wheel_rad.iter().all(|&angle| angle > 0.0));
                }
            }
        }
    }
    Ok(())
}
