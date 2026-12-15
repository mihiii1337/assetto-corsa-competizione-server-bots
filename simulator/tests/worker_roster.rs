//! Apply roster changes before each scheduled tick, even after a delay.
use server_bots_sim::{
    driver::Route,
    pacer::{Pacer, MAX_BATCH},
    pit::Assignment,
    road::Road,
    session::Session,
    timing::Gate,
};
use std::time::Duration;

fn car(slot: u8, x: f64, stalled: bool) -> Assignment {
    Assignment {
        slot,
        route: Route::new(&[[x, 0.], [300., 0.]], 18., 150. - x).unwrap(),
        stalled,
    }
}

fn update_roster(session: &mut Session<'_>, tick: u64) -> Result<(), String> {
    // Both changes occur in the second batch at 316 ms while slot 3 starts.
    match tick {
        80 => session.remove(24),
        92 => session.join(car(1, -80., false)),
        _ => Ok(()),
    }
}

#[test]
fn late_batches_preserve_roster_motion_and_lap_timing() -> Result<(), String> {
    let road =
        Road::new(&[[-100., 0.], [300., 0.]], 6.)?.with_pit(&[[-100., 0.], [150., 0.]], 2.)?;
    let gates = [0., 2., 4.].map(|x| Gate::new([x, 0.], 0., 5.).unwrap());
    let start = || {
        let cars = vec![car(24, -40., false), car(3, -1., true)];
        Session::new(cars, vec![], 1, &road, gates)
    };
    let (mut on_time, mut late) = (start()?, start()?);
    let mut pacer = Pacer::new(800);
    for ms in [1, 3, 3, 316, 726, 1703, 2000] {
        let elapsed = Duration::from_millis(ms);
        loop {
            let due = ms * 400 / 1000 - pacer.completed();
            let batch = pacer.advance_to(elapsed, |tick, deadline| {
                let next = on_time.tick() + 1;
                assert_eq!(tick, next);
                assert_eq!(deadline, Duration::from_micros(next * 2500));
                update_roster(&mut on_time, next)?;
                update_roster(&mut late, tick)?;
                assert_eq!(late.step(true)?, on_time.step(true)?, "tick {tick}");
                assert_eq!(
                    late.clock(3).unwrap().start_ms(),
                    on_time.clock(3).unwrap().start_ms()
                );
                Ok(())
            })?;
            assert_eq!(batch.steps, due.min(MAX_BATCH));
            assert_eq!(batch.pending, due - batch.steps);
            if batch.pending == 0 {
                break;
            }
        }
    }
    assert_eq!(late.tick(), 800);
    assert_eq!(late.restart_count(3), Some(1));
    assert!(late.clock(3).unwrap().start_ms().is_some());
    Ok(())
}
