//! Check both directions and reverse the input order for each drive.
mod observer;

use observer::Observer;
use server_bots_sim::{
    dynamics::HZ,
    road::Road,
    rolling::{PassingField, Phase},
};

fn pair(leader: u8) -> Result<(), String> {
    let chaser = leader + 10;
    let centre = [[0., 0.], [2100., 0.]];
    let road = Road::new(&centre, 5.)?;
    let mut first = PassingField::new(&[leader, chaser], &centre, 140., &road, &[(leader, 22.)])?;
    let mut second = PassingField::new(&[chaser, leader], &centre, 140., &road, &[(leader, 22.)])?;
    let mut check = Observer::new(leader, chaser);
    check.observe(first.samples(), first.commands())?;
    for (phase, seconds) in [(Phase::Hold, 3), (Phase::Formation, 6), (Phase::Green, 20)] {
        for _ in 0..seconds * HZ {
            first.step(phase)?;
            second.step(phase)?;
            check.observe(first.samples(), first.commands())?;
            if !first.samples().iter().eq(second.samples().iter().rev())
                || !first.commands().iter().eq(second.commands().iter().rev())
            {
                return Err(format!(
                    "slot order changed the pass at tick {}",
                    first.samples()[0].tick
                ));
            }
        }
    }
    let result = check.finish()?;
    println!("Slot {chaser} passed slot {leader} at tick {} | back in lane at tick {} | minimum side clearance {:.3} m",result.pass_tick,result.return_tick,result.min_clearance_m);
    Ok(())
}

pub fn run() -> Result<(), String> {
    pair(1)?;
    pair(2)?;
    println!("Synthetic pass | 2 directions, 2 input orders, 0 contacts");
    Ok(())
}

#[test]
fn the_same_driver_can_pass_again_one_lap_later() -> Result<(), String> {
    use crate::test_course::{course_with_laps, station, LAP_M};
    let line = course_with_laps(1., 5);
    let road = Road::new(&line, 5.)?;
    let mut field = PassingField::new(&[1, 11], &line, 140., &road, &[(1, 22.)])?;
    let mut distance = [0., -45.];
    let mut passes = 0;
    let mut home = 0;
    for (phase, seconds) in [(Phase::Hold, 3), (Phase::Formation, 6), (Phase::Green, 150)] {
        for _ in 0..seconds * HZ {
            field.step(phase)?;
            let mut lane = [0.; 2];
            for (i, car) in field.samples().iter().enumerate() {
                let (s, y) = station(car.center[0], car.center[1], 1.);
                let movement = (s - distance[i] + 0.5 * LAP_M).rem_euclid(LAP_M) - 0.5 * LAP_M;
                assert!((-0.001..0.25).contains(&movement));
                distance[i] += movement;
                lane[i] = y;
            }
            let gap = distance[1] - distance[0];
            if gap >= f64::from(passes) * LAP_M {
                assert_eq!(home, passes);
                assert!(lane[0] - lane[1] > 3.);
                passes += 1;
            }
            if passes > home && gap > f64::from(home) * LAP_M + 12. && lane[1] > 1.6 {
                home += 1;
            }
        }
    }
    assert_eq!((passes, home), (2, 2));
    Ok(())
}
