//! Synthetic boxes on a straight lane. The exit is in the +X direction.
use server_bots_sim::{
    contact::Body,
    driver::Route,
    dynamics::{Vehicle, HZ},
    pit::{Assignment, PitField},
};

const MERGE_M: f64 = 18.0;

fn box_x(slot: u8) -> f64 {
    (1.0 - f64::from(slot)) * 12.5
}

fn assignment(slot: u8) -> Assignment {
    let x = box_x(slot);
    Assignment {
        slot,
        route: Route::new(&[[x, 0.0], [500.0, 0.0]], MERGE_M, 400.0 - x).unwrap(),
        stalled: slot != 24,
    }
}

fn wall(x: f64) -> Body {
    Body {
        center: [x, 0.0],
        half_length: 0.25,
        half_width: 2.0,
        inv_mass: 0.0,
        inv_inertia: 0.0,
        ..Vehicle::default().body()
    }
}

#[test]
fn releases_by_slot_and_keeps_cars_and_samples_in_input_order() {
    // At short intervals the merge limits release. At long intervals the
    // starter delay must not count towards the gap after first motion.
    for (slots, spacing) in [([24, 1, 3], 1), ([3, 24, 1], 7 * HZ)] {
        let mut field = PitField::new(slots.map(assignment).into(), vec![], spacing).unwrap();
        let mut first = [None; 3];
        let mut departures = Vec::<usize>::new();
        for tick in 1..=20 * HZ {
            let release = tick > HZ;
            assert_eq!(field.step(release).unwrap(), 0);
            assert_eq!(field.tick(), u64::from(tick));
            assert_eq!(field.samples().len(), slots.len());
            for (i, slot) in slots.into_iter().enumerate() {
                let car = &field.cars()[i];
                let sample = &field.samples()[i];
                assert_eq!(field.slot(i), Some(slot));
                assert_eq!((sample.tick, sample.slot), (field.tick(), slot));
                assert_eq!(sample.center, car.body().center);
                assert_eq!(sample.speed_mps, car.state().speed_mps);
                if !release {
                    assert_eq!(field.restart_count(i), Some(0));
                }
                if first[i].is_none() && sample.speed_mps > 0.0 {
                    assert!(release);
                    assert_eq!(slot, [1, 3, 24][departures.len()]);
                    if let Some(&previous) = departures.last() {
                        let distance = field.cars()[previous].state().x_m - box_x(slots[previous]);
                        assert!(distance >= MERGE_M + 3.0, "slot {slot} at {distance} m");
                        assert!(field.tick() >= first[previous].unwrap() + u64::from(spacing));
                    }
                    first[i] = Some(field.tick());
                    departures.push(i);
                }
                assert_eq!(field.first_motion(i), first[i]);
                if first[i].is_none() {
                    assert_eq!(sample.center, [box_x(slot), 0.0]);
                    assert_eq!(sample.wheel_rad, [0.0; 4]);
                }
            }
        }
        assert_eq!(departures.len(), 3);
        for (i, slot) in slots.into_iter().enumerate() {
            assert_eq!(field.restart_count(i), Some(u64::from(slot != 24)));
            assert!(field.cars()[i].engine_running());
        }
    }
}

#[test]
fn withdrawing_release_holds_a_starting_car_but_lets_a_moving_car_continue() {
    let mut field = PitField::new(vec![assignment(1), assignment(3)], vec![], 1).unwrap();
    let initial = [field.cars()[0].body(), field.cars()[1].body()];
    assert_eq!(field.step(true).unwrap(), 0);
    assert_eq!(field.restart_count(0), Some(1));
    assert!(!field.cars()[0].engine_running());
    for _ in 0..HZ {
        assert_eq!(field.step(false).unwrap(), 0);
        for (i, body) in initial.iter().enumerate() {
            assert_eq!(field.cars()[i].body(), *body);
            assert_eq!(field.first_motion(i), None);
        }
    }
    assert!(field.cars()[0].engine_running());
    assert_eq!(field.step(true).unwrap(), 0);
    assert_eq!(field.first_motion(0), Some(field.tick()));
    for _ in 0..7 * HZ {
        assert_eq!(field.step(false).unwrap(), 0);
        assert_eq!(field.cars()[1].body(), initial[1]);
        assert_eq!(field.restart_count(1), Some(0));
    }
    assert!(field.cars()[0].state().x_m > MERGE_M + 3.0);
    for _ in 0..HZ {
        assert_eq!(field.step(true).unwrap(), 0);
    }
    assert!(field.first_motion(1).is_some());
    assert_eq!(field.restart_count(0), Some(1));
    assert_eq!(field.restart_count(1), Some(1));
}

#[test]
fn rejects_invalid_slots_and_overlaps_before_the_first_tick() {
    assert!(PitField::new(vec![], vec![], 1).is_err());
    for slot in [0, 1, 25] {
        let other = Assignment {
            slot,
            ..assignment(3)
        };
        assert!(PitField::new(vec![assignment(1), other], vec![], 1).is_err());
    }
    let same_box = Assignment {
        slot: 2,
        ..assignment(1)
    };
    assert!(PitField::new(vec![assignment(1), same_box], vec![], 1).is_err());
    assert!(PitField::new(vec![assignment(1)], vec![wall(0.0)], 1).is_err());
}

#[test]
fn first_contact_stops_the_run() {
    let mut field = PitField::new(vec![assignment(1)], vec![wall(10.0)], 1).unwrap();
    for _ in 0..5 * HZ {
        let contacts = field.step(true).unwrap();
        if contacts > 0 {
            assert_eq!(contacts, 1);
            let tick = field.tick();
            assert!(field.first_motion(0).unwrap() < tick);
            assert!(field.step(true).is_err());
            assert_eq!(field.tick(), tick);
            return;
        }
    }
    panic!("the car did not reach the wall");
}
