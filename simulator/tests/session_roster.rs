//! Roster changes between 400 Hz ticks on a straight pit lane.
use server_bots_sim::{
    contact::Body,
    driver::Route,
    dynamics::{Vehicle, HZ},
    motion::Sample,
    pit::Assignment,
    road::{Road, Surface},
    session::Session,
    timing::Gate,
};

fn road() -> Road {
    Road::new(&[[-400., 0.], [300., 0.]], 6.)
        .unwrap()
        .with_pit(&[[-400., 0.], [150., 0.]], 2.)
        .unwrap()
}

fn gates() -> [Gate; 3] {
    [0., 40., 80.].map(|x| Gate::new([x, 0.], 0., 5.).unwrap())
}

fn car(slot: u8, x: f64, y: f64) -> Assignment {
    Assignment {
        slot,
        route: Route::new(&[[x, y], [300., y]], 18., 150. - x).unwrap(),
        stalled: false,
    }
}

#[test]
fn cars_that_stop_again_still_occupy_the_exit() {
    let road = road();
    let entries = vec![car(24, 0., 0.), car(2, -40., 0.), car(3, -52., 0.)];
    let mut session = Session::new(entries, vec![], 1, &road, gates()).unwrap();
    for _ in 0..15 * HZ {
        session.step(true).unwrap();
        if session.first_motion(3).is_some() {
            break;
        }
    }
    for _ in 0..15 * HZ {
        session.step(false).unwrap();
    }
    for slot in [2, 3] {
        assert!(session.first_motion(slot).is_some());
        assert!(session.sample(slot).unwrap().speed_mps < 0.01);
    }
    assert_eq!(session.first_motion(24), None);
    session.join(car(1, -37.5, 0.)).unwrap();
    let release = session.tick() + 1;
    session.step(true).unwrap();
    assert_eq!(session.first_motion(24), Some(release));
    assert_eq!(session.first_motion(1), None);
    for _ in 0..12 * HZ {
        session.step(true).unwrap();
    }
    for slot in [24, 2, 3, 1] {
        assert!(session.sample(slot).unwrap().speed_mps > 1.);
    }
}

#[test]
fn an_empty_session_keeps_time_and_a_reused_slot_has_no_history() {
    let road = road();
    let mut session = Session::new(vec![], vec![], 1, &road, gates()).unwrap();
    for tick in 1..=HZ {
        assert!(session.step(true).unwrap().is_empty());
        assert_eq!(session.tick(), u64::from(tick));
    }
    session
        .join(Assignment {
            stalled: true,
            ..car(24, -1., 0.)
        })
        .unwrap();
    assert_eq!(session.sample(24).unwrap().tick, u64::from(HZ));
    assert_eq!(session.restart_count(24), Some(0));
    for _ in 0..2 * HZ {
        let reports = session.step(true).unwrap();
        assert_eq!(reports.len(), 1);
        assert_eq!(reports[0].motion.slot, 24);
        assert_eq!(reports[0].surface, Surface::Pit);
    }
    assert!(session.clock(24).unwrap().start_ms().unwrap() > 1000);
    assert!(session.first_motion(24).unwrap() > u64::from(HZ));
    assert!(session.sample(24).unwrap().wheel_rad[0] > 0.);
    assert_eq!(session.restart_count(24), Some(1));

    session.remove(24).unwrap();
    assert!(session.is_empty());
    assert!(session.sample(24).is_none());
    assert!(session.clock(24).is_none());
    assert_eq!(session.first_motion(24), None);
    assert_eq!(session.restart_count(24), None);
    assert!(session.remove(24).is_err());
    assert!(session.step(false).unwrap().is_empty());

    let tick = u64::from(3 * HZ + 1);
    session.join(car(24, -30., 0.)).unwrap();
    assert_eq!(session.tick(), tick);
    assert_eq!(
        session.sample(24),
        Some(&Sample {
            slot: 24,
            tick,
            center: [-30., 0.],
            yaw_rad: 0.,
            speed_mps: 0.,
            wheel_rad: [0.; 4],
        })
    );
    let clock = session.clock(24).unwrap();
    assert_eq!(
        (
            clock.start_ms(),
            clock.completed(),
            clock.last(),
            clock.best()
        ),
        (None, 0, None, None)
    );
    assert_eq!(session.restart_count(24), Some(0));
    assert_eq!(session.first_motion(24), None);
    assert_eq!(session.step(true).unwrap()[0].motion.tick, tick + 1);
    assert_eq!(session.first_motion(24), Some(tick + 1));
}

#[test]
fn all_four_wheel_centres_must_be_in_the_pit_lane() {
    let road = road();
    let mut session = Session::new(vec![], vec![], 1, &road, gates()).unwrap();
    // At y = 1.21 m the left wheels are outside, but the right wheels
    // still give a pit surface report. At y = 4 m all wheels are on track.
    for y in [1.21, 4.] {
        assert!(Session::new(vec![car(1, 0., y)], vec![], 1, &road, gates()).is_err());
        assert!(session.join(car(1, 0., y)).is_err());
        assert!(session.is_empty());
    }
    session.join(car(1, 0., 1.2)).unwrap();
    assert_eq!(session.len(), 1);
}

#[test]
fn rejected_changes_preserve_motion_clocks_and_the_release_queue() {
    let road = road();
    let wall = Body {
        center: [-120., 0.],
        inv_mass: 0.,
        inv_inertia: 0.,
        ..Vehicle::default().body()
    };
    let start = || {
        let leader = Assignment {
            stalled: true,
            ..car(3, -1., 0.)
        };
        let cars = vec![car(24, -80., 0.), leader, car(8, -40., 0.)];
        Session::new(cars, vec![wall], HZ, &road, gates()).unwrap()
    };
    let (mut session, mut reference) = (start(), start());
    for _ in 0..3 * HZ {
        session.step(true).unwrap();
        reference.step(true).unwrap();
    }
    let x = session.sample(3).unwrap().center[0];
    assert!(x > 5.);
    assert!(session.clock(3).unwrap().start_ms().is_some());
    assert_eq!(session.first_motion(8), None);
    for (slot, box_x) in [
        (0, -160.),
        (25, -160.),
        (3, -160.),
        (1, -120.),
        (1, -80.),
        (1, x),
    ] {
        assert!(session.join(car(slot, box_x, 0.)).is_err());
    }
    for slot in [0, 1, 25] {
        assert!(session.remove(slot).is_err());
    }
    assert_eq!(session.len(), 3);
    assert_eq!(session.tick(), reference.tick());
    for slot in [3, 8, 24] {
        assert_eq!(session.sample(slot), reference.sample(slot));
        assert_eq!(session.first_motion(slot), reference.first_motion(slot));
        assert_eq!(session.restart_count(slot), reference.restart_count(slot));
        assert_eq!(
            session.clock(slot).unwrap().start_ms(),
            reference.clock(slot).unwrap().start_ms()
        );
    }
    for _ in 0..4 * HZ {
        assert_eq!(session.step(true).unwrap(), reference.step(true).unwrap());
    }
    assert!(session.first_motion(8).is_some());
    assert_eq!(session.first_motion(24), None);
}

#[test]
fn removing_the_last_departure_preserves_spacing_from_first_motion() {
    let road = road();
    for empty_interval in [false, true] {
        let mut session = Session::new(vec![], vec![], HZ, &road, gates()).unwrap();
        if !empty_interval {
            session.join(car(24, -40., 0.)).unwrap();
        }
        session
            .join(Assignment {
                stalled: true,
                ..car(1, 0., 0.)
            })
            .unwrap();
        for _ in 0..HZ {
            session.step(true).unwrap();
            if session.first_motion(1).is_some() {
                break;
            }
        }
        let departure = session.first_motion(1).unwrap();
        assert!(departure > 1);
        assert_eq!(session.restart_count(1), Some(1));
        session.remove(1).unwrap();
        if empty_interval {
            assert!(session.step(true).unwrap().is_empty());
            session.join(car(24, -40., 0.)).unwrap();
        }
        let due = departure + u64::from(HZ);
        for tick in session.tick() + 1..due {
            session.step(true).unwrap();
            assert_eq!(session.tick(), tick);
            assert_eq!(session.first_motion(24), None);
            assert_eq!(session.sample(24).unwrap().center, [-40., 0.]);
        }
        session.step(true).unwrap();
        assert_eq!(session.first_motion(24), Some(due));
        assert_eq!(session.restart_count(24), Some(0));
    }
}

#[test]
fn a_starter_in_progress_stays_with_its_slot_when_the_first_car_leaves() {
    let road = road();
    let stalled = || Assignment {
        stalled: true,
        ..car(3, -1., 0.)
    };
    let cars = vec![car(24, -40., 0.), stalled()];
    let mut session = Session::new(cars, vec![], HZ, &road, gates()).unwrap();
    let mut reference = Session::new(vec![stalled()], vec![], HZ, &road, gates()).unwrap();
    for _ in 0..HZ / 5 {
        session.step(true).unwrap();
        reference.step(true).unwrap();
    }
    assert_eq!(session.restart_count(3), Some(1));
    assert_eq!(session.first_motion(3), None);
    session.remove(24).unwrap();
    session.join(car(8, -80., 0.)).unwrap();
    assert_eq!(session.restart_count(8), Some(0));
    for _ in 0..2 * HZ {
        session.step(true).unwrap();
        reference.step(true).unwrap();
        assert_eq!(session.sample(3), reference.sample(3));
        assert_eq!(session.restart_count(3), Some(1));
    }
    assert!(session.first_motion(3).is_some());
    assert_eq!(session.first_motion(3), reference.first_motion(3));
    assert_eq!(session.first_motion(8), None);
}

#[test]
fn a_new_box_must_be_clear_of_approaching_traffic() {
    let road = road();
    let mut session = Session::new(vec![car(3, -100., 0.)], vec![], 0, &road, gates()).unwrap();
    for _ in 0..8 * HZ {
        session.step(true).unwrap();
    }
    let leader = *session.sample(3).unwrap();
    assert!(leader.speed_mps > 15.);
    let box_x = leader.center[0] + 6.;
    assert!(session.join(car(4, box_x, 0.)).is_err());
    assert_eq!(session.sample(3), Some(&leader));
    assert!(session.clock(4).is_none());
    for _ in 0..2 * HZ {
        session.step(true).unwrap();
    }
    // It is safe to use the same box once the car has passed.
    session.join(car(4, box_x, 0.)).unwrap();
    assert!(session.sample(3).unwrap().center[0] > box_x + 20.);
}

#[test]
fn a_waiting_car_can_leave_if_it_blocks_a_new_lower_slot() {
    for gap in [4.9, 5.7, 6., 12., 25., 27.] {
        release_in_front(gap);
    }
}

fn release_in_front(gap: f64) {
    let road = road();
    let mut session = Session::new(vec![car(24, -10., 0.)], vec![], HZ, &road, gates()).unwrap();
    session.step(false).unwrap();
    session.join(car(2, -10. - gap, 0.)).unwrap();
    session.step(true).unwrap();
    assert_eq!(session.first_motion(24), Some(2));
    assert_eq!(session.first_motion(2), None);
    for _ in 0..7 * HZ {
        session.step(true).unwrap();
    }
    assert!(session.first_motion(2).unwrap() > 2 + u64::from(HZ));
}

#[test]
fn a_lower_slot_cannot_interrupt_the_current_starter() {
    let road = road();
    let starter = Assignment {
        stalled: true,
        ..car(18, 0., 0.)
    };
    let mut session = Session::new(vec![starter], vec![], 0, &road, gates()).unwrap();
    session.step(true).unwrap();
    assert_eq!(session.restart_count(18), Some(1));
    session.join(car(1, -80., 0.)).unwrap();
    for _ in 0..HZ {
        session.step(true).unwrap();
        assert_eq!(session.first_motion(1), None);
    }
    assert_eq!(session.restart_count(18), Some(1));
    assert!(session.first_motion(18).is_some());
}

#[test]
fn a_blocked_starter_loses_priority_while_the_lane_is_closed() {
    let road = road();
    let starter = Assignment {
        stalled: true,
        ..car(18, 0., 0.)
    };
    let mut session = Session::new(vec![starter], vec![], 0, &road, gates()).unwrap();
    session.step(true).unwrap();
    session
        .join(Assignment {
            slot: 24,
            route: Route::new(&[[10., 0.], [-300., 0.]], 18., 160.).unwrap(),
            stalled: false,
        })
        .unwrap();
    for _ in 0..HZ {
        session.step(true).unwrap();
    }
    assert!(session.first_motion(18).is_none());
    assert!(session.first_motion(24).is_none());
    session.remove(24).unwrap();
    session.join(car(1, -80., 0.)).unwrap();
    session.step(true).unwrap();
    assert_eq!(session.first_motion(1), Some(session.tick()));
    assert_eq!(session.first_motion(18), None);
}

#[test]
fn removing_a_cranking_car_releases_its_reservation_and_starter() {
    let road = road();
    let starter = Assignment {
        stalled: true,
        ..car(18, 0., 0.)
    };
    let mut session = Session::new(vec![starter], vec![], HZ, &road, gates()).unwrap();
    session.step(true).unwrap();
    session.remove(18).unwrap();
    session.join(car(1, 0., 0.)).unwrap();
    session.join(car(18, -80., 0.)).unwrap();
    session.step(true).unwrap();
    assert_eq!(session.first_motion(1), Some(2));
    assert_eq!(session.first_motion(18), None);
    assert_eq!(session.restart_count(18), Some(0));
}

#[test]
fn no_further_steps_or_changes_after_a_contact() {
    let road = road();
    let wall = Body {
        center: [12., 0.],
        inv_mass: 0.,
        inv_inertia: 0.,
        ..Vehicle::default().body()
    };
    let mut session = Session::new(vec![car(4, 0., 0.)], vec![wall], 0, &road, gates()).unwrap();
    let failure = (0..5 * HZ).find_map(|_| session.step(true).err()).unwrap();
    assert!(failure.contains("contact"));
    let at = session.tick();
    assert!(session.remove(4).is_err());
    assert!(session.join(car(5, -80., 0.)).is_err());
    assert!(session.step(false).is_err());
    assert_eq!(session.tick(), at);
}

#[test]
fn a_full_field_can_replace_the_first_slot_and_release_it_first() {
    let road = road();
    let cars = (1..=24)
        .map(|slot| car(slot, -12.5 * f64::from(slot), 0.))
        .collect();
    let mut session = Session::new(cars, vec![], HZ, &road, gates()).unwrap();
    assert_eq!(session.step(false).unwrap().len(), 24);
    session.remove(1).unwrap();
    assert_eq!(session.len(), 23);
    session.join(car(1, 0., 0.)).unwrap();
    assert_eq!(session.step(true).unwrap().len(), 24);
    assert_eq!(session.first_motion(1), Some(2));
    for slot in 2..=24 {
        assert_eq!(session.first_motion(slot), None);
        assert_eq!(session.sample(slot).unwrap().tick, 2);
    }
}
