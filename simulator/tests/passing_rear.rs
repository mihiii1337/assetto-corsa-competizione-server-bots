use server_bots_sim::{
    contact::{resolve, Body},
    dynamics::{Vehicle, HZ},
    race::{outline, AssignedCar, AssignedField, ClosedCourse},
    rolling::Phase,
};

const LANE: f64 = 1.75;
const DT: f64 = 1. / HZ as f64;

fn course() -> ClosedCourse {
    // Move the first turn of the synthetic oval to extend both straights.
    let mut points = outline();
    for [x, _] in &mut points {
        if *x > 200. {
            *x += 1800.;
        }
    }
    ClosedCourse::new(&points, [100., 1500., 3200.]).unwrap()
}

fn start(course: &ClosedCourse, green_seconds: u32) -> AssignedField<'_> {
    let mut field = AssignedField::new(course, &[1]).unwrap();
    for _ in 0..6 * HZ {
        field.step(Phase::Formation).unwrap();
    }
    for _ in 0..green_seconds * HZ {
        field.step(Phase::Green).unwrap();
    }
    field
}

fn observed(x: f64, y: f64, speed: f64) -> Body {
    Body {
        center: [x, y],
        velocity: [speed, 0.],
        ..Vehicle::default().body()
    }
}

fn step(
    field: &mut AssignedField<'_>,
    traffic: &mut [Body],
    numbers: &[u16],
    leader_decel: f64,
) -> AssignedCar {
    let car = field
        .step_with_numbered_traffic(Phase::Green, traffic, numbers)
        .unwrap()[0];
    let mut own = Body {
        center: car.motion.center,
        yaw: car.motion.yaw_rad,
        velocity: car.velocity_mps,
        yaw_rate: car.state.yaw_rate_rps,
        ..Vehicle::default().body()
    };
    // The driver sees the start of the step. Check the rectangles at the end.
    for (i, other) in traffic.iter_mut().enumerate() {
        let speed = other.velocity[0];
        if i == 0 {
            other.velocity[0] = (speed - leader_decel * DT).max(0.);
        }
        other.center[0] += 0.5 * (speed + other.velocity[0]) * DT;
        other.center[1] += other.velocity[1] * DT;
        let mut probe = *other;
        assert!(
            resolve(&mut own, &mut probe).unwrap().is_none(),
            "contact with car {} at tick {}",
            numbers[i],
            car.motion.tick
        );
    }
    car
}

fn returned_in_front(car: &AssignedCar, leader: &Body) -> bool {
    let [x, y] = car.motion.center;
    x > leader.center[0] + 12. && (y - LANE).abs() < 0.15
}

fn slow_start(course: &ClosedCourse) -> AssignedField<'_> {
    let mut field = AssignedField::new(course, &[1]).unwrap();
    // Release at about 11 m/s. A 64 m lane change takes several seconds.
    for _ in 0..6 * HZ / 5 {
        field.step(Phase::Formation).unwrap();
    }
    field
}

#[test]
fn stay_behind_the_leader_until_the_stopped_car_is_clear_of_the_lane_change() {
    let course = course();
    let mut field = slow_start(&course);
    let x = field.cars()[0].motion.center[0];
    let mut traffic = [observed(x + 12., LANE, 10.), observed(x + 60., -LANE, 0.)];
    for _ in 0..22 * HZ {
        let car = step(&mut field, &mut traffic, &[301, 707], 0.);
        let [x, y] = car.motion.center;
        if x < traffic[1].center[0] + 4.8 {
            assert!(x < traffic[0].center[0]);
            assert!((y - LANE).abs() < 0.3, "pulled out into a blocked lane");
        } else if returned_in_front(&car, &traffic[0]) {
            return;
        }
    }
    panic!("the driver did not pass the stopped car and then the leader");
}

#[test]
fn wait_for_oncoming_and_diagonal_traffic_before_pulling_out() {
    let course = course();
    for (gap, y, vx, vy) in [
        (120., -LANE, -15., 0.),
        (170., -LANE, -30., 0.),
        (-130., 3.95, 36., -0.87),
    ] {
        let mut field = slow_start(&course);
        let x = field.cars()[0].motion.center[0];
        let mut other = observed(x + gap, y, vx);
        other.velocity[1] = vy;
        other.yaw = vy.atan2(vx);
        let mut traffic = [observed(x + 12., LANE, 10.), other];
        // Limit the check to the straight while both observed cars are on the road.
        let mut started = false;
        for _ in 0..9 * HZ {
            let car = step(&mut field, &mut traffic, &[301, 707], 0.);
            let [x, y] = car.motion.center;
            let dx = traffic[1].center[0] - x;
            let clear = if vx < 0. { dx < -4.8 } else { dx > 4.8 };
            if !clear {
                assert!(x < traffic[0].center[0]);
                assert!((y - LANE).abs() < 0.3, "early lane change for gap {gap} m");
            } else if LANE - y > 0.3 {
                started = true;
                break;
            }
        }
        assert!(started, "driver did not use the clear lane for gap {gap} m");
    }
}

#[test]
fn a_blocker_can_prevent_a_return_after_the_outward_move() {
    let course = course();
    for (gap, speed, blocker_speed) in [
        (345., 18., -65.),
        (595., 22., -65.),
        (110., 18., 0.),
        (295., 30., 0.),
    ] {
        let mut field = start(&course, 0);
        let x = field.cars()[0].motion.center[0];
        let mut blocker = observed(x + gap, -LANE, blocker_speed);
        if blocker_speed < 0. {
            blocker.yaw = std::f64::consts::PI;
        }
        let mut traffic = [observed(x + 12., LANE, speed), blocker];
        let mut complete = false;
        for _ in 0..32 * HZ {
            let car = step(&mut field, &mut traffic, &[301, 707], 0.);
            let [x, y] = car.motion.center;
            if traffic[1].center[0] > x - 4.8 {
                assert!((y - LANE).abs() < 0.3);
            } else if returned_in_front(&car, &traffic[0]) {
                complete = true;
                break;
            }
        }
        assert!(complete, "pass incomplete with an initial gap of {gap} m");
    }
}

#[test]
fn leave_room_for_a_faster_car_in_the_original_lane_if_the_leader_departs() {
    let course = course();
    let mut field = start(&course, 0);
    let x = field.cars()[0].motion.center[0];
    let mut traffic = [observed(x + 42., LANE, 22.), observed(x - 66., LANE, 50.)];
    let mut departed = false;
    for _ in 0..18 * HZ {
        departed |= LANE - field.cars()[0].motion.center[1] > 0.65;
        let car = if departed {
            step(&mut field, &mut traffic[1..], &[707], 0.)
        } else {
            step(&mut field, &mut traffic, &[301, 707], 0.)
        };
        if departed && returned_in_front(&car, &traffic[1]) {
            return;
        }
    }
    panic!("the driver did not clear the original lane and return ahead of car 707");
}

#[test]
fn let_the_car_behind_pass_before_changing_lanes_under_braking() {
    let course = course();
    let mut field = start(&course, 6);
    let x = field.cars()[0].motion.center[0];
    let mut traffic = [observed(x + 45., LANE, 22.), observed(x - 45., -LANE, 50.)];
    let mut rear_clear = false;
    let mut alongside = false;
    for _ in 0..16 * HZ {
        let car = step(&mut field, &mut traffic, &[301, 707], 0.);
        let [x, y] = car.motion.center;
        rear_clear |= traffic[1].center[0] > x + 12.;
        if !rear_clear {
            assert!(
                (y - LANE).abs() < 0.3,
                "left the lane before car 707 passed"
            );
        }
        if (traffic[0].center[0] - x).abs() < 4.8 {
            assert!(LANE - y > 2.5);
            alongside = true;
        }
        if returned_in_front(&car, &traffic[0]) {
            assert!(rear_clear && alongside);
            return;
        }
    }
    panic!("the driver did not pass car 301 and return to the starting lane");
}

#[test]
fn finish_the_pass_when_the_leader_brakes_to_a_stop_during_the_lane_change() {
    let course = course();
    let mut field = start(&course, 4);
    let x = field.cars()[0].motion.center[0];
    let mut traffic = [observed(x + 30., LANE, 18.)];
    let mut braking = false;
    for _ in 0..16 * HZ {
        braking |= LANE - field.cars()[0].motion.center[1] > 0.65;
        let decel = if braking { 8. } else { 0. };
        let car = step(&mut field, &mut traffic, &[301], decel);
        if traffic[0].velocity[0] == 0. && returned_in_front(&car, &traffic[0]) {
            return;
        }
    }
    assert_eq!(traffic[0].velocity[0], 0., "the leader did not stop");
    let car = field.cars()[0].motion;
    panic!(
        "pass incomplete at {:.2} m/s, {:.2} m to leader, {:.2} m from starting lane",
        car.speed_mps,
        traffic[0].center[0] - car.center[0],
        (car.center[1] - LANE).abs()
    );
}
