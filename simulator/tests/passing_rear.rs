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

#[test]
fn stay_behind_the_leader_until_the_stopped_car_is_clear_of_the_lane_change() {
    let course = course();
    let mut field = AssignedField::new(&course, &[1]).unwrap();
    // Release at about 11 m/s. The stopped car is inside the 64 m lane change.
    for _ in 0..6 * HZ / 5 {
        field.step(Phase::Formation).unwrap();
    }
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
