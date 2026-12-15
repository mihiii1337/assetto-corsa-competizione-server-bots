use super::{outline, ClosedCourse};
use crate::{
    formation::OFFSET_M,
    rolling::Phase,
    test_course::{station, LAP_M},
};

#[test]
fn a_car_can_return_to_its_lane_across_the_fourth_lap_boundary() -> Result<(), String> {
    let course = ClosedCourse::new(&outline(), [100., 800., 1415.])?;
    // At this pace, slot 11 laps slot 1 just before the signal. Its
    // return to the left lane spans the change of the local station.
    let mut field = course.passing_field_with_limits(&[1, 11], &[(1, 24.85)])?;
    let mut distance = [0, 1].map(|i| field.station(i) - course.pole_m);
    let boundary = 4. * LAP_M;
    for _ in 0..course.limit_ticks() {
        let phase = if distance[0] < course.length_m() {
            Phase::Formation
        } else {
            Phase::Green
        };
        field.step(phase)?; // A contact or a wheel off the road stops the run.

        // Measure progress on the exact oval independently of the planner.
        let before = distance[1];
        let mut lane = [0.; 2];
        for (i, car) in field.samples().iter().enumerate() {
            let (s, offset) = station(car.center[0], car.center[1], 1.);
            let step = (s - distance[i] + 0.5 * LAP_M).rem_euclid(LAP_M) - 0.5 * LAP_M;
            assert!((-0.001..0.25).contains(&step));
            distance[i] += step;
            lane[i] = offset;
            assert!((field.station(i) - course.pole_m - distance[i]).abs() < 0.1);
        }

        let gap = distance[1] - distance[0] - LAP_M;
        if gap.abs() <= 4.8 {
            assert!(lane[0] - lane[1] > 3.);
        }
        if before < boundary && distance[1] >= boundary {
            assert!(gap > 12.);
            assert!(lane[1].abs() < 1.);
        }
        if before < boundary + 150. && distance[1] >= boundary + 150. {
            assert!((lane[1] - OFFSET_M).abs() < 0.15);
        }
        if distance.iter().all(|s| *s > boundary + 150.) {
            return Ok(());
        }
    }
    Err("both cars must complete more than four laps".into())
}
