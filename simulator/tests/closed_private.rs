//! Local geometry only. Do not put position files in the repository.
use server_bots_sim::{race::ClosedCourse, trajectory};
use std::{env, fs};

type TestResult = Result<(), Box<dyn std::error::Error>>;

fn field(variable: &str) -> TestResult {
    let text = fs::read_to_string(env::var_os(variable).ok_or(variable)?)?;
    let points = trajectory::positions(&text)?;
    let course = ClosedCourse::from_recording(&points, 640.)?;
    let mut height = [0_f64; 2];
    let mut grade = [0_f64; 2];
    for metre in 0..course.length_m() as u32 {
        let (y, rise) = course.profile_at(f64::from(metre));
        height = [height[0].min(y), height[1].max(y)];
        grade = [grade[0].min(rise), grade[1].max(rise)];
    }
    assert!((8.0..9.0).contains(&(height[1] - height[0])));
    assert!(grade[0] < -0.005 && grade[1] > 0.005);
    println!(
        "{variable} | height range {:.2} m | grades {:.2}% to {:+.2}%",
        height[1] - height[0],
        100. * grade[0],
        100. * grade[1]
    );
    let mut slots = std::array::from_fn(|i| (i + 1) as u8);
    let run = |slots: &[u8; 24]| {
        course
            .run(slots, |_| true)?
            .ok_or_else(|| "incomplete race".to_owned())
    };
    let result = run(&slots)?;
    assert_eq!(result.rows.len(), 24);
    assert!(result.approach_kmh[0] >= 69.8 && result.approach_kmh[1] <= 70.);
    for row in &result.rows {
        assert!(row
            .laps
            .iter()
            .all(|lap| lap.invalid.is_none() && !lap.sectors_ms.contains(&0)));
    }
    slots.reverse();
    assert_eq!(result, run(&slots)?);
    println!("{variable} | {:.1} m | 24 finishers, 48 valid race laps, both orders agree | green {}, last {}, winner {} ms, speed {:.5} to {:.5} km/h",course.length_m(),result.green,result.last,result.rows[0].elapsed_ms,result.approach_kmh[0],result.approach_kmh[1]);
    Ok(())
}

#[test]
#[ignore = "local position trace"]
fn long_route() -> TestResult {
    field("ACC_BOT_LONG_TRACE")
}
#[test]
#[ignore = "local position trace"]
fn second_route() -> TestResult {
    field("ACC_BOT_TRACE_26")
}
#[test]
#[ignore = "local position trace"]
fn third_route() -> TestResult {
    field("ACC_BOT_TRACE_93")
}
