use server_bots_sim::{
    dynamics::HZ,
    race::{AssignedField, ClosedCourse},
    rolling::Phase,
};

#[test]
fn keep_the_speed_along_the_road_below_the_limit_on_a_rise_and_a_descent() {
    let points = server_bots_sim::test_course::course(1.);
    for slope in [-0.18, 0.18] {
        let mut recording = Vec::new();
        for pair in points.windows(2) {
            let [x, z] = pair[0];
            let [u, v] = pair[1];
            for i in 0..4 {
                let t = f64::from(i) * 0.25;
                let x = x + t * (u - x);
                let y = slope * (x - 120.).clamp(0., 100.);
                recording.push([x, y, z + t * (v - z)]);
            }
        }
        let course = ClosedCourse::from_recording(&recording, 140.).unwrap();
        let mut field = AssignedField::new(&course, &[1, 2, 19, 20]).unwrap();
        let mut peak = [0.0_f64; 4];
        for _ in 0..25 * HZ {
            for (i, car) in field.step(Phase::Formation).unwrap().iter().enumerate() {
                let [vx, vz] = car.velocity_mps;
                let (sin, cos) = car.motion.yaw_rad.sin_cos();
                let vy = (vx * cos + vz * sin) * car.grade;
                let speed = 3.6 * vx.hypot(vz).hypot(vy);
                assert!(
                    speed <= 70.,
                    "{speed} km/h at {} m, grade {}",
                    car.station_m,
                    car.grade
                );
                if car.grade.abs() > 0.17 {
                    peak[i] = peak[i].max(speed);
                }
            }
        }
        assert!(peak.iter().all(|v| *v > 69.8), "{peak:?}");
    }
}
