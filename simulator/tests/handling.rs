//! Black-box checks of the public vehicle API. Positions are differentiated
//! in world coordinates so yaw during a slide cannot inflate lateral grip.

use server_bots_sim::dynamics::{Controls, State, Vehicle, HZ};

const GAS: Controls = Controls {
    throttle: 1.0,
    brake: 0.0,
    steer: 0.0,
};
const STOP: Controls = Controls {
    throttle: 0.0,
    brake: 1.0,
    steer: 0.0,
};

#[derive(Default)]
struct Run {
    car: Vehicle,
    previous: Option<State>,
    peak_lateral: f64,
    ticks: usize,
}

impl Run {
    fn step(&mut self, controls: Controls) -> State {
        let middle = self.car.state();
        self.car.step(controls);
        let now = self.car.state();
        self.ticks += 1;
        let hz = f64::from(HZ);
        assert!(
            now.x_m.is_finite()
                && now.y_m.is_finite()
                && now.yaw_rad.is_finite()
                && now.yaw_rate_rps.is_finite()
                && (0.0..100.0).contains(&now.speed_mps)
                && (1..=6).contains(&now.gear)
                && (500.0..9500.0).contains(&now.rpm),
            "invalid state at tick {}: {now:?}",
            self.ticks
        );
        let vx = (now.x_m - middle.x_m) * hz;
        let vy = (now.y_m - middle.y_m) * hz;
        // Allow up to 30 m/s² and a 1 cm/s rest threshold.
        assert!((now.speed_mps - middle.speed_mps).abs() <= 30.0 / hz + 0.01);
        assert!((vx.hypot(vy) - middle.speed_mps).abs() <= 15.0 / hz + 0.01);
        if let Some(before) = self.previous {
            let ux = (middle.x_m - before.x_m) * hz;
            let uy = (middle.y_m - before.y_m) * hz;
            let speed = (ux + vx).hypot(uy + vy) * 0.5;
            if speed > 0.1 {
                let lateral = ((ux * vy - uy * vx) * hz / speed).abs();
                self.peak_lateral = self.peak_lateral.max(lateral);
                // Dry envelope with a 1% margin for position differencing.
                let bound = 1.01 * 1.70 * (9.81 + 0.5 * 1.225 * 3.5 / 1390.0 * speed * speed);
                assert!(
                    lateral < bound,
                    "tick {}: {lateral} m/s² at {speed} m/s",
                    self.ticks
                );
            }
        }
        self.previous = Some(middle);
        now
    }

    fn hold(&mut self, controls: Controls, ticks: u32) -> State {
        for _ in 0..ticks {
            self.step(controls);
        }
        self.car.state()
    }
}

#[test]
fn brake_in_a_turn_from_sixth_gear_then_hold_at_rest() {
    assert_eq!(HZ, 400);
    for steer in [-1.0, -0.08, 0.0, 0.08, 1.0] {
        let mut run = Run::default();
        let top = run.hold(GAS, 30 * HZ);
        assert!(top.speed_mps > 65.0 && top.gear == 6);
        let stopped = run.hold(Controls { steer, ..STOP }, 15 * HZ);
        assert_eq!(
            (stopped.speed_mps, stopped.yaw_rate_rps, stopped.gear),
            (0.0, 0.0, 1)
        );
        assert_eq!(
            run.hold(
                Controls {
                    steer: -steer,
                    ..STOP
                },
                5 * HZ
            ),
            stopped
        );
        if steer != 0.0 {
            assert!(run.peak_lateral > 4.0);
        }
    }
}

#[test]
fn slow_stop_and_go_with_lock_changes_does_not_creep_or_roll_back() {
    let mut run = Run::default();
    for cycle in 0..40 {
        let start = run.car.state();
        let steer = if cycle % 2 == 0 { 1.0 } else { -1.0 };
        let moving = run.hold(
            Controls {
                throttle: 0.15,
                steer,
                brake: 0.0,
            },
            HZ,
        );
        assert!((0.3..2.0).contains(&moving.speed_mps));
        let stopped = run.hold(
            Controls {
                steer: -steer,
                ..STOP
            },
            HZ,
        );
        assert_eq!(stopped.speed_mps, 0.0);
        let forward = (stopped.x_m - start.x_m) * start.yaw_rad.cos()
            + (stopped.y_m - start.y_m) * start.yaw_rad.sin();
        assert!(forward > 0.1);
        assert_eq!(run.hold(Controls::default(), HZ), stopped);
    }
}

#[test]
fn alternating_traffic_inputs_keep_lateral_acceleration_bounded() {
    let mut run = Run::default();
    let mut peak_speed: f64 = 0.0;
    for tick in 0..240 * HZ {
        let t = f64::from(tick) / f64::from(HZ);
        let steer = 0.08 * (t * 1.1).sin() + 0.04 * (t * 3.5).sin();
        let (throttle, brake) = match tick % (8 * HZ) {
            n if n < 3 * HZ => (1.0, 0.0),
            n if n < 4 * HZ => (0.0, 0.0),
            n if n < 5 * HZ => (0.0, 0.75),
            n if n < 6 * HZ => (0.6, 0.0),
            _ => (0.0, 0.5),
        };
        let state = run.step(Controls {
            throttle,
            brake,
            steer,
        });
        peak_speed = peak_speed.max(state.speed_mps);
    }
    assert!(peak_speed > 20.0 && run.peak_lateral > 6.0);
    assert_eq!(run.hold(STOP, 12 * HZ).speed_mps, 0.0);
}

#[test]
fn tiny_brake_overlap_does_not_change_the_traction_regime() {
    let gas = Controls { steer: 0.1, ..GAS };
    let overlap = Controls {
        brake: 1e-12,
        ..gas
    };
    let mut baseline = Vehicle::default();
    let mut repeated = Vehicle::default();
    for tick in 1..=4 * HZ {
        // Start each single-tick comparison from an identical state. This
        // distinguishes discontinuities from errors accumulated in a turn.
        let mut single = baseline.clone();
        baseline.step(gas);
        single.step(overlap);
        repeated.step(overlap);
        let a = baseline.state();
        let b = single.state();
        let delta = (a.speed_mps - b.speed_mps).abs() * f64::from(HZ);
        assert!(
            delta < 1e-6,
            "tick {tick}: acceleration changed by {delta} m/s²"
        );
        assert!((a.yaw_rate_rps - b.yaw_rate_rps).abs() < 1e-8);
    }
    let a = baseline.state();
    let b = repeated.state();
    assert!((a.x_m - b.x_m).hypot(a.y_m - b.y_m) < 1e-5);
}

#[test]
fn sustained_turn_has_consistent_direction_and_radius_at_low_speed() {
    let mut run = Run::default();
    let target = 6.0;
    for tick in 0..60 * HZ {
        let error = target - run.car.state().speed_mps;
        let state = run.step(Controls {
            throttle: error.clamp(0.0, 1.0),
            brake: (-error).clamp(0.0, 1.0),
            steer: 0.5,
        });
        if tick > 5 * HZ {
            assert!((5.5..6.5).contains(&state.speed_mps));
            // A 2.8 m wheelbase and 0.225 rad steer imply about 12 m.
            let radius = state.speed_mps / state.yaw_rate_rps;
            assert!((10.0..15.0).contains(&radius), "radius {radius} m");
        }
    }
}
