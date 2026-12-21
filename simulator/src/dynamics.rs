//! Planar single-track model for a generic rear-wheel-drive GT car on dry
//! pavement. The vehicle parameters are estimates. SI units except where
//! indicated.

use crate::contact::Body;
use std::f64::consts::TAU;

pub const HZ: u32 = 400;
const DT: f64 = 1.0 / HZ as f64;
const MASS: f64 = 1390.0;
const WEIGHT: f64 = MASS * 9.81;
const YAW_INERTIA: f64 = 2300.0;
pub(crate) const FRONT_ARM: f64 = 1.45; // CG to front axle, m
pub(crate) const REAR_ARM: f64 = 1.35;
const WHEELBASE: f64 = FRONT_ARM + REAR_ARM;
const CG_HEIGHT: f64 = 0.36;
// Below this speed (m/s), brake force varies with wheel speed.
const BRAKE_SPEED: f64 = 0.1;
// Effective dry envelope for one reference run. With 3.5 m² assumed for
// downforce, the 99th percentile of implied combined grip was about 1.70.
// Positions alone cannot identify tire and aerodynamic parameters separately.
const GRIP: f64 = 1.70;
const FRONT_GRIP: f64 = 1.55;
const DOWNFORCE_AREA: f64 = 3.5;
const DRAG_AREA: f64 = 1.05;
pub const WHEEL_RADIUS: f64 = 0.33;
const RATIOS: [f64; 6] = [11.2, 8.1, 6.35, 5.15, 4.30, 3.70]; // includes final drive
const IDLE_RPM: f64 = 1000.0;
const START_TICKS: u32 = HZ * 400 / 1000;
const UPSHIFT_RPM: f64 = 7900.0;
pub(crate) const MAX_UPSHIFT_RPM: f64 = 8300.0;
const TORQUE_FADE_RPM: f64 = 300.0;
const DOWNSHIFT_RPM: f64 = 4800.0;
const SHIFT_MARGIN_RPM: f64 = 400.0;
const SHIFT_TICKS: u32 = HZ * 80 / 1000;
pub const MAX_STEER_RAD: f64 = 0.45;

/// Keep the model's ratio spacing between fifth and sixth gears.
pub(crate) fn model_sixth_ratio(fifth: f64) -> f64 {
    fifth * (RATIOS[5] / RATIOS[4])
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Controls {
    /// Pedal travel from 0 to 1.
    pub throttle: f64,
    pub brake: f64,
    /// Normalized road-wheel steering from -1 to 1. Positive turns left.
    pub steer: f64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct State {
    /// World position of the center of gravity. Initially facing +x, +y to the left.
    pub x_m: f64,
    pub y_m: f64,
    pub yaw_rad: f64,
    /// Magnitude of velocity at the center of gravity.
    pub speed_mps: f64,
    pub yaw_rate_rps: f64,
    pub rpm: f64,
    /// One-based forward gear.
    pub gear: u8,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Engine {
    Stopped,
    Starting(u32), // Elapsed starter ticks.
    Running,
}

#[derive(Clone, Debug)]
pub struct Vehicle {
    state: State,
    engine: Engine,
    ratios: [f64; 6],
    upshift_rpm: f64,
    forward: f64,
    lateral: f64,
    longitudinal_accel: f64,
    road_accel: f64,
    shift_ticks: u32,
    shift_start_rpm: f64,
    braking_reduction: f64,
    shaft_reduction: f64,
    wheels: Option<crate::gearing::WheelResponse>,
    wheel_factors: [f64; 2],
    rear_transfer: f64,
    pub(crate) front_direction: (f64, f64), // sine and cosine of the applied steering angle
}

// Estimate the rear force per unit of rear load during straight acceleration.
// Use the same level road, load transfer and resistance as the vehicle.
pub(crate) fn drive_load(speed: f64, accel: f64) -> f64 {
    let pressure = 0.5 * 1.225 * speed * speed;
    let rear = (WEIGHT * FRONT_ARM + MASS * accel * CG_HEIGHT) / WHEELBASE
        + 0.55 * pressure * DOWNFORCE_AREA;
    (MASS * accel + pressure * DRAG_AREA + 0.014 * WEIGHT) / rear
}

impl Default for Vehicle {
    fn default() -> Self {
        Self {
            state: State {
                rpm: IDLE_RPM,
                gear: 1,
                ..State::default()
            },
            engine: Engine::Running,
            ratios: RATIOS,
            upshift_rpm: UPSHIFT_RPM,
            forward: 0.0,
            lateral: 0.0,
            longitudinal_accel: 0.0,
            road_accel: 0.0,
            shift_ticks: 0,
            shift_start_rpm: 0.,
            braking_reduction: 0.,
            shaft_reduction: 0.,
            wheels: None,
            wheel_factors: [1.; 2],
            rear_transfer: 0.,
            front_direction: (0., 1.),
        }
    }
}

fn input(value: f64, minimum: f64) -> f64 {
    if value.is_finite() {
        value.clamp(minimum, 1.0)
    } else {
        0.0
    }
}

/// Tire forces in wheel coordinates. Regularize slip near rest. Model ideal
/// anti-lock braking by reserving lateral grip first under braking.
fn axle(
    vx: f64,
    vy: f64,
    drive: f64,
    brake: f64,
    load: f64,
    stiffness: f64,
    grip: f64,
) -> (f64, f64) {
    let fx = drive - brake * (vx / BRAKE_SPEED).clamp(-1.0, 1.0);
    let fy = -stiffness * vy.atan2(vx.abs().max(1.5));
    let limit = grip * load;
    // Cancel opposing pedal forces before choosing the tire response. A
    // barely touched brake must not give all grip to cornering under power.
    // When sliding backwards, braking can add to the forward engine force.
    // In that case let the brakes use only the remaining grip.
    let traction = fx.clamp(0.0, drive);
    if brake == 0.0 || traction > 0.0 {
        let scale = limit / traction.hypot(fy).max(limit);
        if fx == traction || scale < 1.0 {
            return (traction * scale, fy * scale);
        }
    }
    let fy = fy.clamp(-limit, limit);
    let mut available = (limit * limit - fy * fy).sqrt();
    if vx > 0.0 {
        // A fit to braking under lateral load. The friction circle still
        // limits the resultant force. Driving in reverse needs no such cap.
        available = available.min((1.38 * load - 0.44 * fy * fy / load).max(0.0));
    }
    (fx.clamp(-available, available), fy)
}

impl Vehicle {
    /// Use one initial speed and gear for a straight-line test. The shaft
    /// speed follows from the gear ratio. No later observation can set it.
    pub fn rolling(speed_mps: f64, gear: u8) -> Result<Self, String> {
        Self::with_ratios(speed_mps, gear, RATIOS)
    }

    pub fn with_ratios(speed_mps: f64, gear: u8, ratios: [f64; 6]) -> Result<Self, String> {
        if !(0.0..=120.0).contains(&speed_mps) || !(1..=6).contains(&gear) {
            return Err("invalid initial speed or gear".into());
        }
        if ratios.iter().any(|r| !(1.0..=30.0).contains(r))
            || ratios.windows(2).any(|r| r[0] <= r[1])
        {
            return Err("expected six decreasing forward gear ratios".into());
        }
        let mut car = Self {
            ratios,
            ..Self::default()
        };
        car.state.gear = gear;
        car.state.speed_mps = speed_mps;
        car.forward = speed_mps;
        car.state.rpm = car.rpm();
        Ok(car)
    }

    /// Set the same initial transmission for a rolling test and a field car.
    pub fn with_calibration(
        speed_mps: f64,
        gear: u8,
        calibration: crate::gearing::Calibration,
    ) -> Result<Self, String> {
        let mut car = Self::with_ratios(speed_mps, gear, calibration.ratios())?;
        car.set_response(calibration);
        Ok(car)
    }

    /// Apply the field settings at placement, before the first step.
    pub(crate) fn set_gearing(&mut self, calibration: crate::gearing::Calibration) {
        debug_assert_eq!(self.state.speed_mps, 0.);
        self.ratios = calibration.ratios();
        self.set_response(calibration);
    }

    fn set_response(&mut self, calibration: crate::gearing::Calibration) {
        self.upshift_rpm = calibration.upshift_rpm().unwrap_or(UPSHIFT_RPM);
        self.braking_reduction = calibration.braking_reduction().unwrap_or(0.);
        self.wheels = calibration.wheel_response();
    }

    /// Front and rear wheel rotation relative to free rolling for this step.
    pub fn wheel_factors(&self) -> [f64; 2] {
        self.wheel_factors
    }

    /// Scale for the change of the rear wheel speed difference under power.
    pub fn rear_transfer(&self) -> f64 {
        self.rear_transfer
    }

    pub fn state(&self) -> State {
        self.state
    }

    /// Speed to the left of the vehicle, in the vehicle frame.
    pub(crate) fn lateral_speed_mps(&self) -> f64 {
        self.lateral
    }

    /// Stop the engine without changing the position or motion of the car.
    pub fn stall(&mut self) {
        self.engine = Engine::Stopped;
        // A restart must not resume an interrupted shift at the old rpm.
        self.shift_ticks = 0;
        self.shift_start_rpm = 0.;
        self.shaft_reduction = 0.;
        self.state.rpm = 0.0;
    }

    /// The starter alone cannot supply drive torque.
    pub fn engine_running(&self) -> bool {
        self.engine == Engine::Running
    }

    pub(crate) fn start_if_stopped(&mut self) -> bool {
        if self.engine != Engine::Stopped
            || self.state.speed_mps != 0.0
            || self.state.yaw_rate_rps != 0.0
        {
            return false;
        }
        self.engine = Engine::Starting(0);
        true
    }

    /// Apply one shift threshold from a separate calibration drive.
    pub fn with_upshift_rpm(mut self, rpm: f64) -> Result<Self, String> {
        if !(6000.0..=MAX_UPSHIFT_RPM).contains(&rpm) {
            return Err(format!(
                "expected a shift threshold from 6000 to {MAX_UPSHIFT_RPM} rpm"
            ));
        }
        self.upshift_rpm = rpm;
        Ok(self)
    }

    /// Set the initial pose in the test field. Velocity is in body axes.
    pub fn place(&mut self, x_m: f64, y_m: f64, yaw_rad: f64) {
        self.state.x_m = x_m;
        self.state.y_m = y_m;
        self.state.yaw_rad = yaw_rad;
    }

    /// Generic 4.8 by 2.0 metre rectangle centred on the model origin.
    pub fn body(&self) -> Body {
        let (s, c) = self.state.yaw_rad.sin_cos();
        Body {
            center: [self.state.x_m, self.state.y_m],
            velocity: [
                c * self.forward - s * self.lateral,
                s * self.forward + c * self.lateral,
            ],
            yaw: self.state.yaw_rad,
            yaw_rate: self.state.yaw_rate_rps,
            half_length: 2.4,
            half_width: 1.0,
            inv_mass: 1. / MASS,
            inv_inertia: 1. / YAW_INERTIA,
        }
    }

    pub(crate) fn apply_body(&mut self, body: Body) {
        self.place(body.center[0], body.center[1], body.yaw);
        let [vx, vy] = body.velocity;
        let (s, c) = body.yaw.sin_cos();
        self.forward = c * vx + s * vy;
        self.lateral = -s * vx + c * vy;
        self.state.yaw_rate_rps = body.yaw_rate;
        self.state.speed_mps = vx.hypot(vy);
        self.state.rpm = self.rpm();
    }

    // A taller first gear gives less force for the same engine torque.
    // Limit the change in pedal response for very small fitted ratios.
    pub(crate) fn first_gear_gain(&self) -> f64 {
        if self.state.gear == 1 {
            (RATIOS[0] / self.ratios[0]).clamp(1., 1.5)
        } else {
            1.
        }
    }

    fn ratio(&self) -> f64 {
        self.ratios[self.state.gear as usize - 1]
    }

    fn shaft_rpm(&self, gear: u8) -> f64 {
        self.forward / WHEEL_RADIUS * self.ratios[gear as usize - 1] * 60.0 / TAU
    }

    fn rpm(&self) -> f64 {
        match self.engine {
            Engine::Stopped => 0.0,
            Engine::Starting(ticks) => IDLE_RPM * ticks as f64 / START_TICKS as f64,
            Engine::Running => {
                let target =
                    (self.shaft_rpm(self.state.gear) * (1. - self.shaft_reduction)).max(IDLE_RPM);
                if self.shift_ticks == 0 || self.shift_start_rpm == 0. {
                    return target;
                }
                let remaining = f64::from(self.shift_ticks) / f64::from(SHIFT_TICKS);
                target + (self.shift_start_rpm - target) * remaining
            }
        }
    }

    fn lower_gear_safe(&self, lower: u8, slowing: bool) -> bool {
        let free = self.shaft_rpm(lower);
        if !slowing || self.shaft_reduction == 0. {
            return free <= self.upshift_rpm - SHIFT_MARGIN_RPM;
        }
        // The grade can change during the cut. Allow for a 20% descent
        // throughout, even if the driver releases the brake at the crest.
        // Use total speed in case the car straightens during the shift.
        let gain = 9.81 * 0.20 * f64::from(SHIFT_TICKS) * DT;
        let released =
            (self.state.speed_mps + gain) / WHEEL_RADIUS * self.ratios[lower as usize - 1] * 60.
                / TAU;
        free * (1. - self.shaft_reduction) <= self.upshift_rpm - SHIFT_MARGIN_RPM
            && released <= self.upshift_rpm - 50.
    }

    fn drive_force(&mut self, throttle: f64, brake: f64) -> f64 {
        // Keep drive torque available up to the calibrated shift point.
        let fade_start = self.upshift_rpm.max(8000.0);
        if self.shift_ticks == 0 {
            let old = self.state.gear;
            // Use the lower gear sooner during deceleration. Keep room
            // below the upshift threshold after the torque cut.
            let slowing = brake > 0.1 && self.longitudinal_accel < -0.5;
            // A rolling test can start just above the usual upshift point
            // under braking. Avoid an upshift followed by an immediate
            // downshift. Keep the high-rpm limit and allow acceleration.
            let allow_upshift = brake <= 0.1
                || (throttle > brake && self.longitudinal_accel > 0.0)
                || self.state.rpm > fade_start;
            if allow_upshift
                && self.state.rpm > self.upshift_rpm
                && (old as usize) < self.ratios.len()
            {
                self.state.gear += 1;
            } else if (self.state.rpm < DOWNSHIFT_RPM || slowing)
                && old > 1
                && self.lower_gear_safe(old - 1, slowing)
            {
                self.state.gear -= 1;
            }
            if self.state.gear != old {
                self.shift_start_rpm =
                    if self.state.gear < old && slowing && self.shaft_reduction > 0. {
                        self.state.rpm
                    } else {
                        0.
                    };
                self.shift_ticks = SHIFT_TICKS;
            }
        }
        if self.shift_ticks > 0 {
            self.shift_ticks -= 1;
            return 0.0;
        }
        // The previous step includes any clutch slip at low speed.
        let rpm = self.state.rpm;
        let torque = if rpm < 3000.0 {
            390.0 + (rpm - IDLE_RPM) * 0.09
        } else if rpm < 6000.0 {
            570.0 + (rpm - 3000.0) * 0.01
        } else {
            let cutoff = fade_start + TORQUE_FADE_RPM;
            (600.0 - (rpm - 6000.0) * 0.06) * ((cutoff - rpm) / TORQUE_FADE_RPM).clamp(0.0, 1.0)
        };
        throttle * torque.max(0.0) * self.ratio() * 0.85 / WHEEL_RADIUS
    }

    /// Advance exactly one tick. No wall clock or external simulation is used.
    pub fn step(&mut self, controls: Controls) {
        self.step_on_grade(controls, 0.0);
    }

    /// Apply a 50 km/h pit limiter for one level-road step. Reduce the
    /// throttle request near the limit. Never add throttle or brake.
    pub fn step_pit_limited(&mut self, mut controls: Controls) {
        const LIMIT_MPS: f64 = 50.0 / 3.6;
        const BAND_MPS: f64 = 0.75;
        let ceiling = ((LIMIT_MPS - self.state.speed_mps) / BAND_MPS).clamp(0.0, 1.0);
        controls.throttle = input(controls.throttle, 0.0).min(ceiling);
        self.step(controls);
    }

    /// Grade is rise divided by horizontal run. Positive is uphill in the
    /// forward direction. The caller supplies a finite grade within ±0.20.
    /// Grade changes the forces only. Motion stays planar with no pitch or bank.
    pub(crate) fn step_on_grade(&mut self, controls: Controls, grade: f64) {
        self.step_with_launch(controls, grade, false);
    }

    pub(crate) fn step_with_launch(
        &mut self,
        controls: Controls,
        grade: f64,
        timed_formation: bool,
    ) {
        let brake = input(controls.brake, 0.0);
        // Decouple at rest against a held brake. At speed the pedals
        // request independent forces that oppose each other at the rear.
        let coupled = (self.forward / 10.0).clamp(0.0, 1.0);
        // Give a full stop priority at the last tenth of brake travel.
        let cut = (brake * (1.0 - coupled)).max(10.0 * brake - 9.0);
        let (sin, cos) = (input(controls.steer, -1.0) * MAX_STEER_RAD).sin_cos();
        self.front_direction = (sin, cos);
        let braking = brake * 1.65 * WEIGHT;
        let (throttle, drive, coast) = if self.engine_running() {
            let throttle = input(controls.throttle, 0.0) * (1.0 - cut);
            let shifting = self.shift_ticks != 0;
            let drive = self.drive_force(throttle, brake);
            let coast = if shifting || self.shift_ticks != 0 {
                0.0
            } else {
                0.16 * WEIGHT * coupled * (1.0 - throttle)
            };
            (throttle, drive, coast)
        } else {
            (0.0, 0.0, 0.0)
        };
        let speed = self.state.speed_mps;
        let pressure = 0.5 * 1.225 * speed * speed;
        let downforce = pressure * DOWNFORCE_AREA;
        // Grade = tan(angle). Resolve weight normal and parallel to the road.
        let normal_weight = WEIGHT / (1.0 + grade * grade).sqrt();
        let slope_force = normal_weight * grade;
        let normal = normal_weight + downforce;
        // Use the previous tick's tire forces and resistance at road level.
        // Gravity acts through the CG and adds no transfer moment.
        let transfer = MASS * self.road_accel * CG_HEIGHT / WHEELBASE;
        let front_load = (normal_weight * REAR_ARM / WHEELBASE + 0.45 * downforce - transfer)
            .clamp(0.05 * normal, 0.95 * normal);

        let u = self.forward;
        let v = self.lateral;
        let r = self.state.yaw_rate_rps;
        let front_v = v + FRONT_ARM * r;
        let (fx, fy) = axle(
            u * cos + front_v * sin,
            front_v * cos - u * sin,
            0.0,
            0.68 * braking,
            front_load,
            120_000.0,
            FRONT_GRIP,
        );
        let front_x = fx * cos - fy * sin;
        let front_y = fx * sin + fy * cos;
        let (rear_x, rear_y) = axle(
            u,
            v - REAR_ARM * r,
            drive,
            0.32 * braking + coast,
            normal - front_load,
            165_000.0,
            GRIP,
        );

        if let Some(response) = self.wheels {
            self.wheel_factors =
                response.factors(coupled, fx / front_load, rear_x / (normal - front_load));
            self.rear_transfer = response.transfer(self.wheel_factors[1], u, r, throttle);
        }

        // Scale the measured reduction with the rear braking force.
        // Use the force after tire limits and opposing pedal requests.
        // The next shift decision uses the load from this step.
        self.shaft_reduction = if self.braking_reduction > 0. && self.engine_running() {
            let load_fraction = (-rear_x / (1.38 * (normal - front_load))).clamp(0., 1.);
            self.braking_reduction * load_fraction * coupled
        } else {
            0.
        };

        // Integrate in the current body's fixed axes, then rotate velocity
        // into the new body frame. Resistance opposes the direction of travel.
        let resistance = (pressure * DRAG_AREA + 0.014 * normal_weight) / speed.max(0.1);
        let mut road_force = front_x + rear_x - resistance * u;
        if grade != 0.0 && braking > 0.0 && speed < BRAKE_SPEED {
            // Near rest, axle() uses only part of the brake force. Bound the
            // speed at both axles and use the spare force to stop and hold.
            let axle_speed = speed + FRONT_ARM * r.abs();
            let spare = braking * (1.0 - axle_speed / BRAKE_SPEED).max(0.0);
            let stop_force = slope_force - MASS * u / DT;
            road_force = stop_force.clamp(road_force - spare, road_force + spare);
        }
        self.road_accel = road_force / MASS;
        self.longitudinal_accel = (road_force - slope_force) / MASS;
        let du = self.longitudinal_accel * DT;
        let dv = (front_y + rear_y - resistance * v) / MASS * DT;
        let dr = (FRONT_ARM * front_y - REAR_ARM * rear_y) / YAW_INERTIA * DT;
        let dyaw = (r + dr * 0.5) * DT;
        let (sy, cy) = self.state.yaw_rad.sin_cos();
        self.state.x_m += ((u + du * 0.5) * cy - (v + dv * 0.5) * sy) * DT;
        self.state.y_m += ((u + du * 0.5) * sy + (v + dv * 0.5) * cy) * DT;
        self.state.yaw_rate_rps += dr;
        self.state.yaw_rad += dyaw;
        let (s, c) = dyaw.sin_cos();
        self.forward = (u + du) * c + (v + dv) * s;
        self.lateral = (v + dv) * c - (u + du) * s;
        self.state.speed_mps = self.forward.hypot(self.lateral);
        if throttle == 0.0
            && braking >= slope_force.abs()
            && self.state.speed_mps < 0.01
            && self.state.yaw_rate_rps.abs() < 0.01
        {
            self.forward = 0.0;
            self.lateral = 0.0;
            self.state.speed_mps = 0.0;
            self.state.yaw_rate_rps = 0.0;
        }
        if let Engine::Starting(ticks) = self.engine {
            self.engine = if ticks + 1 == START_TICKS {
                Engine::Running
            } else {
                Engine::Starting(ticks + 1)
            };
        }
        let previous_rpm = self.state.rpm;
        self.state.rpm = self.rpm();
        // Model a slipping clutch at the start of a timed formation.
        // A 25% loss of leverage requests the full 4800 rpm at full
        // throttle. These limits are estimates. The shaft takes over
        // when it reaches the requested speed. Do not change the ratio.
        if timed_formation
            && self.engine_running()
            && self.state.gear == 1
            && self.shift_ticks == 0
            && brake == 0.
        {
            let loss = (1. - self.ratios[0] / RATIOS[0]).clamp(0., 0.25);
            let request = IDLE_RPM + (4800. - IDLE_RPM) * throttle * (loss / 0.25);
            let limit = previous_rpm + 16_000. * DT;
            self.state.rpm = self.state.rpm.max(request.min(limit));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const GAS: Controls = Controls {
        throttle: 1.0,
        brake: 0.0,
        steer: 0.0,
    };

    fn run(vehicle: &mut Vehicle, controls: Controls, seconds: u32) -> State {
        for _ in 0..seconds * HZ {
            vehicle.step(controls);
        }
        vehicle.state()
    }

    #[test]
    fn timed_launch_uses_the_clutch_until_the_shaft_catches_up() {
        let mut car = Vehicle::with_ratios(0., 1, [8.5, 7., 5.5, 4.6, 3.9, 3.3]).unwrap();
        car.step_with_launch(Controls { brake: 1., ..GAS }, 0., true);
        assert_eq!((car.state.speed_mps, car.state.rpm), (0., IDLE_RPM));
        let mut normal = car.clone();
        for _ in 0..HZ {
            normal.step(GAS);
            car.step_with_launch(GAS, 0., true);
        }
        assert!(car.state.speed_mps > normal.state.speed_mps);
        assert!(car.state.rpm > car.shaft_rpm(1));
        assert!(car.state.rpm <= 4800.);
        for _ in 0..2 * HZ {
            car.step_with_launch(GAS, 0., true);
        }
        assert_eq!(car.state.gear, 1);
        assert!(car.state.rpm > 4800.);
        assert_eq!(car.state.rpm, car.shaft_rpm(1));
    }

    #[test]
    fn zero_grade_preserves_the_level_straight_run() {
        let mut flat = Vehicle::default();
        let mut graded = flat.clone();
        for tick in 0..10 * HZ {
            let command = Controls {
                throttle: if tick < 8 * HZ { 1.0 } else { 0.0 },
                brake: if tick >= 9 * HZ { 1.0 } else { 0.0 },
                steer: 0.0,
            };
            flat.step(command);
            graded.step_on_grade(command, 0.0);
            assert_eq!(graded.state(), flat.state());
        }
        // Reference after 8 s on throttle, 1 s coasting and 1 s braking.
        assert!((graded.state().x_m - 344.80150705906055).abs() < 1e-8);
        assert!((graded.state().speed_mps - 31.851129869204755).abs() < 1e-8);
    }

    #[test]
    fn coasting_resolves_gravity_once_and_reduces_rolling_resistance() {
        let mut car = Vehicle::rolling(20.0, 2).unwrap();
        car.stall(); // Isolate the road and air forces from engine braking.
        for grade in [0.20_f64, -0.20, 0.0] {
            let speed = car.forward;
            let angle = grade.atan();
            let drag = 0.5 * 1.225 * speed * speed * DRAG_AREA;
            let resistance = drag / MASS + 0.014 * 9.81 * angle.cos();
            car.step_on_grade(Controls::default(), grade);
            let accel = (car.forward - speed) / DT;
            assert!((accel + resistance + 9.81 * angle.sin()).abs() < 1e-10);
            assert!((car.road_accel + resistance).abs() < 1e-10);
        }
    }

    #[test]
    fn rear_grip_uses_normal_weight_and_the_previous_road_force() {
        // First gear at this speed gives more drive than the rear tires can use.
        let mut car = Vehicle::rolling(8.0, 1).unwrap();
        let mut transfer = 0.0;
        for grade in [0.20_f64, -0.20] {
            let speed = car.forward;
            let pressure = 0.5 * 1.225 * speed * speed;
            let weight = WEIGHT * grade.atan().cos();
            let rear = weight * FRONT_ARM / WHEELBASE + 0.55 * pressure * DOWNFORCE_AREA + transfer;
            let force = GRIP * rear - pressure * DRAG_AREA - 0.014 * weight;
            car.step_on_grade(GAS, grade);
            let accel = (car.forward - speed) / DT;
            assert!((accel - (force - weight * grade) / MASS).abs() < 1e-10);
            transfer = force * CG_HEIGHT / WHEELBASE;
        }
    }

    #[test]
    fn braking_from_speed_stops_sooner_uphill_and_later_downhill() {
        let brake = Controls {
            brake: 1.0,
            ..Controls::default()
        };
        let distance = |grade| {
            let mut car = Vehicle::rolling(20.0, 2).unwrap();
            for _ in 0..3 * HZ {
                let before = car.forward;
                car.step_on_grade(brake, grade);
                assert!((0.0..=before).contains(&car.forward));
                assert!(before - car.forward < 20.0 * DT);
            }
            let stop = car.state();
            assert_eq!(stop.speed_mps, 0.0);
            car.step_on_grade(brake, grade);
            assert_eq!(car.state(), stop);
            stop.x_m
        };
        let flat = distance(0.0);
        assert!((0.7..1.2).contains(&(flat - distance(0.10))));
        assert!((0.9..1.5).contains(&(distance(-0.10) - flat)));
    }

    #[test]
    fn brakes_hold_on_both_slopes_and_release_allows_rollback() {
        for grade in [-0.10_f64, 0.10] {
            let mut car = Vehicle::default();
            let rest = car.state();
            let hold = Controls {
                brake: 0.07,
                steer: 0.6,
                ..Controls::default()
            };
            for _ in 0..3 * HZ {
                car.step_on_grade(hold, grade);
                assert_eq!(car.state(), rest);
            }
            assert!((car.road_accel - 9.81 * grade.atan().sin()).abs() < 1e-10);
            let mut weak = car.clone();
            weak.step_on_grade(
                Controls {
                    brake: 0.04,
                    ..hold
                },
                grade,
            );
            assert!(weak.forward * grade < 0.0);

            for _ in 0..HZ {
                car.step_on_grade(Controls::default(), grade);
            }
            assert!((0.75..0.90).contains(&(-grade.signum() * car.forward)));
            assert!((0.38..0.45).contains(&(-grade.signum() * car.state().x_m)));
        }
    }

    #[test]
    fn stationary_with_bad_input_and_under_braking() {
        let mut car = Vehicle::default();
        let rest = car.state();
        let invalid = Controls {
            throttle: f64::NAN,
            brake: f64::INFINITY,
            steer: f64::NEG_INFINITY,
        };
        assert_eq!(run(&mut car, invalid, 1), rest);
        assert_eq!(
            run(
                &mut car,
                Controls {
                    brake: 1.0,
                    steer: 1.0,
                    ..GAS
                },
                1
            ),
            rest
        );
    }

    #[test]
    fn simultaneous_drive_and_cornering_share_grip() {
        let (x, y) = axle(20.0, 10.0, 10_000.0, 0.0, 4000.0, 140_000.0, GRIP);
        assert!(x > 0.0 && y < 0.0);
        assert!((x.hypot(y) - 4000.0 * GRIP).abs() < 1e-8);
    }

    #[test]
    fn overlapping_pedals_are_continuous_at_net_zero_and_in_reverse() {
        let epsilon = 1e-7;
        for lateral in [0.1, 8.0] {
            // Cross zero net force with and without saturated lateral grip.
            let force = |brake| axle(15.0, lateral, 4000.0, brake, 3500.0, 140_000.0, GRIP);
            let zero = force(4000.0);
            assert_eq!(zero.0, 0.0);
            for side in [-epsilon, epsilon] {
                let (x, y) = force(4000.0 + side);
                assert!(x.hypot(y - zero.1) < 2.0 * epsilon);
            }
            let reverse = |brake| axle(-15.0, lateral, 4000.0, brake, 3500.0, 140_000.0, GRIP);
            let (x, y) = reverse(0.0);
            let (bx, by) = reverse(epsilon);
            assert!((bx - x).hypot(by - y) < 2.0 * epsilon);
        }
    }

    #[test]
    fn accelerates_shifts_coasts_and_stops() {
        let mut car = Vehicle::default();
        let fast = run(&mut car, GAS, 8);
        assert!(fast.speed_mps > 35.0 && fast.speed_mps < 65.0 && fast.gear >= 3);
        assert_eq!(fast.y_m, 0.0);
        let coasting = run(&mut car, Controls::default(), 1);
        assert!(coasting.speed_mps < fast.speed_mps);
        let stop = run(&mut car, Controls { brake: 1.0, ..GAS }, 6);
        assert_eq!((stop.speed_mps, stop.gear, stop.rpm), (0.0, 1, IDLE_RPM));
        assert_eq!(run(&mut car, Controls::default(), 1), stop);
    }

    #[test]
    fn brake_response_does_not_reduce_brake_force_or_apply_under_power() {
        let mut normal = Vehicle::rolling(42., 4).unwrap();
        let mut measured = normal.clone();
        measured.braking_reduction = 0.06;
        for input in [
            GAS,
            Controls {
                brake: 1.,
                ..Controls::default()
            },
            GAS,
        ] {
            normal.step(input);
            measured.step(input);
            if input.brake > 0. {
                assert_eq!(normal.state.speed_mps, measured.state.speed_mps);
                let reduction = 1. - measured.state.rpm / normal.state.rpm;
                assert!(reduction > 0.04 && reduction <= 0.060001);
            } else {
                assert_eq!(measured.shaft_reduction, 0.);
                assert_eq!(measured.state.rpm, measured.shaft_rpm(measured.state.gear));
            }
        }
    }

    #[test]
    fn stall_during_a_downshift_clears_the_previous_engine_speed() {
        let mut car = Vehicle::rolling(22., 2).unwrap();
        car.braking_reduction = 0.06;
        let stop = Controls {
            brake: 1.,
            ..Controls::default()
        };
        for _ in 0..HZ {
            car.step(stop);
            if car.shift_ticks != 0 {
                break;
            }
        }
        assert!(car.shift_start_rpm > IDLE_RPM);
        car.stall();
        run(&mut car, stop, 4);
        assert!(car.start_if_stopped());
        for _ in 0..START_TICKS {
            car.step(GAS);
        }
        assert!(car.engine_running());
        assert_eq!(car.state.rpm, IDLE_RPM);
        car.step(GAS);
        assert!(car.state.speed_mps > 0.);
        assert_eq!(car.state.rpm, IDLE_RPM);
    }

    #[test]
    fn reserve_speed_for_brake_release_on_a_descent() {
        let ratios = [15., 10., 8., 6., 5., 4.];
        let speed = 7903. * TAU * WHEEL_RADIUS / (60. * ratios[0]);
        let mut car = Vehicle::with_ratios(speed, 2, ratios).unwrap();
        car.braking_reduction = 0.06;
        for _ in 0..4 {
            car.step_on_grade(
                Controls {
                    brake: 1.,
                    ..Controls::default()
                },
                -0.20,
            );
        }
        let light_brake = Controls {
            brake: 0.11,
            ..Controls::default()
        };
        car.step_on_grade(light_brake, -0.20);
        let mut released = car.clone();
        for _ in 0..SHIFT_TICKS {
            released.step_on_grade(Controls::default(), -0.20);
        }
        assert_eq!(released.state.gear, 2);
        assert_eq!(
            released.shift_ticks, 0,
            "unexpected second shift at {} rpm",
            released.state.rpm
        );
        assert_eq!(car.state.gear, 2);

        // Continue braking to a safe shift point. Release the brake
        // immediately after the downshift starts.
        for _ in 0..HZ {
            car.step_on_grade(
                Controls {
                    brake: 1.,
                    ..Controls::default()
                },
                -0.20,
            );
            if car.state.gear == 1 {
                break;
            }
        }
        assert_eq!(car.state.gear, 1);
        for _ in 0..SHIFT_TICKS {
            car.step_on_grade(Controls::default(), -0.20);
        }
        assert_eq!(car.state.gear, 1);
        assert_eq!(car.shift_ticks, 0);
        assert!(car.state.rpm < car.upshift_rpm);
    }

    #[test]
    fn a_downshift_keeps_a_margin_if_the_driver_releases_the_brake() {
        for threshold in [6000., 7250., 8000., 8300.] {
            for gear in 2..=6 {
                let speed =
                    (threshold + 100.) * TAU * WHEEL_RADIUS / (60. * RATIOS[gear as usize - 2]);
                let mut car = Vehicle::rolling(speed, gear)
                    .unwrap()
                    .with_upshift_rpm(threshold)
                    .unwrap();
                car.braking_reduction = 0.06;
                let mut shifted = false;
                for _ in 0..HZ {
                    let free = car.shaft_rpm(gear - 1);
                    let loaded = free * (1. - car.shaft_reduction);
                    let previous = car.state.rpm;
                    car.step(Controls {
                        brake: 1.,
                        ..Controls::default()
                    });
                    if car.state.gear == gear {
                        continue;
                    }
                    assert_eq!(car.state.gear, gear - 1);
                    assert!(free <= threshold - 50. && free > threshold - 400.);
                    assert!(loaded <= threshold - 400.);
                    assert!((car.state.rpm - previous).abs() < 100.);
                    for _ in 1..SHIFT_TICKS {
                        car.step(Controls::default());
                        assert!(car.state.rpm < threshold);
                    }
                    assert_eq!(car.shift_ticks, 0);
                    assert_eq!(car.state.rpm, car.shaft_rpm(gear - 1));
                    car.step(Controls::default());
                    assert_eq!(car.state.gear, gear - 1);
                    shifted = true;
                    break;
                }
                assert!(shifted, "gear {gear}, threshold {threshold}");
            }
        }
    }

    #[test]
    fn full_brake_cancels_a_pending_acceleration_upshift() {
        let speed = 7199.0 * TAU * WHEEL_RADIUS / (60.0 * RATIOS[0]);
        let mut car = Vehicle::rolling(speed, 1)
            .unwrap()
            .with_upshift_rpm(7200.0)
            .unwrap();
        car.step(GAS);
        assert!(car.state().rpm > 7200.0);
        for _ in 0..HZ / 4 {
            car.step(Controls {
                throttle: 0.0,
                brake: 1.0,
                steer: 0.0,
            });
            assert_eq!(car.state().gear, 1);
        }
    }

    #[test]
    fn braking_holds_the_current_gear_until_a_safe_downshift() {
        let brake = Controls {
            brake: 1.0,
            ..Controls::default()
        };
        let mut car = Vehicle::rolling(32.0, 2)
            .unwrap()
            .with_upshift_rpm(7200.)
            .unwrap();
        let mut gas = car.clone();
        assert!(car.state().rpm > 7200. && car.state().rpm < 8000.);
        gas.step(GAS);
        assert_eq!(gas.state().gear, 3);
        for _ in 0..HZ {
            let lower_rpm = car.shaft_rpm(1);
            let old = car.state().gear;
            car.step(brake);
            assert!(car.state().gear <= old);
            if car.state().gear != old {
                assert!(lower_rpm <= 6800.);
                assert!(lower_rpm > 6400.);
            }
        }
        assert_eq!(car.state().gear, 1);
        let mut high = Vehicle::rolling(35.0, 2).unwrap();
        high.step(brake);
        assert_eq!(high.state().gear, 3);
    }

    #[test]
    fn torque_fades_over_300_rpm_above_the_higher_limit() {
        // Use sixth gear to measure drive force without an upshift.
        for (threshold, start) in [
            (7900., 8000.),
            (8000., 8000.),
            (8150., 8150.),
            (8300., 8300.),
        ] {
            for (offset, fraction) in [(0., 1.), (150., 0.5), (300., 0.)] {
                let rpm = start + offset;
                let speed = rpm * TAU * WHEEL_RADIUS / (60. * RATIOS[5]);
                let mut car = Vehicle::rolling(speed, 6)
                    .unwrap()
                    .with_upshift_rpm(threshold)
                    .unwrap();
                let torque = car.drive_force(1., 0.) * WHEEL_RADIUS / (RATIOS[5] * 0.85);
                let expected = (600. - (rpm - 6000.) * 0.06) * fraction;
                assert!((torque - expected).abs() < 1e-8, "{threshold} rpm at {rpm}");
            }
        }
    }

    #[test]
    fn full_throttle_reaches_the_highest_shift_point() {
        let mut car = Vehicle::rolling(34., 2)
            .unwrap()
            .with_upshift_rpm(8300.)
            .unwrap();
        assert!(car.state.rpm < 8000.);
        for _ in 0..HZ {
            if car.state.rpm > 8300. {
                break;
            }
            car.step(GAS);
            assert_eq!(car.state.gear, 2);
        }
        assert!(car.state.rpm > 8300.);
        let mut braking = car.clone();
        car.step(GAS);
        braking.step(Controls {
            brake: 1.,
            ..Controls::default()
        });
        assert_eq!(car.state.gear, 3);
        assert_eq!(braking.state.gear, 3);
    }

    #[test]
    fn calibrated_shifts_keep_the_rpm_margin_across_a_wide_gap() {
        for invalid in [f64::NAN, f64::INFINITY, 5999., 8301.] {
            assert!(Vehicle::default().with_upshift_rpm(invalid).is_err());
        }
        let ratios = [12., 7., 6., 5., 4., 3.7];
        for threshold in [6000., 7250., 8000., 8300.] {
            let mut car = Vehicle::with_ratios(23., 1, ratios)
                .unwrap()
                .with_upshift_rpm(threshold)
                .unwrap();
            for _ in 0..HZ * 3 {
                let gear = car.state().gear;
                car.step(GAS);
                assert!(car.state().gear >= gear);
            }
            assert!(car.state().speed_mps > 30.);
        }
    }

    #[test]
    fn wide_ratio_gap_does_not_trap_full_throttle_in_repeated_shifts() {
        let ratios = [12.0, 7.0, 6.0, 5.0, 4.0, 3.7];
        let mut car = Vehicle::with_ratios(23.0, 1, ratios).unwrap();
        let mut changes = 0;
        for _ in 0..3 * HZ {
            let gear = car.state().gear;
            car.step(GAS);
            changes += usize::from(gear != car.state().gear);
        }
        let state = car.state();
        assert_eq!(
            changes,
            usize::from(state.gear - 1),
            "{changes} shifts, {state:?}"
        );
        assert!(state.gear >= 2 && state.speed_mps > 30.0, "{state:?}");
    }

    #[test]
    fn downshift_requires_headroom_but_still_works_at_idle() {
        let ratios = [12.0, 7.0, 6.0, 5.0, 4.0, 3.7];
        let mut car = Vehicle::with_ratios(22.5, 2, ratios).unwrap();
        assert!(car.state().rpm < DOWNSHIFT_RPM && car.shaft_rpm(1) < UPSHIFT_RPM);
        car.step(GAS);
        assert_eq!(car.state().gear, 2);
        let mut slower = Vehicle::with_ratios(20.0, 2, ratios).unwrap();
        slower.step(GAS);
        assert_eq!(slower.state().gear, 1);
        let mut idle = Vehicle::with_ratios(0.0, 2, [30.0, 2.0, 1.8, 1.6, 1.4, 1.2]).unwrap();
        idle.step(GAS);
        assert_eq!(idle.state().gear, 1);
    }

    #[test]
    fn light_steering_keeps_braking_stable() {
        let mut car = Vehicle::default();
        run(&mut car, GAS, 4);
        let corner = run(&mut car, Controls { steer: 0.05, ..GAS }, 3);
        let stop = run(
            &mut car,
            Controls {
                steer: 0.05,
                brake: 1.0,
                ..GAS
            },
            6,
        );
        assert_eq!(stop.speed_mps, 0.0);
        assert!((0.0..1.0).contains(&(stop.yaw_rad - corner.yaw_rad)));
    }

    #[test]
    fn equal_inputs_repeat_and_opposite_steering_mirrors() {
        let turn = |steer| {
            let mut car = Vehicle::default();
            run(&mut car, GAS, 2);
            run(
                &mut car,
                Controls {
                    steer,
                    throttle: 0.14,
                    brake: 0.0,
                },
                3,
            )
        };
        let left = turn(0.11);
        let right = turn(-0.11);
        assert_eq!(left, turn(0.11));
        assert!(left.y_m > 1.0 && left.yaw_rad > 0.1 && left.yaw_rate_rps > 0.0);
        assert!((left.x_m - right.x_m).abs() < 1e-8);
        assert!((left.y_m + right.y_m).abs() < 1e-8);
        assert!((left.yaw_rad + right.yaw_rad).abs() < 1e-8);
    }
}
