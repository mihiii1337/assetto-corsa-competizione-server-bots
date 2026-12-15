//! Two-column formation on a flat reference line. Only the caller can
//! give the green signal. The field keeps the same vehicles throughout.
mod passing;
use crate::{
    contact::Body,
    driver::{CircuitLine, Driver},
    dynamics::Controls,
    field::Field,
    formation::{Formation, Start, OFFSET_M, ROW_M, TARGET_KMH},
    guidance::{formation_steering, project, Point},
    motion::{MotionSink, Sample},
    road::Road,
    scene::start_grid,
};
pub use passing::PassingField;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Phase {
    Hold,
    Formation,
    Green,
}

struct Lane {
    // The position is on the lane. The station s is on the centre line.
    path: Vec<Point>,
    metres: Vec<f64>,
    line: CircuitLine,
}

impl Lane {
    fn new(centre: &CircuitLine, offset: f64) -> Result<Self, String> {
        let source = centre.path();
        let path: Vec<_> = source
            .iter()
            .map(|p| {
                let (sin, cos) = centre.heading(p.s).sin_cos();
                Point {
                    x: p.x - offset * sin,
                    y: p.y + offset * cos,
                    s: p.s,
                }
            })
            .collect();
        let mut metres = Vec::with_capacity(path.len());
        let mut distance = 0.;
        metres.push(distance);
        for (lane, mid) in path.windows(2).zip(source.windows(2)) {
            let dx = lane[1].x - lane[0].x;
            let dy = lane[1].y - lane[0].y;
            let length = dx.hypot(dy);
            if length < 1e-6 || dx * (mid[1].x - mid[0].x) + dy * (mid[1].y - mid[0].y) <= 0. {
                return Err("turn is too sharp for two lanes".into());
            }
            distance += length;
            metres.push(distance);
        }
        let xy: Vec<_> = path.iter().map(|p| [p.x, p.y]).collect();
        Ok(Self {
            path,
            metres,
            line: CircuitLine::new(&xy)?,
        })
    }

    // The outer lane is longer. The race driver needs distance along
    // the actual lane, including the completed part of this lap.
    fn distance(&self, s: f64) -> f64 {
        let j = self
            .path
            .partition_point(|p| p.s < s)
            .clamp(1, self.path.len() - 1);
        let a = self.path[j - 1].s;
        let t = ((s - a) / (self.path[j].s - a)).clamp(0., 1.);
        self.metres[j - 1] + (self.metres[j] - self.metres[j - 1]) * t
    }
}

struct Position {
    lane: usize,
    row_m: f64,
    // Local centre-line distance in the stored geometry.
    s: f64,
    // Shift count includes formation and is independent of the lap clock.
    shifts: u64,
}

#[derive(Clone, Copy)]
struct Circuit {
    shift_at_m: f64,
    lap_m: f64,
}

pub struct RollingField {
    field: Field,
    motion: MotionSink,
    positions: Vec<Position>,
    circuit: Option<Circuit>,
    // Optional timing for controllers that share a one-lap formation.
    green_tick: Option<u64>,
    lanes: [Lane; 2],
    drivers: Vec<Driver>,
    commands: Vec<Controls>,
    phase: Phase,
    // Some start straights have a small bend. Allow a few centimetres
    // of difference between rows on the approach to the signal.
    approach: bool,
    stopped: bool,
}

impl RollingField {
    /// Specify the slot for each car. Give the pole distance in metres
    /// from the first centre point. Include enough line for all rows,
    /// all laps and the run after green. Road checks apply at placement.
    pub fn new(
        slots: &[u8],
        centre: &[[f64; 2]],
        pole_m: f64,
        road: &Road,
    ) -> Result<Self, String> {
        let indices: Vec<_> = slots.iter().copied().map(usize::from).collect();
        let mut cars = Formation::new(&indices)?.cars(Start::Standing)?;
        let centre = CircuitLine::new(centre)?;
        if !(0.0..centre.length_m()).contains(&pole_m) {
            return Err("pole is outside the line".into());
        }
        let lanes = [
            Lane::new(&centre, OFFSET_M)?,
            Lane::new(&centre, -OFFSET_M)?,
        ];
        let mut positions = Vec::with_capacity(slots.len());
        for (&slot, car) in slots.iter().zip(&mut cars) {
            let lane = usize::from((slot - 1) % 2);
            let row_m = f64::from((slot - 1) / 2) * ROW_M;
            let s = pole_m - row_m;
            if s < 0. {
                return Err(format!("insufficient space behind pole for slot {slot}"));
            }
            let lane_m = lanes[lane].distance(s);
            let line = &lanes[lane].line;
            let [x, y] = line.point(lane_m);
            car.place(x, y, line.heading(lane_m));
            positions.push(Position {
                lane,
                row_m,
                s,
                shifts: 0,
            });
        }
        let (field, motion) = start_grid(road, slots, cars)?;
        Ok(Self {
            field,
            motion,
            positions,
            circuit: None,
            green_tick: None,
            lanes,
            drivers: Vec::with_capacity(slots.len()),
            commands: vec![Controls::default(); slots.len()],
            phase: Phase::Hold,
            approach: false,
            stopped: false,
        })
    }

    pub fn samples(&self) -> &[Sample] {
        self.motion.current()
    }

    pub fn commands(&self) -> &[Controls] {
        &self.commands
    }

    fn offset(&self, pos: &Position) -> f64 {
        self.circuit.map_or(0., |c| c.lap_m * pos.shifts as f64)
    }

    fn station(&self, pos: &Position) -> f64 {
        pos.s + self.offset(pos)
    }

    // Keep an entire lap behind the car and two ahead of it for
    // projection, braking and passing. Only the route cursors move.
    fn repeat_circuit(&mut self) {
        let Some(circuit) = self.circuit else { return };
        for (i, pos) in self.positions.iter_mut().enumerate() {
            if pos.s >= circuit.shift_at_m {
                pos.s -= circuit.lap_m;
                pos.shifts += 1;
                if let Some(driver) = self.drivers.get_mut(i) {
                    // The two lanes have different arc lengths. Use the
                    // current lane to convert the new centre-line station.
                    let lane = &self.lanes[pos.lane];
                    driver.repeat_lane(&lane.line, lane.distance(pos.s));
                }
            }
        }
    }

    /// A phase error changes no state. Stop on a simulation error.
    /// Keep the last complete set of motion samples for diagnosis.
    pub fn step(&mut self, phase: Phase) -> Result<(), String> {
        self.step_with(phase, None, &[], &[])
    }

    fn step_with(
        &mut self,
        phase: Phase,
        passing: Option<&mut passing::Plan<'_>>,
        traffic: &[Body],
        numbers: &[u16],
    ) -> Result<(), String> {
        if self.stopped {
            return Err("the field has stopped".into());
        }
        if self.phase != phase
            && !matches!(
                (self.phase, phase),
                (Phase::Hold, Phase::Formation) | (Phase::Formation, Phase::Green)
            )
        {
            return Err("expected a hold, a formation and then green".into());
        }
        let result = self.advance(phase, passing, traffic, numbers);
        self.stopped = result.is_err();
        result
    }

    fn advance(
        &mut self,
        phase: Phase,
        mut passing: Option<&mut passing::Plan<'_>>,
        traffic: &[Body],
        numbers: &[u16],
    ) -> Result<(), String> {
        self.repeat_circuit();
        let mut grades = [0.; crate::field::MAX_CARS];
        let elevation = passing.as_ref().and_then(|p| p.elevation);
        if phase != Phase::Green {
            self.sample_grades(elevation, &mut grades);
        }
        let cars = self.field.cars();
        match phase {
            Phase::Hold => self.commands.fill(Controls {
                brake: 1.,
                ..Controls::default()
            }),
            Phase::Formation => self.form_commands(&grades, traffic),
            Phase::Green => {
                if self.phase != Phase::Green {
                    for (car, pos) in cars.iter().zip(&self.positions) {
                        let lane = &self.lanes[pos.lane];
                        self.drivers.push(Driver::rolling_from_grid(
                            &lane.line,
                            lane.distance(pos.s),
                            car,
                        )?);
                    }
                }
                if let Some(plan) = passing.as_deref_mut() {
                    plan.prepare(self, traffic, numbers)?;
                    // prepare() projects each current pose onto the centre line.
                    self.sample_grades(elevation, &mut grades);
                }
                for (i, driver) in self.drivers.iter_mut().enumerate() {
                    let cars = self.field.cars();
                    self.commands[i] = match &passing {
                        Some(plan) => {
                            driver.controls_with_traffic(cars, i, false, plan.speed(i), traffic)?
                        }
                        None => driver.controls(cars, i, false)?,
                    };
                    if driver.remaining_m() < 0.5 {
                        return Err("the race needs more line after green".into());
                    }
                }
            }
        }
        if !self
            .field
            .step_on_grades(&self.commands, &grades)?
            .is_empty()
        {
            return Err("contact during the rolling start".into());
        }
        if phase == Phase::Formation {
            for (i, (pos, car)) in self.positions.iter_mut().zip(self.field.cars()).enumerate() {
                let lane = &self.lanes[pos.lane];
                let state = car.state();
                let (s, error) = project(&lane.path, state, pos.s);
                if error > 1.0
                    || !error.is_finite()
                    || s >= lane.path.last().unwrap().s
                    || state.speed_mps * 3.6 > TARGET_KMH
                {
                    return Err(format!(
                        "invalid formation step in slot {} at {s:.2} m, lane error {error:.3} m, speed {:.3} km/h",
                        self.motion.current()[i].slot,
                        state.speed_mps * 3.6
                    ));
                }
                pos.s = s;
            }
        }
        let tick = self.samples()[0]
            .tick
            .checked_add(1)
            .ok_or("tick overflow")?;
        self.motion.record(tick, self.field.cars())?;
        if let Some(plan) = passing {
            plan.check_road(self.samples())?;
        }
        self.phase = phase;
        Ok(())
    }

    fn sample_grades(
        &self,
        elevation: Option<(&crate::elevation::Elevation, f64)>,
        grades: &mut [f64],
    ) {
        if let Some((profile, pole_m)) = elevation {
            for (grade, pos) in grades.iter_mut().zip(&self.positions) {
                *grade = profile.sample(pos.s - pole_m).1;
            }
        }
    }

    fn form_commands(&mut self, grades: &[f64], traffic: &[Body]) {
        // Convert each row to the station of its pole car. The least
        // advanced car sets the reference. A car that gets ahead slows
        // down. No car has to exceed the speed cap to recover its place.
        let mut pace = TARGET_KMH / 3.6;
        let reference = self
            .positions
            .iter()
            .map(|pos| self.station(pos) + pos.row_m)
            .fold(f64::INFINITY, f64::min);
        let allowance = if self.approach { 0.25 } else { 0. };
        let mut reductions = [0.; crate::field::MAX_CARS];
        for (i, (pos, car)) in self.positions.iter().zip(self.field.cars()).enumerate() {
            let lane = &self.lanes[pos.lane];
            let ahead = (self.station(pos) + pos.row_m - reference - allowance).max(0.);
            reductions[i] = 3.0 * ahead;
            let progress = lane.distance(pos.s);
            pace = pace.min(0.85 * lane.line.speed_at(progress));
            // The traffic limit applies to this car after row correction.
            // Convert it to a limit on the shared pace. Otherwise each
            // column applies the inside car's reduction a second time.
            let limit = lane.line.traffic_limit(car, progress, traffic);
            if limit < 0.01 {
                pace = 0.;
                break;
            }
            pace = pace.min(limit + reductions[i]);
        }
        if let (Some(green), Some(circuit)) = (self.green_tick, self.circuit) {
            let distance = circuit.shift_at_m - circuit.lap_m - reference;
            let remaining = green.saturating_sub(self.samples()[0].tick);
            pace = pace.min(approach_pace(distance, remaining));
        }
        // Keep the brake on at rest, including on a slope.
        if pace < 0.01 {
            self.commands.fill(Controls {
                brake: 1.,
                ..Controls::default()
            });
            return;
        }
        for (i, ((pos, car), &grade)) in self
            .positions
            .iter()
            .zip(self.field.cars())
            .zip(grades)
            .enumerate()
        {
            let state = car.state();
            let error = (pace - reductions[i]).max(0.) - state.speed_mps;
            // Compensate for the grade with the pedals. On a 20% descent,
            // start to brake 0.02 m/s below the cap. Coasting alone can
            // still accelerate the car. Keep the original check at 70 km/h.
            let bias = 0.1 * grade;
            let margin = TARGET_KMH / 3.6 - state.speed_mps + bias;
            self.commands[i] = Controls {
                throttle: (5.0 * (error + bias)).clamp(0., 1.),
                // Let drag remove small differences between rows.
                brake: (-error - 0.30).max(-2. * margin).clamp(0., 1.),
                steer: formation_steering(&self.lanes[pos.lane].path, state, pos.s),
            };
        }
    }
}

// A short field can traverse a bend faster than a full grid. Remove
// excess distance progressively before the final 120 m. Use the same
// front-row reference for both lanes and preserve empty rows.
fn approach_pace(distance: f64, ticks: u64) -> f64 {
    const SPEED: f64 = TARGET_KMH / 3.6;
    if distance < 120. {
        return SPEED;
    }
    let remaining = ticks as f64 / f64::from(crate::dynamics::HZ);
    // Allow for slower travel through the last bends. Remove the
    // reserve gradually before the final 250 m. Never raise the cap.
    let reserve = 0.04 * (distance - 250.).clamp(0., 350.);
    let lead = SPEED * remaining - distance - reserve;
    let response_s = ((distance - 150.) / 30.).max(2.);
    let correction = (lead / response_s).clamp(0., (600. - distance).max(0.) * 0.12);
    let mut pace = SPEED - correction;
    // At 8 m/s the approach alone cannot absorb a long delay. Spread
    // the extra time over the lap. Leave at most 15 s to lose in the
    // last 500 m, where the normal approach can already request 8 m/s.
    let early_distance = distance - 500.;
    let extra_time = lead / SPEED - 15.;
    if early_distance > 0. && extra_time > 0. {
        pace = pace.min(early_distance / (early_distance / SPEED + extra_time));
    }
    pace.max(8.)
}
