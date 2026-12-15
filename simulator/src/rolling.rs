//! Two-column formation on a flat reference line. Only the caller can
//! give the green signal. The field keeps the same vehicles throughout.
mod passing;
use crate::{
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
    s: f64,
}

pub struct RollingField {
    field: Field,
    motion: MotionSink,
    positions: Vec<Position>,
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
            positions.push(Position { lane, row_m, s });
        }
        let (field, motion) = start_grid(road, slots, cars)?;
        Ok(Self {
            field,
            motion,
            positions,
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

    /// A phase error changes no state. Stop on a simulation error.
    /// Keep the last complete set of motion samples for diagnosis.
    pub fn step(&mut self, phase: Phase) -> Result<(), String> {
        self.step_with(phase, None)
    }

    fn step_with(
        &mut self,
        phase: Phase,
        passing: Option<&mut passing::Plan<'_>>,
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
        let result = self.advance(phase, passing);
        self.stopped = result.is_err();
        result
    }

    fn advance(
        &mut self,
        phase: Phase,
        mut passing: Option<&mut passing::Plan<'_>>,
    ) -> Result<(), String> {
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
            Phase::Formation => self.form_commands(&grades),
            Phase::Green => {
                if self.phase != Phase::Green {
                    for (car, pos) in cars.iter().zip(&self.positions) {
                        let lane = &self.lanes[pos.lane];
                        self.drivers
                            .push(Driver::rolling(&lane.line, lane.distance(pos.s), car)?);
                    }
                }
                if let Some(plan) = passing.as_deref_mut() {
                    plan.prepare(self)?;
                    // prepare() projects each current pose onto the centre line.
                    self.sample_grades(elevation, &mut grades);
                }
                for (i, driver) in self.drivers.iter_mut().enumerate() {
                    let cars = self.field.cars();
                    self.commands[i] = match &passing {
                        Some(plan) => driver.controls_at_pace(cars, i, false, plan.speed(i))?,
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

    fn form_commands(&mut self, grades: &[f64]) {
        // Convert each row to the station of its pole car. The least
        // advanced car sets the reference. A car that gets ahead slows
        // down. No car has to exceed the speed cap to recover its place.
        let mut pace = TARGET_KMH / 3.6;
        let mut reference = f64::INFINITY;
        for pos in &self.positions {
            let lane = &self.lanes[pos.lane];
            reference = reference.min(pos.s + pos.row_m);
            pace = pace.min(0.85 * lane.line.speed_at(lane.distance(pos.s)));
        }
        for (((cmd, pos), car), &grade) in self
            .commands
            .iter_mut()
            .zip(&self.positions)
            .zip(self.field.cars())
            .zip(grades)
        {
            let state = car.state();
            let allowance = if self.approach { 0.25 } else { 0. };
            let ahead = (pos.s + pos.row_m - reference - allowance).max(0.);
            let error = (pace - 3.0 * ahead).max(0.) - state.speed_mps;
            // Compensate for the grade with the pedals. On a 20% descent,
            // start to brake 0.02 m/s below the cap. Coasting alone can
            // still accelerate the car. Keep the original check at 70 km/h.
            let bias = 0.1 * grade;
            let margin = TARGET_KMH / 3.6 - state.speed_mps + bias;
            *cmd = Controls {
                throttle: (5.0 * (error + bias)).clamp(0., 1.),
                // Let drag remove small differences between rows.
                brake: (-error - 0.30).max(-2. * margin).clamp(0., 1.),
                steer: formation_steering(&self.lanes[pos.lane].path, state, pos.s),
            };
        }
    }
}
