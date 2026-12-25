//! Start a complete field on a closed line. A separate signal
//! marks the end of formation. The timing gates measure all three sectors.
mod practice;
pub use practice::{PitClearance, PitLane, PitLayout, PitRoute, PracticeField};

use super::{display, Frame, Layout, Race, Row};
use crate::{
    driver::{CircuitLine, Route},
    dynamics::HZ,
    elevation::Elevation,
    road::Road,
    rolling::{GridLayout, PassingField},
    timing::{FieldTiming, Gate},
};

const WIDTH: f64 = 5.; // metres to either side of the centre line
pub(super) const LAP_LENGTH_M: std::ops::RangeInclusive<f64> = 500.0..=30_000.;

pub struct ClosedCourse {
    centre: Vec<[f64; 2]>,
    pits: Option<practice::PreparedPits>,
    gearing: Option<crate::gearing::Calibration>,
    outline: std::ops::Range<usize>,
    elevation: Option<Elevation>,
    road: Road,
    pub(super) gates: [Gate; 3],
    lap_m: f64,
    start_m: f64,
    short_green: Option<f64>,
    pub(super) short_grid: GridLayout,
    pub(super) signal: Gate,
    pub(super) pole_m: f64,
}

#[derive(Debug, PartialEq)]
pub struct RaceResult {
    /// Physics steps since the start of the grid hold.
    pub green: u64,
    pub last: u64,
    /// Minimum and maximum speed of all cars over the last 100 m to green.
    pub approach_kmh: [f64; 2],
    /// In finish order. Each row has two timed laps.
    pub rows: Vec<Row>,
}

enum Lines {
    Metres([f64; 3]),
    Fractions { finish_m: f64, ends: [f64; 2] },
}

impl ClosedCourse {
    /// Use the same synthetic circuit and timing lines in the viewer
    /// and in the command-line comparison.
    pub fn mixed() -> Result<Self, String> {
        Self::new(&crate::mixed_course::mixed_loop(), [100., 800., 1415.])
    }

    /// Extract one complete lap from a 400 Hz recording. The first
    /// crossing selects the shape only. Estimate the gradient from the
    /// vertical coordinate. Use separate local timing lines.
    pub fn from_recording(points: &[[f64; 3]], crossing_m: f64) -> Result<Self, String> {
        Self::from_recording_with_timing(points, crossing_m, None)
    }

    /// Validate the selected timing lines directly. A default line can
    /// cross a second section of a narrow circuit and would reject it.
    pub fn from_recording_with_timing(
        points: &[[f64; 3]],
        crossing_m: f64,
        gates_m: Option<[f64; 3]>,
    ) -> Result<Self, String> {
        let route = Route::from_circuit_positions(points)?;
        let lap = super::recorded::lap_from_route(&route, crossing_m)?;
        let gates = gates_m.unwrap_or_else(|| {
            let length: f64 = lap
                .points
                .windows(2)
                .map(|p| (p[1][0] - p[0][0]).hypot(p[1][1] - p[0][1]))
                .sum();
            [100., length / 3., length * 2. / 3.]
        });
        let mut course = Self::new(&lap.points, gates)?;
        course.elevation = Some(Elevation::from_recording(
            points,
            crossing_m,
            lap.length_m,
            lap.rotation,
            &lap.points,
        )?);
        Ok(course)
    }

    /// Give one complete lap in travel order. Repeat the first point
    /// at the end. This point sets pole and the green signal. Supply the
    /// timing line and two sector lines in metres from the signal.
    /// Allow a near-straight approach for the full grid to attain 69.8
    /// to 70 km/h. The run stops if a car cannot meet this limit.
    pub fn new(points: &[[f64; 2]], gates_m: [f64; 3]) -> Result<Self, String> {
        Self::build(points, Lines::Metres(gates_m))
    }

    /// Measure the finish from the green signal and the sector ends
    /// from the finish. A sector can cross the origin of the circuit.
    pub fn from_sector_fractions(
        points: &[[f64; 2]],
        finish_m: f64,
        [first, second]: [f64; 2],
    ) -> Result<Self, String> {
        if !(0. < first && first < second && second < 1.) {
            return Err("Use two increasing sector fractions between zero and one.".into());
        }
        Self::build(
            points,
            Lines::Fractions {
                finish_m,
                ends: [first, second],
            },
        )
    }

    fn build(points: &[[f64; 2]], lines: Lines) -> Result<Self, String> {
        if !(4..=100_000).contains(&points.len()) || points.first() != points.last() {
            return Err("expected one closed centre line with 4 to 100000 points".into());
        }
        let line = CircuitLine::new(points)?;
        let lap_m = line.length_m();
        if !LAP_LENGTH_M.contains(&lap_m) {
            return Err("expected a lap of 500 m to 30 km".into());
        }
        let road = Road::new(points, WIDTH)?;
        let (start_m, gates) = match lines {
            Lines::Metres(gates_m) => (
                gates_m[0],
                Self::timing_gates(points, &line, &road, gates_m)?,
            ),
            Lines::Fractions {
                finish_m: start_m,
                ends: [first, second],
            } => {
                if !(10.0..lap_m - 100.).contains(&start_m) {
                    return Err("Keep the finish clear of the starting grid.".into());
                }
                let station = |fraction: f64| (start_m + fraction * lap_m).rem_euclid(lap_m);
                (
                    start_m,
                    Self::checked_gates(
                        points,
                        &line,
                        &road,
                        [start_m, station(first), station(second)],
                    )?,
                )
            }
        };
        let heading = line.heading(0.);
        if (heading - line.heading(lap_m)).cos() < 0.999 {
            return Err("centre line changes direction at the start".into());
        }
        let signal = Gate::new(points[0], heading, WIDTH)?;
        Self::check_crossing(points, signal)?;
        // Start far enough behind pole for slot 24. Follow the last
        // section of this lap so the grid can have any world heading.
        let mut centre: Vec<_> = (1..=140)
            .rev()
            .map(|d| line.point(lap_m - f64::from(d)))
            .collect();
        let outline = centre.len()..centre.len() + points.len();
        centre.push(points[0]);
        let pole_m = centre
            .windows(2)
            .map(|p| (p[1][0] - p[0][0]).hypot(p[1][1] - p[0][1]))
            .sum();
        // Reuse the second copy after its end. The other copies keep
        // the route continuous behind and ahead of each car.
        for _ in 0..4 {
            centre.extend_from_slice(&points[1..]);
        }
        Ok(Self {
            centre,
            pits: None,
            gearing: None,
            outline,
            elevation: None,
            road,
            gates,
            lap_m,
            start_m,
            short_green: None,
            short_grid: GridLayout::Paired,
            signal,
            pole_m,
        })
    }

    /// Set the transmission before the pit trials. The same ratios must
    /// apply to the trial runs, later arrivals and the starting grid.
    pub fn with_gearing(mut self, gearing: crate::gearing::Calibration) -> Result<Self, String> {
        if self.pits.is_some() {
            return Err("Set the gearing before you install the pit layout.".into());
        }
        self.gearing = Some(gearing);
        Ok(self)
    }

    /// Estimate height from a complete pass along a map with one vertex
    /// per metre. Keep all horizontal coordinates and timing lines.
    /// Set the height before you install a measured pit lane.
    pub fn with_recorded_heights(mut self, positions: &[[f64; 3]]) -> Result<Self, String> {
        if self.pits.as_ref().is_some_and(|p| p.has_measured_heights()) {
            return Err("Set the circuit height before you install a measured pit lane.".into());
        }
        self.elevation = Some(Elevation::align(positions, self.outline())?);
        Ok(self)
    }

    /// Return the filtered height at each point of the outline, relative to green.
    pub fn relative_heights(&self) -> Option<Vec<f64>> {
        self.elevation.as_ref().map(Elevation::relative_heights)
    }

    /// Rebuild a measured circuit from a filtered profile. The first and
    /// last heights must be zero at the green signal.
    pub fn with_height_profile(mut self, green_y_m: f64, heights: &[f64]) -> Result<Self, String> {
        if self.pits.is_some() {
            return Err("Set the circuit height before you install the pit layout.".into());
        }
        self.elevation = Some(Elevation::filtered(green_y_m, heights, self.outline())?);
        Ok(self)
    }

    /// Return the range of input samples that supplied a complete pass.
    /// Keep this section to reproduce the height without the rest of the drive.
    pub fn recorded_height_span(
        &self,
        positions: &[[f64; 3]],
    ) -> Result<std::ops::Range<usize>, String> {
        Elevation::align_pass(positions, self.outline()).map(|(_, span)| span)
    }

    /// Replace the start/finish line and the ends of sectors 1 and 2.
    /// Measure all three distances in metres from the green signal.
    /// Keep the grid, road, elevation and pit routes in place.
    pub fn with_timing(mut self, gates_m: [f64; 3]) -> Result<Self, String> {
        let line = CircuitLine::new(self.outline())?;
        self.gates = Self::timing_gates(self.outline(), &line, &self.road, gates_m)?;
        self.start_m = gates_m[0];
        Ok(self)
    }

    fn timing_gates(
        points: &[[f64; 2]],
        line: &CircuitLine,
        road: &Road,
        gates_m: [f64; 3],
    ) -> Result<[Gate; 3], String> {
        let [start, first, second] = gates_m;
        if !(start >= 10. && start < first && first < second && second < line.length_m() - 100.) {
            return Err("expected three ordered gates clear of the starting grid".into());
        }
        Self::checked_gates(points, line, road, gates_m)
    }

    fn checked_gates(
        points: &[[f64; 2]],
        line: &CircuitLine,
        road: &Road,
        gates_m: [f64; 3],
    ) -> Result<[Gate; 3], String> {
        let [a, b, c] = gates_m.map(|s| Gate::new(line.point(s), line.heading(s), WIDTH));
        let gates = [a?, b?, c?];
        FieldTiming::empty(road, gates)?;
        for gate in gates {
            Self::check_crossing(points, gate)?;
        }
        Ok(gates)
    }

    fn check_crossing(points: &[[f64; 2]], gate: Gate) -> Result<(), String> {
        let mut events = points.windows(2).filter_map(|p| gate.crossing(p[0], p[1]));
        if !matches!(events.next(), Some((true, _))) || events.next().is_some() {
            return Err("each line must have exactly one forward crossing per lap".into());
        }
        Ok(())
    }

    /// Distance from green to the first timing line, in metres.
    pub fn finish_m(&self) -> f64 {
        self.start_m
    }

    /// Place the short formation signal at a fraction of a lap from
    /// the finish. Keep the full grid, timing lines and pit routes fixed.
    pub fn with_short_green(mut self, fraction: f64) -> Result<Self, String> {
        if !(0.0..1.).contains(&fraction) {
            return Err("Use a fraction from 0 up to but not including 1 for short green.".into());
        }
        self.short_green = Some(fraction);
        Ok(self)
    }

    /// Use 14 m between rows. Place each even slot 4.5 m behind its partner.
    /// This setting applies only to a short formation.
    pub fn with_staggered_short_grid(mut self) -> Self {
        self.short_grid = GridLayout::Staggered;
        self
    }

    /// The station of the short signal in the original course coordinates.
    pub(super) fn short_signal_m(&self) -> f64 {
        self.short_green.map_or(0., |f| {
            (self.start_m + f * self.lap_m).rem_euclid(self.lap_m)
        })
    }

    pub fn length_m(&self) -> f64 {
        self.lap_m
    }

    /// The filtered Y coordinate at the green signal, in metres.
    /// Add it to the relative height to get Y in the recording.
    /// Courses without a height profile use zero.
    pub fn green_y_m(&self) -> f64 {
        self.elevation.as_ref().map_or(0., |e| e.green_y_m)
    }

    /// Height above the green signal in metres and rise per horizontal
    /// metre. Distances start at green and wrap around the circuit.
    pub fn profile_at(&self, distance_m: f64) -> (f64, f64) {
        self.elevation
            .as_ref()
            .map_or((0., 0.), |e| e.sample(distance_m))
    }

    /// A single lap from the green signal to the same point. Exclude
    /// the grid approach and the extra road beyond the finish.
    pub fn outline(&self) -> &[[f64; 2]] {
        &self.centre[self.outline.clone()]
    }

    /// Include the grid hold, formation and two race laps. Allow an
    /// average speed of 10 m/s and a further 30 s to start and finish.
    pub fn limit_ticks(&self) -> u64 {
        (30 + ((3. * self.lap_m + self.start_m + self.pole_m) / 10.).ceil() as u64) * u64::from(HZ)
    }

    pub(super) fn passing_field(&self, slots: &[u8]) -> Result<PassingField<'_>, String> {
        self.passing_field_with_limits(slots, &[])
    }

    pub(super) fn passing_field_with_limits(
        &self,
        slots: &[u8],
        limits: &[(u8, f64)],
    ) -> Result<PassingField<'_>, String> {
        self.place_field(slots, limits, self.pole_m, GridLayout::Paired)
    }

    pub(super) fn place_field(
        &self,
        slots: &[u8],
        limits: &[(u8, f64)],
        grid_m: f64,
        layout: GridLayout,
    ) -> Result<PassingField<'_>, String> {
        let mut field = PassingField::with_gearing(
            slots,
            &self.centre,
            grid_m,
            &self.road,
            limits,
            self.gearing,
            layout,
        )?;
        field.repeat_circuit(self.pole_m, self.lap_m);
        if let Some(profile) = &self.elevation {
            field.use_elevation(profile, self.pole_m);
        }
        Ok(field)
    }

    /// Give a permutation of slots 1 to 24. Each driver chooses its own
    /// speed from the road and traffic. No slot has a reduced speed target.
    /// A false callback before the final finish cancels the run.
    pub fn run(
        &self,
        slots: &[u8; 24],
        publish: impl FnMut(Frame) -> bool,
    ) -> Result<Option<RaceResult>, String> {
        let race = Race::start(
            slots,
            self.passing_field(slots)?,
            FieldTiming::new(slots, &self.road, self.gates)?,
            Layout::Closed(self),
        )?;
        display(race, self.limit_ticks(), publish, |race, last| {
            race.classify(last)
        })
    }
}

impl Race<'_> {
    pub(super) fn classify(&self, last: u64) -> Result<RaceResult, String> {
        let (green, score) = self.green.as_ref().ok_or("no green signal")?;
        if self.last_finish != Some(last) {
            return Err("the clock did not stop on the final lap report".into());
        }
        let rows = score.standings()?;
        for row in &rows {
            if self.race_starts[usize::from(row.slot - 1)] != Some(row.laps[0].start_ms) {
                return Err(format!("missing lap after formation in slot {}", row.slot));
            }
        }
        Ok(RaceResult {
            green: *green,
            last,
            rows,
            approach_kmh: self.approach_kmh,
        })
    }
}

#[cfg(test)]
mod sector_tests {
    use super::ClosedCourse;
    use crate::{mixed_course::mixed_loop, race::AssignedField, rolling::Phase};

    #[test]
    fn measure_the_sectors_in_lap_order_across_the_green_signal() {
        let points = mixed_loop();
        let lap = ClosedCourse::mixed().unwrap().length_m();
        // The car crosses one or both sector lines before the clock starts.
        for origin in [0.48, 0.81] {
            let finish = lap * origin;
            let course =
                ClosedCourse::from_sector_fractions(&points, finish, [0.27, 0.64]).unwrap();
            let mut field = AssignedField::new(&course, &[1]).unwrap();
            field.step(Phase::Formation).unwrap();
            let mut sectors = Vec::new();
            for _ in 0..course.limit_ticks() {
                let car = field.step(Phase::Green).unwrap()[0];
                if let Some(c) = car.crossing {
                    let expected = finish + [0., 0.27, 0.64, 1.][c.sector as usize] * lap;
                    assert!(
                        (car.station_m - expected).abs() < 0.3,
                        "{expected} {:?}",
                        car.station_m
                    );
                    sectors.push(c.sector);
                }
                if let Some(lap) = car.lap {
                    assert_eq!(lap.invalid, None);
                    assert_eq!(lap.sectors_ms.iter().sum::<u64>(), lap.elapsed_ms());
                    break;
                }
            }
            assert_eq!(sectors, [0, 1, 2, 3]);
        }
    }

    #[test]
    fn keep_the_finish_clear_of_the_grid_and_the_sectors_separate() {
        let points = mixed_loop();
        let len = ClosedCourse::mixed().unwrap().length_m();
        for (start, ends) in [
            (5., [0.3, 0.6]),
            (len - 99., [0.3, 0.6]),
            (150., [0.25, 0.25001]),
            (150., [0.3, f64::NAN]),
        ] {
            assert!(ClosedCourse::from_sector_fractions(&points, start, ends).is_err());
        }
        assert!(ClosedCourse::new(&points, [len - 200., 50., 400.]).is_err());
    }
}
