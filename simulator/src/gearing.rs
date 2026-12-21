//! Optional, per-recording estimates for six-speed transmissions. The
//! assumed rolling radius and any remaining wheel slip affect these values.
//! A stable estimate is useful for matching rpm at road speed. It cannot
//! identify individual gear teeth, the final drive or a true rolling radius.

use crate::{
    dynamics::{model_sixth_ratio, MAX_UPSHIFT_RPM, WHEEL_RADIUS},
    recording::Recording,
};
use std::f64::consts::TAU;

mod wheels;
pub use wheels::WheelResponse;

/// A local six-speed fit for the whole field. Do not keep the recording
/// or change a moving car when the operator selects a new file.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Calibration {
    ratios: [f64; 6],
    model_sixth: bool,
    upshift_rpm: Option<f64>,
    braking_reduction: Option<f64>,
    wheels: Option<WheelResponse>,
}

impl Calibration {
    /// Fit the gears and the optional wheel response from the same LD export.
    pub fn read_ld(bytes: &[u8]) -> Result<(Recording, Self), String> {
        let (run, wheels) = crate::recording::read_with_wheels(bytes)?;
        let mut fit = Self::from_recording(&run)?;
        fit.wheels = wheels.and_then(|channels| wheels::estimate(&run, channels));
        Ok((run, fit))
    }

    pub fn wheel_response(self) -> Option<WheelResponse> {
        self.wheels
    }

    pub fn wheel_summary(self) -> String {
        match self.wheels {
            Some(response) => {
                let [front, rear] = response.braking();
                let turn = match response.rear_turn_m() {
                    Some(value) => format!(
                        "Rear speed difference per unit of yaw rate under power   {value:.2} m"
                    ),
                    None => "Same drive factor on both rear wheels.".into(),
                };
                format!("Wheel speed under full braking   Front −{:.1}%   Rear −{:.1}%\nRear wheel speed at drive force equal to rear load   +{:.1}%\n{turn}",
                    100. * front, 100. * rear, 100. * response.drive())
            }
            None => "Wheel speed from free rolling.".into(),
        }
    }

    /// Use only the standard channels. Wheel rotation assumes free rolling.
    pub fn from_recording(run: &Recording) -> Result<Self, String> {
        if run.gear.iter().any(|&g| !(-1..=6).contains(&g)) {
            return Err("the model supports up to six forward gears".into());
        }
        // Never replace rejected sixth-gear evidence with a model ratio.
        let model_sixth = !run.gear.contains(&6);
        let ratios = fit_ratios(run, model_sixth)?;
        // Check the same limits as the single-car comparison.
        crate::dynamics::Vehicle::with_ratios(0., 1, ratios)?;
        Ok(Self {
            ratios,
            model_sixth,
            upshift_rpm: estimate_upshift_rpm(run, ratios),
            braking_reduction: estimate_braking_reduction(run, ratios),
            wheels: None,
        })
    }

    /// True if the recording ends at fifth gear and the model supplies
    /// the spacing between fifth and sixth.
    pub fn uses_model_sixth(self) -> bool {
        self.model_sixth
    }

    pub fn ratios(self) -> [f64; 6] {
        self.ratios
    }

    /// Maximum fractional reduction in shaft speed under braking.
    /// This estimate includes driveline effects. It does not measure wheel slip.
    pub fn braking_reduction(self) -> Option<f64> {
        self.braking_reduction
    }

    /// None keeps the shift threshold of the generic vehicle.
    pub fn upshift_rpm(self) -> Option<f64> {
        self.upshift_rpm
    }
}

const WIDTH: usize = 12; // 200 ms at 60 Hz
const GUARD: usize = 2; // 100 ms at 20 Hz on each side of each window

fn median(values: &mut [f64]) -> f64 {
    values.sort_unstable_by(f64::total_cmp);
    (values[(values.len() - 1) / 2] + values[values.len() / 2]) * 0.5
}

fn window_ratio(run: &Recording, start: usize) -> Option<f64> {
    let end = start + WIDTH;
    // Exclude creeping, the pit limiter and near-constant road speeds.
    let change = run.speed_mps[end - 1] - run.speed_mps[start];
    if !(0.06..=2.0).contains(&change) {
        return None;
    }
    let mut ratios = [0.0; WIDTH];
    for (j, value) in ratios.iter_mut().enumerate() {
        let i = start + j;
        let speed = run.speed_mps[i];
        let rpm = run.rpm[i];
        // Moderate or greater throttle. Full throttle must pass the same
        // stability checks, since top gear often only occurs at full load.
        if !(15.0..=120.0).contains(&speed)
            || !(2000.0..=20_000.0).contains(&rpm)
            || !(0.15..=1.0).contains(&run.throttle[i])
            || !(0.0..=0.01).contains(&run.clutch[i])
            || !(0.0..=0.02).contains(&run.brake[i])
            || !(-12.0..=12.0).contains(&run.steer_deg[i])
            || (j > 0 && (speed - run.speed_mps[i - 1]).abs() > 0.4)
        {
            return None;
        }
        *value = (rpm * TAU / 60.0) * WHEEL_RADIUS / speed;
    }
    let center = median(&mut ratios);
    // Reject a transient shift or changing wheel slip inside the window.
    (ratios[WIDTH - 1] <= 1.03 * ratios[0]).then_some(center)
}

fn aligned(run: &Recording) -> bool {
    let n = run.speed_mps.len();
    let fast = [
        &run.throttle,
        &run.brake,
        &run.clutch,
        &run.rpm,
        &run.steer_deg,
    ];
    fast.iter().all(|x| x.len() == n) && n.abs_diff(run.gear.len() * 3) <= 3
}

// Require a median relative deviation of at most 2% and at least 80% of
// samples within 5% of the median. This consumes the sample values.
fn stable_median(values: &mut [f64]) -> Option<f64> {
    let center = median(values);
    for x in values.iter_mut() {
        *x = (*x / center - 1.0).abs();
    }
    let close = values.iter().filter(|&&d| d <= 0.05).count();
    (median(values) <= 0.02 && close * 5 >= values.len() * 4).then_some(center)
}

/// Estimate engine angular speed divided by implied wheel angular speed.
/// Each gear needs one second of non-overlapping, eligible 200 ms windows.
/// Return only complete, strictly descending sets. No model is modified.
pub fn estimate(run: &Recording) -> Result<[f64; 6], String> {
    fit_ratios(run, false)
}

// First gear often has short acceleration periods. Start a new search
// every gear sample (50 ms). After a match, skip the full 200 ms.
// Ignore the launch and differences in wheel speed at partial throttle.
fn first_at_load(run: &Recording) -> Option<f64> {
    let mut values = Vec::new();
    let mut next = 0;
    for start in (3 * GUARD..=run.speed_mps.len().saturating_sub(WIDTH)).step_by(3) {
        if start < next {
            continue;
        }
        let Some(gears) = run.gear.get(start / 3 - GUARD..(start + WIDTH) / 3 + GUARD) else {
            break;
        };
        if gears.iter().any(|&g| g != 1)
            || run.speed_mps[start] < 20.
            || run.throttle[start..start + WIDTH].iter().any(|&v| v < 0.9)
        {
            continue;
        }
        if let Some(ratio) = window_ratio(run, start) {
            values.push(ratio);
            next = start + WIDTH;
        }
    }
    if values.len() < 5 {
        return None;
    }
    stable_median(&mut values)
}

fn measured_ratio(gear: usize, values: &mut [f64]) -> Result<f64, String> {
    if values.len() < 5 {
        return Err(format!(
            "gear {gear} has {} usable windows, need at least 5",
            values.len()
        ));
    }
    stable_median(values)
        .ok_or_else(|| format!("unstable speed-to-rpm relationship in gear {gear}"))
}

fn first_ratio(run: &Recording, values: &[f64]) -> Result<f64, String> {
    // Retain the normal estimate if it passes. For the second search,
    // check every original observation for a conflicting setup.
    measured_ratio(1, &mut values.to_vec()).or_else(|error| {
        first_at_load(run)
            .filter(|ratio| values.iter().all(|v| (v / ratio - 1.).abs() <= 0.10))
            .ok_or(error)
    })
}

fn fit_ratios(run: &Recording, model_sixth: bool) -> Result<[f64; 6], String> {
    if !aligned(run) {
        return Err("inconsistent channel lengths for gearing".into());
    }
    let n = run.speed_mps.len();
    let mut windows: [Vec<f64>; 6] = std::array::from_fn(|_| Vec::new());
    // Speed, rpm and pedal samples are at 60 Hz. Gear samples are at 20 Hz.
    for start in (3 * GUARD..=n.saturating_sub(WIDTH)).step_by(WIDTH) {
        let gear_start = start / 3;
        let gear_end = gear_start + WIDTH / 3;
        let Some(gears) = run.gear.get(gear_start - GUARD..gear_end + GUARD) else {
            break;
        };
        let gear = gears[0];
        if !(1..=6).contains(&gear) || gears.iter().any(|&g| g != gear) {
            continue;
        }
        if let Some(ratio) = window_ratio(run, start) {
            windows[gear as usize - 1].push(ratio);
        }
    }

    let mut result = [0.0; 6];
    for (i, values) in windows.iter_mut().enumerate() {
        let gear = i + 1;
        if gear == 6 && model_sixth {
            result[i] = model_sixth_ratio(result[i - 1]);
            continue;
        }
        let center = if gear == 1 {
            first_ratio(run, values)
        } else {
            measured_ratio(gear, values)
        }?;
        if i > 0 && center >= result[i - 1] {
            return Err(format!("estimated ratios do not decrease at gear {gear}"));
        }
        result[i] = center;
    }
    Ok(result)
}

// Require consistent samples in at least two different gears.
#[derive(Default)]
struct Evidence(Vec<(i8, f64)>);

impl Evidence {
    fn fit(&self, low: f64, high: f64, tolerance: f64) -> Option<f64> {
        if self.0.len() < 10 {
            return None;
        }
        let middle = median(&mut self.0.iter().map(|&(_, x)| x).collect::<Vec<_>>());
        let mut counts = [0; 6];
        for &(gear, x) in &self.0 {
            if (x - middle).abs() <= tolerance {
                counts[gear as usize - 1] += 1;
            }
        }
        ((low..=high).contains(&middle)
            && counts.iter().sum::<usize>() * 4 >= self.0.len() * 3
            && counts.iter().filter(|&&n| n >= 3).count() >= 2)
            .then_some(middle)
    }
}

// Use disjoint 150 ms intervals in one gear. The caller has already
// checked the channel lengths and the six ratios. Exclude changes of
// gear for 100 ms on either side. A gear indication can lead the rpm.
fn estimate_braking_reduction(run: &Recording, ratios: [f64; 6]) -> Option<f64> {
    const FRAMES: usize = 9;
    let mut observations = Evidence::default();
    for start in (3 * GUARD..run.speed_mps.len()).step_by(FRAMES) {
        let end = start + FRAMES;
        let Some(window) = run.gear.get(start / 3 - GUARD..end / 3 + GUARD) else {
            break;
        };
        let gear = window[0];
        if !(1..=6).contains(&gear) || window.iter().any(|&g| g != gear) {
            continue;
        }
        let speed = &run.speed_mps[start..end];
        let deceleration = (speed[0] - speed[FRAMES - 1]) * 60.0 / (FRAMES - 1) as f64;
        if !(5.0..=25.0).contains(&deceleration)
            || speed.windows(2).any(|v| (v[1] - v[0]).abs() > 0.6)
            || (start..end).any(|i| {
                !(15.0..=100.0).contains(&run.speed_mps[i])
                    || !(0.85..=1.0).contains(&run.brake[i])
                    || !(0.0..=0.01).contains(&run.clutch[i])
                    || !(-15.0..=15.0).contains(&run.steer_deg[i])
                    || !(2500.0..=8500.0).contains(&run.rpm[i])
            })
        {
            continue;
        }
        let scale = ratios[gear as usize - 1] * 60.0 / (TAU * WHEEL_RADIUS);
        let mut loss: [f64; FRAMES] =
            std::array::from_fn(|j| 1.0 - run.rpm[start + j] / (speed[j] * scale));
        observations.0.push((gear, median(&mut loss)));
    }
    // The measured change can also include a change in rolling radius.
    observations.fit(0.02, 0.16, 0.04).map(|x| x.min(0.06))
}

/// Estimate the model shaft speed at full-load upshifts. Use the same
/// independent calibration run and ratios as for the speed-to-rpm fit.
/// Return None if the observations cannot support one shift threshold.
pub fn estimate_upshift_rpm(run: &Recording, ratios: [f64; 6]) -> Option<f64> {
    if !aligned(run)
        || ratios.iter().any(|r| !(1.0..=30.0).contains(r))
        || ratios.windows(2).any(|r| r[0] <= r[1])
    {
        return None;
    }
    let mut by_gear: [Vec<f64>; 5] = std::array::from_fn(|_| Vec::new());
    // Keep a 200 ms stable window before the last old-gear sample.
    // Require the next gear to stay engaged for at least 100 ms.
    const BEFORE: usize = WIDTH / 3 + 1;
    for (k, gears) in run.gear.windows(BEFORE + 1 + GUARD).enumerate() {
        let old = gears[0];
        if !(1..=5).contains(&old)
            || gears[..BEFORE].iter().any(|&g| g != old)
            || gears[BEFORE..].iter().any(|&g| g != old + 1)
        {
            continue;
        }
        let start = 3 * k;
        let end = start + WIDTH;
        let index = old as usize - 1;
        let Some(ratio) = window_ratio(run, start) else {
            continue;
        };
        if (ratio / ratios[index] - 1.0).abs() > 0.05
            // Include the entire 50 ms interval between the old and new
            // gear readings. A lift here invalidates a full-load shift.
            || run.throttle[start..=end + 3]
                .iter()
                .any(|x| !(0.90..=1.0).contains(x))
            || (end..=end + 3).any(|i| {
                !(0.0..=0.02).contains(&run.brake[i])
                    || !(0.0..=0.01).contains(&run.clutch[i])
                    || !(-0.4..=0.4).contains(&(run.speed_mps[i] - run.speed_mps[i - 1]))
            })
        {
            continue;
        }
        // The 20 Hz gear signal brackets the shift. Use the speed halfway
        // between samples. Engine rpm can already fall during the torque cut.
        let speed = (run.speed_mps[end + 1] + run.speed_mps[end + 2]) * 0.5;
        by_gear[index].push(speed / WHEEL_RADIUS * ratios[index] * 60.0 / TAU);
    }
    let mut shifts: Vec<_> = by_gear.iter().flatten().copied().collect();
    if shifts.len() < 5 {
        return None;
    }
    let rpm = stable_median(&mut shifts)?;
    // At least two different gear changes must support this threshold.
    let support = by_gear
        .iter()
        .filter(|events| events.iter().any(|x| (x / rpm - 1.0).abs() <= 0.05))
        .count();
    (support >= 2 && (6000.0..=MAX_UPSHIFT_RPM).contains(&rpm)).then_some(rpm)
}

#[cfg(test)]
mod tests {
    use super::*;

    const RATIOS: [f64; 6] = [9.0, 7.0, 5.5, 4.6, 3.9, 3.3];

    fn drive() -> Recording {
        let n = 6 * 120;
        let speed_mps: Vec<_> = (0..n).map(|i| 18.0 + i as f64 * 0.04).collect();
        let rpm = speed_mps
            .iter()
            .enumerate()
            .map(|(i, &v)| v / WHEEL_RADIUS * RATIOS[i / 120] * 60.0 / TAU)
            .collect();
        Recording {
            throttle: vec![0.6; n],
            brake: vec![0.0; n],
            clutch: vec![0.0; n],
            steer_deg: vec![0.0; n],
            speed_mps,
            rpm,
            gear: (0..n / 3).map(|i| 1 + (i / 40) as i8).collect(),
            lateral_raw: vec![0.0; n / 3],
            longitudinal_raw: vec![0.0; n / 3],
            yaw_rate_rps: vec![0.0; n / 3],
        }
    }

    fn braking(loss: f64) -> Recording {
        let mut run = drive();
        for gear in [2, 3, 4] {
            let first = gear * 120;
            for j in 0..120 {
                let i = first + j;
                let speed = 53. - 0.16 * j as f64;
                run.speed_mps[i] = speed;
                run.brake[i] = 1.;
                run.throttle[i] = 0.;
                run.rpm[i] = speed * RATIOS[gear] * 60. / (TAU * WHEEL_RADIUS) * (1. - loss);
            }
        }
        run
    }

    #[test]
    fn brake_estimate_requires_repeated_reductions_in_at_least_two_gears() {
        let estimate = |run: &Recording| estimate_braking_reduction(run, RATIOS);
        assert_eq!(estimate(&braking(0.11)), Some(0.06));
        assert!((estimate(&braking(0.035)).unwrap() - 0.035).abs() < 1e-12);
        for loss in [-0.02, 0., 0.01, 0.2] {
            assert_eq!(estimate(&braking(loss)), None);
        }
        for case in 0..7 {
            let mut run = braking(0.1);
            match case {
                0 => run.brake[360..].fill(0.),
                1 => run.rpm[360..480].iter_mut().for_each(|x| *x /= 0.9),
                2 => run.clutch.fill(0.5),
                3 => run.speed_mps.fill(40.),
                4 => run.steer_deg.fill(20.),
                5 => run.brake.fill(0.5),
                _ => run.rpm.fill(f64::NAN),
            }
            assert_eq!(estimate(&run), None, "case {case}");
        }
    }

    fn upshifts(targets: [f64; 5]) -> Recording {
        let mut run = drive();
        run.throttle.fill(1.0);
        for (gear, target) in targets.into_iter().enumerate() {
            let shift = (gear + 1) * 120;
            let rpm_per_mps = RATIOS[gear] / WHEEL_RADIUS * 60.0 / TAU;
            for i in shift - WIDTH - 3..=shift {
                let dt = 1.5 - (shift - i) as f64;
                run.speed_mps[i] = target / rpm_per_mps + 0.04 * dt;
                run.rpm[i] = run.speed_mps[i] * rpm_per_mps;
            }
            run.rpm[shift - 3..=shift].fill(target - 1200.0);
        }
        run
    }

    #[test]
    fn only_an_absent_sixth_gear_can_use_the_model_spacing() {
        let mut run = drive();
        let full = Calibration::from_recording(&run).unwrap();
        assert!(!full.uses_model_sixth());
        assert!((full.ratios()[5] - RATIOS[5]).abs() < 1e-9);
        run.gear[200..].fill(0);
        assert!(estimate(&run).is_err());
        let five = Calibration::from_recording(&run).unwrap();
        assert!(five.uses_model_sixth());
        assert_eq!(five.ratios()[..5], full.ratios()[..5]);
        assert!((five.ratios()[5] - RATIOS[4] * 3.70 / 4.30).abs() < 1e-9);
        for invalid in [6, 7, 8] {
            run.gear[200] = invalid;
            assert!(Calibration::from_recording(&run).is_err());
        }
        run.gear[160..].fill(0);
        assert!(Calibration::from_recording(&run).is_err());
        let mut unstable = drive();
        for rpm in &mut unstable.rpm[600..660] {
            *rpm *= 1.3;
        }
        assert!(Calibration::from_recording(&unstable).is_err());
    }

    #[test]
    fn first_gear_needs_five_disjoint_intervals_even_after_a_retry() {
        let mut run = drive();
        run.throttle[..120].fill(0.);
        // First gear reaches 20 m/s at index 50. The interval from
        // index 51 through 110 supplies exactly five windows.
        run.throttle[51..111].fill(1.);
        let first = Calibration::from_recording(&run).unwrap();
        assert!((first.ratios()[0] - RATIOS[0]).abs() < 1e-9);
        run.throttle[110] = 0.89;
        assert!(Calibration::from_recording(&run).is_err());
        run.throttle[110] = 1.;
        // Two contradictory windows exceed the normal 20% outlier
        // allowance. A full-load retry must not hide them.
        run.throttle[6..30].fill(0.6);
        for rpm in &mut run.rpm[6..30] {
            *rpm *= 1.3;
        }
        assert!(Calibration::from_recording(&run).is_err());
    }

    #[test]
    fn accepts_consistent_high_engine_speed_shifts() {
        let high = upshifts([8240.; 5]);
        let rpm = estimate_upshift_rpm(&high, RATIOS).unwrap();
        assert!((rpm - 8240.).abs() < 1e-8);
        assert_eq!(estimate_upshift_rpm(&upshifts([8301.; 5]), RATIOS), None);
    }

    #[test]
    fn throttle_must_stay_high_until_the_first_sample_in_the_new_gear() {
        let mut run = upshifts([7200.; 5]);
        for shift in (120..=600).step_by(120) {
            run.throttle[shift - 3..=shift].fill(0.0);
        }
        assert_eq!(estimate_upshift_rpm(&run, RATIOS), None);
        for index in 117..=120 {
            for invalid in [0.89, 1.01, f64::NAN] {
                let mut run = upshifts([7200.; 5]);
                run.throttle[index] = invalid;
                assert_eq!(estimate_upshift_rpm(&run, RATIOS), None);
            }
        }
        let mut run = upshifts([7200.; 5]);
        run.throttle.fill(0.90);
        assert!(estimate_upshift_rpm(&run, RATIOS).is_some());
    }

    #[test]
    fn estimates_upshift_from_speed_despite_torque_cut_and_one_early_shift() {
        let run = upshifts([6100.0, 6620.0, 6650.0, 6650.0, 6680.0]);
        let rpm = estimate_upshift_rpm(&run, RATIOS).unwrap();
        assert!((rpm - 6650.0).abs() < 1e-9);
    }

    #[test]
    fn one_gear_pair_and_an_unrelated_outlier_cannot_set_the_threshold() {
        let mut run = upshifts([7600.0, 7600.0, 7600.0, 7600.0, 6100.0]);
        for shift in [240, 360, 480] {
            let k = shift / 3;
            run.gear[k - 5..k].fill(1);
            run.gear[k..k + 3].fill(2);
            run.speed_mps.copy_within(105..=120, shift - 15);
            run.rpm.copy_within(105..=120, shift - 15);
        }
        assert_eq!(estimate_upshift_rpm(&run, RATIOS), None);
    }

    #[test]
    fn leaves_generic_upshift_when_evidence_is_missing_or_inconsistent() {
        assert_eq!(estimate_upshift_rpm(&drive(), RATIOS), None);
        for targets in [
            [5900.0; 5],
            [8400.0; 5],
            [6200.0, 6500.0, 7100.0, 7500.0, 7850.0],
        ] {
            assert_eq!(estimate_upshift_rpm(&upshifts(targets), RATIOS), None);
        }
        for variant in 0..7 {
            let mut run = upshifts([7600.0; 5]);
            match variant {
                0 => run.gear[41] = 1, // The new gear did not stay engaged.
                1 => run.throttle[110] = 0.5,
                2 => run.brake[119] = 0.3,
                3 => run.clutch[120] = 0.8,
                4 => run.speed_mps[118] += 3.0,
                5 => run.gear.clear(),
                _ => run.rpm.clear(),
            }
            assert_eq!(estimate_upshift_rpm(&run, RATIOS), None);
        }
    }

    #[test]
    fn recovers_ratios_despite_shift_transients_and_outliers() {
        let mut run = drive();
        run.throttle[600..].fill(1.0);
        run.rpm[119..123].fill(8500.0);
        for rpm in &mut run.rpm[30..42] {
            *rpm *= 1.15;
        }
        for (actual, expected) in estimate(&run).unwrap().into_iter().zip(RATIOS) {
            assert!((actual - expected).abs() < 1e-9);
        }
    }

    #[test]
    fn refuses_missing_stalled_turning_or_misaligned_data() {
        for variant in 0..7 {
            let mut run = drive();
            match variant {
                0 => run.gear[200..].fill(0),
                1 => run.clutch[..120].fill(0.50),
                2 => run.brake[..120].fill(0.12),
                3 => run.steer_deg[..120].fill(35.0),
                4 => run.speed_mps[..120].fill(24.0),
                5 => run.throttle[..120].fill(0.0),
                _ => run.rpm.truncate(1),
            }
            assert!(estimate(&run).is_err());
        }
    }

    #[test]
    fn rejects_inconsistent_or_non_descending_gearing() {
        let mut run = drive();
        for rpm in &mut run.rpm[600..660] {
            *rpm *= 1.3;
        }
        assert!(estimate(&run).unwrap_err().contains("unstable"));
        for rpm in &mut run.rpm[660..] {
            *rpm *= 1.3;
        }
        assert!(estimate(&run).unwrap_err().contains("decrease"));
    }
}
