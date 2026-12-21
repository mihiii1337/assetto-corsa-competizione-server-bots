//! Apply driver inputs from a recording. Only the initial speed and gear
//! enter the model. Use the other measurements to calculate errors.
use crate::{
    comparison::ErrorStats,
    dynamics::{Controls, State, Vehicle, HZ, MAX_STEER_RAD},
    gearing::Calibration,
    recording::Recording,
};
use std::fmt;

const FAST: usize = 60;
const SLOW: usize = 20;
const STRIDE: usize = FAST / SLOW;
const STEPS: usize = HZ as usize / SLOW;
const MPS2_PER_G: f64 = 9.81;
const _: () = assert!(HZ as usize == STEPS * SLOW);

#[derive(Debug)]
pub struct Report {
    // Only run() can set the interval. RMS needs a nonempty sample set.
    first: usize,
    last: usize,
    pit_limit_until: Option<usize>,
    pub ratio: f64,
    pub initial_mps: f64,
    pub observed_mps: f64,
    pub simulated_mps: f64,
    pub gear_errors: usize,
    pub distance_error_m: f64,
    speed: ErrorStats,
    rpm: ErrorStats,
    lateral: ErrorStats,
    yaw: ErrorStats,
}

impl Report {
    pub fn frames(&self) -> std::ops::RangeInclusive<usize> {
        self.first..=self.last
    }
    pub fn speed_rms(&self) -> f64 {
        self.speed.rms((self.last - self.first) as u64)
    }
    pub fn rpm_rms(&self) -> f64 {
        self.rpm.rms((self.last - self.first) as u64)
    }
    pub fn yaw_rms(&self) -> f64 {
        self.yaw.rms(((self.last - self.first) / STRIDE) as u64)
    }
    pub fn lateral_rms(&self) -> f64 {
        self.lateral
            .rms(((self.last - self.first) / STRIDE - 1) as u64)
    }
}

impl fmt::Display for Report {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let count = self.last - self.first;
        if let Some(end) = self.pit_limit_until {
            writeln!(
                f,
                "Assumed 50 km/h pit limiter from frame {} up to but excluding frame {end}.",
                self.first
            )?;
        }
        writeln!(
            f,
            "Frames {} to {} at {FAST} Hz. {} model steps at {HZ} Hz.",
            self.first,
            self.last,
            count / STRIDE * STEPS
        )?;
        writeln!(
            f,
            "Signed steering ratio {:.3}. The model selects its own gears.",
            self.ratio
        )?;
        writeln!(
            f,
            "Speed in m/s. Initial {:.3}, final recorded {:.3}, final model {:.3}.",
            self.initial_mps, self.observed_mps, self.simulated_mps
        )?;
        writeln!(
            f,
            "Speed error   RMS {:.3} m/s   Peak {:.3} m/s",
            self.speed_rms(),
            self.speed.peak
        )?;
        writeln!(
            f,
            "Engine error  RMS {:.1} rpm   Peak {:.1} rpm",
            self.rpm_rms(),
            self.rpm.peak
        )?;
        writeln!(
            f,
            "Gear differences at {SLOW} Hz   {} of {}",
            self.gear_errors,
            count / STRIDE
        )?;
        writeln!(
            f,
            "Integrated speed difference (model minus recording)   {:+.3} m",
            self.distance_error_m
        )?;
        writeln!(
            f,
            "Yaw rate error at {SLOW} Hz   RMS {:.4} rad/s   Peak {:.4} rad/s",
            self.yaw_rms(),
            self.yaw.peak
        )?;
        write!(f, "Lateral acceleration error at {SLOW} Hz (assumes G_LAT in g)   RMS {:.3} m/s²   Peak {:.3} m/s²",
            self.lateral_rms(), self.lateral.peak)
    }
}

fn validate(r: &Recording, first: usize, last: usize, ratio: f64) -> Result<(), String> {
    if !first.is_multiple_of(STRIDE)
        || !last.is_multiple_of(STRIDE)
        || last.saturating_sub(first) < FAST
    {
        return Err("use multiples of 3 for both indices and select at least one second".into());
    }
    if !(1.0..=60.0).contains(&ratio.abs()) {
        return Err("specify the signed steering ratio (magnitude 1 to 60)".into());
    }
    if [
        &r.speed_mps,
        &r.rpm,
        &r.steer_deg,
        &r.throttle,
        &r.brake,
        &r.clutch,
    ]
    .iter()
    .any(|v| v.len() <= last)
        || r.gear.len() <= last / STRIDE
        || r.lateral_raw.len() <= last / STRIDE
        || r.yaw_rate_rps.len() <= last / STRIDE
    {
        return Err("the recording does not cover the selected interval".into());
    }
    if r.steer_deg[first..first + 6].iter().any(|v| v.abs() > 3.0) {
        return Err("start with the steering wheel within 3 degrees of centre for 0.1 s".into());
    }
    for i in first..=last {
        let gear = r.gear[i / STRIDE];
        if !(1..=6).contains(&gear) {
            return Err(format!(
                "gear {gear} at frame {i} is outside the supported range 1 to 6"
            ));
        }
        if !(0.0..=0.01).contains(&r.clutch[i]) {
            return Err(format!("frame {i} requires a released clutch (0 to 1%)"));
        }
        if !(0.0..=120.0).contains(&r.speed_mps[i])
            || !(0.0..=20000.0).contains(&r.rpm[i])
            || !(0.0..=1.0).contains(&r.throttle[i])
            || !(0.0..=1.0).contains(&r.brake[i])
            || !(-MAX_STEER_RAD..=MAX_STEER_RAD).contains(&(r.steer_deg[i].to_radians() / ratio))
            || !(r.lateral_raw[i / STRIDE] * MPS2_PER_G).is_finite()
            || !r.yaw_rate_rps[i / STRIDE].is_finite()
        {
            return Err(format!(
                "invalid sample or steering outside model limits at frame {i}"
            ));
        }
        if i > first && (r.speed_mps[i] - r.speed_mps[i - 1]).abs() > 1.0 {
            return Err(format!("speed discontinuity at frame {i}"));
        }
    }
    Ok(())
}

// Project the second difference of the position onto the lateral body axis.
fn lateral(a: State, b: State, c: State) -> f64 {
    let (sin, cos) = b.yaw_rad.sin_cos();
    let x = (c.x_m - b.x_m) - (b.x_m - a.x_m);
    let y = (c.y_m - b.y_m) - (b.y_m - a.y_m);
    (y * cos - x * sin) * (SLOW * SLOW) as f64
}

/// Use inclusive 60 Hz sample indices. The initial pose is on a straight.
/// Use a positive ratio for left-positive steering. The lateral channel
/// must use the same sign convention as the steering wheel.
pub fn run(
    r: &Recording,
    first: usize,
    last: usize,
    ratio: f64,
    gearing: Option<[f64; 6]>,
) -> Result<Report, String> {
    match gearing {
        Some(gears) => run_calibrated(r, first, last, ratio, gears, None),
        None => compare(r, first, last, ratio, None, Vehicle::rolling),
    }
}

/// Use fixed gear ratios and an optional shift threshold. Derive both from
/// another drive. The gear samples after the start only measure differences.
pub fn run_calibrated(
    r: &Recording,
    first: usize,
    last: usize,
    ratio: f64,
    gears: [f64; 6],
    upshift_rpm: Option<f64>,
) -> Result<Report, String> {
    compare(r, first, last, ratio, None, |speed, gear| {
        let car = Vehicle::with_ratios(speed, gear, gears)?;
        match upshift_rpm {
            Some(rpm) => car.with_upshift_rpm(rpm),
            None => Ok(car),
        }
    })
}

/// Apply the gear, shift and brake settings from a separate recording.
pub fn run_with_calibration(
    r: &Recording,
    first: usize,
    last: usize,
    ratio: f64,
    calibration: Calibration,
) -> Result<Report, String> {
    compare(r, first, last, ratio, None, |speed, gear| {
        Vehicle::with_calibration(speed, gear, calibration)
    })
}

/// Assume that the pit limiter is active from the first input until
/// the specified absolute 60 Hz frame (exclusive). Do not infer the
/// switch position from the recorded speed.
pub fn run_pit_exit(
    r: &Recording,
    first: usize,
    last: usize,
    ratio: f64,
    calibration: Option<Calibration>,
    release: usize,
) -> Result<Report, String> {
    if release <= first || release > last {
        return Err("the pit limiter release frame must be after the first frame and at or before the last frame".into());
    }
    compare(
        r,
        first,
        last,
        ratio,
        Some(release),
        |speed, gear| match calibration {
            Some(fit) => Vehicle::with_calibration(speed, gear, fit),
            None => Vehicle::rolling(speed, gear),
        },
    )
}

/// Show the settings that the offline comparison commands apply.
pub fn calibration_summary(calibration: Option<Calibration>) -> String {
    let Some(fit) = calibration else {
        return "Default gear ratios and upshift speed. No rpm adjustment under braking.".into();
    };
    let shift = match fit.upshift_rpm() {
        Some(rpm) => format!("Estimated upshift speed {rpm:.1} rpm."),
        None => "Insufficient shift data. The model uses the default upshift speed.".into(),
    };
    let brake = match fit.braking_reduction() {
        Some(fraction) => format!(
            "Maximum rpm reduction under braking {:.1}%.",
            100.0 * fraction
        ),
        None => "No rpm adjustment under braking.".into(),
    };
    let ratios = fit.ratios();
    let source = if fit.uses_model_sixth() {
        format!(
            "Measured ratios for gears 1–5 {:.4?}\n\
             Model ratio for gear 6 {:.4} (measured fifth gear ratio and default spacing).",
            &ratios[..5],
            ratios[5]
        )
    } else {
        format!("Separate gear calibration {ratios:.4?}")
    };
    format!("{source}\n{shift}\n{brake}\n{}", fit.wheel_summary())
}

fn compare(
    r: &Recording,
    first: usize,
    last: usize,
    ratio: f64,
    pit_limit_until: Option<usize>,
    make_vehicle: impl FnOnce(f64, u8) -> Result<Vehicle, String>,
) -> Result<Report, String> {
    validate(r, first, last, ratio)?;
    let speed = r.speed_mps[first];
    let gear = r.gear[first / STRIDE] as u8;
    let mut car = make_vehicle(speed, gear)?;
    let mut report = Report {
        first,
        last,
        pit_limit_until,
        ratio,
        initial_mps: speed,
        observed_mps: r.speed_mps[last],
        simulated_mps: speed,
        gear_errors: 0,
        distance_error_m: 0.0,
        speed: ErrorStats::default(),
        rpm: ErrorStats::default(),
        lateral: ErrorStats::default(),
        yaw: ErrorStats::default(),
    };
    let mut previous_error = 0.0;
    let mut prior = car.state();
    // One 50 ms block contains three driver samples and twenty model steps.
    // This integer schedule cannot drift. Hold each input until the first
    // model step that starts at or after the next input time.
    for base in (first..last).step_by(STRIDE) {
        let start = car.state();
        for tick in 0..STEPS {
            let frame = base + tick * STRIDE / STEPS;
            let before = car.state();
            let controls = Controls {
                throttle: r.throttle[frame],
                brake: r.brake[frame],
                steer: r.steer_deg[frame].to_radians() / ratio / MAX_STEER_RAD,
            };
            if pit_limit_until.is_some_and(|end| frame < end) {
                car.step_pit_limited(controls);
            } else {
                car.step(controls);
            }
            let after = car.state();
            let next = (tick + 1) * STRIDE;
            if next / STEPS == tick * STRIDE / STEPS {
                continue;
            }
            // Interpolate only the model outputs to the real sample time.
            let i = base + next / STEPS;
            let alpha = 1.0 - (next % STEPS) as f64 / STRIDE as f64;
            let sample = |a: f64, b: f64| a + (b - a) * alpha;
            let error = sample(before.speed_mps, after.speed_mps) - r.speed_mps[i];
            report.speed.record(error);
            report.rpm.record(sample(before.rpm, after.rpm) - r.rpm[i]);
            report.distance_error_m += (error + previous_error) * 0.5 / FAST as f64;
            previous_error = error;
        }
        let now = car.state();
        let k = base / STRIDE;
        report.gear_errors += usize::from(now.gear as i8 != r.gear[k + 1]);
        report
            .yaw
            .record(now.yaw_rate_rps - r.yaw_rate_rps[k + 1] * ratio.signum());
        if base > first {
            let observed = r.lateral_raw[k] * MPS2_PER_G * ratio.signum();
            report.lateral.record(lateral(prior, start, now) - observed);
        }
        prior = start;
    }
    report.simulated_mps = car.state().speed_mps;
    Ok(report)
}
