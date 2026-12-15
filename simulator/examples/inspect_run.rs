//! Find candidate rolling-start windows without running the vehicle model.
//! Input order identifies a run. File paths and log metadata stay private.
use server_bots_sim::recording::{self, Recording};
use std::{env, fs, process::ExitCode};

const HZ: usize = 60;
const STRIDE: usize = 3; // One gear and acceleration sample every three frames.

#[derive(Clone, Copy, Debug)]
struct Window {
    start: usize,
    end: usize,
    peak_deg: f64,
}

fn samples(r: &Recording) -> usize {
    [
        r.speed_mps.len(),
        r.rpm.len(),
        r.steer_deg.len(),
        r.throttle.len(),
        r.brake.len(),
        r.clutch.len(),
        STRIDE * r.gear.len(),
        STRIDE * r.lateral_raw.len(),
    ]
    .into_iter()
    .min()
    .unwrap()
}

fn clean(r: &Recording, i: usize, gear: i8) -> bool {
    r.gear[i / STRIDE] == gear
        && r.clutch[i] <= 0.01
        && (12.0..=120.0).contains(&r.speed_mps[i])
        && (1000.0..=12000.0).contains(&r.rpm[i])
        && (i == 0
            || ((r.speed_mps[i] - r.speed_mps[i - 1]).abs() <= 0.6
                && (r.rpm[i] - r.rpm[i - 1]).abs() <= 500.0
                && (r.steer_deg[i] - r.steer_deg[i - 1]).abs() <= 10.0
                && (r.throttle[i] - r.throttle[i - 1]).abs() <= 0.5
                && (r.brake[i] - r.brake[i - 1]).abs() <= 0.5))
}

fn windows(r: &Recording) -> [Option<Window>; 2] {
    let n = samples(r);
    let mut best: [Option<Window>; 2] = [None; 2];
    let mut scores = [(0, 0.0); 2];
    for start in (0..n.saturating_sub(HZ)).step_by(STRIDE) {
        let gear = r.gear[start / STRIDE];
        // A centered wheel on its own also occurs during a direction change.
        // Require low lateral signal and steering for the first 0.1 s.
        if !(1..=6).contains(&gear)
            || !(start..start + 6).all(|i| {
                clean(r, i, gear)
                    && r.steer_deg[i].abs() <= 3.0
                    && r.lateral_raw[i / STRIDE].abs() <= 0.15
            })
        {
            continue;
        }
        let mut peak = 0.0_f64;
        let mut lateral = 0.0_f64;
        let mut turning = 0;
        for end in start..n.min(start + 3 * HZ + 1) {
            if !clean(r, end, gear) {
                break;
            }
            let angle = r.steer_deg[end].abs();
            peak = peak.max(angle);
            lateral = lateral.max(r.lateral_raw[end / STRIDE].abs());
            turning += usize::from(angle >= 12.0);
            let steps = end - start;
            if steps < HZ || end % STRIDE != 0 {
                continue;
            }
            // Prefer long straight windows with a speed change. A turn needs
            // at least 0.2 s of steering outside the straight-ahead band.
            let (kind, strength) = if peak <= 5.0 && lateral <= 0.25 {
                (0, (r.speed_mps[end] - r.speed_mps[start]).abs())
            } else if turning >= 12 && lateral >= 0.25 {
                (1, turning as f64)
            } else {
                continue;
            };
            if (steps, strength) > scores[kind] {
                scores[kind] = (steps, strength);
                best[kind] = Some(Window {
                    start,
                    end,
                    peak_deg: peak,
                });
            }
        }
    }
    best
}

// On level straights the average longitudinal acceleration approximates
// delta speed / delta time. Fit a scale through zero over matched 0.2 s
// intervals, keeping the 20 Hz sensor and 60 Hz speed clocks aligned.
#[derive(Default)]
struct Fit {
    n: usize,
    xx: f64,
    xy: f64,
    yy: f64,
}

impl Fit {
    fn add(&mut self, r: &Recording) {
        let n = samples(r).min(STRIDE * r.longitudinal_raw.len());
        for i in (0..n.saturating_sub(12)).step_by(STRIDE) {
            let gear = r.gear[i / STRIDE];
            if !(1..=6).contains(&gear)
                || !(i..=i + 12).all(|t| clean(r, t, gear) && r.steer_deg[t].abs() <= 5.0)
            {
                continue;
            }
            let k = i / STRIDE;
            let a = &r.longitudinal_raw[k..=k + 4];
            let x = (a[0] + 2.0 * (a[1] + a[2] + a[3]) + a[4]) / 8.0;
            let y = (r.speed_mps[i + 12] - r.speed_mps[i]) / 0.2;
            self.n += 1;
            self.xx += x * x;
            self.xy += x * y;
            self.yy += y * y;
        }
    }

    fn result(&self) -> Option<(f64, f64)> {
        if self.n < 20 || self.xx <= 1e-10 || self.yy < self.n as f64 * 0.25 {
            return None;
        }
        let scale = self.xy / self.xx;
        let residual = ((self.yy - scale * self.xy).max(0.0) / self.n as f64).sqrt();
        Some((scale, residual))
    }
}

fn main() -> ExitCode {
    let mut fit = Fit::default();
    let mut failed = false;
    let mut inputs = env::args_os().skip(1).peekable();
    if inputs.peek().is_none() {
        eprintln!("usage: inspect_run <input.ld> ...");
        return ExitCode::FAILURE;
    }
    println!("Inclusive 60 Hz indices. Input order only. Candidate windows, 1 to 3 s.");
    for (i, file) in inputs.enumerate() {
        let id = i + 1;
        let Some(r) = fs::read(file)
            .ok()
            .and_then(|bytes| recording::read(&bytes).ok())
        else {
            eprintln!("Run {id} could not be read or decoded");
            failed = true;
            continue;
        };
        fit.add(&r);
        for (kind, w) in ["straight", "turn"].iter().zip(windows(&r)) {
            if let Some(Window {
                start,
                end,
                peak_deg,
            }) = w
            {
                println!("Run {id} {kind} [{start},{end}] gear {}, {:.2} to {:.2} m/s, peak steering {peak_deg:.1} deg",
                    r.gear[start/STRIDE],r.speed_mps[start],r.speed_mps[end]);
            } else {
                println!("Run {id} {kind} unavailable");
            }
        }
    }
    if let Some((scale, rms)) = fit.result() {
        println!("G_LON fit over {} straight intervals: {scale:.5} m/s² per raw unit, residual RMS {rms:.3} m/s²",fit.n);
    } else {
        println!("Insufficient straights with varying speed to estimate G_LON units");
    }
    if failed {
        ExitCode::FAILURE
    } else {
        ExitCode::SUCCESS
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn example() -> Recording {
        Recording {
            throttle: vec![0.2; 181],
            brake: vec![0.; 181],
            steer_deg: vec![0.; 181],
            speed_mps: (0..=180)
                .map(|i| 20.0 + 0.5 * (i as f64 / 60.0).powi(2))
                .collect(),
            rpm: vec![4500.; 181],
            gear: vec![2; 61],
            lateral_raw: vec![0.; 61],
            longitudinal_raw: (0..=60).map(|i| i as f64 / 20.0 / 9.81).collect(),
            yaw_rate_rps: vec![0.; 61],
            clutch: vec![0.; 181],
        }
    }

    #[test]
    fn aligned_turn_and_straight() {
        let mut r = example();
        assert_eq!(windows(&r)[0].unwrap().end, 180);
        assert!(windows(&r)[1].is_none());
        for (i, v) in r.steer_deg[100..].iter_mut().enumerate() {
            *v = (i as f64).min(20.0);
        }
        r.lateral_raw[38..].fill(0.5);
        let [a, b] = windows(&r);
        assert!(a.unwrap().end <= 105);
        let b = b.unwrap();
        assert_eq!((b.start, b.end), (0, 180));
    }

    #[test]
    fn reject_unclean_and_short() {
        for i in 0..5 {
            let mut r = example();
            r.steer_deg.truncate(61);
            match i {
                0 => r.gear[15] = 3,
                1 => r.clutch[2] = 1.0,
                2 => r.speed_mps[30] = 70.0,
                3 => r.lateral_raw[0] = 0.5,
                _ => r.gear.truncate(20),
            }
            assert!(windows(&r).iter().all(Option::is_none));
        }
    }

    #[test]
    fn detects_sensor_scale_and_sign() {
        let mut r = example();
        for x in &mut r.longitudinal_raw {
            *x = -*x;
        }
        let mut fit = Fit::default();
        fit.add(&r);
        let (scale, rms) = fit.result().unwrap();
        assert!((scale + 9.81).abs() < 1e-10 && rms < 1e-6);
    }
}
