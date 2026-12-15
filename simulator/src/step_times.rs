//! Measure only the steps in the specified test window.
use server_bots_sim::dynamics::HZ;
use std::time::Duration;

pub fn report(label: &str, times: &mut [Duration]) {
    let budget = Duration::from_secs_f64(1.0 / f64::from(HZ));
    let misses = times.iter().filter(|&&d| d > budget).count();
    let elapsed: Duration = times.iter().sum();
    times.sort_unstable();
    let count = times.len();
    let p99 = times[(count * 99).div_ceil(100) - 1];
    let worst = times[count - 1];
    println!(
        "{label} {:.4} s, p99 {:.3} ms, worst {:.3} ms, {misses}/{count} over {:.3} ms",
        elapsed.as_secs_f64(),
        p99.as_secs_f64() * 1000.0,
        worst.as_secs_f64() * 1000.0,
        budget.as_secs_f64() * 1000.0
    );
}
