//! Driver entry points and shared session timing.
#[cfg(feature = "game")]
#[allow(dead_code)]
#[path = "../../rust-guest/approach.rs"]
mod approach;
#[allow(dead_code)]
#[path = "../../rust-guest/spacing.rs"]
mod spacing;
// The profile compiler must apply the same rules without loading the game.
#[path = "track/traffic_spacing.rs"]
mod spacing_plan;
pub use spacing_plan::Plan as TrafficPlan;
#[cfg(any(feature = "game", test))]
mod clock;
mod grid;
pub mod independent;
mod join;
#[cfg(feature = "game")]
#[allow(dead_code)]
#[path = "../../reference_files.rs"]
mod reference_files;
mod roster;
mod schedule;
mod submission;
#[cfg(all(test, feature = "game", target_arch = "x86_64"))]
#[path = "../../rust-guest/traffic_spacing.rs"]
mod traffic_spacing;
mod udp_timing;

/// Check the caller's IPv4 destination before either driver opens a socket.
/// Exclude network zero, multicast and reserved addresses (including broadcast).
pub fn valid_server_endpoint(host: std::net::Ipv4Addr, tcp: u16, udp: u16) -> bool {
    (1..=223).contains(&host.octets()[0]) && tcp != 0 && udp != 0
}

const INVALID: i32 = -1;

// The Windows bridge and its modules use crate-relative paths.
#[cfg(feature = "game")]
include!("lib.rs");
