//! Driver entry points and shared session timing.
mod grid;
pub mod independent;
mod schedule;

const INVALID: i32 = -1;

// The Windows bridge and its modules use crate-relative paths.
#[cfg(feature = "game")]
include!("lib.rs");
