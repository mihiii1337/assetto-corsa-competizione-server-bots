//! Driver entry points and shared session timing.
#[cfg(any(feature = "game", test))]
mod clock;
mod grid;
pub mod independent;
mod join;
mod roster;
mod schedule;
mod submission;

const INVALID: i32 = -1;

// The Windows bridge and its modules use crate-relative paths.
#[cfg(feature = "game")]
include!("lib.rs");
