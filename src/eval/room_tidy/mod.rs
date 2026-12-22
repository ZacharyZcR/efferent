//! Deterministic room evaluation. Simulation only, never tested on or run on physical hardware.
mod rules;
mod runner;
mod scripted;
mod spec;
#[cfg(test)]
mod tests;

pub(super) use rules::judge;
pub use runner::{eval_suite, eval_suite_with_control};
pub use scripted::Scripted;
pub use spec::{Task, select};
pub const SUITE: &str = "room-tidy-v0-dev";
