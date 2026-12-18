//! Efferent: a runtime between AI models and robots where every motion can be
//! interrupted.
//!
//! v0.3 (simulation only; not run on real hardware):
//! - Capability-driven [`driver::Driver`] contract decoupled from robot-specific
//!   types, with a backend-independent [`conformance`] suite and a pack
//!   boundary ([`pack::Pack`], with the G1-D supermarket reference pack in
//!   [`pack::g1d_supermarket`]).
//! - One OpenAI-compatible chat driver ([`model::Chat`]); no realtime speech
//!   model driver yet.
//! - Four simulation driver backends: built-in deterministic simulator
//!   ([`sim::SimRobot`]), `unitree_sim_isaaclab` launcher over loopback HTTP
//!   ([`robot::IsaacLauncher`], default), Unitree DDS ([`dds`], optional
//!   feature `dds`, domain 1 on `lo` only, no collision avoidance, with camera
//!   frames from the launcher or [`teleimager`]), and stdio JSONL external
//!   drivers ([`ext::ExtRobot`], verified on URSim for single-arm linear moves).
//! - Preemptible [`skill`] plans with `resume` for commands declared resumable,
//!   terminal [`approval`] codes, camera-based object localisation
//!   ([`seeing`], [`vision`]), optional offline Chinese `speech` (feature
//!   `speech`), and the `efferent-eval` interruption harness ([`eval`]).

pub mod approval;
pub mod base;
pub mod cli;
pub mod conformance;
pub mod dds;
pub mod driver;
pub mod eval;
pub mod ext;
pub mod kin;
pub mod log;
pub mod model;
pub mod pack;
pub mod robot;
pub mod runner;
pub mod seeing;
pub mod session;
pub mod sim;
pub mod skill;
#[cfg(feature = "speech")]
pub mod speech;
pub mod stdio;
pub mod teleimager;
pub mod vision;

use std::fmt;

/// Errors carry a short human message, never a request or response body from
/// the model API and never a credential. A driver may also classify the error
/// as a robot fault ([`driver::FaultKind`]); `Runner` reads it from `alive()`.
#[derive(Debug, Clone, PartialEq)]
pub struct Error {
    message: String,
    fault: Option<driver::FaultKind>,
}

impl Error {
    pub fn new(message: impl Into<String>) -> Self {
        Self {
            message: message.into(),
            fault: None,
        }
    }

    /// A fault the robot reported, classified by what may clear it.
    pub fn with_fault(fault: driver::FaultKind, message: impl Into<String>) -> Self {
        Self {
            message: message.into(),
            fault: Some(fault),
        }
    }

    /// The robot fault this error reports, if the driver classified it.
    pub fn fault(&self) -> Option<driver::FaultKind> {
        self.fault
    }

    /// A transport error, reduced to its kind: no URL, headers or body.
    pub fn network(what: &str, e: &reqwest::Error) -> Self {
        let kind = if e.is_timeout() {
            "timed out"
        } else if e.is_connect() {
            "could not connect"
        } else {
            "network error"
        };
        Self::new(format!("{what}: {kind}"))
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for Error {}
