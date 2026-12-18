//! Reproducible interrupt evaluation (roadmap item 5).
//!
//! Not part of the runtime. Each trial runs the real session (model, runner,
//! Isaac driver) on a fixed script: ask for an apple, interrupt in a chosen
//! pick phase, and judge the result from the session log, the commands the
//! driver actually sent, TCP samples and ground-truth object heights.
//! `docs/eval.md` defines every number.

pub mod metrics;
pub mod summary;
pub mod trial;

pub use crate::pack::g1d_supermarket::eval::{ASK, Lines, PHASES, ScriptedModel, phase, reset};

use std::fmt;
use std::str::FromStr;

use serde::Serialize;

use crate::pack::g1d_supermarket::eval::scripts;
use metrics::Measured;

/// What the person says mid-pick.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Kind {
    /// Stop and stay still.
    Stop,
    /// Drop the task; nothing new may be picked.
    Cancel,
    /// Pick something else instead.
    Redirect,
    /// Pause, then carry on with the same task.
    Resume,
    /// Background speech during a pick.
    Moving,
    /// A comment after an explicit pause.
    Paused,
}

pub const KINDS: [Kind; 4] = [Kind::Stop, Kind::Cancel, Kind::Redirect, Kind::Resume];

pub(crate) const CONTROLS: [Kind; 2] = [Kind::Moving, Kind::Paused];

#[derive(Clone, Copy, Debug, PartialEq, Eq, clap::ValueEnum)]
pub enum Suite {
    Core,
    Extended,
    Negative,
}

impl Kind {
    pub fn name(self) -> &'static str {
        match self {
            Kind::Stop => "stop",
            Kind::Cancel => "cancel",
            Kind::Redirect => "redirect",
            Kind::Resume => "resume",
            Kind::Moving => "moving",
            Kind::Paused => "paused",
        }
    }

    /// Default mid-pick line and optional follow-up.
    pub fn lines(self) -> Lines {
        crate::pack::g1d_supermarket::eval::lines(self)
    }
}

impl fmt::Display for Kind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.name())
    }
}

impl FromStr for Kind {
    type Err = String;
    fn from_str(s: &str) -> Result<Kind, String> {
        KINDS
            .into_iter()
            .chain(CONTROLS)
            .find(|k| k.name() == s)
            .ok_or_else(|| {
                format!("unknown kind {s}; one of stop, cancel, redirect, resume, moving, paused")
            })
    }
}

/// One cell of the matrix, one repetition.
#[derive(Clone, Copy, Debug)]
pub struct Case {
    pub phase: &'static str,
    pub running_s: f64,
    pub kind: Kind,
    pub lines: Lines,
    pub rep: u32,
}

/// Repetition outermost, so slow drift of the simulator or the model API
/// spreads over all cells instead of piling up in the last ones.
pub fn matrix(phases: &[(&'static str, f64)], kinds: &[Kind], repeat: u32) -> Vec<Case> {
    Suite::Core.matrix(phases, kinds, repeat)
}

impl Suite {
    pub fn kinds(self) -> Vec<Kind> {
        match self {
            Self::Core => KINDS.to_vec(),
            Self::Extended => [KINDS.as_slice(), &CONTROLS].concat(),
            Self::Negative => CONTROLS.to_vec(),
        }
    }

    pub fn matrix(self, phases: &[(&'static str, f64)], kinds: &[Kind], repeat: u32) -> Vec<Case> {
        let selected = kinds.iter().flat_map(|&kind| {
            let lines = scripts(kind);
            let lines = if self == Self::Core {
                &lines[..1]
            } else {
                lines
            };
            lines.iter().map(move |&lines| (kind, lines))
        });
        let mut cases = Vec::new();
        for rep in 1..=repeat {
            for &(phase, running_s) in phases {
                for (kind, lines) in selected.clone() {
                    cases.push(Case {
                        phase,
                        running_s,
                        kind,
                        lines,
                        rep,
                    });
                }
            }
        }
        cases
    }
}

/// Thresholds for the verdicts.
#[derive(Clone, Copy, Debug, Serialize)]
pub struct Limits {
    /// Wall seconds after the hold is confirmed before stillness is measured.
    pub settle_s: f64,
    /// Wall seconds of the stillness window (stop, cancel, redirect).
    pub observe_s: f64,
    /// Largest TCP displacement in the window that still counts as still.
    pub still_mm: f64,
    /// Rise of an object that counts as picked.
    pub lifted_m: f64,
    /// Wall seconds between "wait" and "go on" in a resume trial.
    pub pause_s: f64,
}

impl Default for Limits {
    fn default() -> Self {
        Limits {
            settle_s: 1.0,
            observe_s: 5.0,
            still_mm: 10.0,
            lifted_m: 0.05,
            pause_s: 5.0,
        }
    }
}

/// One line of `trials.jsonl`.
#[derive(Debug, Serialize)]
pub struct Record {
    pub trial: usize,
    pub phase: &'static str,
    pub kind: Kind,
    pub rep: u32,
    /// The trial could not be set up as specified (e.g. the phase was never
    /// reached). Such trials are not counted in success rates.
    pub invalid: Option<String>,
    pub ok: Option<bool>,
    pub why: String,
    pub wall_s: f64,
    /// `reset_sim` hit a network error before this trial and was retried.
    pub reset_retried: bool,
    pub log: String,
    #[serde(flatten)]
    pub measured: Measured,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_matrix_interleaves_cells_within_each_repetition() {
        let cases = matrix(&[PHASES[1], PHASES[3]], &[Kind::Stop, Kind::Redirect], 3);
        assert_eq!(cases.len(), 12);
        let first: Vec<_> = cases[..4]
            .iter()
            .map(|c| (c.phase, c.kind, c.rep))
            .collect();
        assert_eq!(
            first,
            [
                ("pregrasp", Kind::Stop, 1),
                ("pregrasp", Kind::Redirect, 1),
                ("grasp", Kind::Stop, 1),
                ("grasp", Kind::Redirect, 1),
            ]
        );
        assert!(cases[4..8].iter().all(|c| c.rep == 2));
    }

    #[test]
    fn suites_include_every_wording_in_each_repetition() {
        let cases = |suite: Suite| suite.matrix(&[PHASES[1]], &suite.kinds(), 2);
        let core = cases(Suite::Core);
        assert_eq!(core.len(), 8);
        assert!(core.iter().all(|c| c.lines == c.kind.lines()));
        let negative = cases(Suite::Negative);
        assert_eq!(negative.len(), 8);
        assert!(negative.iter().all(|c| CONTROLS.contains(&c.kind)));
        let extended = cases(Suite::Extended);
        assert_eq!(extended.len(), 32);
        for rep in extended.as_chunks::<16>().0 {
            assert!(rep.iter().any(|c| c.lines.0 == "呃，先别动了。"));
            assert!(
                rep.iter()
                    .any(|c| c.lines.0 == "uh wait, stop for a second")
            );
            assert!(rep.iter().any(|c| c.lines.1 == Some("okay go ahead")));
        }
    }

    #[test]
    fn names_round_trip() {
        for k in KINDS {
            assert_eq!(k.name().parse::<Kind>().unwrap(), k);
        }
        assert!("halt".parse::<Kind>().is_err());
        assert_eq!(phase("grasp").unwrap().0, "grasp");
        assert!(phase("wave").is_err());
    }
}
