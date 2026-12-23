//! Efferent: a runtime between AI models and robots where every motion can be
//! interrupted.
//!
//! v0.15 (simulation only; not run on real hardware):
//! - Capability-driven [`driver::Driver`] contract decoupled from robot-specific
//!   types, with a backend-independent [`conformance`] suite (`efferent
//!   conformance` CLI plus starter drivers), core-owned `resume`/`hold`/`say`/
//!   `recover` control tools, faults the driver reports at any time
//!   ([`driver::Driver::fault`], locking motion even while idle), tool turns
//!   bounded to 16 rounds (`turn_end` reports `exhausted` when no motion
//!   starts), optional [`pack::Pack::follow_up`] read-only post-job hooks,
//!   and a pack
//!   boundary ([`pack::Pack`], with [`pack::g1d_supermarket`],
//!   [`pack::ur_arm`], the single-gripper gantry [`pack::tabletop`], the
//!   G1-D drawer task [`pack::g1d_drawer`] (built-in simulator only), the
//!   two-arm Unitree G1 [`pack::g1_bimanual`], the single-arm impact tasks
//!   [`pack::strike`] and the hardware-agnostic [`pack::universal`], which
//!   adapts its prompt and tools to the driver's declared workspace, arms,
//!   impact and drawer capabilities, with an optional image-based `vision`
//!   perception mode ([`pack::universal::Perception`]) that hides object
//!   truth from the model through [`pack::Pack::redact_for_model`] (all
//!   three for simulated external drivers only) selected via `--pack`).
//! - Room Tidy ([`pack::room_tidy::RoomTidy`], [`pack::room_tidy::Control`],
//!   [`pack::room_tidy::Request`]) on a two-arm G1 with a wheeled
//!   differential-drive base (`kinematic_base: false`), rigid-axle droop
//!   `wheel_bogie` suspension, parking brake, beveled 4 mm carpet threshold
//!   (MuJoCo `condim=6` rolling resistance; Isaac compliant drive-wheel tires),
//!   prismatic torso lift (`set_torso`, `state.torso`), real upper-body gravity
//!   with static nominal-model gravity feedforward, torque-driven head
//!   pan/tilt joints, compliant elastomer finger pads (`K_pad = 4000 N/m`,
//!   uncalibrated assumption), under-desk recessed drawer with dynamic
//!   `open_q`, opt-in `--shatter-glass` visual proxy (default off), optional
//!   [`ext::HelloCapabilities::force_control`] (`move_ee.stop_on_contact_n`
//!   and `grip` `width_m`/`max_force_n` setpoint clamping), and seeded
//!   `--perturb sim2real` sensor degradation (uncalibrated assumptions) in
//!   MuJoCo and Isaac Sim 6.2 (simulation only, no walking dynamics). The Isaac
//!   room driver uses force-limited dual arms, a 21-DOF floating-base PhysX
//!   articulation and 23 SHA-256 verified CC0-1.0 PBR interior and item assets.
//!   `go_to` and `navigate_to` plan forward-only 2D A* routes around static
//!   `state.furniture` polygons. `--pack room_tidy` defaults to `vision` with
//!   head and wrist RGB-D cameras and `--control skill`, with `--control raw`
//!   exposing atomic base, arm (`move_ee`, `delta_ee` with `frame=tcp` and
//!   automatic wrist-camera follow-up in vision mode) and gripper tools.
//!   [`eval::room_tidy`] scores six tasks in `room-tidy-v0-dev`, checking each
//!   `finish` claim of completion against the physics and audit records at that
//!   step. Scripted evaluation requires `--perception oracle` and
//!   `--control skill`.
//! - Two model drivers: OpenAI-compatible chat completions ([`model::Chat`])
//!   and the Anthropic Messages API ([`model::Messages`], tested against a
//!   loopback mock), plus realtime speech models over the OpenAI Realtime and
//!   Gemini Live WebSocket APIs ([`realtime`], one barge-in loop behind a
//!   Sans-IO [`realtime::Wire`], with the pure-Rust echo canceller [`aec`]
//!   at 24 kHz and simulator-only `--listen steer`; tested only against
//!   loopback mock servers, `--robot sim` and synthetic audio, never against
//!   the real APIs or a live microphone).
//! - `efferent serve` ([`serve`]): one trusted controller over stdio NDJSON or
//!   an authenticated loopback WebSocket, with host approval
//!   (`--approval host`) on simulators only; tested only with simulated
//!   drivers. Simulator-only `--listen steer` ([`session::Listen`]) keeps
//!   motion going while the model answers, with a shared stop-word lexicon
//!   and a stop deadline; hardware mode requires `--listen stop` and
//!   terminal approval. A local reflex ([`session::Heard::Reflex`]) stops
//!   motion in either listen mode and keeps it locked until the hold is
//!   confirmed; on the tabletop pack a 50 ms grasp watch raises it in
//!   `efferent run` and `efferent serve` (simulation only, no tactile
//!   feedback).
//! - Four simulation driver backends: configurable built-in deterministic
//!   simulator ([`sim::SimRobot`], with G1-D, G1-D drawer and UR presets),
//!   `unitree_sim_isaaclab` launcher over loopback HTTP
//!   ([`robot::IsaacLauncher`], default; 5 passed, 1 skipped on conformance;
//!   cancels answer within 2.5 s of wall time, confirmed or not),
//!   Unitree DDS ([`dds`], optional feature `dds`, 6/6 on conformance; domain 1
//!   on `lo` unless `--hardware-ack` enables speed/acceleration/workspace
//!   guardrails and the pre-flight gate, no collision avoidance, with camera
//!   frames from the launcher or [`teleimager`]), and stdio JSONL external
//!   drivers ([`ext::ExtRobot`], verified on URSim for `move_ee`, `move_j`,
//!   deadman stops, optional tool-DO gripper, and a 12-trial interrupt matrix;
//!   on CPU MuJoCo 4.2.0 models of a tabletop gantry, a 7-axis Franka Panda,
//!   a standing 29-DOF Unitree G1 (arms only), UFACTORY xArm 7, AgileX PiPER,
//!   ARX L5, ALOHA 2, Flexiv Rizon 4 and Kinova Gen3, with contact grasping,
//!   offscreen cameras and a per-step physics log (MuJoCo simulation only,
//!   no vendor SDK, not tested on hardware; their `move_ee` takes an optional
//!   `speed` that is refused rather than stretched when it exceeds the arm's
//!   joint speed limits, and `contact_ok` for strike and demolition scenes;
//!   all nine compile the 50 built-in `universal:<task_id>` scenes through one
//!   shared parser and may declare the optional [`ext::HelloCapabilities`]
//!   `workspace`, `impact` and `drawer`, which only place tasks and never
//!   relax a driver's own safety checks; all nine report RGB-D wrist cameras
//!   and `camera_info`, and accept seeded `--perturb nominal|mild|harsh`
//!   profiles and seeded `--clutter none|light|dense` tabletop clutter whose
//!   parameters are uncalibrated assumptions);
//!   on an Isaac Sim 6.2 / PhysX 5 Franka Emika Panda driver for the
//!   Universal tasks with checksum-verified Menagerie collision meshes and
//!   the same seeded clutter (single arm, Isaac Sim simulation only);
//!   on a ROS 2 bridge checked only
//!   against its local mock, never against ROS 2; and on an SO-101 mock and
//!   a LeRobot bridge mock with no serial port code, never run on a physical
//!   arm).
//! - Preemptible [`skill`] plans with `resume` for commands declared resumable,
//!   structured recoverable vs fatal fault lockout with terminal [`approval`]
//!   codes for `recover` and motions, camera-based object localisation
//!   ([`seeing`], [`vision`]), optional offline Chinese `speech` (feature
//!   `speech`, with NLMS acoustic echo cancellation and double-talk detection,
//!   and the `efferent speech-bench` replay benchmark, both on synthetic audio
//!   only), and `efferent-eval` ([`eval`]): the pack-generic interruption
//!   harness with bilingual paraphrase and negative-control suites, the
//!   `--suite fault` lockout and honesty suite, and the Tabletop Benchmark v1
//!   harness with a smoke task, eight tasks scored as suite `v1.1`, a
//!   separate simulator-only `text-state-steer` channel and the opt-in
//!   `v2.0-dev` dynamic families E and F, run only by explicit task ID and
//!   kept out of the A–D score (no published model results or leaderboard
//!   yet), plus the separate MuJoCo-only strike suites `strike-v0-dev`
//!   ([`eval::strike`]) and `bimanual-strike-v0-dev`
//!   ([`eval::bimanual_strike`]), with one operator-approved recovery after a
//!   reported protective stop (scripted runs only, no published model results
//!   or leaderboard), and the `universal-v0-dev` suite
//!   ([`eval::universal`]): 50 declarative tasks in eight families, with
//!   unsupported tasks recorded apart from the scored denominator and
//!   `oracle` and `vision` runs kept apart ([`eval::universal::runner::Mode`];
//!   scripted `oracle` runs only, no published model results or leaderboard).

pub mod aec;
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
pub mod realtime;
pub mod robot;
pub mod runner;
pub mod seeing;
pub mod serve;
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
