//! G1-D robot types (`Arm`, `Camera`, `GoalState`, `SceneObject`) and the Isaac Sim launcher driver.

use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use tokio::sync::Notify;

use crate::Error;
use crate::base::{self, Cmd, Leg, Odom, Stall};
use crate::driver::{Capabilities, CommandSpec, Observation, ProbeCall, ProbeSpec, parse_field};
use crate::vision::{self, Snapshot};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Arm {
    Left,
    Right,
}

impl Arm {
    pub fn name(self) -> &'static str {
        match self {
            Arm::Left => "left",
            Arm::Right => "right",
        }
    }

    pub fn other(self) -> Arm {
        match self {
            Arm::Left => Arm::Right,
            Arm::Right => Arm::Left,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Camera {
    Head,
    LeftWrist,
    RightWrist,
}

impl Camera {
    pub fn name(self) -> &'static str {
        match self {
            Camera::Head => "head",
            Camera::LeftWrist => "left_wrist",
            Camera::RightWrist => "right_wrist",
        }
    }
}

/// Where a goal stands. Anything but `accepted` / `executing` is final.
#[derive(Clone, Debug)]
pub struct GoalState {
    pub status: String,
    pub message: String,
    pub pos_err_mm: Value,
    /// Optional outcome payload (for gripper goals: commanded/measured width and `holding`).
    pub result: Value,
}

impl GoalState {
    pub fn is_final(&self) -> bool {
        !matches!(self.status.as_str(), "accepted" | "executing")
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SceneObject {
    pub name: String,
    /// Bottom origin of the object in the robot base frame [m].
    pub pos_base: [f64; 3],
}

/// Standard capability set for G1-D backends (`move_ee`, `grip`, `drive`).
pub fn g1d_capabilities(
    driver: impl Into<String>,
    observations: Vec<String>,
    brakes: bool,
) -> Capabilities {
    Capabilities {
        driver: driver.into(),
        robot: "g1d".into(),
        commands: vec![
            CommandSpec {
                name: "move_ee".into(),
                resumable: true,
                result_key: None,
            },
            CommandSpec {
                name: "grip".into(),
                resumable: true,
                result_key: Some("gripper".into()),
            },
            CommandSpec {
                name: "drive".into(),
                resumable: false,
                result_key: Some("base".into()),
            },
        ],
        observations,
        probe: Some(ProbeSpec {
            start: ProbeCall {
                command: "move_ee".into(),
                args: json!({
                    "arm": "left",
                    "pos": [0.40, 0.15, 0.78],
                    "quat_xyzw": [0.0, 0.5736, 0.0, 0.8192],
                }),
            },
            conflict: Some(ProbeCall {
                command: "drive".into(),
                args: json!({
                    "forward_m": -0.2,
                    "turn_rad": 0.0,
                }),
            }),
            independent: Some(ProbeCall {
                command: "move_ee".into(),
                args: json!({
                    "arm": "right",
                    "pos": [0.40, -0.15, 0.78],
                    "quat_xyzw": [0.0, 0.5736, 0.0, 0.8192],
                }),
            }),
            brakes,
            hold_pos: Some("/left/pos".into()),
        }),
        one_hand_contact_at_a_time: false,
    }
}

/// Launcher tools this driver may call. Nothing that launches, stops or
/// resets the simulator, and nothing that drives the base.
pub const ALLOWED_TOOLS: &[&str] = &[
    "move_ee",
    "get_goal",
    "cancel_goal",
    "set_gripper",
    "scene_get_objects",
    "get_ee_pose",
    "sim_status",
    "get_camera_image",
];

/// Launcher tools of the perception client a DDS driver uses in simulation: ground truth and cameras, plus
/// `release_arms` so that the launcher stops commanding the arms before the driver takes over. Nothing that
/// moves anything.
pub const PERCEPTION_TOOLS: &[&str] = &[
    "scene_get_objects",
    "release_arms",
    "sim_status",
    "get_camera_image",
];

/// Commanded point sits at the finger pad centre (measured, see pick recipe).
pub const TCP_OFFSET: f64 = 0.008;

const DEX1_MOTOR_OPEN: f64 = 5.4;
const GRIP_DURATION_S: f64 = 1.0;
const GRIP_DURATION_MS: u64 = 1000;
const GRIP_CANCEL_DURATION_S: f64 = 0.05;
const GRIP_POLL_STEP: Duration = Duration::from_millis(250);
const GRIP_TIMEOUT: Duration = Duration::from_secs(30);
const GRIP_PREFIX: &str = "grip-";
const KEPT_GRIPS: usize = 64;

const DRIVE_PREFIX: &str = "drive-";
const KEPT_DRIVES: usize = 16;
/// Between control steps of a drive.
const DRIVE_STEP: Duration = Duration::from_millis(100);
/// After a segment is sent, wait this long for the launcher's 5 Hz snapshot to show it.
const SEGMENT_SHOWS: Duration = Duration::from_secs(1);
/// A cancelled arm goal is held once both TCPs moved less than `STILL_MM` over `STILL_MS` of robot time, within
/// `SETTLE_MS` of robot time and `SETTLE_WALL` of wall time.
const STILL_MM: f64 = 0.2;
const STILL_MS: u64 = 50;
const SETTLE_MS: u64 = 1000;
/// A cancel answers within this wall time, confirmed or not: the runtime waits 3 s for a stop before it locks
/// motions without knowing why. At the simulator's usual 0.25-0.3x real time this is 0.6-0.75 s of robot time.
const SETTLE_WALL: Duration = Duration::from_millis(2500);
const SETTLE_POLL: Duration = Duration::from_millis(20);
/// A stopped base: odometry speeds below these [m/s, rad/s].
const BASE_STILL_LIN: f64 = 0.01;
const BASE_STILL_ANG: f64 = 0.02;

#[derive(Default)]
struct DriveTable {
    next: u64,
    goals: BTreeMap<u64, DriveGoal>,
}

impl DriveTable {
    fn get(&mut self, id: &str) -> Result<&mut DriveGoal, Error> {
        id.strip_prefix(DRIVE_PREFIX)
            .and_then(|n| n.parse().ok())
            .and_then(|n| self.goals.get_mut(&n))
            .ok_or_else(|| Error::new(format!("unknown goal {id}")))
    }

    fn running(&mut self) -> Option<&mut DriveGoal> {
        self.goals.values_mut().find(|g| !g.is_final())
    }
}

struct DriveGoal {
    forward_m: f64,
    turn_rad: f64,
    /// Planned at the first step with no base command running (an earlier one may still be ending).
    start: Option<Odom>,
    legs: Vec<Leg>,
    leg: usize,
    stall: Stall,
    /// When the last segment was sent, until the snapshot shows it running.
    sent: Option<Instant>,
    status: String,
    message: String,
    result: Value,
}

impl DriveGoal {
    fn is_final(&self) -> bool {
        !matches!(self.status.as_str(), "accepted" | "executing")
    }

    fn state(&self) -> GoalState {
        GoalState {
            status: self.status.clone(),
            message: self.message.clone(),
            pos_err_mm: Value::Null,
            result: self.result.clone(),
        }
    }

    fn end(&mut self, status: &str, message: String, at: Odom) {
        self.status = status.into();
        self.message = message;
        self.result = base::report(self.start.unwrap_or(at), at);
    }
}

#[derive(Default)]
struct GripTable {
    next: u64,
    /// Keyed by the goal's sequence number, so the first entry is the oldest.
    goals: BTreeMap<u64, GripGoal>,
}

/// Sequence number of a grip goal id; 0 (never issued) for anything else.
fn grip_seq(id: &str) -> u64 {
    id.strip_prefix(GRIP_PREFIX)
        .and_then(|n| n.parse().ok())
        .unwrap_or(0)
}

struct GripGoal {
    arm: Arm,
    full_width_m: f64,
    commanded_m: f64,
    via_reach: bool,
    start_tick_ms: Option<u64>,
    started: Instant,
    ramp_done: bool,
    prev_q: Option<f64>,
    still: u8,
    status: String,
    message: String,
    result: Value,
    notify: Arc<Notify>,
}

impl GripGoal {
    fn is_final(&self) -> bool {
        !matches!(self.status.as_str(), "accepted" | "executing")
    }

    fn state(&self) -> GoalState {
        GoalState {
            status: self.status.clone(),
            message: self.message.clone(),
            pos_err_mm: Value::Null,
            result: self.result.clone(),
        }
    }
}

struct GripSample {
    q: f64,
    measured_m: f64,
    busy: bool,
}

/// The `unitree_sim_isaaclab` launcher over HTTP, on this machine only.
pub struct IsaacLauncher {
    tx: Transport,
    caps: Capabilities,
    grips: Mutex<GripTable>,
    /// Drive goals; held across a control step (in a spawned task so dropping `goal()` cannot release it early)
    /// so that a cancel never interleaves with a new segment.
    drives: Arc<tokio::sync::Mutex<DriveTable>>,
    /// The last move_ee goal, until it is seen final: a drive waits for it.
    arm_goal: Mutex<Option<String>>,
}

#[derive(Clone)]
struct Transport {
    base: String,
    http: reqwest::Client,
    tools: &'static [&'static str],
}

impl IsaacLauncher {
    pub fn new(url: &str) -> Result<Self, Error> {
        Self::with_tools(url, ALLOWED_TOOLS)
    }

    /// A client limited to [`PERCEPTION_TOOLS`] and the camera.
    pub fn perception(url: &str) -> Result<Self, Error> {
        Self::with_tools(url, PERCEPTION_TOOLS)
    }

    fn with_tools(url: &str, tools: &'static [&'static str]) -> Result<Self, Error> {
        let parsed = reqwest::Url::parse(url).map_err(|_| Error::new("launcher URL is invalid"))?;
        let host = parsed.host_str().unwrap_or("");
        if parsed.scheme() != "http" || !matches!(host, "127.0.0.1" | "localhost" | "[::1]") {
            return Err(Error::new(
                "the launcher must be on this machine (http://127.0.0.1, localhost or [::1]); forward a remote one with ssh -L",
            ));
        }
        let http = reqwest::Client::builder()
            .no_proxy()
            .redirect(reqwest::redirect::Policy::none())
            .connect_timeout(Duration::from_secs(5))
            .build()
            .map_err(|_| Error::new("cannot build the HTTP client"))?;
        // A drive's cancel returns only after the base is still (`base_still`): no braking window follows it.
        let mut caps = g1d_capabilities(
            "launcher",
            vec!["state".into(), "find".into(), "image".into(), "snap".into()],
            false,
        );
        // The launcher runs one move_ee goal for both arms: a goal for the other arm preempts it.
        if let Some(probe) = caps.probe.as_mut() {
            probe.independent = None;
        }
        // In Isaac Sim the two Dex1 fingers are separate joints: a gripper holding an object can be kicked out
        // when the other gripper's contacts change (docs/eval.md).
        caps.one_hand_contact_at_a_time = true;
        Ok(Self {
            tx: Transport {
                base: url.trim_end_matches('/').to_string(),
                http,
                tools,
            },
            caps,
            grips: Mutex::default(),
            drives: Arc::default(),
            arm_goal: Mutex::default(),
        })
    }

    pub(crate) async fn call(
        &self,
        name: &str,
        args: Value,
        timeout: Duration,
    ) -> Result<Value, Error> {
        if !self.tx.tools.contains(&name) {
            return Err(Error::new(format!("launcher tool {name} is not allowed")));
        }
        let response = self
            .tx
            .http
            .post(format!("{}/api/agent/call", self.tx.base))
            .json(&json!({"name": name, "arguments": args}))
            .timeout(timeout)
            .send()
            .await
            .map_err(|e| Error::network(name, &e))?;
        let status = response.status();
        let body: Value = response
            .json()
            .await
            .map_err(|_| Error::new(format!("{name}: launcher answered {status} without JSON")))?;
        if body["ok"] != true {
            let error = body.get("error").unwrap_or(&body).to_string();
            return Err(Error::new(format!("{name}: {}", clip(&error, 400))));
        }
        Ok(body["data"].clone())
    }

    /// Read live Dex1 motor angle and launcher activity flags via `GET /api/state?dds=1`.
    async fn gripper_snapshot(&self, arm: Arm, full_width_m: f64) -> Result<GripSample, Error> {
        let dds = &self.tx.dds_state().await?;
        let activities = &dds["activities"];
        let busy = activities.get("gripper").is_some() || activities.get("joints").is_some();
        let snap = &dds["snapshot"];
        let sim = &snap["sides"]["sim"];
        let robot = snap["robot"].as_str().unwrap_or("");
        let internal_slot = matches!(robot, "g1d" | "r1a7d").then_some(match arm {
            Arm::Left => 31,
            Arm::Right => 33,
        });
        let q = internal_slot
            .and_then(|slot| sim["lowstate"]["q"][slot].as_f64())
            .or_else(|| sim["hands"][format!("rt/dex1/{}/state", arm.name())][0].as_f64())
            .ok_or_else(|| Error::new(format!("state: no {} gripper reading", arm.name())))?;
        let measured_m = (q / DEX1_MOTOR_OPEN * full_width_m * 1e4).round() / 1e4;
        Ok(GripSample {
            q,
            measured_m,
            busy,
        })
    }

    #[cfg(test)]
    async fn base_segment(&self, lin: f64, ang: f64, secs: f64) -> Result<(), Error> {
        self.tx.base_segment(lin, ang, secs).await
    }

    /// Stop the running segment: once the launcher has acknowledged it, its worker has been told to stop and
    /// sends zero velocity. (Its 5 Hz snapshot can show the segment for another second or two.) Returns the
    /// odometry at the stop.
    async fn stop_base(&self) -> Result<Odom, Error> {
        self.tx
            .base_cmd(json!({"cmd": "stop_activity", "name": "base"}))
            .await?;
        Ok(self.tx.base_snapshot().await?.0)
    }

    async fn drive_goal(&self, id: &str, wait: Duration) -> Result<GoalState, Error> {
        let end = Instant::now() + wait;
        loop {
            // Run the locked control step in its own task: dropping `drive_goal` (e.g. via
            // `tokio::select!` on cancel) must not release `drives` while a base HTTP segment is in flight.
            let step = tokio::spawn({
                let tx = self.tx.clone();
                let drives = self.drives.clone();
                let id = id.to_string();
                async move {
                    let mut table = drives.lock().await;
                    let g = table.get(&id)?;
                    if !g.is_final() {
                        tx.drive_step(g).await?;
                    }
                    Ok::<GoalState, Error>(g.state())
                }
            });
            let state = step
                .await
                .map_err(|_| Error::new("drive: step task failed"))??;
            if state.is_final() || Instant::now() >= end {
                return Ok(state);
            }
            tokio::time::sleep(DRIVE_STEP.min(end.saturating_duration_since(Instant::now()))).await;
        }
    }

    async fn cancel_drive(&self, id: &str) -> Result<String, Error> {
        let mut table = self.drives.lock().await;
        let g = table.get(id)?;
        if !g.is_final() {
            self.stop_base().await?;
            let at = self.base_still().await?;
            g.end("canceled", "canceled: the base stopped".into(), at);
        }
        Ok(g.status.clone())
    }

    /// After a stop the launcher still sends zero velocity for a moment: the cancel is confirmed once the base
    /// command has ended and the odometry shows the base still, so no braking outlives it.
    async fn base_still(&self) -> Result<Odom, Error> {
        let end = Instant::now() + SETTLE_WALL;
        loop {
            let (at, busy) = self.tx.base_snapshot().await?;
            if !busy && at.lin.abs() < BASE_STILL_LIN && at.ang.abs() < BASE_STILL_ANG {
                return Ok(at);
            }
            if Instant::now() >= end {
                return Err(Error::new(
                    "cancel not confirmed: the base did not come to rest after the stop",
                ));
            }
            tokio::time::sleep(SETTLE_POLL).await;
        }
    }

    /// A drive waits for the arms and grippers.
    async fn arms_idle(&self) -> Result<(), Error> {
        let gripping = self
            .grips
            .lock()
            .unwrap()
            .goals
            .values()
            .any(|g| !g.is_final());
        if gripping {
            return Err(Error::new(
                "drive: a gripper is moving; wait for it or stop it first",
            ));
        }
        let arm_goal = self.arm_goal.lock().unwrap().clone();
        if let Some(id) = arm_goal
            && !self.goal(&id, Duration::ZERO).await?.is_final()
        {
            return Err(Error::new(
                "drive: an arm is moving; wait for it or stop it first",
            ));
        }
        Ok(())
    }

    /// Arm and gripper goals wait for the base.
    async fn base_idle(&self, what: &str) -> Result<(), Error> {
        if self.drives.lock().await.running().is_some() {
            return Err(Error::new(format!(
                "{what}: the base is driving; wait for it or stop it first"
            )));
        }
        Ok(())
    }

    async fn tick_ms(&self) -> Result<u64, Error> {
        let data = self
            .call("get_ee_pose", json!({"target": "sim"}), SHORT)
            .await?;
        data["tick_ms"]
            .as_u64()
            .ok_or_else(|| Error::new("get_ee_pose returned no tick_ms"))
    }

    async fn grip_goal(&self, id: &str, wait: Duration) -> Result<GoalState, Error> {
        let (arm, full_width_m, via_reach, start_tick_ms, ramp_done, notify) = {
            let table = self.grips.lock().unwrap();
            let g = table
                .goals
                .get(&grip_seq(id))
                .ok_or_else(|| Error::new(format!("unknown goal {id}")))?;
            if g.is_final() {
                return Ok(g.state());
            }
            (
                g.arm,
                g.full_width_m,
                g.via_reach,
                g.start_tick_ms,
                g.ramp_done,
                g.notify.clone(),
            )
        };
        if !wait.is_zero() {
            tokio::select! {
                () = tokio::time::sleep(wait.min(GRIP_POLL_STEP)) => {}
                () = notify.notified() => {}
            }
        }
        {
            let table = self.grips.lock().unwrap();
            if let Some(g) = table.goals.get(&grip_seq(id))
                && g.is_final()
            {
                return Ok(g.state());
            }
        }
        let sample = self.gripper_snapshot(arm, full_width_m).await?;
        let now_ramp_done = if ramp_done {
            true
        } else if via_reach {
            match start_tick_ms {
                Some(t0) => self.tick_ms().await?.wrapping_sub(t0) >= GRIP_DURATION_MS,
                None => self
                    .grips
                    .lock()
                    .unwrap()
                    .goals
                    .get(&grip_seq(id))
                    .is_some_and(|g| {
                        g.started.elapsed() >= Duration::from_secs_f64(GRIP_DURATION_S)
                    }),
            }
        } else {
            !sample.busy
        };
        let mut table = self.grips.lock().unwrap();
        let g = table
            .goals
            .get_mut(&grip_seq(id))
            .ok_or_else(|| Error::new(format!("unknown goal {id}")))?;
        if g.is_final() {
            return Ok(g.state());
        }
        g.ramp_done = now_ramp_done;
        if g.ramp_done {
            if g.prev_q.is_some_and(|p| (sample.q - p).abs() < 0.01) {
                g.still += 1;
            } else {
                g.still = 0;
            }
        }
        g.prev_q = Some(sample.q);
        if g.still >= 3 || g.started.elapsed() >= GRIP_TIMEOUT {
            g.status = "succeeded".into();
            g.message = format!("gripper at {:.4} m", sample.measured_m);
            g.result = json!({
                "commanded_m": g.commanded_m,
                "measured_m": sample.measured_m,
                "holding": sample.measured_m - g.commanded_m > 0.003,
            });
            g.notify.notify_waiters();
        }
        Ok(g.state())
    }

    async fn cancel_grip(&self, id: &str) -> Result<String, Error> {
        let (arm, full_width_m) = {
            let table = self.grips.lock().unwrap();
            let g = table
                .goals
                .get(&grip_seq(id))
                .ok_or_else(|| Error::new(format!("unknown goal {id}")))?;
            if g.is_final() {
                return Ok(g.status.clone());
            }
            (g.arm, g.full_width_m)
        };
        let sample = self.gripper_snapshot(arm, full_width_m).await?;
        let mut args = json!({"wait": false, "duration": GRIP_CANCEL_DURATION_S});
        args[arm.name()] = json!(sample.measured_m);
        self.call("set_gripper", args, SHORT).await?;
        let mut table = self.grips.lock().unwrap();
        let g = table
            .goals
            .get_mut(&grip_seq(id))
            .ok_or_else(|| Error::new(format!("unknown goal {id}")))?;
        if !g.is_final() {
            g.status = "canceled".into();
            g.message = format!("canceled: gripper held at {:.4} m", sample.measured_m);
            g.notify.notify_waiters();
        }
        Ok(g.status.clone())
    }
}

impl Transport {
    /// The launcher's DDS view (`GET /api/state?dds=1`): activities and a 5 Hz snapshot of each side.
    async fn dds_state(&self) -> Result<Value, Error> {
        let response = self
            .http
            .get(format!("{}/api/state", self.base))
            .query(&[("dds", "1")])
            .timeout(SHORT)
            .send()
            .await
            .map_err(|e| Error::network("state", &e))?;
        let status = response.status();
        let body: Value = response
            .json()
            .await
            .map_err(|_| Error::new(format!("state: launcher answered {status} without JSON")))?;
        if body["ok"] != true {
            return Err(Error::new("state: launcher reported an error"));
        }
        let mut body = body;
        let dds = body["data"]["dds"].take();
        let sim = &dds["snapshot"]["sides"]["sim"];
        if let Some(problem) = sim["problem"].as_str().filter(|s| !s.is_empty()) {
            return Err(Error::new(format!("state: {}", clip(problem, 200))));
        }
        Ok(dds)
    }

    /// Odometry, and whether a base command is running in the launcher.
    async fn base_snapshot(&self) -> Result<(Odom, bool), Error> {
        let dds = self.dds_state().await?;
        let odom = Odom::from_json(&dds["snapshot"]["sides"]["sim"]["base"])
            .ok_or_else(|| Error::new("state: no base odometry from the simulator"))?;
        Ok((odom, dds["activities"].get("base").is_some()))
    }

    /// `POST /api/dds/cmd`. Only [`Self::base_segment`] and `IsaacLauncher::stop_base` build its body.
    async fn base_cmd(&self, body: Value) -> Result<(), Error> {
        if !self.tools.contains(&"move_ee") {
            return Err(Error::new("this launcher client does not move the base"));
        }
        let response = self
            .http
            .post(format!("{}/api/dds/cmd", self.base))
            .json(&body)
            .timeout(SHORT)
            .send()
            .await
            .map_err(|e| Error::network("base", &e))?;
        let status = response.status();
        let answer: Value = response
            .json()
            .await
            .map_err(|_| Error::new(format!("base: launcher answered {status} without JSON")))?;
        if answer["ok"] != true {
            let error = answer.get("error").unwrap_or(&answer).to_string();
            return Err(Error::new(format!("base: {}", clip(&error, 400))));
        }
        Ok(())
    }

    /// One velocity segment to the simulator, at most `MAX_SEGMENT_S` of robot time; the launcher ends it
    /// with zero velocity.
    async fn base_segment(&self, lin: f64, ang: f64, secs: f64) -> Result<(), Error> {
        self.base_cmd(json!({
            "cmd": "base",
            "target": "sim",
            "lin": lin.clamp(-base::MAX_LIN, base::MAX_LIN),
            "ang": ang.clamp(-base::MAX_ANG, base::MAX_ANG),
            "lift": 0.0,
            "duration": secs.min(base::MAX_SEGMENT_S),
            "robot_time": true,
        }))
        .await
    }

    /// One control step of drive `g`: wait while a segment runs, else send the next one or end the goal.
    async fn drive_step(&self, g: &mut DriveGoal) -> Result<(), Error> {
        let (at, busy) = self.base_snapshot().await?;
        if busy {
            g.sent = None;
            return Ok(());
        }
        if g.sent.is_some_and(|t| t.elapsed() < SEGMENT_SHOWS) {
            return Ok(()); // sent, not in the snapshot yet
        }
        g.sent = None;
        if g.start.is_none() {
            g.start = Some(at);
            g.legs = Leg::plan(at, g.forward_m, g.turn_rad);
        }
        while let Some(&leg) = g.legs.get(g.leg) {
            if let Some(why) = g.stall.blocked(leg, at) {
                g.end("aborted", why, at);
                return Ok(());
            }
            match leg.command(at) {
                Cmd::Wait => return Ok(()),
                Cmd::Arrived => {
                    g.leg += 1;
                    g.stall = Stall::default();
                    if let Some(next) = g.legs.get_mut(g.leg) {
                        *next = next.restart(at);
                    }
                }
                cmd @ Cmd::Go { lin, ang, secs } => {
                    if g.stall.count() >= base::MAX_SEGMENTS {
                        let why = format!(
                            "{} did not arrive in {} segments",
                            leg.name(),
                            base::MAX_SEGMENTS
                        );
                        g.end("aborted", why, at);
                        return Ok(());
                    }
                    self.base_segment(lin, ang, secs).await?;
                    g.stall.sent(cmd, at);
                    g.sent = Some(Instant::now());
                    return Ok(());
                }
            }
        }
        g.end("succeeded", "arrived".into(), at);
        Ok(())
    }
}

const SHORT: Duration = Duration::from_secs(10);

fn moved_mm(a: &[f64; 3], b: &[f64; 3]) -> f64 {
    a.iter()
        .zip(b)
        .map(|(x, y)| (x - y).powi(2))
        .sum::<f64>()
        .sqrt()
        * 1e3
}

impl IsaacLauncher {
    pub(crate) async fn move_ee(
        &self,
        arm: Arm,
        pos: [f64; 3],
        quat_xyzw: [f64; 4],
    ) -> Result<String, Error> {
        self.base_idle("move_ee").await?;
        let pos = pos.map(|v| (v * 1e4).round() / 1e4);
        let mut args = json!({"wait": false, "tcp_offset": TCP_OFFSET, "target": "sim"});
        args[arm.name()] = json!({"pos": pos, "quat_xyzw": quat_xyzw});
        args[arm.other().name()] = json!("hold");
        let data = self.call("move_ee", args, SHORT).await?;
        let id = data
            .get("id")
            .or_else(|| data.get("goal_id"))
            .and_then(Value::as_str)
            .map(str::to_string)
            .ok_or_else(|| Error::new("move_ee returned no goal id"))?;
        *self.arm_goal.lock().unwrap() = Some(id.clone());
        Ok(id)
    }

    pub(crate) async fn goal(&self, id: &str, wait: Duration) -> Result<GoalState, Error> {
        if id.starts_with(GRIP_PREFIX) {
            return self.grip_goal(id, wait).await;
        }
        if id.starts_with(DRIVE_PREFIX) {
            return self.drive_goal(id, wait).await;
        }
        let args = json!({"goal_id": id, "wait": wait.as_secs_f64()});
        let g = self.call("get_goal", args, SHORT + wait).await?;
        let text = |v: &Value| v.as_str().unwrap_or("").to_string();
        let message = [&g["result"]["message"], &g["message"], &g["summary"]]
            .into_iter()
            .map(text)
            .find(|s| !s.is_empty())
            .unwrap_or_default();
        let state = GoalState {
            status: text(&g["status"]),
            message,
            pos_err_mm: g["feedback"]["pos_err_mm"].clone(),
            result: Value::Null,
        };
        if state.is_final() {
            let mut last = self.arm_goal.lock().unwrap();
            if last.as_deref() == Some(id) {
                *last = None;
            }
        }
        Ok(state)
    }

    pub(crate) async fn cancel_goal(&self, id: &str) -> Result<String, Error> {
        if id.starts_with(GRIP_PREFIX) {
            return self.cancel_grip(id).await;
        }
        if id.starts_with(DRIVE_PREFIX) {
            return self.cancel_drive(id).await;
        }
        let data = self
            .call("cancel_goal", json!({"goal_id": id}), SHORT)
            .await?;
        let status = data["status"]
            .as_str()
            .or(data["summary"].as_str())
            .unwrap_or("?")
            .to_string();
        if status == "canceled" {
            self.arms_still().await?;
        }
        if !matches!(status.as_str(), "accepted" | "executing") {
            let mut last = self.arm_goal.lock().unwrap();
            if last.as_deref() == Some(id) {
                *last = None;
            }
        }
        Ok(status)
    }

    /// The launcher's cancel only marks the goal: its next control step commands the measured joints, and arms
    /// that were moving still settle under that hold (in Isaac Sim 2.8 mm within 30 ms of robot time). Confirm the
    /// hold by watching both TCPs come to rest.
    async fn arms_still(&self) -> Result<(), Error> {
        // The last motion seen: arm, distance from the rest point [mm], robot time since the first read [ms].
        let mut moved: Option<(Arm, f64, u64)> = None;
        // Ok(true): at rest; Ok(false): still moving after SETTLE_MS of robot time.
        let watch = async {
            let first = self.tcps().await?;
            let mut rest = first;
            loop {
                tokio::time::sleep(SETTLE_POLL).await;
                let now = self.tcps().await?;
                let [l, r] = [0, 1].map(|i| moved_mm(&rest.1[i], &now.1[i]));
                let (arm, mm) = if l >= r {
                    (Arm::Left, l)
                } else {
                    (Arm::Right, r)
                };
                if now.0 < rest.0 || mm >= STILL_MM {
                    moved = Some((arm, mm, now.0.saturating_sub(first.0)));
                    rest = now;
                } else if now.0 - rest.0 >= STILL_MS {
                    return Ok(true);
                }
                if now.0.saturating_sub(first.0) > SETTLE_MS {
                    return Ok(false);
                }
            }
        };
        match (tokio::time::timeout(SETTLE_WALL, watch).await, moved) {
            (Ok(Ok(true)), _) => Ok(()),
            (Ok(Err(e)), _) => Err(e),
            (_, Some((arm, mm, at))) => Err(Error::new(format!(
                "cancel not confirmed: the {} arm still moved {mm:.2} mm within {STILL_MS} ms of robot time, {at} ms after the launcher's cancel",
                arm.name()
            ))),
            (_, None) => Err(Error::new(format!(
                "cancel not confirmed: no still pose of both arms within {} s after the launcher's cancel",
                SETTLE_WALL.as_secs_f64()
            ))),
        }
    }

    /// Robot time [ms] and both TCP positions [m].
    async fn tcps(&self) -> Result<(u64, [[f64; 3]; 2]), Error> {
        let d = self
            .call("get_ee_pose", json!({"target": "sim"}), SHORT)
            .await?;
        let pos = |arm: &str| -> Result<[f64; 3], Error> {
            serde_json::from_value(d[arm]["pos"].clone())
                .map_err(|_| Error::new(format!("get_ee_pose returned no {arm} position")))
        };
        let tick = d["tick_ms"]
            .as_u64()
            .ok_or_else(|| Error::new("get_ee_pose returned no tick_ms"))?;
        Ok((tick, [pos("left")?, pos("right")?]))
    }

    pub(crate) async fn grip(&self, arm: Arm, close: bool) -> Result<String, Error> {
        self.base_idle("grip").await?;
        let mut args = json!({"wait": false, "duration": GRIP_DURATION_S});
        args[arm.name()] = json!(if close { "close" } else { "open" });
        let data = self.call("set_gripper", args, SHORT).await?;
        let full_width_m = data["full_width_m"].as_f64().unwrap_or(0.082);
        let commanded_m = data["grippers"][arm.name()]["commanded_m"]
            .as_f64()
            .unwrap_or(if close { 0.0 } else { full_width_m });
        let via_reach = data["via"].as_str() == Some("move_ee session");
        let start_tick_ms = if via_reach {
            self.tick_ms().await.ok()
        } else {
            None
        };
        let mut table = self.grips.lock().unwrap();
        for g in table.goals.values_mut() {
            if g.arm == arm && !g.is_final() {
                g.status = "preempted".into();
                g.message = "preempted by a newer grip goal".into();
                g.notify.notify_waiters();
            }
        }
        table.next += 1;
        let id = format!("{GRIP_PREFIX}{}", table.next);
        let seq = table.next;
        table.goals.insert(
            seq,
            GripGoal {
                arm,
                full_width_m,
                commanded_m,
                via_reach,
                start_tick_ms,
                started: Instant::now(),
                ramp_done: false,
                prev_q: None,
                still: 0,
                status: "executing".into(),
                message: String::new(),
                result: Value::Null,
                notify: Arc::new(Notify::new()),
            },
        );
        while table.goals.len() > KEPT_GRIPS {
            table.goals.pop_first();
        }
        Ok(id)
    }

    pub(crate) async fn drive(&self, forward_m: f64, turn_rad: f64) -> Result<String, Error> {
        base::check(forward_m, turn_rad).map_err(|why| Error::new(format!("drive: {why}")))?;
        self.arms_idle().await?;
        let mut table = self.drives.lock().await;
        if let Some(old) = table.running() {
            let at = self.stop_base().await?;
            old.end("preempted", "preempted by a newer drive".into(), at);
        }
        table.next += 1;
        let seq = table.next;
        table.goals.insert(
            seq,
            DriveGoal {
                forward_m,
                turn_rad,
                start: None,
                legs: Vec::new(),
                leg: 0,
                stall: Stall::default(),
                sent: None,
                status: "executing".into(),
                message: String::new(),
                result: Value::Null,
            },
        );
        while table.goals.len() > KEPT_DRIVES {
            table.goals.pop_first();
        }
        Ok(format!("{DRIVE_PREFIX}{seq}"))
    }

    pub(crate) async fn find(&self, query: &str) -> Result<Vec<SceneObject>, Error> {
        let data = self
            .call(
                "scene_get_objects",
                json!({"query": query, "limit": 6}),
                SHORT,
            )
            .await?;
        let props = data["scene_props"].as_array().cloned().unwrap_or_default();
        Ok(props
            .iter()
            .filter_map(|p| {
                let name = p["name"].as_str()?;
                let pos: Vec<f64> = p["pos_base"]
                    .as_array()?
                    .iter()
                    .filter_map(Value::as_f64)
                    .collect();
                Some(SceneObject {
                    // "/World/.../apple_b01_00/..." -> "apple_b01_00"
                    name: name.split('/').nth(3).unwrap_or(name).to_string(),
                    pos_base: pos.try_into().ok()?,
                })
            })
            .collect())
    }

    pub(crate) async fn state(&self) -> Result<Value, Error> {
        let d = self
            .call("get_ee_pose", json!({"target": "sim"}), SHORT)
            .await?;
        Ok(json!({
            "left": d["left"], "right": d["right"], "lift": d["lift"],
            "waist_pitch": d["waist_pitch"], "waist_yaw": d["waist_yaw"],
        }))
    }

    pub(crate) async fn image(&self, camera: Camera) -> Result<Vec<u8>, Error> {
        let response = self
            .tx
            .http
            .get(format!("{}/api/camera", self.tx.base))
            .query(&[("camera", camera.name())])
            .timeout(SHORT)
            .send()
            .await
            .map_err(|e| Error::network("camera", &e))?;
        if !response.status().is_success() {
            return Err(Error::new(format!(
                "camera: launcher answered {}",
                response.status()
            )));
        }
        let bytes = response
            .bytes()
            .await
            .map_err(|e| Error::network("camera", &e))?;
        Ok(bytes.to_vec())
    }

    pub(crate) async fn alive(&self) -> Result<(), Error> {
        sim_running(&self.call("sim_status", json!({"lines": 0}), SHORT).await?)
    }
}

impl crate::driver::Driver for IsaacLauncher {
    fn capabilities(&self) -> &Capabilities {
        &self.caps
    }

    async fn start(&self, command: &str, args: Value) -> Result<String, Error> {
        match command {
            "move_ee" => {
                let arm: Arm = parse_field(&args, command, "arm")?;
                let pos: [f64; 3] = parse_field(&args, command, "pos")?;
                let quat: [f64; 4] = parse_field(&args, command, "quat_xyzw")?;
                self.move_ee(arm, pos, quat).await
            }
            "grip" => {
                let arm: Arm = parse_field(&args, command, "arm")?;
                let close: bool = parse_field(&args, command, "close")?;
                self.grip(arm, close).await
            }
            "drive" => {
                let forward_m: f64 = parse_field(&args, command, "forward_m")?;
                let turn_rad: f64 = parse_field(&args, command, "turn_rad")?;
                self.drive(forward_m, turn_rad).await
            }
            other => Err(Error::new(format!("unsupported command: {other}"))),
        }
    }

    async fn goal(&self, id: &str, wait: Duration) -> Result<GoalState, Error> {
        self.goal(id, wait).await
    }

    async fn cancel_goal(&self, id: &str) -> Result<String, Error> {
        self.cancel_goal(id).await
    }

    async fn observe(&self, what: &str, args: Value) -> Result<Observation, Error> {
        match what {
            "state" => Ok(Observation::Json(self.state().await?)),
            "find" => {
                let query: String = parse_field(&args, "find", "query")?;
                let objs = self.find(&query).await?;
                Ok(Observation::Json(serde_json::to_value(objs).map_err(
                    |e| Error::new(format!("find: serialize objects: {e}")),
                )?))
            }
            "image" => {
                let camera: Camera = parse_field(&args, "image", "camera")?;
                Ok(Observation::Bytes(self.image(camera).await?))
            }
            "snap" => {
                let camera: Camera = parse_field(&args, "snap", "camera")?;
                Ok(Observation::Snapshot(self.snapshot(camera).await?))
            }
            other => Err(Error::new(format!("unsupported observation: {other}"))),
        }
    }

    async fn alive(&self) -> Result<(), Error> {
        self.alive().await
    }
}

impl IsaacLauncher {
    /// A frame with its geometry from the launcher (`get_camera_image(info=true)`: the calibration file and the
    /// URDF at the joint positions the robot reports, read in the same call as the image).
    pub async fn snapshot(&self, camera: Camera) -> Result<Snapshot, Error> {
        let d = self
            .call(
                "get_camera_image",
                json!({"camera": camera.name(), "info": true, "target": "sim"}),
                SHORT,
            )
            .await?;
        if d["camera_moving"] == true {
            return Err(Error::new(
                "camera: the camera moved while the frame was taken",
            ));
        }
        let jpeg = vision::base64_decode(d["image_base64"].as_str().unwrap_or(""))?;
        let views = d["camera_info"]["views"]
            .as_array()
            .ok_or_else(|| Error::new("camera: no camera_info"))?
            .iter()
            .map(vision::view_from_launcher)
            .collect::<Result<Vec<_>, _>>()?;
        Ok(Snapshot { jpeg, views })
    }
}

/// `sim_status` data: is the simulation running?
fn sim_running(data: &Value) -> Result<(), Error> {
    let status = &data["status"];
    if status["running"] == true && status["phase"] == "running" {
        return Ok(());
    }
    let phase = status["phase"].as_str().unwrap_or("unknown");
    Err(Error::new(format!(
        "the simulator is not running (phase {})",
        clip(phase, 40)
    )))
}

pub fn clip(s: &str, max: usize) -> &str {
    match s.char_indices().nth(max) {
        Some((i, _)) => &s[..i],
        None => s,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_simulator_counts_as_alive_only_while_running() {
        let status = |running: bool, phase: &str| json!({"status": {"running": running, "phase": phase}, "summary": "x"});
        assert!(sim_running(&status(true, "running")).is_ok());
        for (running, phase) in [(false, "stopped"), (true, "starting"), (false, "running")] {
            let err = sim_running(&status(running, phase)).unwrap_err();
            assert!(err.to_string().contains("not running"), "{err}");
        }
        assert!(sim_running(&json!({})).is_err());
    }

    #[tokio::test]
    async fn an_unreachable_launcher_is_not_alive() {
        let launcher = IsaacLauncher::new("http://127.0.0.1:1").unwrap();
        assert!(launcher.alive().await.is_err());
    }

    #[test]
    fn the_launcher_limits_contact_to_one_hand() {
        let launcher = IsaacLauncher::new("http://127.0.0.1:18090").unwrap();
        assert!(launcher.caps.one_hand_contact_at_a_time);
        assert!(!g1d_capabilities("sim", vec![], true).one_hand_contact_at_a_time);
    }

    #[test]
    fn launcher_must_be_loopback() {
        assert!(IsaacLauncher::new("http://127.0.0.1:18090").is_ok());
        assert!(IsaacLauncher::new("http://localhost:8090/").is_ok());
        assert!(IsaacLauncher::new("http://[::1]:8090").is_ok());
        for bad in [
            "http://10.1.1.36:8090",
            "https://127.0.0.1:8090",
            "http://127.0.0.1.evil.com",
            "nope",
        ] {
            assert!(IsaacLauncher::new(bad).is_err(), "{bad}");
        }
    }

    #[tokio::test]
    async fn tools_outside_the_allowlist_are_refused_before_any_request() {
        // Port 9 (discard) is never contacted: the check comes first.
        let launcher = IsaacLauncher::new("http://127.0.0.1:9").unwrap();
        for tool in [
            "reset_sim",
            "launch_sim",
            "stop_sim",
            "emergency_stop",
            "drive_base",
        ] {
            let err = launcher.call(tool, json!({}), SHORT).await.unwrap_err();
            assert!(err.to_string().contains("not allowed"), "{tool}: {err}");
        }
    }

    #[tokio::test]
    async fn the_perception_client_cannot_move_anything() {
        let launcher = IsaacLauncher::perception("http://127.0.0.1:9").unwrap();
        for tool in [
            "move_ee",
            "set_gripper",
            "cancel_goal",
            "reset_sim",
            "drive_base",
            "set_joint_positions",
        ] {
            let err = launcher.call(tool, json!({}), SHORT).await.unwrap_err();
            assert!(err.to_string().contains("not allowed"), "{tool}: {err}");
        }
        assert!(!ALLOWED_TOOLS.contains(&"release_arms"));
    }

    /// Minimal loopback fake launcher for testing preemptible `IsaacLauncher::grip`.
    mod fake_launcher {
        use std::sync::{Arc, Mutex};

        use serde_json::{Value, json};
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        use tokio::net::{TcpListener, TcpStream};

        #[derive(Default)]
        pub struct State {
            pub q_right: f64,
            pub tick_ms: u64,
            pub via: String,
            pub fail_cancel: bool,
            pub calls: Vec<(String, Value)>,
            /// Base odometry {x, y, yaw, lin, ang}; a base command runs while `base_busy`.
            pub odom: Value,
            pub base_busy: bool,
            /// Bodies posted to /api/dds/cmd.
            pub dds: Vec<Value>,
            /// What get_goal answers.
            pub arm_status: String,
            /// When set, `POST /api/dds/cmd` ("base") signals `base_entered` and waits on `base_gate` before recording.
            pub base_entered: Option<Arc<tokio::sync::Notify>>,
            pub base_gate: Option<Arc<tokio::sync::Notify>>,
            /// Each get_ee_pose advances robot time by `tick_step`; while `ee_moves` > 0 it also moves the left TCP
            /// 1 mm along x.
            pub tick_step: u64,
            pub ee_moves: usize,
            pub ee_left: [f64; 3],
        }

        pub async fn serve(state: Arc<Mutex<State>>) -> String {
            let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
            let base = format!("http://{}", listener.local_addr().unwrap());
            tokio::spawn(async move {
                while let Ok((mut socket, _)) = listener.accept().await {
                    let st = state.clone();
                    tokio::spawn(async move {
                        handle(&mut socket, st).await;
                    });
                }
            });
            base
        }

        async fn handle(socket: &mut TcpStream, state: Arc<Mutex<State>>) {
            let mut buf = Vec::new();
            let mut chunk = [0u8; 4096];
            let (head, body) = loop {
                let Ok(n) = socket.read(&mut chunk).await else {
                    return;
                };
                if n == 0 {
                    return;
                }
                buf.extend_from_slice(&chunk[..n]);
                let text = String::from_utf8_lossy(&buf);
                if let Some(end) = text.find("\r\n\r\n") {
                    let len = text[..end]
                        .lines()
                        .find_map(|l| {
                            l.to_ascii_lowercase()
                                .strip_prefix("content-length:")
                                .map(|v| v.trim().parse::<usize>().unwrap_or(0))
                        })
                        .unwrap_or(0);
                    if buf.len() >= end + 4 + len {
                        break (
                            text[..end].to_string(),
                            String::from_utf8_lossy(&buf[end + 4..end + 4 + len]).to_string(),
                        );
                    }
                }
            };
            let first = head.lines().next().unwrap_or("");
            let resp = if first.starts_with("GET /api/state") {
                let st = state.lock().unwrap();
                let mut q = vec![0.0; 35];
                q[33] = st.q_right;
                let activities = if st.base_busy {
                    json!({"base": {}})
                } else {
                    json!({})
                };
                json!({
                    "ok": true,
                    "data": {
                        "dds": {
                            "activities": activities,
                            "snapshot": {
                                "robot": "g1d",
                                "sides": {
                                    "sim": {
                                        "lowstate": {"q": q},
                                        "hands": {"rt/dex1/right/state": [st.q_right]},
                                        "base": st.odom
                                    }
                                }
                            }
                        }
                    }
                })
            } else if first.starts_with("POST /api/dds/cmd") {
                let body: Value = serde_json::from_str(&body).unwrap_or(Value::Null);
                let (entered, gate) = if body["cmd"].as_str() == Some("base") {
                    let st = state.lock().unwrap();
                    (st.base_entered.clone(), st.base_gate.clone())
                } else {
                    (None, None)
                };
                if let Some(n) = entered {
                    n.notify_one();
                }
                if let Some(g) = gate {
                    g.notified().await;
                }
                let mut st = state.lock().unwrap();
                match body["cmd"].as_str() {
                    Some("base") if st.base_busy => json!({"ok": false, "error": "base 正在进行"}),
                    Some("base") => {
                        st.base_busy = true;
                        st.dds.push(body);
                        json!({"ok": true, "data": {"cmd": "base"}})
                    }
                    Some("stop_activity") => {
                        st.base_busy = false;
                        st.dds.push(body);
                        json!({"ok": true, "data": {"cmd": "stop_activity"}})
                    }
                    _ => json!({"ok": false, "error": "not allowed"}),
                }
            } else {
                let req: Value = serde_json::from_str(&body).unwrap_or(Value::Null);
                let name = req["name"].as_str().unwrap_or("").to_string();
                let args = req["arguments"].clone();
                let mut st = state.lock().unwrap();
                st.calls.push((name.clone(), args.clone()));
                match name.as_str() {
                    "set_gripper" => {
                        if st.fail_cancel && args["right"].is_number() {
                            json!({"ok": false, "error": "busy"})
                        } else {
                            let commanded = match &args["right"] {
                                Value::String(s) if s == "open" => 0.082,
                                Value::String(_) => 0.0,
                                Value::Number(n) => n.as_f64().unwrap_or(0.0),
                                _ => 0.0,
                            };
                            let measured = (st.q_right / 5.4 * 0.082 * 1e4).round() / 1e4;
                            json!({
                                "ok": true,
                                "data": {
                                    "full_width_m": 0.082,
                                    "via": st.via,
                                    "grippers": {
                                        "right": {
                                            "commanded_m": commanded,
                                            "measured_m": measured,
                                            "holding": measured - commanded > 0.003
                                        }
                                    }
                                }
                            })
                        }
                    }
                    "get_ee_pose" => {
                        st.tick_ms += st.tick_step;
                        if st.ee_moves > 0 {
                            st.ee_moves -= 1;
                            st.ee_left[0] += 0.001;
                        }
                        json!({"ok": true, "data": {
                            "tick_ms": st.tick_ms,
                            "left": {"pos": st.ee_left},
                            "right": {"pos": [0.42, -0.15, 0.87]},
                        }})
                    }
                    "move_ee" => json!({"ok": true, "data": {"id": "ee-1"}}),
                    "cancel_goal" => json!({"ok": true, "data": {"status": "canceled"}}),
                    "get_goal" if st.arm_status == "unknown" => {
                        json!({"ok": false, "error": "unknown goal"})
                    }
                    "get_goal" => json!({"ok": true, "data": {"status": st.arm_status}}),
                    _ => json!({"ok": false, "error": "unknown"}),
                }
            };
            let out = resp.to_string();
            let hdr = format!(
                "HTTP/1.1 200 OK\r\ncontent-type: application/json\r\ncontent-length: {}\r\nconnection: close\r\n\r\n",
                out.len()
            );
            let _ = socket.write_all(hdr.as_bytes()).await;
            let _ = socket.write_all(out.as_bytes()).await;
        }
    }

    #[tokio::test]
    async fn launcher_grip_polls_until_ramp_and_settling_complete() {
        let state = Arc::new(Mutex::new(fake_launcher::State {
            q_right: 4.5, // ~0.0683 m (an object between fingers)
            tick_ms: 1000,
            via: "move_ee session".into(),
            fail_cancel: false,
            calls: Vec::new(),
            ..Default::default()
        }));
        let base = fake_launcher::serve(state.clone()).await;
        let launcher = IsaacLauncher::new(&base).unwrap();

        let id = launcher.grip(Arm::Right, true).await.unwrap();
        assert!(id.starts_with(GRIP_PREFIX));
        // Before the 1 s robot-time ramp finishes, even a stationary finger does not complete early.
        for _ in 0..4 {
            let g = launcher.goal(&id, Duration::ZERO).await.unwrap();
            assert_eq!(g.status, "executing", "must not finish before ramp ends");
        }
        // Advance robot time past 1000 ms; 3 consecutive still polls complete the goal.
        state.lock().unwrap().tick_ms = 2100;
        let mut final_state = None;
        for _ in 0..4 {
            let g = launcher.goal(&id, Duration::ZERO).await.unwrap();
            if g.is_final() {
                final_state = Some(g);
                break;
            }
        }
        let g = final_state.expect("grip should finish after ramp + settling");
        assert_eq!(g.status, "succeeded");
        assert_eq!(g.result["holding"], true);
        assert_eq!(g.result["commanded_m"], 0.0);
        assert_eq!(g.result["measured_m"], 0.0683);
    }

    #[tokio::test]
    async fn the_newest_grip_goal_survives_past_a_hundred() {
        let state = Arc::new(Mutex::new(fake_launcher::State {
            q_right: 4.5,
            tick_ms: 1000,
            via: "move_ee session".into(),
            fail_cancel: false,
            calls: Vec::new(),
            ..Default::default()
        }));
        let base = fake_launcher::serve(state).await;
        let launcher = IsaacLauncher::new(&base).unwrap();
        let mut id = String::new();
        for _ in 0..(KEPT_GRIPS + 40) {
            id = launcher.grip(Arm::Right, true).await.unwrap();
        }
        assert_eq!(id, format!("{GRIP_PREFIX}{}", KEPT_GRIPS + 40));
        // "grip-104" sorts before "grip-41" as a string; it must not be pruned.
        launcher.goal(&id, Duration::ZERO).await.unwrap();
        assert!(launcher.goal("grip-1", Duration::ZERO).await.is_err());
    }

    #[tokio::test]
    async fn launcher_grip_cancel_freezes_at_measured_opening() {
        let state = Arc::new(Mutex::new(fake_launcher::State {
            q_right: 2.9634, // 0.0450 m mid-stroke
            tick_ms: 1000,
            via: "move_ee session".into(),
            fail_cancel: false,
            calls: Vec::new(),
            ..Default::default()
        }));
        let base = fake_launcher::serve(state.clone()).await;
        let launcher = Arc::new(IsaacLauncher::new(&base).unwrap());

        let id = launcher.grip(Arm::Right, true).await.unwrap();
        let l2 = launcher.clone();
        let id2 = id.clone();
        let poll = tokio::spawn(async move { l2.goal(&id2, Duration::from_secs(5)).await });
        tokio::time::sleep(Duration::from_millis(20)).await;

        let t0 = Instant::now();
        assert_eq!(launcher.cancel_goal(&id).await.unwrap(), "canceled");
        let polled = poll.await.unwrap().unwrap();
        assert_eq!(polled.status, "canceled");
        assert!(
            t0.elapsed() < Duration::from_millis(300),
            "poll did not wake immediately on cancel: {:?}",
            t0.elapsed()
        );

        let calls = state.lock().unwrap().calls.clone();
        let freeze = calls
            .iter()
            .rev()
            .find(|(name, _)| name == "set_gripper")
            .unwrap();
        assert_eq!(freeze.1["wait"], false);
        assert_eq!(freeze.1["duration"], GRIP_CANCEL_DURATION_S);
        assert_eq!(freeze.1["right"], 0.045);
    }

    #[tokio::test]
    async fn launcher_grip_cancel_failure_is_unconfirmed() {
        let state = Arc::new(Mutex::new(fake_launcher::State {
            q_right: 2.9634,
            tick_ms: 1000,
            via: "move_ee session".into(),
            fail_cancel: true,
            calls: Vec::new(),
            ..Default::default()
        }));
        let base = fake_launcher::serve(state.clone()).await;
        let launcher = IsaacLauncher::new(&base).unwrap();

        let id = launcher.grip(Arm::Right, true).await.unwrap();
        assert!(launcher.cancel_goal(&id).await.is_err());
        assert_eq!(
            launcher.goal(&id, Duration::ZERO).await.unwrap().status,
            "executing",
            "failed cancel must not mark the goal canceled"
        );
        state.lock().unwrap().fail_cancel = false;
        assert_eq!(launcher.cancel_goal(&id).await.unwrap(), "canceled");
    }

    fn at_start() -> Value {
        json!({"x": -0.025, "y": -4.258, "yaw": -0.015, "lin": 0.0, "ang": 0.0})
    }

    async fn base_launcher() -> (Arc<Mutex<fake_launcher::State>>, IsaacLauncher) {
        let state = Arc::new(Mutex::new(fake_launcher::State {
            odom: at_start(),
            arm_status: "succeeded".into(),
            tick_step: 20,
            ee_left: [0.42, 0.15, 0.87],
            ..Default::default()
        }));
        let base = fake_launcher::serve(state.clone()).await;
        (state, IsaacLauncher::new(&base).unwrap())
    }

    fn dds(state: &Mutex<fake_launcher::State>) -> Vec<Value> {
        state.lock().unwrap().dds.clone()
    }

    /// Poll once while the segment runs (the driver sees it), then let it end.
    async fn finish_segment(state: &Mutex<fake_launcher::State>, l: &IsaacLauncher, id: &str) {
        assert_eq!(
            l.goal(id, Duration::ZERO).await.unwrap().status,
            "executing"
        );
        state.lock().unwrap().base_busy = false;
    }

    #[tokio::test]
    async fn a_drive_sends_short_capped_segments_to_the_simulator_only() {
        let (state, l) = base_launcher().await;
        let id = l.drive(-0.3, 0.0).await.unwrap();
        assert!(
            dds(&state).is_empty(),
            "nothing moves before the first poll"
        );
        l.goal(&id, Duration::ZERO).await.unwrap();
        let sent = dds(&state);
        assert_eq!(sent.len(), 1);
        let seg = &sent[0];
        assert_eq!(seg["cmd"], "base");
        assert_eq!(seg["target"], "sim");
        assert_eq!(seg["robot_time"], true);
        assert_eq!(seg["lin"], -base::MAX_LIN);
        assert_eq!(seg["ang"], 0.0);
        assert!(seg["duration"].as_f64().unwrap() <= base::MAX_SEGMENT_S);
        // While it runs, nothing more is sent.
        finish_segment(&state, &l, &id).await;
        assert_eq!(dds(&state).len(), 1);
        // At the goal and still: done, nothing more sent.
        state.lock().unwrap().odom =
            json!({"x": -0.32, "y": -4.258, "yaw": -0.015, "lin": 0.0, "ang": 0.0});
        let g = l.goal(&id, Duration::ZERO).await.unwrap();
        assert_eq!(g.status, "succeeded", "{}", g.message);
        assert!(
            (g.result["moved_m"].as_f64().unwrap() - 0.295).abs() < 1e-3,
            "{}",
            g.result
        );
        assert_eq!(dds(&state).len(), 1);
    }

    #[tokio::test]
    async fn cancelling_a_drive_brakes_and_then_sends_nothing() {
        let (state, l) = base_launcher().await;
        let id = l.drive(-0.2, 0.3).await.unwrap();
        l.goal(&id, Duration::ZERO).await.unwrap();
        assert_eq!(dds(&state).last().unwrap()["cmd"], "base");
        assert_eq!(l.cancel_goal(&id).await.unwrap(), "canceled");
        let sent = dds(&state);
        assert_eq!(
            sent.last().unwrap(),
            &json!({"cmd": "stop_activity", "name": "base"})
        );
        let n = sent.len();
        for _ in 0..3 {
            assert_eq!(
                l.goal(&id, Duration::from_millis(50)).await.unwrap().status,
                "canceled"
            );
        }
        assert_eq!(
            dds(&state).len(),
            n,
            "nothing after the brake: {:?}",
            dds(&state)
        );
    }

    #[tokio::test]
    async fn a_new_drive_preempts_the_old_one_with_a_brake_first() {
        let (state, l) = base_launcher().await;
        let old = l.drive(-0.2, 0.0).await.unwrap();
        l.goal(&old, Duration::ZERO).await.unwrap();
        let new = l.drive(0.0, -0.5).await.unwrap();
        let sent = dds(&state);
        assert_eq!(sent.len(), 2);
        assert_eq!(sent[1]["cmd"], "stop_activity");
        assert_eq!(
            l.goal(&old, Duration::ZERO).await.unwrap().status,
            "preempted"
        );
        assert_eq!(dds(&state).len(), 2, "the old drive sends nothing more");
        // The launcher may still show the stopped segment: the new drive waits for it to end.
        state.lock().unwrap().base_busy = true;
        l.goal(&new, Duration::ZERO).await.unwrap();
        assert_eq!(dds(&state).len(), 2);
        state.lock().unwrap().base_busy = false;
        l.goal(&new, Duration::ZERO).await.unwrap();
        let turn = &dds(&state)[2];
        assert_eq!(
            (turn["lin"].as_f64(), turn["ang"].as_f64()),
            (Some(0.0), Some(-base::MAX_ANG))
        );
    }

    #[tokio::test]
    async fn arms_and_grippers_wait_for_the_base() {
        let (state, l) = base_launcher().await;
        let id = l.drive(-0.2, 0.0).await.unwrap();
        let calls = state.lock().unwrap().calls.len();
        let e = l
            .move_ee(Arm::Left, [0.42, 0.15, 0.87], [0.0, 0.0, 0.0, 1.0])
            .await
            .unwrap_err();
        assert!(e.to_string().contains("base is driving"), "{e}");
        let e = l.grip(Arm::Right, true).await.unwrap_err();
        assert!(e.to_string().contains("base is driving"), "{e}");
        assert_eq!(
            state.lock().unwrap().calls.len(),
            calls,
            "nothing reached the launcher"
        );
        l.cancel_goal(&id).await.unwrap();
        l.move_ee(Arm::Left, [0.42, 0.15, 0.87], [0.0, 0.0, 0.0, 1.0])
            .await
            .unwrap();
    }

    #[tokio::test]
    async fn the_base_waits_for_the_arms_and_grippers() {
        let (state, l) = base_launcher().await;
        state.lock().unwrap().arm_status = "executing".into();
        l.move_ee(Arm::Left, [0.42, 0.15, 0.87], [0.0, 0.0, 0.0, 1.0])
            .await
            .unwrap();
        let e = l.drive(-0.2, 0.0).await.unwrap_err();
        assert!(e.to_string().contains("an arm is moving"), "{e}");
        state.lock().unwrap().arm_status = "succeeded".into();
        let grip = l.grip(Arm::Right, true).await.unwrap();
        let e = l.drive(-0.2, 0.0).await.unwrap_err();
        assert!(e.to_string().contains("gripper is moving"), "{e}");
        l.cancel_goal(&grip).await.unwrap();
        l.drive(-0.2, 0.0).await.unwrap();
        assert!(dds(&state).is_empty());
    }

    #[tokio::test]
    async fn a_base_that_does_not_move_is_reported_blocked() {
        let (state, l) = base_launcher().await;
        let id = l.drive(-0.4, 0.0).await.unwrap();
        let mut g = l.goal(&id, Duration::ZERO).await.unwrap();
        for _ in 0..5 {
            if g.is_final() {
                break;
            }
            finish_segment(&state, &l, &id).await;
            g = l.goal(&id, Duration::ZERO).await.unwrap();
        }
        assert_eq!(g.status, "aborted");
        assert!(g.message.starts_with("blocked"), "{}", g.message);
        assert_eq!(dds(&state).len(), 3);
    }

    #[tokio::test]
    async fn the_perception_client_cannot_drive() {
        let l = IsaacLauncher::perception("http://127.0.0.1:9").unwrap();
        let e = l.base_segment(-0.1, 0.0, 0.5).await.unwrap_err();
        assert!(e.to_string().contains("does not move the base"), "{e}");
    }

    #[tokio::test]
    async fn dropping_drive_goal_does_not_let_cancel_interleave_with_base_segment() {
        let entered = Arc::new(Notify::new());
        let gate = Arc::new(Notify::new());
        let (state, l) = base_launcher().await;
        {
            let mut st = state.lock().unwrap();
            st.base_entered = Some(entered.clone());
            st.base_gate = Some(gate.clone());
        }
        let l = Arc::new(l);
        let id = l.drive(-0.2, 0.0).await.unwrap();

        let l_poll = l.clone();
        let id_poll = id.clone();
        let poll = tokio::spawn(async move { l_poll.goal(&id_poll, Duration::from_secs(5)).await });
        entered.notified().await;

        // Drop the in-flight drive_goal future (as Runner::run_goal's select! does on cancel).
        poll.abort();
        let _ = poll.await;

        let l_cancel = l.clone();
        let id_cancel = id.clone();
        let cancel = tokio::spawn(async move { l_cancel.cancel_goal(&id_cancel).await });
        tokio::time::sleep(Duration::from_millis(30)).await;
        gate.notify_one();
        assert_eq!(cancel.await.unwrap().unwrap(), "canceled");

        let cmds: Vec<String> = dds(&state)
            .iter()
            .filter_map(|v| v["cmd"].as_str().map(String::from))
            .collect();
        assert_eq!(
            cmds,
            vec!["base", "stop_activity"],
            "cancel_drive must wait for the in-flight base segment instead of braking before it lands"
        );
    }

    #[tokio::test]
    async fn cancelled_arm_goal_does_not_block_drive_if_launcher_forgets_old_id() {
        let (state, l) = base_launcher().await;
        let id = l
            .move_ee(Arm::Left, [0.42, 0.15, 0.87], [0.0, 0.0, 0.0, 1.0])
            .await
            .unwrap();
        assert_eq!(l.cancel_goal(&id).await.unwrap(), "canceled");
        // Simulate the launcher forgetting the old cancelled goal id (e.g. table eviction or restart).
        state.lock().unwrap().arm_status = "unknown".into();
        l.drive(-0.1, 0.0)
            .await
            .expect("drive should succeed after arm goal was already cancelled");
    }

    fn ee_reads(state: &Mutex<fake_launcher::State>) -> usize {
        let st = state.lock().unwrap();
        st.calls.iter().filter(|(n, _)| n == "get_ee_pose").count()
    }

    #[tokio::test]
    async fn an_arm_cancel_returns_once_the_arms_are_at_rest() {
        let (state, l) = base_launcher().await;
        let id = l
            .move_ee(Arm::Left, [0.42, 0.15, 0.87], [0.0, 0.0, 0.0, 1.0])
            .await
            .unwrap();
        state.lock().unwrap().ee_moves = 5;
        assert_eq!(l.cancel_goal(&id).await.unwrap(), "canceled");
        assert_eq!(state.lock().unwrap().ee_moves, 0, "returned while moving");
        // The last move, then STILL_MS of robot time (20 ms per read) without one.
        assert!(ee_reads(&state) > 5 + 2, "{}", ee_reads(&state));
    }

    #[tokio::test]
    async fn an_arm_cancel_that_never_comes_to_rest_is_unconfirmed() {
        let (state, l) = base_launcher().await;
        let id = l
            .move_ee(Arm::Left, [0.42, 0.15, 0.87], [0.0, 0.0, 0.0, 1.0])
            .await
            .unwrap();
        {
            let mut st = state.lock().unwrap();
            st.ee_moves = usize::MAX;
            st.tick_step = 100;
        }
        let e = l.cancel_goal(&id).await.unwrap_err();
        assert!(e.to_string().contains("cancel not confirmed"), "{e}");
    }

    /// The runtime gives a stop 3 s (`runner::CANCEL_TIMEOUT`); the launcher's own answer must come before that.
    const RUNTIME_STOP_LIMIT: Duration = Duration::from_millis(2900);

    #[tokio::test]
    async fn an_arm_still_moving_on_a_slow_simulator_is_reported_before_the_runtime_gives_up() {
        let (state, l) = base_launcher().await;
        let id = l
            .move_ee(Arm::Left, [0.42, 0.15, 0.87], [0.0, 0.0, 0.0, 1.0])
            .await
            .unwrap();
        {
            // 1 ms of robot time per read: SETTLE_MS of robot time is never reached in wall time
            let mut st = state.lock().unwrap();
            st.ee_moves = usize::MAX;
            st.tick_step = 1;
        }
        let t = Instant::now();
        let e = l.cancel_goal(&id).await.unwrap_err().to_string();
        assert!(t.elapsed() < RUNTIME_STOP_LIMIT, "{:?}", t.elapsed());
        assert!(
            e.contains("cancel not confirmed") && e.contains("left arm") && e.contains("1.00 mm"),
            "{e}"
        );
    }

    #[tokio::test]
    async fn a_base_still_rolling_is_reported_before_the_runtime_gives_up() {
        let (state, l) = base_launcher().await;
        let id = l.drive(-0.2, 0.0).await.unwrap();
        state.lock().unwrap().odom["lin"] = json!(-0.15);
        let t = Instant::now();
        let e = l.cancel_goal(&id).await.unwrap_err().to_string();
        assert!(t.elapsed() < RUNTIME_STOP_LIMIT, "{:?}", t.elapsed());
        assert!(e.contains("the base did not come to rest"), "{e}");
    }

    #[tokio::test]
    async fn a_drive_cancel_waits_for_the_base_to_come_to_rest() {
        let (state, l) = base_launcher().await;
        let id = l.drive(-0.2, 0.0).await.unwrap();
        state.lock().unwrap().odom["lin"] = json!(-0.15); // still rolling after the stop
        let stopper = tokio::spawn({
            let state = state.clone();
            async move {
                tokio::time::sleep(Duration::from_millis(150)).await;
                state.lock().unwrap().odom["lin"] = json!(0.0);
            }
        });
        let t = Instant::now();
        assert_eq!(l.cancel_goal(&id).await.unwrap(), "canceled");
        assert!(
            t.elapsed() >= Duration::from_millis(150),
            "{:?}",
            t.elapsed()
        );
        stopper.await.unwrap();
        // Nothing brakes after the cancel: an arm goal starts at once.
        l.move_ee(Arm::Left, [0.42, 0.15, 0.87], [0.0, 0.0, 0.0, 1.0])
            .await
            .unwrap();
    }

    #[test]
    fn the_launcher_declares_no_braking_and_no_concurrent_arm_goals() {
        let probe = IsaacLauncher::new("http://127.0.0.1:8090")
            .unwrap()
            .caps
            .probe
            .unwrap();
        assert!(!probe.brakes);
        assert!(probe.independent.is_none());
        assert!(probe.conflict.is_some());
        assert_eq!(probe.hold_pos.as_deref(), Some("/left/pos"));
    }
}
