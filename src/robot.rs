//! Robot side: the driver interface and the Isaac Sim launcher driver.

use std::collections::BTreeMap;
use std::future::Future;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use tokio::sync::Notify;

use crate::Error;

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

#[derive(Clone, Debug, Serialize)]
pub struct SceneObject {
    pub name: String,
    /// Bottom origin of the object in the robot base frame [m].
    pub pos_base: [f64; 3],
}

/// What a skill needs from a robot. Motions (`move_ee` and `grip`) are goals:
/// each returns at once with an id that can be polled with `goal` and cancelled
/// with `cancel_goal`. While no goal runs, the arms and grippers hold where
/// they are.
pub trait Robot: Send + Sync + 'static {
    /// Start moving one arm's TCP to a pose in the base frame; the other arm holds.
    fn move_ee(
        &self,
        arm: Arm,
        pos: [f64; 3],
        quat_xyzw: [f64; 4],
    ) -> impl Future<Output = Result<String, Error>> + Send;
    /// Poll a goal, blocking up to `wait` for it to end.
    fn goal(
        &self,
        id: &str,
        wait: Duration,
    ) -> impl Future<Output = Result<GoalState, Error>> + Send;
    /// Cancel one goal; the arm or gripper holds where it is. Returns the final status.
    fn cancel_goal(&self, id: &str) -> impl Future<Output = Result<String, Error>> + Send;
    /// Start opening or closing a gripper; returns a goal id that can be polled and cancelled.
    fn grip(&self, arm: Arm, close: bool) -> impl Future<Output = Result<String, Error>> + Send;
    /// Objects whose name contains `query`, nearest first.
    fn find(&self, query: &str) -> impl Future<Output = Result<Vec<SceneObject>, Error>> + Send;
    /// TCP poses, lift and waist.
    fn state(&self) -> impl Future<Output = Result<Value, Error>> + Send;
    /// One JPEG frame.
    fn image(&self, camera: Camera) -> impl Future<Output = Result<Vec<u8>, Error>> + Send;
    /// Whether the robot (or simulator) is still there and running. Asked
    /// after a command fails, and before motions resume after a loss.
    fn alive(&self) -> impl Future<Output = Result<(), Error>> + Send;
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
];

/// Launcher tools of the perception client a DDS driver uses in simulation: ground truth and cameras, plus
/// `release_arms` so that the launcher stops commanding the arms before the driver takes over. Nothing that
/// moves anything.
pub const PERCEPTION_TOOLS: &[&str] = &["scene_get_objects", "release_arms", "sim_status"];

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
    base: String,
    http: reqwest::Client,
    tools: &'static [&'static str],
    grips: Mutex<GripTable>,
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
        Ok(Self {
            base: url.trim_end_matches('/').to_string(),
            http,
            tools,
            grips: Mutex::default(),
        })
    }

    pub(crate) async fn call(
        &self,
        name: &str,
        args: Value,
        timeout: Duration,
    ) -> Result<Value, Error> {
        if !self.tools.contains(&name) {
            return Err(Error::new(format!("launcher tool {name} is not allowed")));
        }
        let response = self
            .http
            .post(format!("{}/api/agent/call", self.base))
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
        let dds = &body["data"]["dds"];
        let activities = &dds["activities"];
        let busy = activities.get("gripper").is_some() || activities.get("joints").is_some();
        let snap = &dds["snapshot"];
        let sim = &snap["sides"]["sim"];
        if let Some(problem) = sim["problem"].as_str().filter(|s| !s.is_empty()) {
            return Err(Error::new(format!("state: {}", clip(problem, 200))));
        }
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

const SHORT: Duration = Duration::from_secs(10);

impl Robot for IsaacLauncher {
    async fn move_ee(&self, arm: Arm, pos: [f64; 3], quat_xyzw: [f64; 4]) -> Result<String, Error> {
        let pos = pos.map(|v| (v * 1e4).round() / 1e4);
        let mut args = json!({"wait": false, "tcp_offset": TCP_OFFSET, "target": "sim"});
        args[arm.name()] = json!({"pos": pos, "quat_xyzw": quat_xyzw});
        args[arm.other().name()] = json!("hold");
        let data = self.call("move_ee", args, SHORT).await?;
        data.get("id")
            .or_else(|| data.get("goal_id"))
            .and_then(Value::as_str)
            .map(str::to_string)
            .ok_or_else(|| Error::new("move_ee returned no goal id"))
    }

    async fn goal(&self, id: &str, wait: Duration) -> Result<GoalState, Error> {
        if id.starts_with(GRIP_PREFIX) {
            return self.grip_goal(id, wait).await;
        }
        let args = json!({"goal_id": id, "wait": wait.as_secs_f64()});
        let g = self.call("get_goal", args, SHORT + wait).await?;
        let text = |v: &Value| v.as_str().unwrap_or("").to_string();
        let message = [&g["result"]["message"], &g["message"], &g["summary"]]
            .into_iter()
            .map(text)
            .find(|s| !s.is_empty())
            .unwrap_or_default();
        Ok(GoalState {
            status: text(&g["status"]),
            message,
            pos_err_mm: g["feedback"]["pos_err_mm"].clone(),
            result: Value::Null,
        })
    }

    async fn cancel_goal(&self, id: &str) -> Result<String, Error> {
        if id.starts_with(GRIP_PREFIX) {
            return self.cancel_grip(id).await;
        }
        let data = self
            .call("cancel_goal", json!({"goal_id": id}), SHORT)
            .await?;
        Ok(data["status"]
            .as_str()
            .or(data["summary"].as_str())
            .unwrap_or("?")
            .to_string())
    }

    async fn grip(&self, arm: Arm, close: bool) -> Result<String, Error> {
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

    async fn find(&self, query: &str) -> Result<Vec<SceneObject>, Error> {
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

    async fn state(&self) -> Result<Value, Error> {
        let d = self
            .call("get_ee_pose", json!({"target": "sim"}), SHORT)
            .await?;
        Ok(json!({
            "left": d["left"], "right": d["right"], "lift": d["lift"],
            "waist_pitch": d["waist_pitch"], "waist_yaw": d["waist_yaw"],
        }))
    }

    async fn image(&self, camera: Camera) -> Result<Vec<u8>, Error> {
        let response = self
            .http
            .get(format!("{}/api/camera", self.base))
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

    async fn alive(&self) -> Result<(), Error> {
        sim_running(&self.call("sim_status", json!({"lines": 0}), SHORT).await?)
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

        pub struct State {
            pub q_right: f64,
            pub tick_ms: u64,
            pub via: String,
            pub fail_cancel: bool,
            pub calls: Vec<(String, Value)>,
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
                json!({
                    "ok": true,
                    "data": {
                        "dds": {
                            "activities": {},
                            "snapshot": {
                                "robot": "g1d",
                                "sides": {
                                    "sim": {
                                        "lowstate": {"q": q},
                                        "hands": {"rt/dex1/right/state": [st.q_right]}
                                    }
                                }
                            }
                        }
                    }
                })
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
                    "get_ee_pose" => json!({"ok": true, "data": {"tick_ms": st.tick_ms}}),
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
}
