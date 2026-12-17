//! Robot side: the driver interface and the Isaac Sim launcher driver.

use std::future::Future;
use std::time::Duration;

use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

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

/// What a skill needs from a robot. Motions are goals: `move_ee` returns at
/// once with an id that can be polled and cancelled; while no goal runs, the
/// arms hold their last goal.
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
    /// Cancel one goal; the arms hold where they are. Returns the final status.
    fn cancel_goal(&self, id: &str) -> impl Future<Output = Result<String, Error>> + Send;
    /// Open or close a gripper and wait until the fingers stop.
    fn grip(&self, arm: Arm, close: bool) -> impl Future<Output = Result<Value, Error>> + Send;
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

/// The `unitree_sim_isaaclab` launcher over HTTP, on this machine only.
pub struct IsaacLauncher {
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
        Ok(Self {
            base: url.trim_end_matches('/').to_string(),
            http,
            tools,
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
}

const SHORT: Duration = Duration::from_secs(10);
const SLOW: Duration = Duration::from_secs(60);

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
        })
    }

    async fn cancel_goal(&self, id: &str) -> Result<String, Error> {
        let data = self
            .call("cancel_goal", json!({"goal_id": id}), SHORT)
            .await?;
        Ok(data["status"]
            .as_str()
            .or(data["summary"].as_str())
            .unwrap_or("?")
            .to_string())
    }

    async fn grip(&self, arm: Arm, close: bool) -> Result<Value, Error> {
        let mut args = json!({"wait": true});
        args[arm.name()] = json!(if close { "close" } else { "open" });
        let data = self.call("set_gripper", args, SLOW).await?;
        Ok(data["grippers"][arm.name()].clone())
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
}
