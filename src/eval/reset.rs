//! Scene reset for the evaluator only.
//!
//! The runtime's driver (`robot::IsaacLauncher`) has an allowlist without
//! `reset_sim`: nothing a model or a session does may rewind the world, and
//! on a real robot there is no such thing. The evaluator needs the same start
//! for every trial, so it gets its own client here, which can call exactly
//! one launcher tool, `reset_sim`. It is not a `Robot` and is never handed to
//! a session or a runner; only the `efferent-eval` binary builds one.

use std::sync::atomic::{AtomicU32, Ordering};
use std::time::Duration;

use serde_json::{Value, json};

use crate::Error;
use crate::robot::{Arm, Robot};
use crate::skill::{self, Action};

pub struct SceneReset {
    url: String,
    http: reqwest::Client,
    /// How many times `objects` had to retry, for the trial record.
    retries: AtomicU32,
}

impl SceneReset {
    /// Same rule as the runtime driver: a launcher on this machine only.
    pub fn new(launcher: &str) -> Result<Self, Error> {
        let parsed =
            reqwest::Url::parse(launcher).map_err(|_| Error::new("launcher URL is invalid"))?;
        let host = parsed.host_str().unwrap_or("");
        if parsed.scheme() != "http" || !matches!(host, "127.0.0.1" | "localhost" | "[::1]") {
            return Err(Error::new("the launcher must be on this machine"));
        }
        let http = reqwest::Client::builder()
            .no_proxy()
            .redirect(reqwest::redirect::Policy::none())
            .connect_timeout(Duration::from_secs(5))
            .timeout(Duration::from_secs(120))
            .build()
            .map_err(|_| Error::new("cannot build the HTTP client"))?;
        Ok(Self {
            url: format!("{}/api/agent/call", launcher.trim_end_matches('/')),
            http,
            retries: AtomicU32::new(0),
        })
    }

    pub fn retries(&self) -> u32 {
        self.retries.load(Ordering::SeqCst)
    }

    /// Put every movable prop back where it rested at start; the robot stays.
    /// A transport error is retried once after 2 s (the SSH tunnel to the
    /// simulator drops now and then); resetting the objects twice is
    /// harmless. A refusal by the launcher is not retried.
    pub async fn objects(&self) -> Result<(), Error> {
        let body = json!({"name": "reset_sim", "arguments": {"kind": "object"}});
        let send = || self.http.post(&self.url).json(&body).send();
        let response = match send().await {
            Ok(response) => response,
            Err(e) => {
                self.retries.fetch_add(1, Ordering::SeqCst);
                println!(
                    "reset_sim: {}; retrying once",
                    Error::network("reset_sim", &e)
                );
                tokio::time::sleep(Duration::from_secs(2)).await;
                send()
                    .await
                    .map_err(|e| Error::network("reset_sim (retried once)", &e))?
            }
        };
        let reply: Value = response
            .json()
            .await
            .map_err(|_| Error::new("reset_sim: no JSON"))?;
        if reply["ok"] != true {
            return Err(Error::new("reset_sim: the launcher refused"));
        }
        Ok(())
    }
}

/// Rest pose of each arm, from the runtime's own `home` skill.
fn rest(arm: Arm) -> Result<[f64; 3], Error> {
    let plan = skill::home(arm)?;
    plan.steps()
        .iter()
        .find_map(|s| match s.action {
            Action::Move { pos, .. } => Some(pos),
            _ => None,
        })
        .ok_or_else(|| Error::new("home has no move"))
}

/// Open both grippers (dropping anything carried) and bring both arms to rest,
/// then reset the objects. An arm already within 1 cm of rest is not moved.
pub async fn prepare<R: Robot>(robot: &R, reset: &SceneReset) -> Result<(), Error> {
    for arm in [Arm::Left, Arm::Right] {
        run_plan(robot, &skill::gripper(arm, false)?, arm).await?;
        let now = tcp(&robot.state().await?, arm)?;
        if super::metrics::dist_mm(now, rest(arm)?) > 10.0 {
            run_plan(robot, &skill::home(arm)?, arm).await?;
        }
    }
    reset.objects().await?;
    // Let the props settle before the start snapshot.
    tokio::time::sleep(Duration::from_secs(1)).await;
    Ok(())
}

/// Give the arms back to the launcher after a run on another driver (DDS), which must have stopped
/// commanding: grippers open and both arms home through `robot` (the launcher's own driver, whose move_ee
/// then keeps holding them), objects reset. Unlike [`prepare`], an arm already at rest is moved too: the
/// launcher only holds an arm it has moved itself.
pub async fn hand_back<R: Robot>(robot: &R, reset: &SceneReset) -> Result<(), Error> {
    for arm in [Arm::Left, Arm::Right] {
        run_plan(robot, &skill::gripper(arm, false)?, arm).await?;
        run_plan(robot, &skill::home(arm)?, arm).await?;
    }
    reset.objects().await
}

async fn run_plan<R: Robot>(robot: &R, plan: &skill::Plan, arm: Arm) -> Result<(), Error> {
    for step in plan.steps() {
        let id = match step.action {
            Action::Grip { arm, close } => robot.grip(arm, close).await?,
            Action::Move {
                arm,
                pos,
                quat_xyzw,
            } => robot.move_ee(arm, pos, quat_xyzw).await?,
            Action::Drive {
                forward_m,
                turn_rad,
            } => robot.drive(forward_m, turn_rad).await?,
            _ => return Err(Error::new("home has only motions, grips and drives")),
        };
        let mut g = robot.goal(&id, Duration::from_secs(30)).await?;
        while !g.is_final() {
            g = robot.goal(&id, Duration::from_secs(30)).await?;
        }
        if g.status != "succeeded" {
            return Err(Error::new(format!(
                "{} {}: {}",
                plan.kind(),
                arm.name(),
                g.status
            )));
        }
    }
    Ok(())
}

/// TCP position of one arm from `Robot::state`.
pub fn tcp(state: &Value, arm: Arm) -> Result<[f64; 3], Error> {
    serde_json::from_value(state[arm.name()]["pos"].clone())
        .map_err(|_| Error::new("state has no TCP position"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_reset_client_is_loopback_only() {
        assert!(SceneReset::new("http://127.0.0.1:18091").is_ok());
        assert!(SceneReset::new("http://10.1.1.36:8090").is_err());
        assert!(SceneReset::new("https://localhost:8090").is_err());
    }

    #[test]
    fn rest_poses_come_from_the_home_skill() {
        assert_eq!(rest(Arm::Left).unwrap(), [0.42, 0.15, 0.87]);
        assert_eq!(rest(Arm::Right).unwrap(), [0.42, -0.15, 0.87]);
    }
}
