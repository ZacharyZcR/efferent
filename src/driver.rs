//! Generic robot driver contract (Contract v1).
//!
//! Decouples the core runtime (`Runner`, `Session`, conformance tests) from
//! robot-specific types (`Arm`, `Camera`, `move_ee`, `grip`, `drive`):
//! - [`Driver::capabilities`] declares supported commands (`resumable`),
//!   read-only observations, and optional conformance [`ProbeSpec`] calls.
//! - [`Driver::start`] launches an asynchronous command and returns an opaque
//!   goal ID; [`Driver::goal`], [`Driver::cancel_goal`] and [`Driver::alive`]
//!   form the goal lifecycle.
//! - [`Driver::observe`] handles read-only queries (`state`, `find`, `image`,
//!   `snap`); [`Driver::locate`] handles vision triangulation over snapshots
//!   without pushing images through JSON.

use std::future::Future;
use std::sync::Arc;
use std::time::Duration;

use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

use crate::Error;
use crate::robot::{Arm, Camera, GoalState, Robot};
use crate::vision::Snapshot;

/// Read-only payload returned by [`Driver::observe`].
#[derive(Clone, Debug)]
pub enum Observation {
    Json(Value),
    Bytes(Vec<u8>),
    Snapshot(Snapshot),
}

impl Observation {
    pub fn into_json(self) -> Result<Value, Error> {
        match self {
            Observation::Json(v) => Ok(v),
            _ => Err(Error::new("observe: expected JSON payload")),
        }
    }

    pub fn into_bytes(self) -> Result<Vec<u8>, Error> {
        match self {
            Observation::Bytes(b) => Ok(b),
            _ => Err(Error::new("observe: expected binary payload")),
        }
    }

    pub fn into_snapshot(self) -> Result<Snapshot, Error> {
        match self {
            Observation::Snapshot(s) => Ok(s),
            _ => Err(Error::new("observe: expected camera snapshot")),
        }
    }
}

/// One motion command supported by a [`Driver`].
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct CommandSpec {
    pub name: String,
    /// Whether an interrupted goal of this command may be resumed from the
    /// interrupted step (false for relative motions such as `drive`).
    pub resumable: bool,
}

/// One `(command, args)` call declared by a driver for conformance probing.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ProbeCall {
    pub command: String,
    pub args: Value,
}

/// Safe conformance-test motions declared by a driver in its own workspace.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ProbeSpec {
    /// A safe motion that runs long enough to be cancelled mid-flight.
    pub start: ProbeCall,
    /// A motion that must be refused while `start` is active (and vice versa).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub conflict: Option<ProbeCall>,
    /// A motion that can run concurrently with `start` and must remain
    /// `executing` when `start` is cancelled by ID.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub independent: Option<ProbeCall>,
    /// Whether stopping `conflict` enters a braking window that continues to
    /// refuse conflicting starts until braking finishes.
    #[serde(default)]
    pub brakes: bool,
}

/// Static description of what a [`Driver`] supports.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Capabilities {
    pub driver: String,
    pub robot: String,
    pub commands: Vec<CommandSpec>,
    pub observations: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub probe: Option<ProbeSpec>,
}

impl Capabilities {
    pub fn command(&self, name: &str) -> Option<&CommandSpec> {
        self.commands.iter().find(|c| c.name == name)
    }

    pub fn supports_command(&self, name: &str) -> bool {
        self.command(name).is_some()
    }

    pub fn supports_observation(&self, what: &str) -> bool {
        self.observations.iter().any(|o| o == what)
    }

    /// Standard capability set for G1-D backends (`move_ee`, `grip`, `drive`).
    pub fn g1d(driver: impl Into<String>, observations: Vec<String>, brakes: bool) -> Self {
        Self {
            driver: driver.into(),
            robot: "g1d".into(),
            commands: vec![
                CommandSpec {
                    name: "move_ee".into(),
                    resumable: true,
                },
                CommandSpec {
                    name: "grip".into(),
                    resumable: true,
                },
                CommandSpec {
                    name: "drive".into(),
                    resumable: false,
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
            }),
        }
    }
}

/// Generic backend driver contract.
pub trait Driver: Send + Sync + 'static {
    fn capabilities(&self) -> &Capabilities;

    /// Start one asynchronous command; returns an opaque goal ID immediately.
    fn start(
        &self,
        command: &str,
        args: Value,
    ) -> impl Future<Output = Result<String, Error>> + Send;

    /// Poll a goal by ID, blocking up to `wait` for it to become final.
    fn goal(
        &self,
        id: &str,
        wait: Duration,
    ) -> impl Future<Output = Result<GoalState, Error>> + Send;

    /// Cancel one goal; must return `Ok(final_status)` only after hold/brake
    /// is confirmed.
    fn cancel_goal(&self, id: &str) -> impl Future<Output = Result<String, Error>> + Send;

    /// Read-only observation query (`state`, `find`, `image`, `snap`).
    fn observe(
        &self,
        what: &str,
        args: Value,
    ) -> impl Future<Output = Result<Observation, Error>> + Send;

    /// Whether the robot or simulator is still responsive.
    fn alive(&self) -> impl Future<Output = Result<(), Error>> + Send;

    /// Locate `object` from previously captured camera snapshots (overridden
    /// by vision wrappers such as `Seeing`, which also declare `"locate"` in
    /// `capabilities().observations`).
    fn locate(
        &self,
        object: &str,
        snaps: &[Snapshot],
    ) -> impl Future<Output = Result<[f64; 3], Error>> + Send {
        let _ = (object, snaps);
        async {
            Err(Error::new(
                "unsupported: this driver cannot locate objects in camera frames",
            ))
        }
    }
}

/// Thin transitional adapter exposing any legacy [`Robot`] as a [`Driver`].
/// Removed once all backends implement [`Driver`] directly.
pub struct LegacyRobotAdapter<R> {
    robot: Arc<R>,
    caps: Capabilities,
}

impl<R: Robot> LegacyRobotAdapter<R> {
    pub fn new(robot: Arc<R>, caps: Capabilities) -> Self {
        Self { robot, caps }
    }

    pub fn g1d(robot: Arc<R>, driver: impl Into<String>, brakes: bool) -> Self {
        let mut observations = vec!["state".into(), "find".into()];
        if robot.sees() {
            observations.push("image".into());
            observations.push("snap".into());
            observations.push("locate".into());
        }
        Self {
            robot,
            caps: Capabilities::g1d(driver, observations, brakes),
        }
    }

    pub fn inner(&self) -> &Arc<R> {
        &self.robot
    }
}

fn parse_field<T: serde::de::DeserializeOwned>(
    args: &Value,
    cmd: &str,
    field: &str,
) -> Result<T, Error> {
    let val = args
        .get(field)
        .ok_or_else(|| Error::new(format!("{cmd}: missing field `{field}`")))?;
    serde_json::from_value(val.clone())
        .map_err(|_| Error::new(format!("{cmd}: invalid field `{field}`")))
}

impl<R: Robot> Driver for LegacyRobotAdapter<R> {
    fn capabilities(&self) -> &Capabilities {
        &self.caps
    }

    async fn start(&self, command: &str, args: Value) -> Result<String, Error> {
        if !self.caps.supports_command(command) {
            return Err(Error::new(format!("unsupported command: {command}")));
        }
        match command {
            "move_ee" => {
                let arm: Arm = parse_field(&args, command, "arm")?;
                let pos: [f64; 3] = parse_field(&args, command, "pos")?;
                let quat: [f64; 4] = parse_field(&args, command, "quat_xyzw")?;
                self.robot.move_ee(arm, pos, quat).await
            }
            "grip" => {
                let arm: Arm = parse_field(&args, command, "arm")?;
                let close: bool = parse_field(&args, command, "close")?;
                self.robot.grip(arm, close).await
            }
            "drive" => {
                let forward_m: f64 = parse_field(&args, command, "forward_m")?;
                let turn_rad: f64 = parse_field(&args, command, "turn_rad")?;
                self.robot.drive(forward_m, turn_rad).await
            }
            other => Err(Error::new(format!("unsupported command: {other}"))),
        }
    }

    async fn goal(&self, id: &str, wait: Duration) -> Result<GoalState, Error> {
        self.robot.goal(id, wait).await
    }

    async fn cancel_goal(&self, id: &str) -> Result<String, Error> {
        self.robot.cancel_goal(id).await
    }

    async fn observe(&self, what: &str, args: Value) -> Result<Observation, Error> {
        match what {
            "state" => Ok(Observation::Json(self.robot.state().await?)),
            "find" => {
                let query: String = parse_field(&args, "find", "query")?;
                let objs = self.robot.find(&query).await?;
                Ok(Observation::Json(serde_json::to_value(objs).map_err(
                    |e| Error::new(format!("find: serialize objects: {e}")),
                )?))
            }
            "image" => {
                let camera: Camera = parse_field(&args, "image", "camera")?;
                Ok(Observation::Bytes(self.robot.image(camera).await?))
            }
            "snap" => {
                let camera: Camera = parse_field(&args, "snap", "camera")?;
                Ok(Observation::Snapshot(self.robot.snap(camera).await?))
            }
            other => Err(Error::new(format!("unsupported observation: {other}"))),
        }
    }

    async fn alive(&self) -> Result<(), Error> {
        self.robot.alive().await
    }

    async fn locate(&self, object: &str, snaps: &[Snapshot]) -> Result<[f64; 3], Error> {
        self.robot.locate(object, snaps).await
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::{Clock, Faults, SimRobot, supermarket_objects};

    #[test]
    fn capabilities_lookup_and_json_round_trip() {
        let caps = Capabilities::g1d("sim", vec!["state".into(), "find".into()], true);
        assert!(caps.supports_command("move_ee"));
        assert!(caps.command("move_ee").unwrap().resumable);
        assert!(caps.command("grip").unwrap().resumable);
        assert!(!caps.command("drive").unwrap().resumable);
        assert!(!caps.supports_command("move_j"));
        assert!(caps.supports_observation("state"));
        assert!(!caps.supports_observation("locate"));

        let raw = serde_json::to_string(&caps).unwrap();
        let back: Capabilities = serde_json::from_str(&raw).unwrap();
        assert_eq!(back, caps);

        // Minimal single-arm UR capabilities without conflict/independent probes.
        let ur = Capabilities {
            driver: "ur-rtde".into(),
            robot: "ur-e-series".into(),
            commands: vec![CommandSpec {
                name: "move_ee".into(),
                resumable: true,
            }],
            observations: vec!["state".into()],
            probe: Some(ProbeSpec {
                start: ProbeCall {
                    command: "move_ee".into(),
                    args: json!({"pos": [-0.25, -0.43, 0.22], "quat_xyzw": [0.0, 1.0, 0.0, 0.0]}),
                },
                conflict: None,
                independent: None,
                brakes: false,
            }),
        };
        let ur_back: Capabilities =
            serde_json::from_str(&serde_json::to_string(&ur).unwrap()).unwrap();
        assert_eq!(ur_back, ur);
        assert!(!ur_back.supports_command("grip"));
        assert!(!ur_back.supports_command("drive"));
    }

    #[tokio::test]
    async fn legacy_adapter_dispatches_and_fails_closed_on_bad_calls() {
        let sim = Arc::new(SimRobot::with_clock(Clock::manual(), supermarket_objects()));
        let drv = LegacyRobotAdapter::g1d(sim.clone(), "sim", true);

        drv.alive().await.unwrap();

        // Observations: state & find succeed; unsupported fails closed.
        let st = drv
            .observe("state", json!({}))
            .await
            .unwrap()
            .into_json()
            .unwrap();
        assert!(st["left"]["pos"].is_array());
        let found = drv
            .observe("find", json!({"query": "apple"}))
            .await
            .unwrap()
            .into_json()
            .unwrap();
        assert_eq!(found.as_array().unwrap().len(), 1);
        assert!(drv.observe("unknown", json!({})).await.is_err());
        assert!(drv.locate("apple", &[]).await.is_err());

        // Unsupported command and malformed args fail closed.
        assert!(drv.start("move_j", json!({})).await.is_err());
        assert!(
            drv.start(
                "move_ee",
                json!({"arm": "middle", "pos": [0.4, 0.15, 0.78], "quat_xyzw": [0.0, 0.0, 0.0, 1.0]})
            )
            .await
            .is_err()
        );
        assert!(drv.start("drive", json!({"forward_m": 0.1})).await.is_err());

        // Valid start -> executing -> cancel_goal -> canceled.
        let id = drv
            .start(
                "move_ee",
                json!({
                    "arm": "left",
                    "pos": [0.40, 0.15, 0.78],
                    "quat_xyzw": [0.0, 0.5736, 0.0, 0.8192],
                }),
            )
            .await
            .unwrap();
        sim.advance(Duration::from_millis(200));
        assert_eq!(
            drv.goal(&id, Duration::ZERO).await.unwrap().status,
            "executing"
        );
        assert_eq!(drv.cancel_goal(&id).await.unwrap(), "canceled");
        assert_eq!(
            drv.goal(&id, Duration::ZERO).await.unwrap().status,
            "canceled"
        );

        // Grip and drive work through start() and respect SimRobot braking.
        let gid = drv
            .start("grip", json!({"arm": "left", "close": false}))
            .await
            .unwrap();
        sim.advance(Duration::from_secs(2));
        assert_eq!(
            drv.goal(&gid, Duration::ZERO).await.unwrap().status,
            "succeeded"
        );

        let did = drv
            .start("drive", json!({"forward_m": -0.2, "turn_rad": 0.0}))
            .await
            .unwrap();
        sim.advance(Duration::from_millis(300));
        assert_eq!(drv.cancel_goal(&did).await.unwrap(), "canceled");
        assert!(
            drv.start(
                "move_ee",
                json!({
                    "arm": "left",
                    "pos": [0.40, 0.15, 0.78],
                    "quat_xyzw": [0.0, 0.5736, 0.0, 0.8192],
                }),
            )
            .await
            .is_err()
        );

        // Lost robot propagates through alive().
        sim.set_faults(Faults {
            lost: true,
            ..Default::default()
        });
        assert!(drv.alive().await.is_err());
    }
}
