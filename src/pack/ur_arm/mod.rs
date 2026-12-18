//! Single-arm Universal Robots e-Series manipulation pack (`--pack ur`), for `tools/drivers/ur_rtde_driver.py`.

pub mod eval;
pub mod skills;
pub mod tools;

use serde_json::Value;

use crate::Error;
use crate::driver::{Capabilities, Driver};
use crate::pack::{Pack, ToolCall};
use crate::skill::Plan;

const SYSTEM: &str = include_str!("system.md");

/// UR single-arm pack: absolute, relative and joint-space moves, home, state and an optional gripper.
#[derive(Clone, Copy, Debug, Default)]
pub struct UrArm {
    gripper: bool,
}

impl UrArm {
    pub fn for_driver(caps: &Capabilities) -> Self {
        Self {
            gripper: caps.supports_command("grip"),
        }
    }
}

impl Pack for UrArm {
    type Call = tools::Call;

    fn check_driver(&self, caps: &Capabilities) -> Result<(), Error> {
        for cmd in ["move_ee", "move_j"] {
            if !caps.supports_command(cmd) {
                return Err(Error::new(format!(
                    "ur_arm pack requires command `{cmd}`, but driver `{}` does not declare it",
                    caps.driver
                )));
            }
        }
        if !caps.supports_observation("state") {
            return Err(Error::new(format!(
                "ur_arm pack requires observation `state`, but driver `{}` does not declare it",
                caps.driver
            )));
        }
        Ok(())
    }

    fn system_prompt(&self) -> &'static str {
        SYSTEM
    }

    fn tools(&self) -> Value {
        tools::tools(self.gripper)
    }

    fn resume_description(&self) -> &'static str {
        tools::RESUME
    }

    fn hold_description(&self) -> &'static str {
        tools::HOLD
    }

    fn parse_call(&self, name: &str, args: Value) -> Result<ToolCall<Self::Call>, String> {
        if name == "grip" && !self.gripper {
            return Err("grip: driver has no gripper".into());
        }
        tools::parse_call(name, args)
    }

    async fn read<D: Driver>(&self, driver: &D, call: Self::Call, _: &mut Vec<Value>) -> String {
        tools::read(driver, call).await
    }

    async fn plan<D: Driver>(&self, driver: &D, call: Self::Call) -> Result<Plan, Error> {
        tools::plan(driver, call).await
    }
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use serde_json::json;

    use super::*;
    use crate::driver::{CommandSpec, Observation};
    use crate::robot::GoalState;
    use crate::robot::g1d_capabilities;

    fn caps(commands: &[&str]) -> Capabilities {
        Capabilities {
            driver: "ur-rtde".into(),
            robot: "ur-e-series".into(),
            commands: commands
                .iter()
                .map(|&name| CommandSpec {
                    name: name.into(),
                    resumable: true,
                    result_key: None,
                })
                .collect(),
            observations: vec!["state".into()],
            probe: None,
            one_hand_contact_at_a_time: false,
        }
    }

    #[test]
    fn check_driver_accepts_ur_and_rejects_g1d_and_linear_only_drivers() {
        let pack = UrArm::default();
        assert!(pack.check_driver(&caps(&["move_ee", "move_j"])).is_ok());
        let err = pack
            .check_driver(&caps(&["move_ee"]))
            .unwrap_err()
            .to_string();
        assert!(err.contains("requires command `move_j`"), "{err}");
        let g1d = g1d_capabilities("sim", vec!["state".into(), "find".into()], true);
        assert!(pack.check_driver(&g1d).is_err());
        let mut blind = caps(&["move_ee", "move_j"]);
        blind.observations.clear();
        let err = pack.check_driver(&blind).unwrap_err().to_string();
        assert!(err.contains("observation `state`"), "{err}");
    }

    #[tokio::test(flavor = "current_thread")]
    async fn grip_requires_a_declared_peripheral_and_plans_one_motion() {
        let mut robot = ur_at([-0.4, -0.2, 0.3]);
        let bare = UrArm::for_driver(robot.capabilities());
        bare.check_driver(robot.capabilities()).unwrap();
        let has_grip = |pack: &UrArm| {
            crate::pack::tools(pack)
                .as_array()
                .unwrap()
                .iter()
                .any(|t| t["function"]["name"] == "grip")
        };
        assert!(!has_grip(&bare));
        let grip = tools::Call::Grip {
            action: tools::GripAction::Open,
        };
        assert!(bare.plan(&robot, grip).await.is_err());
        assert!(bare.parse_call("grip", json!({"action":"open"})).is_err());

        robot.caps = caps(&["move_ee", "move_j", "grip"]);
        let pack = UrArm::for_driver(robot.capabilities());
        pack.check_driver(robot.capabilities()).unwrap();
        assert!(has_grip(&pack));
        for args in [
            json!({}),
            json!(["open"]),
            json!({"action":true}),
            json!({"action":"release"}),
            json!({"action":{"open":null}}),
            json!({"action":"close","arm":"left"}),
        ] {
            assert!(pack.parse_call("grip", args).is_err());
        }
        for action in ["open", "close"] {
            let args = json!({"action": action});
            let ToolCall::Motion(call) = pack.parse_call("grip", args.clone()).unwrap() else {
                panic!("grip needs motion approval");
            };
            let plan = pack.plan(&robot, call).await.unwrap();
            assert_eq!(plan.steps().len(), 1);
            assert_eq!(plan.steps()[0].command_call(), Some(("grip", args)));
        }
    }

    /// A UR driver that only answers `state`; nothing here may start a motion.
    struct StateOnly {
        caps: Capabilities,
        state: Value,
    }

    impl Driver for StateOnly {
        fn capabilities(&self) -> &Capabilities {
            &self.caps
        }
        async fn start(&self, command: &str, _: Value) -> Result<String, Error> {
            panic!("planning must not start {command}")
        }
        async fn goal(&self, id: &str, _: Duration) -> Result<GoalState, Error> {
            Err(Error::new(format!("unknown goal {id}")))
        }
        async fn cancel_goal(&self, id: &str) -> Result<String, Error> {
            Err(Error::new(format!("unknown goal {id}")))
        }
        async fn observe(&self, what: &str, _: Value) -> Result<Observation, Error> {
            match what {
                "state" => Ok(Observation::Json(self.state.clone())),
                _ => Err(Error::new(format!("unsupported observation: {what}"))),
            }
        }
        async fn alive(&self) -> Result<(), Error> {
            Ok(())
        }
    }

    fn ur_at(pos: [f64; 3]) -> StateOnly {
        StateOnly {
            caps: caps(&["move_ee", "move_j"]),
            state: json!({"tcp": {"pos": pos, "quat_xyzw": [1.0, 0.0, 0.0, 0.0]}, "q": vec![0.0; 6]}),
        }
    }

    #[tokio::test(flavor = "current_thread")]
    async fn move_rel_plans_from_the_measured_tcp_and_fails_closed() {
        let pack = UrArm::default();
        let plan = pack
            .plan(
                &ur_at([-0.4, -0.2, 0.3]),
                tools::Call::MoveRel {
                    offset: [0.1, 0.0, 0.0],
                },
            )
            .await
            .unwrap();
        let (cmd, args) = plan.steps()[0].command_call().unwrap();
        assert_eq!(cmd, "move_ee");
        assert_eq!(args["pos"], json!([-0.3, -0.2, 0.3]));
        assert_eq!(args["quat_xyzw"], json!([1.0, 0.0, 0.0, 0.0]));

        // out of reach after the offset: refused before anything moves
        let err = pack
            .plan(
                &ur_at([-0.7, -0.2, 0.3]),
                tools::Call::MoveRel {
                    offset: [-0.1, 0.0, 0.0],
                },
            )
            .await
            .unwrap_err()
            .to_string();
        assert!(err.contains("reach"), "{err}");

        // a state without a TCP pose: refused
        let no_tcp = StateOnly {
            caps: caps(&["move_ee", "move_j"]),
            state: json!({"q": vec![0.0; 6]}),
        };
        let err = pack
            .plan(
                &no_tcp,
                tools::Call::MoveRel {
                    offset: [0.0, 0.0, 0.05],
                },
            )
            .await
            .unwrap_err()
            .to_string();
        assert!(err.contains("no TCP pose"), "{err}");
    }

    #[tokio::test(flavor = "current_thread")]
    async fn absolute_moves_are_checked_without_reading_the_robot() {
        let robot = ur_at([-0.4, -0.2, 0.3]);
        let far = tools::Call::MoveEe {
            pos: [0.0, -0.9, 0.3],
            quat_xyzw: [1.0, 0.0, 0.0, 0.0],
        };
        let pack = UrArm::default();
        assert!(pack.plan(&robot, far).await.is_err());
        let plan = pack.plan(&robot, tools::Call::Home {}).await.unwrap();
        assert_eq!(plan.steps()[0].command_name(), Some("move_j"));
    }
}
