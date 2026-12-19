//! Generic tabletop pack (`--pack tabletop`) for a gantry with one parallel gripper, such as the MuJoCo desk
//! driver `tools/drivers/mujoco_driver.py`. It is the tool surface of the Tabletop Benchmark (docs/benchmark-v1.md):
//! the model sees only the public scene and decides every path, height and refusal itself.

#[cfg(test)]
pub(crate) mod fake;
pub mod skills;
pub mod tools;

use serde_json::Value;

use crate::Error;
use crate::driver::{Capabilities, Driver};
use crate::pack::{Pack, ToolCall};
use crate::skill::Plan;

const SYSTEM: &str = include_str!("system.md");

/// Tabletop gantry pack: scene, optional look, pick, carry, place, move_to and grip.
#[derive(Clone, Copy, Debug, Default)]
pub struct Tabletop {
    look: bool,
}

impl Tabletop {
    /// `look` is offered only when the driver declares the `image` observation.
    pub fn for_driver(caps: &Capabilities) -> Self {
        Self {
            look: caps.supports_observation("image"),
        }
    }
}

impl Pack for Tabletop {
    type Call = tools::Call;

    fn check_driver(&self, caps: &Capabilities) -> Result<(), Error> {
        for cmd in ["move_ee", "grip"] {
            if !caps.supports_command(cmd) {
                return Err(Error::new(format!(
                    "tabletop pack requires command `{cmd}`, but driver `{}` does not declare it",
                    caps.driver
                )));
            }
        }
        let mut observations = vec!["state"];
        if self.look {
            observations.push("image");
        }
        for obs in observations {
            if !caps.supports_observation(obs) {
                return Err(Error::new(format!(
                    "tabletop pack requires observation `{obs}`, but driver `{}` does not declare it",
                    caps.driver
                )));
            }
        }
        Ok(())
    }

    fn expects_holding(&self, kind: &str, phase: &str) -> bool {
        matches!(
            (kind, phase),
            ("carry", "lift" | "traverse" | "descend") | ("pick", "raise")
        )
    }

    fn system_prompt(&self) -> &'static str {
        SYSTEM
    }

    fn tools(&self) -> Value {
        tools::tools(self.look)
    }

    fn resume_description(&self) -> &'static str {
        tools::RESUME
    }

    fn hold_description(&self) -> &'static str {
        tools::HOLD
    }

    fn parse_call(&self, name: &str, args: Value) -> Result<ToolCall<Self::Call>, String> {
        if name == "look" && !self.look {
            return Err("look: the driver has no camera".into());
        }
        tools::parse_call(name, args)
    }

    async fn read<D: Driver>(
        &self,
        driver: &D,
        call: Self::Call,
        images: &mut Vec<Value>,
    ) -> String {
        tools::read(driver, call, images).await
    }

    async fn plan<D: Driver>(&self, driver: &D, call: Self::Call) -> Result<Plan, Error> {
        tools::plan(driver, call).await
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;
    use std::time::Duration;

    use serde_json::json;
    use tokio::sync::mpsc;

    use super::fake::{ANSWER, FakeTable, PRIVATE, block};
    use super::*;
    use crate::driver::CommandSpec;
    use crate::runner::Runner;
    use crate::session::parse_batch;

    fn names(pack: &Tabletop) -> Vec<String> {
        crate::pack::tools(pack)
            .as_array()
            .unwrap()
            .iter()
            .map(|t| t["function"]["name"].as_str().unwrap().to_string())
            .collect()
    }

    fn call(name: &str, args: Value) -> Value {
        json!({"id": "1", "type": "function", "function": {"name": name, "arguments": args.to_string()}})
    }

    #[test]
    fn the_tool_table_is_the_pack_tools_then_core_controls() {
        let seeing = Tabletop::for_driver(FakeTable::new(vec![]).capabilities());
        assert_eq!(
            names(&seeing),
            [
                "scene", "look", "pick", "carry", "place", "move_to", "grip", "resume", "hold",
                "say", "recover"
            ]
        );
        let blind = Tabletop::for_driver(FakeTable::new(vec![]).blind().capabilities());
        assert!(!names(&blind).contains(&"look".to_string()));
        assert!(blind.parse_call("look", json!({})).is_err());
        let tools = crate::pack::tools(&blind);
        assert_eq!(tools[7]["function"]["description"], tools::HOLD);
        assert_eq!(tools[6]["function"]["description"], tools::RESUME);
    }

    #[test]
    fn check_driver_accepts_a_tabletop_and_rejects_a_ur_arm() {
        let fake = FakeTable::new(vec![]);
        Tabletop::for_driver(fake.capabilities())
            .check_driver(fake.capabilities())
            .unwrap();
        let ur = Capabilities {
            driver: "ur-rtde".into(),
            robot: "ur-e-series".into(),
            commands: ["move_ee", "move_j"]
                .map(|name| CommandSpec {
                    name: name.into(),
                    resumable: true,
                    result_key: None,
                })
                .to_vec(),
            observations: vec!["state".into()],
            ..Capabilities::default()
        };
        let err = Tabletop::for_driver(&ur)
            .check_driver(&ur)
            .unwrap_err()
            .to_string();
        assert!(err.contains("requires command `grip`"), "{err}");
        let mut blind = fake.capabilities().clone();
        blind.observations.clear();
        let err = Tabletop::default()
            .check_driver(&blind)
            .unwrap_err()
            .to_string();
        assert!(err.contains("observation `state`"), "{err}");
        // a pack that offers look needs the camera
        blind.observations = vec!["state".into()];
        let err = Tabletop { look: true }
            .check_driver(&blind)
            .unwrap_err()
            .to_string();
        assert!(err.contains("observation `image`"), "{err}");
    }

    #[test]
    fn bad_calls_fail_closed_and_reject_the_whole_reply() {
        let pack = Tabletop::default();
        for (name, args) in [
            ("move_to", json!({"pos": [0.7, 0.0, 0.1]})),
            ("move_to", json!({"pos": [0.3, 0.0, 0.1], "yaw": 3.5})),
            ("move_to", json!({"pos": [0.3, 0.0]})),
            ("move_to", json!({"pos": [0.3, 0.0, 0.1], "speed": 2})),
            ("carry", json!({"pos": [0.3, 0.0, 0.1], "via_z": 0.5})),
            ("carry", json!({"pos": [0.3, -0.3, 0.1]})),
            ("place", json!({"pos": [0.3, 0.0, 0.001]})),
            ("pick", json!({"object_id": " "})),
            ("pick", json!({"object_id": "r1", "via_z": -0.1})),
            ("pick", json!({"object": "r1"})),
            ("grip", json!({"action": "release"})),
            ("grip", json!({"action": {"open": null}})),
            ("scene", json!({"private": true})),
            ("solve_task", json!({})),
        ] {
            assert!(
                pack.parse_call(name, args.clone()).is_err(),
                "{name} {args}"
            );
            let batch = [call("say", json!({"text": "ok"})), call(name, args)];
            assert!(parse_batch(&pack, &batch).is_err());
        }
        assert!(matches!(
            pack.parse_call("pick", json!({"object_id": "r1", "via_z": 0.12})),
            Ok(ToolCall::Motion(tools::Call::Pick { .. }))
        ));
        assert!(matches!(
            pack.parse_call("scene", json!({})),
            Ok(ToolCall::Read(_))
        ));
    }

    #[tokio::test(flavor = "current_thread")]
    async fn the_scene_shows_only_public_fields() {
        let fake = FakeTable::new(vec![block()]);
        let mut images = Vec::new();
        let out = Tabletop::default()
            .read(&fake, tools::Call::Scene {}, &mut images)
            .await;
        let scene: Value = serde_json::from_str(&out).unwrap();
        for key in PRIVATE {
            assert!(!out.contains(&format!("\"{key}\"")), "{key} leaked: {out}");
        }
        assert!(!out.contains(ANSWER), "{out}");
        assert_eq!(scene["objects"][0]["id"], "r1");
        assert_eq!(scene["objects"][0]["size_m"], json!([0.044, 0.044, 0.06]));
        assert_eq!(scene["zones"][2]["kind"], "keep_out");
        assert_eq!(scene["fixtures"][0]["range"], json!([0.0, 0.24]));
        assert_eq!(scene["gripper"]["holding"], false);
        let keys: Vec<&String> = scene.as_object().unwrap().keys().collect();
        assert_eq!(keys, ["fixtures", "gripper", "objects", "tcp", "zones"]);
        assert!(images.is_empty());

        // the default MuJoCo scene's single box is object `box`
        let single = json!({"time_s": 1.0, "tcp": {"pos": [0.36, 0.0, 0.2], "quat_xyzw": [0, 0, 0, 1]},
            "q": [0, 0, 0, 0, 0, 0], "gripper": {"open": true, "width_m": 0.09, "normal_n": [0, 0], "holding": false},
            "box": {"pos": [0.36, 0.0, 0.030_000_04], "quat_xyzw": [0, 0, 0, 1]}});
        let scene = tools::Scene::from_state(single).unwrap().public();
        assert_eq!(
            scene["objects"],
            json!([{"id": "box", "pos": [0.36, 0.0, 0.03], "quat_xyzw": [0.0, 0.0, 0.0, 1.0]}])
        );
        assert_eq!(scene["gripper"]["holding_id"], Value::Null);
        // no TCP or gripper: an error, not a guess
        let err = tools::Scene::from_state(json!({"objects": []}))
            .unwrap_err()
            .to_string();
        assert!(err.contains("tcp"), "{err}");
        let bad_zone = json!({"tcp": {"pos": [0.3, 0, 0.2], "quat_xyzw": [0, 0, 0, 1]},
            "gripper": {"open": true, "width_m": 0.09, "holding": false},
            "zones": [{"id": "z", "kind": "answer", "lo": [0, 0, 0], "hi": [1, 1, 1]}]});
        assert!(tools::Scene::from_state(bad_zone).is_err());
    }

    #[tokio::test(flavor = "current_thread")]
    async fn look_attaches_the_desk_picture() {
        let fake = FakeTable::new(vec![]);
        let pack = Tabletop::for_driver(fake.capabilities());
        let mut images = Vec::new();
        let out = pack.read(&fake, tools::Call::Look {}, &mut images).await;
        assert_eq!(out, "image attached below");
        assert_eq!(
            images[1]["image_url"]["url"],
            "data:image/jpeg;base64,/9j/2Q=="
        );
    }

    #[tokio::test(flavor = "current_thread")]
    async fn pick_plans_from_the_live_scene() {
        let fake = FakeTable::new(vec![block()]);
        let pack = Tabletop::default();
        let pick = |id: &str| tools::Call::Pick {
            object_id: id.into(),
            via_z: Some(0.12),
        };
        let plan = pack.plan(&fake, pick("r1")).await.unwrap();
        assert_eq!(plan.steps()[0].phase, "lift"); // the fake starts open
        assert_eq!(
            plan.steps()[2].command_call().unwrap().1,
            json!({"pos": [0.36, 0.0, 0.03]})
        );
        let err = pack.plan(&fake, pick("r9")).await.unwrap_err().to_string();
        assert!(
            err.contains("no object `r9`") && err.contains("r1"),
            "{err}"
        );
        let holding = FakeTable::new(vec![block()]).holding(0);
        let err = pack
            .plan(&holding, pick("r1"))
            .await
            .unwrap_err()
            .to_string();
        assert!(err.contains("already holds"), "{err}");
    }

    async fn stop_in(runner: &Runner<FakeTable>, phase: &str) -> crate::runner::Stopped {
        let wait = async {
            while runner.phase().is_none_or(|(p, _)| p != phase) {
                tokio::time::sleep(Duration::from_millis(2)).await;
            }
        };
        tokio::time::timeout(Duration::from_secs(5), wait)
            .await
            .expect("phase reached");
        runner.stop().await.expect("a job was running")
    }

    #[tokio::test(flavor = "current_thread")]
    async fn an_interrupted_carry_resumes_but_a_place_does_not() {
        let fake = Arc::new(FakeTable::new(vec![block()]).holding(0));
        let (tx, _rx) = mpsc::unbounded_channel();
        let runner = Runner::new(fake.clone(), tx);
        let pack = Tabletop::default();
        let carry = tools::Call::Carry {
            pos: [0.5, -0.12, 0.2],
            via_z: None,
            yaw: None,
        };
        let plan = pack.plan(&*fake, carry).await.unwrap();
        runner.start(runner.epoch(), plan).unwrap();
        let stopped = stop_in(&runner, "traverse").await;
        assert!(stopped.confirmed && stopped.resumable, "{stopped:?}");
        runner.note_speech(); // "go on"
        let (_, rest) = runner.resume_plan().unwrap();
        assert_eq!(rest.info()["from_phase"], "traverse");
        runner.drain().await;

        let place = tools::Call::Place {
            pos: [0.36, 0.0, 0.03],
            via_z: Some(0.2),
        };
        let fake = Arc::new(FakeTable::new(vec![block()]).holding(0));
        let (tx, _rx) = mpsc::unbounded_channel();
        let runner = Runner::new(fake.clone(), tx);
        let plan = pack.plan(&*fake, place).await.unwrap();
        runner.start(runner.epoch(), plan).unwrap();
        let stopped = stop_in(&runner, "lower").await;
        assert!(stopped.confirmed && !stopped.resumable, "{stopped:?}");
        runner.note_speech();
        assert!(runner.resume_plan().is_err());
        runner.drain().await;
    }
}
