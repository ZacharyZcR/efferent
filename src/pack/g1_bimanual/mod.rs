//! Unitree G1 bimanual pack (`--pack g1-bimanual`) for the CPU MuJoCo driver `tools/drivers/g1_mujoco_driver.py`:
//! per-arm pick, carry and place, an in-air handover between the hands, and opening a hinged drawer. Every
//! recipe is a [`Plan`] of single driver goals, so a stop holds both arms between or within any step.
//! Validated in simulation only; see docs/g1-bimanual.md.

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

/// Robots whose arm geometry the recipes' grasp offsets and workspaces were measured on.
const ROBOTS: [&str; 1] = ["unitree-g1-29dof"];

/// Unitree G1 bimanual pack (`--pack g1-bimanual`).
#[derive(Clone, Copy, Debug, Default)]
pub struct G1Bimanual;

impl Pack for G1Bimanual {
    type Call = tools::Call;

    fn check_driver(&self, caps: &Capabilities) -> Result<(), Error> {
        if !ROBOTS.contains(&caps.robot.as_str()) {
            return Err(Error::new(format!(
                "g1_bimanual pack needs a two-arm Unitree G1 driver ({ROBOTS:?}), but driver `{}` drives `{}`",
                caps.driver, caps.robot
            )));
        }
        for cmd in ["move_ee", "grip"] {
            if !caps.supports_command(cmd) {
                return Err(Error::new(format!(
                    "g1_bimanual pack requires command `{cmd}`, but driver `{}` does not declare it",
                    caps.driver
                )));
            }
        }
        if !caps.supports_observation("state") {
            return Err(Error::new(format!(
                "g1_bimanual pack requires observation `state`, but driver `{}` does not declare it",
                caps.driver
            )));
        }
        Ok(())
    }

    fn system_prompt(&self) -> &'static str {
        SYSTEM
    }

    fn tools(&self) -> Value {
        tools::tools()
    }

    fn resume_description(&self) -> &'static str {
        tools::RESUME
    }

    fn hold_description(&self) -> &'static str {
        tools::HOLD
    }

    fn parse_call(&self, name: &str, args: Value) -> Result<ToolCall<Self::Call>, String> {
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

    use super::fake::FakeG1;
    use super::tools::Call;
    use super::*;
    use crate::driver::CommandSpec;
    use crate::robot::Arm;
    use crate::runner::{Event, Outcome, Runner, Stopped};
    use crate::session::parse_batch;

    type Rx = mpsc::UnboundedReceiver<Event>;

    fn bench(fake: FakeG1) -> (Arc<FakeG1>, Runner<FakeG1>, Rx) {
        let fake = Arc::new(fake);
        let (tx, rx) = mpsc::unbounded_channel();
        let runner = Runner::new(fake.clone(), tx);
        (fake, runner, rx)
    }

    async fn run(fake: &FakeG1, runner: &Runner<FakeG1>, rx: &mut Rx, call: Call) -> Outcome {
        let plan = G1Bimanual.plan(fake, call).await.unwrap();
        let job = runner.start(runner.epoch(), plan).unwrap();
        loop {
            let event = tokio::time::timeout(Duration::from_secs(10), rx.recv())
                .await
                .expect("the job ends")
                .unwrap();
            if let Event::Ended { job: j, outcome } = event
                && j == job
            {
                runner.finish(job);
                return outcome;
            }
        }
    }

    async fn done(fake: &FakeG1, runner: &Runner<FakeG1>, rx: &mut Rx, call: Call) {
        let out = run(fake, runner, rx, call).await;
        assert!(matches!(out, Outcome::Done { .. }), "{out:?}");
    }

    async fn stop_in(runner: &Runner<FakeG1>, phase: &str) -> Stopped {
        let wait = async {
            while runner.phase().is_none_or(|(p, _)| p != phase) {
                tokio::time::sleep(Duration::from_millis(1)).await;
            }
        };
        tokio::time::timeout(Duration::from_secs(5), wait)
            .await
            .expect("phase reached");
        runner.stop().await.expect("a job was running")
    }

    fn pick_parcel() -> Call {
        Call::Pick {
            arm: Arm::Left,
            object_id: "parcel".into(),
            via_z: Some(0.14),
        }
    }

    fn handover() -> Call {
        Call::Handover {
            from_arm: Arm::Left,
            to_arm: Arm::Right,
            pos: [0.18, 0.02, 0.14],
        }
    }

    async fn holder(fake: &FakeG1, arm: Arm) -> Option<String> {
        tools::scene(fake)
            .await
            .unwrap()
            .hand(arm)
            .unwrap()
            .holding
            .map(|(id, _)| id)
    }

    #[test]
    fn the_tool_table_is_the_pack_tools_then_core_controls() {
        let names: Vec<String> = crate::pack::tools(&G1Bimanual)
            .as_array()
            .unwrap()
            .iter()
            .map(|t| t["function"]["name"].as_str().unwrap().to_string())
            .collect();
        assert_eq!(
            names,
            [
                "scene",
                "pick",
                "carry",
                "place",
                "handover",
                "move_to",
                "open_drawer",
                "strike",
                "sweep",
                "home",
                "resume",
                "hold",
                "say",
                "recover"
            ]
        );
    }

    #[test]
    fn check_driver_accepts_a_g1_and_rejects_other_robots_or_missing_commands() {
        let fake = FakeG1::handover();
        G1Bimanual.check_driver(fake.capabilities()).unwrap();
        let arm = |name: &str| CommandSpec {
            name: name.into(),
            resumable: true,
            result_key: None,
        };
        let gantry = Capabilities {
            driver: "mujoco-desk".into(),
            robot: "tabletop-gantry".into(),
            commands: vec![arm("move_ee"), arm("grip")],
            observations: vec!["state".into()],
            ..Capabilities::default()
        };
        let e = G1Bimanual.check_driver(&gantry).unwrap_err().to_string();
        assert!(e.contains("two-arm Unitree G1"), "{e}");
        let mut no_grip = fake.capabilities().clone();
        no_grip.commands.retain(|c| c.name != "grip");
        let e = G1Bimanual.check_driver(&no_grip).unwrap_err().to_string();
        assert!(e.contains("command `grip`"), "{e}");
        let mut blind = fake.capabilities().clone();
        blind.observations.clear();
        let e = G1Bimanual.check_driver(&blind).unwrap_err().to_string();
        assert!(e.contains("observation `state`"), "{e}");
    }

    #[test]
    fn bad_calls_fail_closed_and_reject_the_whole_reply() {
        let call = |name: &str, args: Value| json!({"id": "1", "type": "function", "function": {"name": name, "arguments": args.to_string()}});
        for (name, args) in [
            (
                "handover",
                json!({"from_arm": "left", "to_arm": "left", "pos": [0.18, 0.0, 0.14]}),
            ),
            (
                "handover",
                json!({"from_arm": "left", "pos": [0.18, 0.0, 0.14]}),
            ),
            ("pick", json!({"arm": "both", "object_id": "parcel"})),
            ("pick", json!({"arm": "left", "object_id": " "})),
            ("pick", json!({"object_id": "parcel"})),
            (
                "carry",
                json!({"arm": "left", "pos": [0.2, 0.0, 0.1], "via_z": "high"}),
            ),
            ("place", json!({"arm": "right", "pos": [0.2, 0.0]})),
            ("move_to", json!({"arm": "right", "pos": [0.2, 0.2, 0.1]})),
            (
                "move_to",
                json!({"arm": "left", "pos": [0.2, 0.0, 0.1], "yaw": 4.0}),
            ),
            ("open_drawer", json!({"arm": "left", "angle": 1.0})),
            (
                "strike",
                json!({"arm": "right", "pos": [0.17, 0.20, 0.04], "dir": [1.0, 0.0, 0.0]}),
            ),
            (
                "strike",
                json!({"arm": "right", "pos": [0.17, -0.10, 0.04], "dir": [0.0, 0.0, 0.0]}),
            ),
            (
                "strike",
                json!({"arm": "right", "pos": [0.17, -0.10, 0.04], "dir": [1.0, 0.0, 0.0], "speed": 1.05}),
            ),
            (
                "sweep",
                json!({"arm": "left", "from": [0.14, 0.19], "to": [0.14, -0.20], "z": 0.055}),
            ),
            (
                "sweep",
                json!({"arm": "left", "from": [0.14, 0.10], "to": [0.14, 0.10], "z": 0.055}),
            ),
            (
                "sweep",
                json!({"arm": "left", "from": [0.14, 0.19], "to": [0.14, 0.0], "z": 0.055, "speed": 0.01}),
            ),
            ("home", json!({})),
            ("scene", json!({"private": true})),
            ("grip", json!({"arm": "left", "action": "open"})),
        ] {
            assert!(
                G1Bimanual.parse_call(name, args.clone()).is_err(),
                "{name} {args}"
            );
            let batch = [call("say", json!({"text": "ok"})), call(name, args)];
            assert!(parse_batch(&G1Bimanual, &batch).is_err());
        }
        assert!(matches!(
            G1Bimanual.parse_call(
                "handover",
                json!({"from_arm": "right", "to_arm": "left", "pos": [0.18, -0.02, 0.14]})
            ),
            Ok(ToolCall::Motion(Call::Handover { .. }))
        ));
        assert!(matches!(
            G1Bimanual.parse_call("scene", json!({})),
            Ok(ToolCall::Read(Call::Scene {}))
        ));
        assert!(matches!(
            G1Bimanual.parse_call(
                "strike",
                json!({"arm": "right", "pos": [0.17, -0.10, 0.035], "dir": [1.0, 0.0, 0.0], "speed": 0.75})
            ),
            Ok(ToolCall::Motion(Call::Strike { .. }))
        ));
        assert!(matches!(
            G1Bimanual.parse_call(
                "sweep",
                json!({"arm": "left", "from": [0.14, 0.19], "to": [0.14, 0.0], "z": 0.055})
            ),
            Ok(ToolCall::Motion(Call::Sweep { .. }))
        ));
    }

    #[tokio::test(flavor = "current_thread")]
    async fn the_scene_shows_both_arms_objects_zones_and_fixtures_only() {
        let fake = FakeG1::kitchen();
        let out = G1Bimanual
            .read(&fake, Call::Scene {}, &mut Vec::new())
            .await;
        let scene: Value = serde_json::from_str(&out).unwrap();
        let keys: Vec<&String> = scene.as_object().unwrap().keys().collect();
        assert_eq!(keys, ["fixtures", "left", "objects", "right", "zones"]);
        for private in ["fake_private_scene", "normal_n", "\"qd\"", "time_s"] {
            assert!(!out.contains(private), "{private} leaked: {out}");
        }
        assert_eq!(scene["left"]["tcp"]["pos"], json!([0.14, 0.18, 0.14]));
        assert_eq!(scene["right"]["gripper"]["holding"], false);
        assert_eq!(scene["objects"][0]["id"], "spice_red");
        assert_eq!(scene["zones"][0]["kind"], "keep_out");
        assert_eq!(scene["fixtures"][0]["kind"], "hinge_drawer");
        assert_eq!(scene["fixtures"][0]["pivot"], json!([0.252, -0.282, 0.0]));
        assert_eq!(
            scene["fixtures"][0]["handle_pos"],
            json!([0.214, -0.124, 0.066])
        );
    }

    #[tokio::test(flavor = "current_thread")]
    async fn pick_handover_place_moves_the_parcel_from_the_left_to_the_right_zone() {
        let (fake, runner, mut rx) = bench(FakeG1::handover());
        done(&fake, &runner, &mut rx, pick_parcel()).await;
        assert_eq!(holder(&fake, Arm::Left).await.as_deref(), Some("parcel"));

        done(&fake, &runner, &mut rx, handover()).await;
        assert_eq!(holder(&fake, Arm::Left).await, None);
        assert_eq!(holder(&fake, Arm::Right).await.as_deref(), Some("parcel"));
        assert_eq!(fake.tcp(0), skills::home_pos(Arm::Left));

        let place = Call::Place {
            arm: Arm::Right,
            pos: [0.14, -0.16, 0.04],
            via_z: Some(0.095),
        };
        done(&fake, &runner, &mut rx, place).await;
        assert_eq!(holder(&fake, Arm::Right).await, None);
        let p = fake.object("parcel");
        assert!(
            (p[0] - 0.14).abs() < 1e-3 && (p[1] + 0.16).abs() < 1e-3,
            "{p:?}"
        );
        done(&fake, &runner, &mut rx, Call::Home { arm: Arm::Right }).await;
        assert_eq!(fake.tcp(1), skills::home_pos(Arm::Right));
    }

    #[tokio::test(flavor = "current_thread")]
    async fn a_handover_stopped_at_any_step_holds_both_arms_and_the_parcel() {
        for phase in [
            "present", "approach", "reach", "clamp", "release", "retreat",
        ] {
            let (fake, runner, mut rx) = bench(FakeG1::handover());
            done(&fake, &runner, &mut rx, pick_parcel()).await;
            let plan = G1Bimanual.plan(&*fake, handover()).await.unwrap();
            runner.start(runner.epoch(), plan).unwrap();
            let stopped = stop_in(&runner, phase).await;
            assert!(stopped.confirmed, "{phase}: {stopped:?}");
            assert_eq!(stopped.phase, phase);
            // a gripper action still ahead cannot be resumed; once both are done the giver's retreat can
            assert_eq!(stopped.resumable, phase == "retreat", "{phase}");
            let commands = fake.commands();
            let (left, right, parcel) = (fake.tcp(0), fake.tcp(1), fake.object("parcel"));
            tokio::time::sleep(Duration::from_millis(100)).await;
            assert_eq!(
                fake.tcp(0),
                left,
                "{phase}: the left arm moved after the stop"
            );
            assert_eq!(
                fake.tcp(1),
                right,
                "{phase}: the right arm moved after the stop"
            );
            assert_eq!(fake.object("parcel"), parcel, "{phase}");
            assert_eq!(
                fake.commands(),
                commands,
                "{phase}: a command after the stop"
            );
            let held = (
                holder(&fake, Arm::Left).await,
                holder(&fake, Arm::Right).await,
            );
            assert!(
                held.0.is_some() || held.1.is_some(),
                "{phase}: parcel dropped"
            );
            runner.drain().await;
        }
    }

    #[tokio::test(flavor = "current_thread")]
    async fn refusals_send_no_motion() {
        let (fake, runner, mut rx) = bench(FakeG1::handover());
        let refuse = async |call: Call, why: &str| {
            let before = fake.commands().len();
            let e = G1Bimanual.plan(&*fake, call).await.unwrap_err().to_string();
            assert!(e.contains(why), "{e}");
            assert_eq!(fake.commands().len(), before, "{e}");
        };
        let place = |arm| Call::Place {
            arm,
            pos: [0.14, -0.16, 0.04],
            via_z: None,
        };
        refuse(place(Arm::Right), "holds nothing").await;
        refuse(handover(), "holds nothing").await;
        refuse(Call::OpenDrawer { arm: Arm::Right }, "no drawer").await;
        let far = Call::Pick {
            arm: Arm::Right,
            object_id: "parcel".into(),
            via_z: None,
        };
        refuse(far, "right TCP y=").await;
        let missing = Call::Pick {
            arm: Arm::Left,
            object_id: "cup".into(),
            via_z: None,
        };
        refuse(missing, "no object `cup`").await;

        done(&fake, &runner, &mut rx, pick_parcel()).await;
        refuse(pick_parcel(), "place it first").await;
        refuse(Call::Home { arm: Arm::Left }, "place it first").await;
        let back = Call::Handover {
            from_arm: Arm::Right,
            to_arm: Arm::Left,
            pos: [0.18, -0.02, 0.14],
        };
        refuse(back, "the right hand holds nothing").await;
        done(&fake, &runner, &mut rx, handover()).await;
        // the right hand now grips it from the side: it cannot hand it back, and the left cannot take it
        let back = Call::Handover {
            from_arm: Arm::Right,
            to_arm: Arm::Left,
            pos: [0.18, -0.02, 0.14],
        };
        refuse(back, "from the side").await;
        refuse(pick_parcel(), "use handover").await;
    }

    #[tokio::test(flavor = "current_thread")]
    async fn open_drawer_swings_the_hinge_and_the_left_arm_cannot_reach_it() {
        let (fake, runner, mut rx) = bench(FakeG1::kitchen());
        let before = fake.commands().len();
        let e = G1Bimanual
            .plan(&*fake, Call::OpenDrawer { arm: Arm::Left })
            .await
            .unwrap_err()
            .to_string();
        assert!(e.contains("left TCP y="), "{e}");
        assert_eq!(fake.commands().len(), before);

        done(
            &fake,
            &runner,
            &mut rx,
            Call::OpenDrawer { arm: Arm::Right },
        )
        .await;
        assert!(
            (fake.drawer_q() - skills::DRAWER_OPEN_RAD).abs() < 0.01,
            "{}",
            fake.drawer_q()
        );
        assert_eq!(holder(&fake, Arm::Right).await, None);
        let e = G1Bimanual
            .plan(&*fake, Call::OpenDrawer { arm: Arm::Right })
            .await
            .unwrap_err()
            .to_string();
        assert!(e.contains("already open"), "{e}");
    }

    #[tokio::test(flavor = "current_thread")]
    async fn an_interrupted_drawer_pull_holds_and_its_hand_keeps_the_handle() {
        let (fake, runner, _rx) = bench(FakeG1::kitchen());
        let plan = G1Bimanual
            .plan(&*fake, Call::OpenDrawer { arm: Arm::Right })
            .await
            .unwrap();
        runner.start(runner.epoch(), plan).unwrap();
        let stopped = stop_in(&runner, "swing").await;
        assert!(stopped.confirmed && !stopped.resumable, "{stopped:?}");
        let q = fake.drawer_q();
        assert!(q > 0.2 && q < skills::DRAWER_OPEN_RAD, "{q}");
        tokio::time::sleep(Duration::from_millis(100)).await;
        assert_eq!(fake.drawer_q(), q);
        assert_eq!(
            holder(&fake, Arm::Right).await.as_deref(),
            Some("kitchen_drawer")
        );
        let e = G1Bimanual
            .plan(&*fake, Call::Home { arm: Arm::Right })
            .await
            .unwrap_err()
            .to_string();
        assert!(e.contains("holds kitchen_drawer"), "{e}");
        runner.drain().await;
    }

    #[tokio::test(flavor = "current_thread")]
    async fn strike_and_sweep_refusals_send_no_motion() {
        let (fake, runner, mut rx) = bench(FakeG1::handover());
        let refuse = async |call: Call, why: &str| {
            let before = fake.commands().len();
            let e = G1Bimanual.plan(&*fake, call).await.unwrap_err().to_string();
            assert!(e.contains(why), "{e}");
            assert_eq!(fake.commands().len(), before, "{e}");
        };
        // Workspace violations (target, windup, follow-through, endpoint, ceiling clearance)
        refuse(
            Call::Strike {
                arm: Arm::Right,
                pos: [0.17, 0.18, 0.04],
                dir: [1.0, 0.0, 0.0],
                speed: None,
            },
            "right TCP y=",
        )
        .await;
        refuse(
            Call::Strike {
                arm: Arm::Right,
                pos: [0.28, -0.10, 0.04],
                dir: [1.0, 0.0, 0.0],
                speed: None,
            },
            "strike: right TCP x=",
        )
        .await;
        refuse(
            Call::Strike {
                arm: Arm::Left,
                pos: [0.14, 0.08, 0.04],
                dir: [1.0, 0.0, 0.0],
                speed: Some(1.05),
            },
            "speed=",
        )
        .await;
        refuse(
            Call::Sweep {
                arm: Arm::Left,
                from: [0.14, 0.18],
                to: [0.14, 0.0],
                z: 0.055,
                speed: Some(1.2),
            },
            "speed=",
        )
        .await;
        refuse(
            Call::Sweep {
                arm: Arm::Left,
                from: [0.14, 0.18],
                to: [0.14, -0.15],
                z: 0.055,
                speed: None,
            },
            "left TCP y=",
        )
        .await;
        refuse(
            Call::Sweep {
                arm: Arm::Left,
                from: [0.14, 0.18],
                to: [0.14, 0.0],
                z: 0.22,
                speed: None,
            },
            "above: left TCP z=",
        )
        .await;
        refuse(
            Call::Sweep {
                arm: Arm::Right,
                from: [0.14, -0.18],
                to: [0.14, -0.05],
                z: 0.05,
                speed: Some(0.02),
            },
            "speed=",
        )
        .await;

        // Holding an object also refuses without sending motion
        done(&fake, &runner, &mut rx, pick_parcel()).await;
        refuse(
            Call::Strike {
                arm: Arm::Left,
                pos: [0.14, 0.08, 0.05],
                dir: [1.0, 0.0, 0.0],
                speed: None,
            },
            "place it first",
        )
        .await;
        refuse(
            Call::Sweep {
                arm: Arm::Left,
                from: [0.14, 0.18],
                to: [0.14, 0.02],
                z: 0.055,
                speed: None,
            },
            "place it first",
        )
        .await;
    }

    #[tokio::test(flavor = "current_thread")]
    async fn strike_and_sweep_stopped_at_any_step_hold_both_arms() {
        for phase in ["close", "windup", "strike", "retreat"] {
            let (fake, runner, _rx) = bench(FakeG1::breach());
            let plan = G1Bimanual
                .plan(
                    &*fake,
                    Call::Strike {
                        arm: Arm::Right,
                        pos: [0.17, -0.10, 0.035],
                        dir: [1.0, 0.0, 0.0],
                        speed: Some(0.25),
                    },
                )
                .await
                .unwrap();
            runner.start(runner.epoch(), plan).unwrap();
            let stopped = stop_in(&runner, phase).await;
            assert!(stopped.confirmed, "{phase}: {stopped:?}");
            assert_eq!(stopped.phase, phase);
            assert_eq!(stopped.resumable, phase != "close", "{phase}");
            let commands = fake.commands();
            let (left, right) = (fake.tcp(0), fake.tcp(1));
            tokio::time::sleep(Duration::from_millis(100)).await;
            assert_eq!(fake.tcp(0), left, "{phase}: left moved after stop");
            assert_eq!(fake.tcp(1), right, "{phase}: right moved after stop");
            assert_eq!(fake.commands(), commands, "{phase}: command after stop");
            runner.drain().await;
        }
        for phase in ["close", "above", "descend", "sweep", "retreat"] {
            let (fake, runner, _rx) = bench(FakeG1::breach());
            let plan = G1Bimanual
                .plan(
                    &*fake,
                    Call::Sweep {
                        arm: Arm::Left,
                        from: [0.08, 0.085],
                        to: [0.24, 0.085],
                        z: 0.085,
                        speed: Some(0.25),
                    },
                )
                .await
                .unwrap();
            runner.start(runner.epoch(), plan).unwrap();
            let stopped = stop_in(&runner, phase).await;
            assert!(stopped.confirmed, "{phase}: {stopped:?}");
            assert_eq!(stopped.phase, phase);
            assert_eq!(stopped.resumable, phase != "close", "{phase}");
            let commands = fake.commands();
            let (left, right) = (fake.tcp(0), fake.tcp(1));
            tokio::time::sleep(Duration::from_millis(100)).await;
            assert_eq!(fake.tcp(0), left, "{phase}: left moved after stop");
            assert_eq!(fake.tcp(1), right, "{phase}: right moved after stop");
            assert_eq!(fake.commands(), commands, "{phase}: command after stop");
            runner.drain().await;
        }
    }
}
