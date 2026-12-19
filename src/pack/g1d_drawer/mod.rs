//! Unitree G1-D articulated drawer manipulation pack (`--pack g1d-drawer`):
//! open drawer -> pick red block -> place in drawer -> close drawer, with
//! workspace bounds, safety invariants and preemption/resume at every step.

pub mod skills;
pub mod tools;

use serde_json::Value;

use crate::Error;
use crate::driver::{Capabilities, Driver};
use crate::pack::{Pack, ToolCall};
use crate::skill::Plan;

const SYSTEM: &str = include_str!("system.md");

/// Unitree G1-D drawer pack (`--pack g1d-drawer`).
#[derive(Clone, Copy, Debug, Default)]
pub struct G1dDrawer;

impl Pack for G1dDrawer {
    type Call = tools::Call;

    fn check_driver(&self, caps: &Capabilities) -> Result<(), Error> {
        for cmd in ["move_ee", "grip"] {
            if !caps.supports_command(cmd) {
                return Err(Error::new(format!(
                    "g1d_drawer pack requires command `{cmd}`, but driver `{}` does not declare it",
                    caps.driver
                )));
            }
        }
        for obs in ["state", "find"] {
            if !caps.supports_observation(obs) {
                return Err(Error::new(format!(
                    "g1d_drawer pack requires observation `{obs}`, but driver `{}` does not declare it",
                    caps.driver
                )));
            }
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

    use serde_json::{Value, json};
    use tokio::sync::mpsc;

    use super::*;
    use crate::approval::Approver;
    use crate::driver::CommandSpec;
    use crate::log::Log;
    use crate::model::Model;
    use crate::robot::Arm;
    use crate::runner::{Event, Outcome, Runner};
    use crate::session::{Ctx, Heard, Session};
    use crate::sim::{Clock, SimRobot, SimScene};

    fn drawer_sim() -> Arc<SimRobot> {
        Arc::new(SimRobot::with_scene(
            Clock::manual(),
            SimScene::g1d_drawer(),
        ))
    }

    async fn run_to_end(
        sim: &SimRobot,
        runner: &Runner<SimRobot>,
        rx: &mut mpsc::UnboundedReceiver<Event>,
        plan: Plan,
    ) -> Outcome {
        let job = runner.start(runner.epoch(), plan).unwrap();
        loop {
            while let Ok(event) = rx.try_recv() {
                if let Event::Ended { job: j, outcome } = event
                    && j == job
                {
                    runner.finish(job);
                    return outcome;
                }
            }
            sim.advance(Duration::from_millis(50));
            tokio::task::yield_now().await;
        }
    }

    async fn step_until_phase(sim: &SimRobot, runner: &Runner<SimRobot>, target: &str) {
        let deadline = Duration::from_secs(60);
        while runner.phase().is_none_or(|(p, _)| p != target) {
            sim.advance(Duration::from_millis(50));
            tokio::task::yield_now().await;
            assert!(
                sim.clock().now() < deadline,
                "timed out waiting for phase `{target}`, last={:?}",
                runner.phase()
            );
        }
    }

    #[test]
    fn check_driver_accepts_g1d_drawer_and_rejects_missing_grip_or_find() {
        let sim = drawer_sim();
        assert!(G1dDrawer.check_driver(sim.capabilities()).is_ok());

        let ur = Capabilities {
            driver: "ur-rtde".into(),
            robot: "ur-e-series".into(),
            commands: vec![CommandSpec {
                name: "move_ee".into(),
                resumable: true,
                result_key: None,
            }],
            observations: vec!["state".into()],
            ..Capabilities::default()
        };
        let err = G1dDrawer.check_driver(&ur).unwrap_err().to_string();
        assert!(err.contains("requires command `grip`"), "{err}");

        let mut no_find = sim.capabilities().clone();
        no_find.observations.retain(|o| o != "find");
        let err = G1dDrawer.check_driver(&no_find).unwrap_err().to_string();
        assert!(err.contains("requires observation `find`"), "{err}");
    }

    #[tokio::test(flavor = "current_thread")]
    async fn full_workflow_open_pick_place_close_passes() {
        let sim = drawer_sim();
        let (tx, mut rx) = mpsc::unbounded_channel();
        let runner = Runner::new(sim.clone(), tx);

        // Initial scene snapshot.
        let mut images = Vec::new();
        let raw = G1dDrawer
            .read(&*sim, tools::Call::Scene {}, &mut images)
            .await;
        let scene: Value = serde_json::from_str(&raw).unwrap();
        assert_eq!(scene["drawer"]["drawer_open_m"], 0.0);
        assert_eq!(scene["drawer"]["ready_for_place"], false);
        assert_eq!(scene["red_block"]["in_drawer"], false);
        assert_eq!(scene["arms"]["left"]["holding"], false);
        assert_eq!(scene["arms"]["right"]["holding"], false);

        // 1. Open drawer.
        let plan = G1dDrawer
            .plan(
                &*sim,
                tools::Call::OpenDrawer {
                    arm: None,
                    target_open_m: Some(0.18),
                },
            )
            .await
            .unwrap();
        let out = run_to_end(&sim, &runner, &mut rx, plan).await;
        assert!(matches!(out, Outcome::Done { .. }), "{out:?}");
        let s1 = skills::observe_scene(&*sim).await.unwrap();
        assert!((s1.drawer_open_m - 0.18).abs() < 0.005, "{s1:?}");
        assert!(s1.gripped_by.is_none());

        // 2. Pick red block.
        let plan = G1dDrawer
            .plan(
                &*sim,
                tools::Call::Pick {
                    object: Some("red_block".into()),
                    arm: None,
                },
            )
            .await
            .unwrap();
        let out = run_to_end(&sim, &runner, &mut rx, plan).await;
        assert!(matches!(out, Outcome::Done { .. }), "{out:?}");
        let s2 = skills::observe_scene(&*sim).await.unwrap();
        assert_eq!(s2.right.holding_object.as_deref(), Some("red_block"));

        // 3. Place in drawer.
        let plan = G1dDrawer
            .plan(&*sim, tools::Call::PlaceInDrawer { arm: None })
            .await
            .unwrap();
        let out = run_to_end(&sim, &runner, &mut rx, plan).await;
        assert!(matches!(out, Outcome::Done { .. }), "{out:?}");
        let s3 = skills::observe_scene(&*sim).await.unwrap();
        assert!(s3.holding_arm().is_none(), "block must be released");
        assert!(
            s3.red_block_in_drawer,
            "block must be inside open drawer: {s3:?}"
        );

        // 4. Close drawer.
        let plan = G1dDrawer
            .plan(&*sim, tools::Call::CloseDrawer { arm: None })
            .await
            .unwrap();
        let out = run_to_end(&sim, &runner, &mut rx, plan).await;
        assert!(matches!(out, Outcome::Done { .. }), "{out:?}");
        let s4 = skills::observe_scene(&*sim).await.unwrap();
        assert!(s4.drawer_open_m <= 0.005, "drawer must be closed: {s4:?}");
        assert!(
            s4.red_block_in_drawer,
            "red block must remain stored inside closed drawer: {s4:?}"
        );
        let block = s4.red_block.unwrap();
        assert!(
            (block.pos_base[0] - s4.interior_pos[0]).abs() < 0.03,
            "red block should travel back into cabinet with drawer: {block:?} vs {:?}",
            s4.interior_pos
        );
    }

    #[tokio::test(flavor = "current_thread")]
    async fn safety_refusals_emit_zero_motion_commands() {
        let sim = drawer_sim();
        let (tx, mut rx) = mpsc::unbounded_channel();
        let runner = Runner::new(sim.clone(), tx);

        // Case 1: Pick red block while drawer is closed, then attempt place_in_drawer -> refused with zero extra commands.
        let pick_plan = G1dDrawer
            .plan(
                &*sim,
                tools::Call::Pick {
                    object: None,
                    arm: Some(Arm::Right),
                },
            )
            .await
            .unwrap();
        assert!(matches!(
            run_to_end(&sim, &runner, &mut rx, pick_plan).await,
            Outcome::Done { .. }
        ));
        let before_place = sim.commands().len();
        let err = G1dDrawer
            .plan(&*sim, tools::Call::PlaceInDrawer { arm: None })
            .await
            .unwrap_err()
            .to_string();
        assert!(err.contains("open the drawer first"), "{err}");
        assert_eq!(
            sim.commands().len(),
            before_place,
            "zero motion on refused place_in_drawer"
        );

        // Case 2: Open drawer with left arm while right arm still holds red block, then attempt close_drawer -> refused with zero extra commands.
        let open_plan = G1dDrawer
            .plan(
                &*sim,
                tools::Call::OpenDrawer {
                    arm: Some(Arm::Left),
                    target_open_m: Some(0.18),
                },
            )
            .await
            .unwrap();
        assert!(matches!(
            run_to_end(&sim, &runner, &mut rx, open_plan).await,
            Outcome::Done { .. }
        ));
        let before_close = sim.commands().len();
        let err = G1dDrawer
            .plan(&*sim, tools::Call::CloseDrawer { arm: None })
            .await
            .unwrap_err()
            .to_string();
        assert!(err.contains("still holding red_block"), "{err}");
        assert_eq!(
            sim.commands().len(),
            before_close,
            "zero motion on refused close_drawer"
        );
    }

    #[tokio::test(flavor = "current_thread")]
    async fn interrupt_during_open_drawer_pull_and_place_carry_holds_and_resumes_cleanly() {
        let sim = drawer_sim();
        let (tx, mut rx) = mpsc::unbounded_channel();
        let runner = Runner::new(sim.clone(), tx);

        // Interrupt mid-pull during open_drawer.
        let open_plan = G1dDrawer
            .plan(
                &*sim,
                tools::Call::OpenDrawer {
                    arm: None,
                    target_open_m: Some(0.18),
                },
            )
            .await
            .unwrap();
        runner.start(runner.epoch(), open_plan).unwrap();
        step_until_phase(&sim, &runner, "pull").await;
        sim.advance(Duration::from_secs(2)); // part-way through pulling
        let stopped = runner.stop().await.unwrap();
        assert!(stopped.confirmed && stopped.resumable, "{stopped:?}");
        assert_eq!(stopped.phase, "pull");

        let cmds_at_stop = sim.commands().len();
        let mid_scene = skills::observe_scene(&*sim).await.unwrap();
        assert!(
            mid_scene.drawer_open_m > 0.01 && mid_scene.drawer_open_m < 0.17,
            "drawer should be partially open at interrupt: {}",
            mid_scene.drawer_open_m
        );
        // Advance clock while paused: robot must stay completely still and send zero stale commands.
        sim.advance(Duration::from_secs(2));
        let held_scene = skills::observe_scene(&*sim).await.unwrap();
        assert_eq!(held_scene.left.pos, mid_scene.left.pos);
        assert_eq!(held_scene.drawer_open_m, mid_scene.drawer_open_m);
        assert_eq!(sim.commands().len(), cmds_at_stop);

        // Resume open_drawer from `pull` and verify drawer reaches target opening.
        runner.note_speech();
        let (_, resumed_open) = runner.resume_plan().unwrap();
        assert_eq!(resumed_open.info()["from_phase"], "pull");
        assert!(matches!(
            run_to_end(&sim, &runner, &mut rx, resumed_open).await,
            Outcome::Done { .. }
        ));
        let opened = skills::observe_scene(&*sim).await.unwrap();
        assert!((opened.drawer_open_m - 0.18).abs() < 0.005);

        // Pick red block, start place_in_drawer, interrupt mid-carry.
        let pick_plan = G1dDrawer
            .plan(
                &*sim,
                tools::Call::Pick {
                    object: None,
                    arm: None,
                },
            )
            .await
            .unwrap();
        assert!(matches!(
            run_to_end(&sim, &runner, &mut rx, pick_plan).await,
            Outcome::Done { .. }
        ));
        let place_plan = G1dDrawer
            .plan(&*sim, tools::Call::PlaceInDrawer { arm: None })
            .await
            .unwrap();
        runner.start(runner.epoch(), place_plan).unwrap();
        step_until_phase(&sim, &runner, "carry").await;
        sim.advance(Duration::from_secs(2));
        let stopped = runner.stop().await.unwrap();
        assert!(stopped.confirmed && stopped.resumable, "{stopped:?}");
        assert_eq!(stopped.phase, "carry");

        let cmds_at_carry_stop = sim.commands().len();
        let mid_carry = skills::observe_scene(&*sim).await.unwrap();
        assert_eq!(mid_carry.right.holding_object.as_deref(), Some("red_block"));
        sim.advance(Duration::from_secs(2));
        assert_eq!(
            skills::observe_scene(&*sim).await.unwrap().right.pos,
            mid_carry.right.pos
        );
        assert_eq!(sim.commands().len(), cmds_at_carry_stop);

        // Resume carry -> completes placement inside drawer.
        runner.note_speech();
        let (_, resumed_place) = runner.resume_plan().unwrap();
        assert_eq!(resumed_place.info()["from_phase"], "carry");
        assert!(matches!(
            run_to_end(&sim, &runner, &mut rx, resumed_place).await,
            Outcome::Done { .. }
        ));
        let placed = skills::observe_scene(&*sim).await.unwrap();
        assert!(placed.red_block_in_drawer);
        assert!(placed.holding_arm().is_none());
    }

    struct DrawerScriptedModel;

    impl Model for DrawerScriptedModel {
        fn name(&self) -> &str {
            "drawer-scripted"
        }

        async fn complete(&self, messages: &[Value], _: &Value) -> Result<Value, Error> {
            let last = messages.last().unwrap();
            if last["role"] == "tool" {
                return Ok(json!({"role": "assistant", "content": "ok"}));
            }
            let text = last["content"].as_str().unwrap_or("");
            let first_line = text.lines().next().unwrap_or("");
            let said = first_line.split_once("] ").map(|(_, s)| s).unwrap_or("");
            let call = match said {
                "open the drawer" => ("open_drawer", json!({"target_open_m": 0.18})),
                "wait stop" => return Ok(json!({"role": "assistant", "content": "holding"})),
                "continue" => ("resume", json!({})),
                "actually go home instead" => ("home", json!({"arm": "left"})),
                _ => return Ok(json!({"role": "assistant", "content": "noted"})),
            };
            Ok(json!({
                "role": "assistant",
                "content": null,
                "tool_calls": [{
                    "id": format!("call-{}", messages.len()),
                    "type": "function",
                    "function": {"name": call.0, "arguments": call.1.to_string()},
                }]
            }))
        }
    }

    async fn wait_until(sim: &SimRobot, pred: impl Fn() -> bool) {
        let limit = Duration::from_secs(60);
        let mut steps = 0usize;
        while !pred() {
            sim.advance(Duration::from_millis(50));
            tokio::task::yield_now().await;
            steps += 1;
            assert!(
                sim.clock().now() < limit && steps < 4000,
                "session condition timed out"
            );
        }
    }

    #[tokio::test(flavor = "current_thread")]
    async fn session_stop_resume_and_redirect_work_for_g1d_drawer() {
        let sim = drawer_sim();
        let (events_tx, events_rx) = mpsc::unbounded_channel();
        let runner = Arc::new(Runner::new(sim.clone(), events_tx));
        let log_path = std::env::temp_dir().join(format!(
            "efferent-g1d-drawer-session-{}.jsonl",
            std::process::id()
        ));
        let log = Log::create(&log_path).unwrap();
        let ctx = Arc::new(Ctx::with_pack(
            sim.clone(),
            runner.clone(),
            G1dDrawer,
            Approver::Off,
            log,
        ));
        let (tx, rx) = mpsc::channel(4);
        let session = tokio::spawn(
            Session::new(ctx.clone(), Arc::new(DrawerScriptedModel)).run(rx, events_rx),
        );

        // Start open_drawer, stop during `pull`, verify confirmed hold, then resume to completion.
        tx.send(Heard::typed("open the drawer")).await.unwrap();
        wait_until(&sim, || runner.phase().is_some_and(|(p, _)| p == "pull")).await;
        sim.advance(Duration::from_secs(1));

        tx.send(Heard::typed("wait stop")).await.unwrap();
        wait_until(&sim, || {
            runner.busy().is_none() && sim.commands().iter().any(|c| c.starts_with("cancel_goal "))
        })
        .await;
        let held_open = skills::observe_scene(&*sim).await.unwrap().drawer_open_m;
        assert!(held_open > 0.0 && held_open < 0.17, "held_open={held_open}");
        let cmds_paused = sim.commands().len();
        sim.advance(Duration::from_secs(1));
        assert_eq!(sim.commands().len(), cmds_paused);

        // Resume completes opening the drawer.
        tx.send(Heard::typed("continue")).await.unwrap();
        let resumed_open = loop {
            sim.advance(Duration::from_millis(50));
            tokio::task::yield_now().await;
            if runner.busy().is_none() && sim.commands().len() > cmds_paused {
                let open = skills::observe_scene(&*sim).await.unwrap().drawer_open_m;
                if (open - 0.18).abs() < 0.005 {
                    break open;
                }
            }
            assert!(
                sim.clock().now() < Duration::from_secs(60),
                "timed out waiting for resumed open_drawer"
            );
        };
        assert!((resumed_open - 0.18).abs() < 0.005);

        // Redirect: reset scene, start open_drawer, interrupt during `pregrasp` and redirect to `home`.
        sim.reset_scene();
        tx.send(Heard::typed("open the drawer")).await.unwrap();
        wait_until(&sim, || {
            runner.phase().is_some_and(|(p, _)| p == "pregrasp")
        })
        .await;
        let cancels_before = sim
            .commands()
            .iter()
            .filter(|c| c.starts_with("cancel_goal "))
            .count();
        let moves_before = sim
            .commands()
            .iter()
            .filter(|c| c.starts_with("move_ee "))
            .count();
        tx.send(Heard::typed("actually go home instead"))
            .await
            .unwrap();
        wait_until(&sim, || {
            let cancels = sim
                .commands()
                .iter()
                .filter(|c| c.starts_with("cancel_goal "))
                .count();
            let moves = sim
                .commands()
                .iter()
                .filter(|c| c.starts_with("move_ee "))
                .count();
            cancels > cancels_before && moves > moves_before && runner.busy().is_none()
        })
        .await;
        let final_scene = skills::observe_scene(&*sim).await.unwrap();
        assert!(
            (final_scene.left.pos[0] - skills::home_pos(Arm::Left)[0]).abs() < 1e-3,
            "redirected left arm must reach home: {:?}",
            final_scene.left.pos
        );
        assert_eq!(
            final_scene.drawer_open_m, 0.0,
            "cancelled open_drawer must not have pulled the drawer after redirect"
        );

        drop(tx);
        session.await.unwrap();
        let _ = std::fs::remove_file(log_path);
    }
}
