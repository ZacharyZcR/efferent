use std::sync::Arc;
use std::time::Duration;

use efferent::Error;
use efferent::approval::Approver;
use efferent::conformance::run_driver_suite;
use efferent::driver::Driver;
use efferent::log::Log;
use efferent::model::Model;
use efferent::pack::Pack;
use efferent::pack::g1d_drawer::G1dDrawer;
use efferent::pack::g1d_supermarket::G1dSupermarket;
use efferent::pack::ur_arm::UrArm;
use efferent::pack::ur_arm::skills::HOME_Q;
use efferent::runner::Runner;
use efferent::session::{Ctx, Heard, ScriptStep, Session, check_script};
use efferent::sim::{Clock, SimRobot, SimScene};
use serde_json::{Value, json};
use tokio::sync::mpsc;
use tokio::time::timeout;

const LIMIT: Duration = Duration::from_secs(5);

async fn state(sim: &SimRobot) -> Value {
    sim.observe("state", json!({}))
        .await
        .unwrap()
        .into_json()
        .unwrap()
}

#[tokio::test(flavor = "current_thread")]
async fn presets_pass_their_pack_and_driver_checks() {
    for (scene, ur) in [
        (SimScene::supermarket(), false),
        (SimScene::g1d_drawer(), false),
        (SimScene::ur5e(), true),
    ] {
        let sim = Arc::new(SimRobot::with_scene(Clock::manual(), scene));
        let caps = sim.capabilities();
        assert_eq!(UrArm::for_driver(caps).check_driver(caps).is_ok(), ur);
        assert_eq!(G1dSupermarket.check_driver(caps).is_ok(), !ur);
        assert_eq!(G1dDrawer.check_driver(caps).is_ok(), !ur);
        if !ur {
            assert_eq!(caps, SimRobot::new().capabilities());
        }
        let report = timeout(LIMIT, run_driver_suite(sim.clone(), |dt| sim.advance(dt)))
            .await
            .unwrap();
        let mut expected = vec![
            "unknown_goal_fails_closed",
            "unsupported_command_fails_closed",
            "cancel_confirms_hold",
            "cancel_hold_drift",
            "busy_or_braking_refuses_conflicts",
        ];
        if !ur {
            expected.push("cancel_by_id_does_not_affect_other_goals");
        }
        assert_eq!(report.passed(), expected);
        assert_eq!(report.skipped().len(), usize::from(ur));
    }
}

#[tokio::test(flavor = "current_thread")]
async fn custom_file_controls_motion_objects_and_reset() {
    timeout(LIMIT, check_file()).await.unwrap();
}

async fn check_file() {
    let file = format!("target/scene-{}.json", std::process::id());
    std::fs::create_dir_all("target").unwrap();
    std::fs::write(
        &file,
        json!({
            "profile":"g1d", "linear_mps":0.05, "grippers":false, "base":false,
            "arms":[
                {"pos":[0.4,0.2,0.8],"quat_xyzw":[0,0,0,1]},
                {"pos":[0.4,-0.2,0.8],"quat_xyzw":[0,0,0,1]}
            ],
            "objects":[{"name":"pear","pos_base":[0.4,0.2,0.7],"half_height_m":0.03}]
        })
        .to_string(),
    )
    .unwrap();
    let scene = SimScene::load(&file).unwrap();
    std::fs::write(&file, r#"{"profile":"ur","joint_rad_s":0}"#).unwrap();
    assert!(SimScene::load(&file).is_err());
    std::fs::remove_file(file).unwrap();
    let sim = SimRobot::with_scene(Clock::manual(), scene);
    assert!(G1dSupermarket.check_driver(sim.capabilities()).is_err());
    assert!(
        sim.capabilities()
            .probe
            .as_ref()
            .unwrap()
            .conflict
            .is_none()
    );
    assert!(
        sim.start("grip", json!({"arm":"left","close":true}))
            .await
            .is_err()
    );
    assert!(
        sim.start("drive", json!({"forward_m":0.1,"turn_rad":0}))
            .await
            .is_err()
    );
    let objects = sim
        .observe("find", json!({"query":""}))
        .await
        .unwrap()
        .into_json()
        .unwrap();
    assert_eq!(objects, json!([{"name":"pear","pos_base":[0.4,0.2,0.7]}]));
    let before = state(&sim).await;
    assert!(before.get("base").is_none());
    let id = sim
        .start(
            "move_ee",
            json!({"arm":"left","pos":[0.6,0.2,0.8],"quat_xyzw":[0,0,0,1]}),
        )
        .await
        .unwrap();
    sim.advance(Duration::from_secs(1));
    assert_eq!(state(&sim).await["left"]["pos"], json!([0.45, 0.2, 0.8]));
    sim.reset_scene();
    assert_eq!(state(&sim).await, before);
    assert_eq!(
        sim.goal(&id, Duration::ZERO).await.unwrap().status,
        "canceled"
    );
}

#[test]
fn invalid_scenes_fail_closed() {
    for bad in [
        json!({}),
        json!({"profile":"unknown"}),
        json!({"profile":"ur","base":true}),
        json!({"profile":"ur","initial_q":[0,0,0,0,0,7]}),
        json!({"profile":"ur","initial_q":[0]}),
        json!({"profile":"ur","linear_mps":-1}),
        json!({"profile":"g1d","arms":[]}),
        json!({"profile":"g1d","objects":[{"name":"a","pos_base":[0,0,0],"half_height_m":0}]}),
        json!({"profile":"g1d","grip_duration_s":0}),
    ] {
        assert!(
            serde_json::from_value::<SimScene>(bad.clone()).is_err(),
            "{bad}"
        );
    }
}

#[tokio::test(flavor = "current_thread")]
async fn joint_motion_is_rate_limited_and_holds_both_joints_and_tcp() {
    timeout(LIMIT, check_joints()).await.unwrap();
}

fn joints(base: f64, shoulder_offset: f64, wrist: f64) -> [f64; 6] {
    let mut q = HOME_Q;
    q[0] = base;
    q[1] += shoulder_offset;
    q[5] = wrist;
    q.map(|v| (v * 1e4).round() / 1e4)
}

async fn check_joints() {
    let scene = serde_json::from_value(json!({
        "profile":"ur","initial_q":joints(0.1, 0.0, 0.0),"joint_rad_s":0.2
    }))
    .unwrap();
    let sim = SimRobot::with_scene(Clock::manual(), scene);
    let before = state(&sim).await;
    for (cmd, args) in [
        ("grip", json!({"arm":"left","close":true})),
        ("drive", json!({"forward_m":0.1,"turn_rad":0})),
        ("move_j", json!({"q":[0,0,0,0,0,7]})),
        ("move_j", json!({"q":[0,0,0,0,0,0],"arm":"left"})),
        ("move_ee", json!({"pos":[0,0,0],"quat_xyzw":[0,1,0,0]})),
        (
            "move_ee",
            json!({"pos":[-0.4,-0.2,0.4],"quat_xyzw":[0,0,0,0]}),
        ),
    ] {
        assert!(sim.start(cmd, args).await.is_err(), "{cmd}");
    }
    assert!(sim.observe("find", json!({"query":"apple"})).await.is_err());
    assert!(sim.commands().is_empty());
    let id = sim
        .start("move_j", json!({"q":joints(0.5, 0.2, 0.2)}))
        .await
        .unwrap();
    sim.advance(Duration::from_secs(1));
    let mid = state(&sim).await;
    assert_eq!(mid["q"], json!(joints(0.3, 0.1, 0.1)));
    assert_eq!(mid["joints"], mid["q"]);
    assert_eq!(mid["tcp"]["pos"], json!([-0.325, -0.175, 0.4]));
    assert_ne!(mid["tcp"]["quat_xyzw"], before["tcp"]["quat_xyzw"]);
    assert_eq!(mid["tcp_speed"], json!([0.05, 0.025, 0.0, 0.0, 0.0, 0.1]));
    assert_eq!(sim.cancel_goal(&id).await.unwrap(), "canceled");
    let held = state(&sim).await;
    assert_eq!(held["q"], mid["q"]);
    assert_eq!(held["tcp"], mid["tcp"]);
    assert_eq!(held["tcp_speed"], json!(vec![0.0; 6]));
    sim.advance(Duration::from_secs(10));
    assert_eq!(state(&sim).await, held);

    let next = sim.start("move_j", json!({"q":before["q"]})).await.unwrap();
    assert_eq!(sim.cancel_goal(&id).await.unwrap(), "canceled");
    assert_eq!(
        sim.goal(&next, Duration::ZERO).await.unwrap().status,
        "executing"
    );
    sim.reset_scene();
    assert_eq!(
        sim.goal(&next, Duration::ZERO).await.unwrap().status,
        "canceled"
    );
    assert_eq!(state(&sim).await, before);
}

struct DemoModel;

impl Model for DemoModel {
    fn name(&self) -> &str {
        "ur-demo"
    }

    async fn complete(&self, messages: &[Value], _: &Value) -> Result<Value, Error> {
        let last = &messages.last().unwrap()["content"];
        let text = last.as_str().unwrap().lines().next().unwrap();
        let (name, args) = match text.split_once("] ").map(|(_, s)| s) {
            Some("把机械臂向下移动 20 厘米。") => {
                ("move_rel", json!({"offset":[0,0,-0.2]}))
            }
            Some("好，继续刚才的动作。") => ("resume", json!({})),
            Some("回到 home 位置。") => ("home", json!({})),
            Some("等等，别回去了，改成从现在的位置向上抬 5 厘米。") => {
                ("move_rel", json!({"offset":[0,0,0.05]}))
            }
            Some("absolute") => (
                "move_ee",
                json!({"pos":[-0.35,-0.2,0.3],"quat_xyzw":[1,0,0,0]}),
            ),
            Some("joint") => ("move_j", json!({"q":joints(0.2, 0.0, 0.0)})),
            Some("too far") => ("move_ee", json!({"pos":[0,1,0.3],"quat_xyzw":[1,0,0,0]})),
            _ => return Ok(json!({"role":"assistant","content":"OK"})),
        };
        Ok(json!({"role":"assistant","content":null,"tool_calls":[{
            "id":format!("call-{}",messages.len()),"type":"function",
            "function":{"name":name,"arguments":args.to_string()}
        }]}))
    }
}

async fn until(ready: impl Fn() -> bool) {
    while !ready() {
        tokio::task::yield_now().await;
    }
}

#[tokio::test(flavor = "current_thread")]
async fn ur_session_runs_demo_and_rejects_out_of_reach() {
    timeout(LIMIT, run_session()).await.unwrap();
}

async fn run_session() {
    let sim = Arc::new(SimRobot::with_scene(Clock::manual(), SimScene::ur5e()));
    UrArm::for_driver(sim.capabilities())
        .check_driver(sim.capabilities())
        .unwrap();
    let home = state(&sim).await;
    let (events_tx, events_rx) = mpsc::unbounded_channel();
    let runner = Arc::new(Runner::new(sim.clone(), events_tx));
    let log = Log::create(std::path::Path::new("target/ur-session.jsonl")).unwrap();
    let ctx = Arc::new(Ctx::with_pack(
        sim.clone(),
        runner.clone(),
        UrArm::for_driver(sim.capabilities()),
        Approver::Off,
        log,
    ));
    let (tx, rx) = mpsc::channel(1);
    let session = tokio::spawn(Session::new(ctx.clone(), Arc::new(DemoModel)).run(rx, events_rx));
    let steps: Vec<ScriptStep> =
        serde_json::from_str(include_str!("../examples/demo-ur.json")).unwrap();
    check_script(&steps).unwrap();
    // Feed the actual demo on simulated time, gating each input on the preceding command.
    for (i, step) in steps.into_iter().enumerate() {
        if let Some(phase) = step.when_phase {
            assert_eq!(runner.phase().unwrap().0, phase);
            sim.advance(Duration::from_secs_f64(step.running.unwrap()));
        }
        if let Some(after) = step.after {
            let before = state(&sim).await;
            sim.advance(Duration::from_secs_f64(after));
            if i == 2 {
                assert_eq!(state(&sim).await, before);
                assert_eq!(before["tcp"]["pos"][2], 0.3625);
            } else {
                until(|| runner.busy().is_none()).await;
                assert_eq!(state(&sim).await["tcp"]["pos"][2], 0.2);
            }
        }
        tx.send(Heard::typed(step.say.unwrap())).await.unwrap();
        until(|| sim.commands().len() == [1, 2, 3, 4, 6][i]).await;
    }
    sim.advance(Duration::from_secs(2));
    until(|| runner.busy().is_none()).await;
    assert_eq!(state(&sim).await["tcp"]["pos"][2], 0.325);
    let commands = sim.commands();
    assert_eq!(commands[1], "cancel_goal sim-1");
    assert_eq!(commands[4], "cancel_goal sim-3");
    assert_eq!(commands[0].replace("sim-1", "sim-2"), commands[2]);
    for (i, text) in ["absolute", "joint", "回到 home 位置。"]
        .into_iter()
        .enumerate()
    {
        tx.send(Heard::typed(text)).await.unwrap();
        until(|| sim.commands().len() == 7 + i).await;
        sim.advance(Duration::from_secs(12));
        until(|| runner.busy().is_none()).await;
        let s = state(&sim).await;
        match i {
            0 => {
                assert_eq!(s["tcp"]["pos"], json!([-0.35, -0.2, 0.3]));
                assert_eq!(s["tcp"]["quat_xyzw"][0].as_f64().unwrap().abs(), 1.0);
            }
            1 => assert_eq!(s["q"][0], 0.2),
            _ => assert_eq!(s, home),
        }
    }
    tx.send(Heard::typed("too far")).await.unwrap();
    drop(tx);
    session.await.unwrap();
    assert_eq!(sim.commands().len(), 9);
    assert!(ctx.messages.lock().unwrap().iter().any(|m| {
        m["role"] == "tool"
            && m["content"]
                .as_str()
                .unwrap()
                .contains("beyond the 0.8 m reach")
    }));
}
