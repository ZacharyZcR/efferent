//! Live CPU MuJoCo conformance tests for the Flexiv Rizon 4 driver.
//!
//! MuJoCo simulation only; never run on physical hardware (no Flexiv RDK).
//! See `docs/flexiv-sim.md` for MuJoCo and Menagerie asset setup.

use std::sync::Arc;
use std::time::{Duration, Instant};

use efferent::conformance::{CheckOutcome, run_driver_suite};
use efferent::driver::{Driver, FaultKind};
use efferent::ext::ExtRobot;
use efferent::vision::Image;
use serde_json::{Value, json};
use tokio::process::Command;

const DRIVER_BIN: &str = r#""${EFFERENT_MUJOCO_PYTHON:-$HOME/.local/share/efferent-mujoco/bin/python3}" tools/drivers/flexiv_mujoco_driver.py"#;
const SCENES: [&str; 2] = ["default", "keepout"];

fn driver_cmd(scene: &str) -> String {
    format!("{DRIVER_BIN} --scene {scene}")
}

async fn start_flexiv(scene: &str) -> Arc<ExtRobot> {
    let robot = ExtRobot::start(&driver_cmd(scene))
        .await
        .unwrap_or_else(|e| panic!("start MuJoCo Flexiv driver ({scene}): {e}"));
    assert_eq!(robot.hello().driver, "mujoco-flexiv");
    assert_eq!(robot.hello().robot.as_deref(), Some("flexiv-rizon4"));
    assert!(robot.hello().simulated);
    assert!(robot.hello().recover);
    let caps = robot.capabilities();
    assert!(caps.command("move_ee").unwrap().resumable);
    assert!(caps.command("move_j").unwrap().resumable);
    let grip = caps.command("grip").unwrap();
    assert!(!grip.resumable);
    assert_eq!(grip.result_key.as_deref(), Some("gripper"));
    let probe = caps.probe.as_ref().unwrap();
    assert_eq!(probe.hold_pos.as_deref(), Some("/tcp/pos"));
    Arc::new(robot)
}

#[tokio::test]
#[ignore = "requires MuJoCo, offscreen GL and fetched Flexiv Rizon 4 assets (see docs/flexiv-sim.md)"]
async fn flexiv_conformance_all_scenes() {
    for scene in SCENES {
        let robot = start_flexiv(scene).await;
        let driver = robot.clone();
        // Keep the heartbeat running while the generic suite sleeps synchronously.
        let report = tokio::task::spawn_blocking(move || {
            tokio::runtime::Handle::current().block_on(run_driver_suite(driver, std::thread::sleep))
        })
        .await
        .unwrap();
        assert_eq!(
            report.passed(),
            [
                "unknown_goal_fails_closed",
                "unsupported_command_fails_closed",
                "cancel_confirms_hold",
                "cancel_hold_drift",
                "busy_or_braking_refuses_conflicts",
            ],
            "scene={scene}"
        );
        assert_eq!(report.skipped().len(), 1, "scene={scene}");
        assert_eq!(
            report.skipped()[0].0,
            "cancel_by_id_does_not_affect_other_goals",
            "scene={scene}"
        );
        assert_eq!(
            robot.check_deadman().await.unwrap(),
            CheckOutcome::Passed("deadman_stop"),
            "scene={scene}"
        );
        assert_eq!(
            robot.alive().await.unwrap_err().fault(),
            Some(FaultKind::Fatal),
            "scene={scene}"
        );
        assert_eq!(
            robot.recover().await.unwrap_err().fault(),
            Some(FaultKind::Fatal),
            "scene={scene}"
        );
    }
}

#[tokio::test]
#[ignore = "requires MuJoCo, offscreen GL and fetched Flexiv Rizon 4 assets (see docs/flexiv-sim.md)"]
async fn flexiv_cli_conformance_all_scenes() {
    for scene in SCENES {
        let mut cmd = Command::new(env!("CARGO_BIN_EXE_efferent"));
        cmd.args(["conformance", "--driver-cmd", &driver_cmd(scene), "--json"])
            .kill_on_drop(true);
        let out = tokio::time::timeout(Duration::from_secs(30), cmd.output())
            .await
            .expect("conformance timed out")
            .unwrap();
        assert!(
            out.status.success(),
            "scene={scene} stderr={}",
            String::from_utf8_lossy(&out.stderr)
        );
        let report: Value = serde_json::from_slice(&out.stdout).unwrap();
        let checks = report["checks"].as_array().unwrap();
        for name in [
            "unknown_goal_fails_closed",
            "unsupported_command_fails_closed",
            "cancel_confirms_hold",
            "cancel_hold_drift",
            "busy_or_braking_refuses_conflicts",
            "deadman_latch",
            "deadman_stop",
        ] {
            assert!(
                checks
                    .iter()
                    .any(|c| c["check"] == name && c["status"] == "PASS"),
                "scene={scene} missing PASS for {name}: {report}"
            );
        }
    }
}

async fn state(robot: &ExtRobot) -> Value {
    robot
        .observe("state", json!({}))
        .await
        .unwrap()
        .into_json()
        .unwrap()
}

fn tcp_pos(state: &Value) -> [f64; 3] {
    serde_json::from_value(state["tcp"]["pos"].clone()).unwrap()
}

fn peak_qd(state: &Value) -> f64 {
    state["qd"].as_array().unwrap()[..7]
        .iter()
        .map(|v| v.as_f64().unwrap().abs())
        .fold(0.0, f64::max)
}

fn dist_mm(a: [f64; 3], b: [f64; 3]) -> f64 {
    a.into_iter()
        .zip(b)
        .map(|(x, y)| (x - y).powi(2))
        .sum::<f64>()
        .sqrt()
        * 1000.0
}

async fn finish(robot: &ExtRobot, command: &str, args: Value) -> String {
    let id = robot.start(command, args).await.unwrap();
    let goal = robot.goal(&id, Duration::from_secs(10)).await.unwrap();
    assert!(goal.is_final(), "{command}: {goal:?}");
    goal.status
}

/// Start `args` (after `setup`), cancel it 600 ms later and report
/// (cancel latency in ms, peak joint speed before the cancel, 1 s TCP drift in mm).
async fn cancel_once(setup: &[(&str, Value)], args: Value) -> (f64, f64, f64, Value) {
    let robot = start_flexiv("default").await;
    for (command, args) in setup {
        assert_eq!(finish(&robot, command, args.clone()).await, "succeeded");
    }
    let id = robot.start("move_ee", args).await.unwrap();
    tokio::time::sleep(Duration::from_millis(600)).await;
    let moving = peak_qd(&state(&robot).await);
    let started = Instant::now();
    assert_eq!(robot.cancel_goal(&id).await.unwrap(), "canceled");
    let latency = started.elapsed().as_secs_f64() * 1000.0;
    let stopped = state(&robot).await;
    tokio::time::sleep(Duration::from_secs(1)).await;
    let held = state(&robot).await;
    let drift = dist_mm(tcp_pos(&stopped), tcp_pos(&held));
    (latency, moving, drift, held)
}

fn median(mut v: Vec<f64>) -> f64 {
    v.sort_by(f64::total_cmp);
    v[v.len() / 2]
}

#[tokio::test]
#[ignore = "requires MuJoCo, offscreen GL and fetched Flexiv Rizon 4 assets (see docs/flexiv-sim.md)"]
async fn flexiv_cancel_latency_and_drift_five_runs() {
    let robot = start_flexiv("keepout").await;
    let jpeg = robot
        .observe("image", json!({"camera": "studio"}))
        .await
        .unwrap()
        .into_bytes()
        .unwrap();
    let image = Image::decode(&jpeg).unwrap();
    assert_eq!((image.width, image.height, image.channels), (640, 480, 3));
    drop(robot);

    let pick = [
        ("move_ee", json!({"pos": [0.36, 0.0, 0.035]})),
        ("grip", json!({"action": "close"})),
    ];
    for (name, setup, target) in [
        ("free probe", &[][..], json!({"pos": [0.12, 0.20, 0.2]})),
        ("50 g lift", &pick[..], json!({"pos": [0.36, 0.0, 0.28]})),
    ] {
        let (mut latency, mut moving, mut drift) = (vec![], vec![], vec![]);
        for _ in 0..5 {
            let (l, m, d, held) = cancel_once(setup, target.clone()).await;
            assert!(d < 0.1, "{name}: drift {d:.4} mm");
            assert!(l < 1000.0, "{name}: cancel {l:.1} ms");
            if !setup.is_empty() {
                assert_eq!(held["gripper"]["holding"], true, "{name}: dropped the box");
            }
            latency.push(l);
            moving.push(m);
            drift.push(d);
        }
        eprintln!(
            "Flexiv {name}: cancel median {:.1} ms max {:.1} ms, peak qd {:.2}-{:.2} rad/s, max 1 s drift {:.4} mm",
            median(latency.clone()),
            latency.iter().copied().fold(0.0, f64::max),
            moving.iter().copied().fold(f64::INFINITY, f64::min),
            moving.iter().copied().fold(0.0, f64::max),
            drift.iter().copied().fold(0.0, f64::max),
        );
    }
}
