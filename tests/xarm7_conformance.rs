//! Live CPU MuJoCo conformance tests for the UFACTORY xArm 7 driver.
//!
//! Simulation only (no real xArm or hardware SDK).
//! See `docs/xarm7-sim.md` for MuJoCo and Menagerie asset setup.

use std::sync::Arc;
use std::time::{Duration, Instant};

use efferent::conformance::{CheckOutcome, run_driver_suite};
use efferent::driver::{Driver, FaultKind};
use efferent::ext::ExtRobot;
use efferent::vision::Image;
use serde_json::{Value, json};
use tokio::process::Command;

const DRIVER_BIN: &str = r#""${EFFERENT_MUJOCO_PYTHON:-$HOME/.local/share/efferent-mujoco/bin/python3}" tools/drivers/xarm7_mujoco_driver.py"#;
const SCENES: [&str; 2] = ["default", "keepout"];

fn driver_cmd(scene: &str) -> String {
    format!("{DRIVER_BIN} --scene {scene}")
}

async fn start_xarm7(scene: &str) -> Arc<ExtRobot> {
    let robot = ExtRobot::start(&driver_cmd(scene))
        .await
        .unwrap_or_else(|e| panic!("start MuJoCo xArm 7 driver ({scene}): {e}"));
    assert_eq!(robot.hello().driver, "mujoco-xarm7");
    assert_eq!(robot.hello().robot.as_deref(), Some("ufactory-xarm7"));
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
#[ignore = "requires MuJoCo, offscreen GL, and fetched xArm 7 assets (see docs/xarm7-sim.md)"]
async fn xarm7_mujoco_conformance_all_scenes() {
    for scene in SCENES {
        let robot = start_xarm7(scene).await;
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
    }
}

#[tokio::test]
#[ignore = "requires MuJoCo, offscreen GL, and fetched xArm 7 assets (see docs/xarm7-sim.md)"]
async fn xarm7_mujoco_cli_conformance_all_scenes() {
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

async fn stopped_tcp(robot: &ExtRobot) -> [f64; 3] {
    let state = robot
        .observe("state", json!({}))
        .await
        .unwrap()
        .into_json()
        .unwrap();
    let speeds = state["qd"].as_array().unwrap();
    assert_eq!(speeds.len(), 13);
    assert!(speeds.iter().all(|v| v.as_f64().unwrap().abs() < 1e-4));
    serde_json::from_value(state["tcp"]["pos"].clone()).unwrap()
}

#[tokio::test]
#[ignore = "requires MuJoCo, offscreen GL, and fetched xArm 7 assets (see docs/xarm7-sim.md)"]
async fn xarm7_cancel_drift_and_camera() {
    let robot = start_xarm7("default").await;
    let jpeg = robot
        .observe("image", json!({"camera":"desk"}))
        .await
        .unwrap()
        .into_bytes()
        .unwrap();
    let image = Image::decode(&jpeg).unwrap();
    assert_eq!((image.width, image.height, image.channels), (640, 480, 3));

    for y in [0.18, -0.18, 0.18, -0.18, 0.18] {
        let goal = robot
            .start("move_ee", json!({"pos":[0.36, y, 0.2]}))
            .await
            .unwrap();
        tokio::time::sleep(Duration::from_millis(500)).await;
        let started = Instant::now();
        assert_eq!(robot.cancel_goal(&goal).await.unwrap(), "canceled");
        let latency = started.elapsed();
        let stopped = stopped_tcp(&robot).await;
        tokio::time::sleep(Duration::from_secs(1)).await;
        let held = stopped_tcp(&robot).await;
        let drift = stopped
            .into_iter()
            .zip(held)
            .map(|(a, b)| (a - b).powi(2))
            .sum::<f64>()
            .sqrt()
            * 1000.;
        assert!(drift < 0.1, "drift {drift:.6} mm");
        eprintln!("xArm 7 cancel {latency:.2?}, drift {drift:.8} mm");
    }
}
