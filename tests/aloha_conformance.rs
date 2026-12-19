//! Live CPU MuJoCo conformance tests for the ALOHA 2 bimanual workcell driver.
//!
//! MuJoCo simulation only: no ALOHA, ViperX or Interbotix hardware, SDK, serial
//! or USB port is involved. See `docs/aloha-sim.md` for MuJoCo and Menagerie
//! asset setup.

use std::sync::Arc;
use std::time::{Duration, Instant};

use efferent::conformance::{CheckOutcome, run_driver_suite};
use efferent::driver::{Driver, FaultKind};
use efferent::ext::ExtRobot;
use efferent::vision::Image;
use serde_json::{Value, json};
use tokio::process::Command;

const DRIVER_BIN: &str = r#""${EFFERENT_MUJOCO_PYTHON:-$HOME/.local/share/efferent-mujoco/bin/python3}" tools/drivers/aloha_mujoco_driver.py"#;
const SCENES: [&str; 2] = ["default", "bimanual_handover"];

fn driver_cmd(scene: &str) -> String {
    format!("{DRIVER_BIN} --scene {scene}")
}

async fn start_aloha(scene: &str) -> Arc<ExtRobot> {
    let robot = ExtRobot::start(&driver_cmd(scene))
        .await
        .unwrap_or_else(|e| panic!("start MuJoCo ALOHA driver ({scene}): {e}"));
    assert_eq!(robot.hello().driver, "mujoco-aloha");
    assert_eq!(
        robot.hello().robot.as_deref(),
        Some("aloha-2-vx300s-bimanual")
    );
    assert!(robot.hello().simulated);
    assert!(robot.hello().recover);
    let caps = robot.capabilities();
    assert!(caps.command("move_ee").unwrap().resumable);
    assert!(caps.command("move_j").unwrap().resumable);
    let grip = caps.command("grip").unwrap();
    assert!(!grip.resumable);
    assert_eq!(grip.result_key.as_deref(), Some("gripper"));
    let probe = caps.probe.as_ref().unwrap();
    assert_eq!(probe.hold_pos.as_deref(), Some("/left/tcp/pos"));
    Arc::new(robot)
}

#[tokio::test]
#[ignore = "requires MuJoCo, offscreen GL, and fetched ALOHA assets (see docs/aloha-sim.md)"]
async fn aloha_mujoco_conformance_all_scenes() {
    for scene in SCENES {
        let robot = start_aloha(scene).await;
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
#[ignore = "requires MuJoCo, offscreen GL, and fetched ALOHA assets (see docs/aloha-sim.md)"]
async fn aloha_mujoco_cli_conformance_all_scenes() {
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

fn tcp_pos(state: &Value, side: &str) -> [f64; 3] {
    serde_json::from_value(state[side]["tcp"]["pos"].clone()).unwrap()
}

fn dist_mm(a: [f64; 3], b: [f64; 3]) -> f64 {
    a.into_iter()
        .zip(b)
        .map(|(x, y)| (x - y).powi(2))
        .sum::<f64>()
        .sqrt()
        * 1000.0
}

#[tokio::test]
#[ignore = "requires MuJoCo, offscreen GL, and fetched ALOHA assets (see docs/aloha-sim.md)"]
async fn aloha_mujoco_cancel_drift_and_camera() {
    let robot = start_aloha("bimanual_handover").await;
    let jpeg = robot
        .observe("image", json!({"camera": "overhead_cam"}))
        .await
        .unwrap()
        .into_bytes()
        .unwrap();
    let image = Image::decode(&jpeg).unwrap();
    assert_eq!((image.width, image.height, image.channels), (640, 480, 3));

    let goal = robot
        .start(
            "move_ee",
            json!({"arm": "left", "pos": [-0.06, 0.12, 0.16]}),
        )
        .await
        .unwrap();
    tokio::time::sleep(Duration::from_millis(500)).await;

    let started = Instant::now();
    assert_eq!(robot.cancel_goal(&goal).await.unwrap(), "canceled");
    let latency = started.elapsed();

    let stopped = robot
        .observe("state", json!({}))
        .await
        .unwrap()
        .into_json()
        .unwrap();
    tokio::time::sleep(Duration::from_secs(1)).await;
    let held = robot
        .observe("state", json!({}))
        .await
        .unwrap()
        .into_json()
        .unwrap();

    let drift_left = dist_mm(tcp_pos(&stopped, "left"), tcp_pos(&held, "left"));
    let drift_right = dist_mm(tcp_pos(&stopped, "right"), tcp_pos(&held, "right"));
    assert!(drift_left < 0.1, "left drift {drift_left:.4} mm");
    assert!(drift_right < 0.1, "right drift {drift_right:.4} mm");
    eprintln!(
        "ALOHA cancel {latency:.2?}, left drift {drift_left:.6} mm, right drift {drift_right:.6} mm"
    );
}
