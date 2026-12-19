//! Live CPU MuJoCo conformance tests for the Kinova Gen3 7-DOF driver.
//!
//! MuJoCo simulation only, never tested on physical hardware (no Kortex API,
//! no network connection to an arm). See `docs/kinova-sim.md` for MuJoCo and
//! Menagerie asset setup.

use std::sync::Arc;
use std::time::{Duration, Instant};

use efferent::conformance::{CheckOutcome, run_driver_suite};
use efferent::driver::{Driver, FaultKind};
use efferent::ext::ExtRobot;
use efferent::vision::Image;
use serde_json::{Value, json};
use tokio::process::Command;

const DRIVER_BIN: &str = r#""${EFFERENT_MUJOCO_PYTHON:-$HOME/.local/share/efferent-mujoco/bin/python3}" tools/drivers/kinova_mujoco_driver.py"#;
const SCENES: [&str; 2] = ["default", "keepout"];

fn driver_cmd(scene: &str) -> String {
    format!("{DRIVER_BIN} --scene {scene}")
}

async fn start_kinova(scene: &str) -> Arc<ExtRobot> {
    let robot = ExtRobot::start(&driver_cmd(scene))
        .await
        .unwrap_or_else(|e| panic!("start MuJoCo Kinova driver ({scene}): {e}"));
    assert_eq!(robot.hello().driver, "mujoco-kinova");
    assert_eq!(robot.hello().robot.as_deref(), Some("kinova-gen3-7dof"));
    assert!(robot.hello().simulated);
    assert!(robot.hello().recover);
    assert_eq!(robot.hello().deadman_ms, 500);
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
#[ignore = "requires MuJoCo, offscreen GL, and fetched Kinova Gen3 assets (see docs/kinova-sim.md)"]
async fn kinova_mujoco_conformance_all_scenes() {
    for scene in SCENES {
        let robot = start_kinova(scene).await;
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
        // One arm and one gripper share a lock: there is no independent goal to keep running.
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
#[ignore = "requires MuJoCo, offscreen GL, and fetched Kinova Gen3 assets (see docs/kinova-sim.md)"]
async fn kinova_mujoco_cli_conformance_all_scenes() {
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
        assert!(
            checks.iter().all(|c| c["status"] != "FAIL"),
            "scene={scene}: {report}"
        );
    }
}

fn tcp_pos(state: &Value) -> [f64; 3] {
    serde_json::from_value(state["tcp"]["pos"].clone()).unwrap()
}

fn dist_mm(a: [f64; 3], b: [f64; 3]) -> f64 {
    a.into_iter()
        .zip(b)
        .map(|(x, y)| (x - y).powi(2))
        .sum::<f64>()
        .sqrt()
        * 1000.0
}

async fn state(robot: &ExtRobot) -> Value {
    robot
        .observe("state", json!({}))
        .await
        .unwrap()
        .into_json()
        .unwrap()
}

/// Five fresh drivers: start the probe, cancel it after 600 ms and read the TCP
/// again 1 s later. Prints the cancel latency and drift recorded in the docs.
#[tokio::test]
#[ignore = "requires MuJoCo, offscreen GL, and fetched Kinova Gen3 assets (see docs/kinova-sim.md)"]
async fn kinova_mujoco_cancel_latency_and_drift() {
    let mut latencies = Vec::new();
    for run in 1..=5 {
        let robot = start_kinova("default").await;
        let goal = robot
            .start("move_ee", json!({"pos": [0.12, 0.20, 0.2]}))
            .await
            .unwrap();
        tokio::time::sleep(Duration::from_millis(600)).await;
        let moving = state(&robot).await;
        let speed = moving["qd"].as_array().unwrap()[..7]
            .iter()
            .map(|v| v.as_f64().unwrap().abs())
            .fold(0.0, f64::max);

        let started = Instant::now();
        assert_eq!(robot.cancel_goal(&goal).await.unwrap(), "canceled");
        let latency = started.elapsed();
        let stopped = state(&robot).await;
        tokio::time::sleep(Duration::from_secs(1)).await;
        let held = state(&robot).await;
        let drift = dist_mm(tcp_pos(&stopped), tcp_pos(&held));
        assert!(drift < 0.1, "run {run}: drift {drift:.4} mm");
        robot.alive().await.unwrap();
        eprintln!(
            "Kinova run {run}: peak joint speed {speed:.2} rad/s, cancel {latency:.1?}, 1 s drift {drift:.4} mm"
        );
        latencies.push(latency);
    }
    latencies.sort();
    eprintln!("Kinova median cancel {:.1?}", latencies[2]);
}

#[tokio::test]
#[ignore = "requires MuJoCo, offscreen GL, and fetched Kinova Gen3 assets (see docs/kinova-sim.md)"]
async fn kinova_mujoco_protective_stop_recovers_and_camera() {
    let robot = start_kinova("keepout").await;
    for camera in ["desk", "studio"] {
        let jpeg = robot
            .observe("image", json!({"camera": camera}))
            .await
            .unwrap()
            .into_bytes()
            .unwrap();
        let image = Image::decode(&jpeg).unwrap();
        assert_eq!((image.width, image.height, image.channels), (640, 480, 3));
    }

    // The fingertips end 6 mm below the TCP: driving it to 5 mm puts a finger on the bench.
    let goal = robot
        .start("move_ee", json!({"pos": [0.36, 0.1, 0.005]}))
        .await
        .unwrap();
    let done = robot.goal(&goal, Duration::from_secs(10)).await.unwrap();
    assert_eq!(done.status, "aborted");
    assert!(
        done.message.starts_with("collision reflex: "),
        "{}",
        done.message
    );
    assert_eq!(
        robot.alive().await.unwrap_err().fault(),
        Some(FaultKind::Recoverable)
    );
    // The heartbeat keeps the fault recoverable while a person decides, well past the deadman.
    tokio::time::sleep(Duration::from_millis(1500)).await;
    assert_eq!(
        robot.alive().await.unwrap_err().fault(),
        Some(FaultKind::Recoverable)
    );
    assert!(
        robot
            .start("grip", json!({"action": "close"}))
            .await
            .is_err()
    );
    robot.recover().await.unwrap();
    robot.alive().await.unwrap();

    // Backing out of the resting contact is allowed; the arm lifts clear.
    let goal = robot
        .start("move_ee", json!({"pos": [0.36, 0.1, 0.1]}))
        .await
        .unwrap();
    let done = robot.goal(&goal, Duration::from_secs(10)).await.unwrap();
    assert_eq!(done.status, "succeeded", "{}", done.message);
    assert!(tcp_pos(&state(&robot).await)[2] > 0.099);
}
