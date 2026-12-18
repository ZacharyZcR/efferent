//! Live CPU physics and offscreen rendering. See docs/mujoco.md for setup.

use std::sync::Arc;
use std::time::{Duration, Instant};

use efferent::conformance::{CheckOutcome, run_driver_suite};
use efferent::driver::{Driver, FaultKind};
use efferent::ext::ExtRobot;
use efferent::vision::Image;
use serde_json::{Value, json};

async fn gantry() -> Arc<ExtRobot> {
    let cmd = r#""${EFFERENT_MUJOCO_PYTHON:-$HOME/.local/share/efferent-mujoco/bin/python3}" tools/drivers/mujoco_driver.py"#;
    let robot = ExtRobot::start(cmd).await.expect("start MuJoCo driver");
    assert_eq!(robot.hello().driver, "mujoco");
    assert!(robot.hello().simulated);
    Arc::new(robot)
}

#[tokio::test]
#[ignore = "requires MuJoCo and offscreen GL (see docs/mujoco.md)"]
async fn mujoco_conformance() {
    let robot = gantry().await;
    let driver = robot.clone();
    // Keep the heartbeat running while the generic suite sleeps.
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
        ]
    );
    assert_eq!(
        report.skipped()[0].0,
        "cancel_by_id_does_not_affect_other_goals"
    );
    assert_eq!(
        robot.check_deadman().await.unwrap(),
        CheckOutcome::Passed("deadman_stop")
    );
    assert_eq!(
        robot.alive().await.unwrap_err().fault(),
        Some(FaultKind::Fatal)
    );
}

async fn state(robot: &ExtRobot) -> Value {
    robot
        .observe("state", json!({}))
        .await
        .unwrap()
        .into_json()
        .unwrap()
}

async fn frame(robot: &ExtRobot) -> Vec<u8> {
    let jpeg = robot
        .observe("image", json!({"camera": "desk"}))
        .await
        .unwrap()
        .into_bytes()
        .unwrap();
    let image = Image::decode(&jpeg).unwrap();
    assert_eq!((image.width, image.height, image.channels), (640, 480, 3));
    jpeg
}

async fn execute(robot: &ExtRobot, command: &str, args: Value) -> Value {
    let id = robot.start(command, args).await.unwrap();
    let end = robot.goal(&id, Duration::from_secs(5)).await.unwrap();
    assert_eq!(end.status, "succeeded", "{end:?}");
    end.result
}

fn drift_mm(before: &Value, after: &Value) -> f64 {
    let pos = |s: &Value| serde_json::from_value::<[f64; 3]>(s["tcp"]["pos"].clone()).unwrap();
    pos(before)
        .into_iter()
        .zip(pos(after))
        .map(|(a, b)| (a - b).powi(2))
        .sum::<f64>()
        .sqrt()
        * 1000.
}

#[tokio::test]
#[ignore = "requires MuJoCo and offscreen GL (see docs/mujoco.md)"]
async fn pick_interrupt_and_release() {
    let robot = gantry().await;
    let initial = frame(&robot).await;
    execute(
        &robot,
        "move_ee",
        json!({"pos":[0.36, 0, 0.03], "quat_xyzw":[0,0,0,1]}),
    )
    .await;
    let grip = execute(&robot, "grip", json!({"action":"close"})).await;
    assert_eq!(grip["holding"], true);
    let lift = robot
        .start("move_ee", json!({"pos":[0.36,0,0.28]}))
        .await
        .unwrap();
    tokio::time::sleep(Duration::from_millis(600)).await;
    let moving = state(&robot).await;
    assert!(moving["qd"][2].as_f64().unwrap() > 0.1);
    let started = Instant::now();
    assert_eq!(robot.cancel_goal(&lift).await.unwrap(), "canceled");
    let latency = started.elapsed();
    let stopped = state(&robot).await;
    assert!(stopped["qd"][2].as_f64().unwrap().abs() < 0.0001);
    tokio::time::sleep(Duration::from_secs(1)).await;
    let held = state(&robot).await;
    let drift = drift_mm(&stopped, &held);
    assert!(drift < 0.1);
    assert_eq!(held["gripper"]["holding"], true);
    let height = held["box"]["pos"][2].as_f64().unwrap();
    assert!((0.08..0.25).contains(&height));
    let lifted = frame(&robot).await;
    assert_ne!(initial, lifted);
    eprintln!(
        "cancel {latency:.2?}, drift {drift:.6} mm, box z {height:.5} m, 640x480 JPEG {}/{} bytes",
        initial.len(),
        lifted.len()
    );
    let release = execute(&robot, "grip", json!({"action":"open"})).await;
    assert_eq!(release["holding"], false);
    let dropped = state(&robot).await;
    assert!((dropped["box"]["pos"][2].as_f64().unwrap() - 0.03).abs() < 0.001);
}

#[tokio::test]
#[ignore = "requires MuJoCo and offscreen GL (see docs/mujoco.md)"]
async fn reject_out_of_range_and_abort_on_table_contact() {
    let robot = gantry().await;
    assert!(
        robot
            .start("move_ee", json!({"pos":[0.36,0,0.004]}))
            .await
            .is_err()
    );
    let id = robot
        .start("move_ee", json!({"pos":[0.36,0,0.005]}))
        .await
        .unwrap();
    let end = robot.goal(&id, Duration::from_secs(5)).await.unwrap();
    assert_eq!(end.status, "aborted", "{end:?}");
    assert!(end.pos_err_mm.as_f64().unwrap() > 10.);
    robot.alive().await.unwrap();
}
