//! Both entry points exercise the mock-only LeRobot bridge over real stdio.

use std::sync::Arc;
use std::time::Duration;

use efferent::conformance::{CheckOutcome, run_driver_suite};
use efferent::driver::{Driver, FaultKind};
use efferent::ext::ExtRobot;
use serde_json::Value;
use tokio::process::Command;

const BRIDGE: &str = "python3 tools/bridges/lerobot_bridge.py --mock --simulated";

async fn passes_the_driver_suite(preset: &str) {
    // The suite sleeps synchronously on this single-thread runtime. Leave room
    // for the full one-second drift check without an intervening heartbeat.
    let cmd = format!("{BRIDGE} --preset {preset} --deadman-ms 1800");
    let driver = Arc::new(ExtRobot::start(&cmd).await.unwrap());
    assert_eq!(driver.hello().driver, "lerobot");
    assert!(driver.hello().simulated);
    assert!(driver.hello().recover);
    let caps = driver.capabilities();
    assert!(caps.command("move_j").unwrap().resumable);
    let grip = caps.command("grip").unwrap();
    assert!(!grip.resumable);
    assert_eq!(grip.result_key.as_deref(), Some("gripper"));
    let probe = caps.probe.as_ref().unwrap();
    assert!(!probe.brakes);
    assert_eq!(probe.hold_pos.as_deref(), Some("/tcp/arm/pos"));

    let report = run_driver_suite(driver.clone(), std::thread::sleep).await;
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
    assert_eq!(report.skipped().len(), 1);
    assert_eq!(
        report.skipped()[0].0,
        "cancel_by_id_does_not_affect_other_goals"
    );
    assert_eq!(
        driver.check_deadman().await.unwrap(),
        CheckOutcome::Passed("deadman_stop")
    );
    assert_eq!(
        driver.alive().await.unwrap_err().fault(),
        Some(FaultKind::Fatal)
    );
}

#[tokio::test]
async fn so101_preset_passes_the_driver_suite() {
    passes_the_driver_suite("so101").await;
}

#[tokio::test]
async fn openarm_7dof_preset_passes_the_driver_suite() {
    passes_the_driver_suite("openarm_7dof").await;
}

#[tokio::test]
async fn aloha_bimanual_preset_passes_cli_including_deadman() {
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_efferent"));
    let driver = format!("{BRIDGE} --preset aloha_bimanual");
    cmd.args(["conformance", "--driver-cmd", &driver, "--json"])
        .kill_on_drop(true);
    let out = tokio::time::timeout(Duration::from_secs(15), cmd.output())
        .await
        .expect("conformance timed out")
        .unwrap();
    assert!(out.status.success(), "{out:?}");
    let report: Value = serde_json::from_slice(&out.stdout).unwrap();
    let checks = report["checks"].as_array().unwrap();
    for name in [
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
            "{report}"
        );
    }
}
