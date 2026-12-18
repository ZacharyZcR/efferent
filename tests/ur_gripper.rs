//! Exercise the UR driver's real stdio loop with mocked RTDE interfaces.

use std::sync::Arc;
use std::time::Duration;

use efferent::conformance;
use efferent::driver::Driver;
use efferent::ext::ExtRobot;
use serde_json::json;

#[tokio::test(flavor = "current_thread")]
async fn ur_probe_and_grip_follow_the_handshake() {
    for flags in ["", "--gripper tool-do --gripper-pin 1"] {
        let cmd = format!("python3 -m tools.drivers.test_ur_rtde_driver {flags}");
        let driver = Arc::new(ExtRobot::start(&cmd).await.unwrap());
        let caps = driver.capabilities();
        let args = json!({"action": "close"});
        if flags.is_empty() {
            assert!(!caps.supports_command("grip"));
            assert!(driver.start("grip", args).await.is_err());
        } else {
            let grip = caps.command("grip").unwrap();
            assert!(!grip.resumable);
            assert_eq!(grip.result_key.as_deref(), Some("gripper"));
            let id = driver.start("grip", args).await.unwrap();
            let goal = driver.goal(&id, Duration::from_secs(1)).await.unwrap();
            assert_eq!(goal.status, "succeeded");
            assert_eq!(goal.result, json!({"open": false, "holding": null}));
        }

        let probe = caps.probe.as_ref().unwrap();
        assert_eq!(probe.start.command, "move_ee");
        assert_eq!(probe.hold_pos.as_deref(), Some("/tcp/pos"));
        let report = conformance::run_driver_suite(driver, |_| {}).await;
        assert_eq!(
            report.passed(),
            [
                "unknown_goal_fails_closed",
                "unsupported_command_fails_closed",
                "cancel_confirms_hold",
                "cancel_hold_drift",
            ]
        );
    }
}
