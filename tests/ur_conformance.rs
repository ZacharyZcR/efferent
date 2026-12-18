//! Live URSim conformance test (ignored by default; requires a local URSim container
//! and a venv with `ur_rtde`, see `docs/ur.md`).
//!
//! Run with:
//!   URSIM_PYTHON=~/.local/share/efferent-ur/bin/python \
//!   cargo test --test ur_conformance -- --ignored --nocapture

use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;

use efferent::conformance;
use efferent::driver::{Capabilities, CommandSpec, LegacyRobotAdapter, ProbeCall, ProbeSpec};
use efferent::ext::ExtRobot;
use efferent::robot::{Arm, Robot};
use serde_json::json;

fn ur_driver_cmd(deadman_ms: u64) -> String {
    let py = std::env::var("URSIM_PYTHON").unwrap_or_else(|_| {
        let home = std::env::var("HOME").expect("HOME set");
        format!("{home}/.local/share/efferent-ur/bin/python")
    });
    let host = std::env::var("URSIM_HOST").unwrap_or_else(|_| "127.0.0.1".into());
    let script = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tools/drivers/ur_rtde_driver.py")
        .display()
        .to_string();
    format!(
        "{py} {script} --host {host} --deadman-ms {deadman_ms} --speed 0.15 --accel 0.5 --stop-decel 2.0 --disable-remote-check"
    )
}

#[tokio::test]
#[ignore = "requires a running local URSim container and ur_rtde venv (see docs/ur.md)"]
async fn ursim_passes_applicable_driver_conformance_checks() {
    let ext = Arc::new(
        ExtRobot::start_with_timeouts(
            &ur_driver_cmd(2000),
            Duration::from_secs(15),
            Duration::from_secs(10),
        )
        .await
        .expect("connect ExtRobot to ur_rtde_driver.py + URSim"),
    );
    assert_eq!(ext.hello().driver, "ur-rtde");
    ext.alive().await.expect("URSim should be alive");

    // 1. G1-D-specific operations must be explicitly refused as unsupported.
    let grip_err = ext.grip(Arm::Left, true).await.unwrap_err().to_string();
    assert!(grip_err.contains("unsupported"), "{grip_err}");
    let drive_err = ext.drive(-0.2, 0.0).await.unwrap_err().to_string();
    assert!(drive_err.contains("unsupported"), "{drive_err}");
    let right_err = ext
        .move_ee(Arm::Right, [-0.2, -0.4, 0.25], [0.0, 1.0, 0.0, 0.0])
        .await
        .unwrap_err()
        .to_string();
    assert!(right_err.contains("unsupported"), "{right_err}");

    // 2. Run capability-driven conformance suite (single-arm UR capabilities
    // automatically skip conflict/independent checks and report the reasons).
    let ur_caps = Capabilities {
        driver: "ur-rtde".into(),
        robot: "ur-e-series".into(),
        commands: vec![CommandSpec {
            name: "move_ee".into(),
            resumable: true,
        }],
        observations: vec!["state".into()],
        probe: Some(ProbeSpec {
            start: ProbeCall {
                command: "move_ee".into(),
                args: json!({
                    "arm": "left",
                    "pos": [0.40, 0.15, 0.78],
                    "quat_xyzw": [0.0, 0.5736, 0.0, 0.8192],
                }),
            },
            conflict: None,
            independent: None,
            brakes: false,
        }),
    };
    let drv = Arc::new(LegacyRobotAdapter::new(ext, ur_caps));
    let report = conformance::run_driver_suite(drv, |dt| {
        std::thread::sleep(dt.min(Duration::from_millis(500)));
    })
    .await;
    assert_eq!(
        report.passed(),
        [
            "unknown_goal_fails_closed",
            "unsupported_command_fails_closed",
            "cancel_confirms_hold",
        ]
    );
    assert_eq!(report.skipped().len(), 2);
}
