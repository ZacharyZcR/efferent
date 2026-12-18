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
use efferent::driver::Driver;
use efferent::ext::ExtRobot;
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

    // 1. Unsupported commands and observations must fail closed.
    let grip_err = ext
        .start("grip", json!({"close": true}))
        .await
        .unwrap_err()
        .to_string();
    assert!(grip_err.contains("unsupported"), "{grip_err}");
    let drive_err = ext
        .start("drive", json!({"forward_m": -0.2, "turn_rad": 0.0}))
        .await
        .unwrap_err()
        .to_string();
    assert!(drive_err.contains("unsupported"), "{drive_err}");
    let find_err = ext
        .observe("find", json!({"query": "apple"}))
        .await
        .unwrap_err()
        .to_string();
    assert!(find_err.contains("unsupported"), "{find_err}");

    // Verify UR state exposes `/tcp/pos` cleanly (no G1-D `"left"` alias).
    let state = ext
        .observe("state", json!({}))
        .await
        .expect("observe state")
        .into_json()
        .expect("state is JSON");
    assert!(state.pointer("/tcp/pos").is_some(), "{state}");
    assert!(
        state.get("left").is_none(),
        "UR state must not fake G1-D left key: {state}"
    );

    // 2. Run capability-driven conformance suite directly against ExtRobot using
    // the live probe computed by ur_rtde_driver.py during hello.
    let report = conformance::run_driver_suite(ext, |dt| {
        std::thread::sleep(dt.min(Duration::from_millis(500)));
    })
    .await;
    assert_eq!(
        report.passed(),
        [
            "unknown_goal_fails_closed",
            "unsupported_command_fails_closed",
            "cancel_confirms_hold",
            "cancel_hold_drift",
        ]
    );
    let skipped: Vec<&str> = report.skipped().into_iter().map(|(c, _)| c).collect();
    assert_eq!(
        skipped,
        [
            "busy_or_braking_refuses_conflicts",
            "cancel_by_id_does_not_affect_other_goals",
        ]
    );
}
