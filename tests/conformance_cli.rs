use std::process::Output;
use std::time::Duration;

use serde_json::Value;
use tokio::process::Command;
use tokio::time::timeout;

async fn check(driver: &str, args: &[&str]) -> Output {
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_efferent"));
    cmd.args(["conformance", "--driver-cmd", driver])
        .args(args)
        .kill_on_drop(true);
    timeout(Duration::from_secs(15), cmd.output())
        .await
        .expect("conformance timed out")
        .unwrap()
}

#[tokio::test(flavor = "current_thread")]
async fn reference_driver_passes_with_default_brake_and_heartbeat() {
    let out = check("python3 tools/drivers/fake_arm.py", &[]).await;
    assert!(out.status.success(), "{out:?}");
    let text = String::from_utf8(out.stdout).unwrap();
    assert!(
        text.contains("PASS busy_or_braking_refuses_conflicts"),
        "{text}"
    );
    assert!(text.contains("PASS deadman_latch"), "{text}");
    assert!(text.contains("SKIP deadman_stop"), "{text}");
    assert!(text.contains("ms"), "{text}");
}

#[tokio::test(flavor = "current_thread")]
async fn refused_cancel_fails_the_suite() {
    let out = check("python3 tools/drivers/fake_arm.py --refuse-cancel", &[]).await;
    assert_eq!(out.status.code(), Some(1), "{out:?}");
    let text = String::from_utf8(out.stdout).unwrap();
    assert!(text.contains("FAIL") && text.contains("refused"), "{text}");
    assert!(!String::from_utf8_lossy(&out.stderr).contains("panicked"));
}

#[tokio::test(flavor = "current_thread")]
async fn handshake_failure_is_reported_as_json() {
    let out = check("echo invalid", &["--json"]).await;
    assert_eq!(out.status.code(), Some(1), "{out:?}");
    let report: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(report["checks"][0]["status"], "FAIL");
    assert!(
        report["checks"][0]["reason"]
            .as_str()
            .unwrap()
            .contains("startup")
    );
}

async fn check_starter(command: &str) {
    let out = check(command, &["--json"]).await;
    assert!(out.status.success(), "{out:?}");
    let report: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert!(report["elapsed_ms"].is_u64());
    let checks = report["checks"].as_array().unwrap();
    let find = |name: &str| checks.iter().find(|c| c["check"] == name).unwrap();
    for name in [
        "cancel_confirms_hold",
        "cancel_hold_drift",
        "deadman_latch",
        "deadman_stop",
    ] {
        assert_eq!(find(name)["status"], "PASS", "{report}");
    }
    let conflict = find("busy_or_braking_refuses_conflicts");
    assert_eq!(conflict["status"], "SKIP");
    assert!(conflict["reason"].is_string());
}

#[tokio::test(flavor = "current_thread")]
async fn python_starter_passes() {
    check_starter("python3 tools/drivers/starter_python.py").await;
}

#[tokio::test(flavor = "current_thread")]
async fn rust_starter_passes_offline() {
    // Keep a cold build outside the driver's handshake timeout.
    let mut build = Command::new(env!("CARGO"));
    build
        .current_dir("tools/drivers/starter_rust")
        .args(["build", "--locked", "--offline", "--target-dir", "target"])
        .kill_on_drop(true);
    let status = timeout(Duration::from_secs(60), build.status())
        .await
        .expect("starter build timed out")
        .unwrap();
    assert!(status.success());
    check_starter("tools/drivers/starter_rust/target/debug/starter-rust").await;
}

#[tokio::test(flavor = "current_thread")]
async fn deadman_requires_a_persistent_latch_and_a_live_process() {
    // With no probe, the suite only sends invalid requests and heartbeats.
    for action in [
        "pass",
        "break",
        r#"reply = dict(error="one-time rejection")"#,
    ] {
        let driver = format!(
            r#"python3 -u -c '
import json, sys, time
print(json.dumps(dict(op="hello", version=1, driver="broken", deadman_ms=100,
                      capabilities=dict(commands=[]))))
last = time.monotonic()
for line in sys.stdin:
    req = json.loads(line)
    reply = dict(ok=True) if req["op"] == "alive" else dict(error="unknown")
    if time.monotonic() - last >= 0.1:
        {action}
    last = time.monotonic()
    print(json.dumps(dict(id=req["id"], **reply)))'"#
        );
        let out = check(&driver, &["--json"]).await;
        assert_eq!(out.status.code(), Some(1), "{out:?}");
        let report: Value = serde_json::from_slice(&out.stdout).unwrap();
        let failure = report["checks"].as_array().unwrap().last().unwrap();
        assert_eq!(failure["check"], "deadman");
        assert_eq!(failure["status"], "FAIL");
    }
}
