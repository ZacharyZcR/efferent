//! Exercise each executable against an offline hello, before a model request or motion.
use serde_json::json;
use std::process::Command;

#[test]
fn vision_requires_simulation_and_images_on_run_serve_and_eval() {
    let dir = std::env::temp_dir().join(format!("universal-vision-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    for action in ["run", "serve", "eval"] {
        for (simulated, images, error) in [(false, true, "simulated=true"), (true, false, "image")]
        {
            let mut caps = json!({
                "driver":"fake","robot":"fake","simulated":simulated,
                "workspace":{"arms":1,"x":[0,1],"y":[0,1],"z":[0,1]},
                "commands":[{"name":"move_ee","resumable":true},{"name":"grip","resumable":false}],
                "observations":["state"]
            });
            if images {
                caps["observations"] = json!(["state", "image"]);
            }
            let hello = json!({"op":"hello","driver":"fake","version":1,"deadman_ms":500,"capabilities":caps});
            let driver = format!("echo '{hello}'; cat >/dev/null # {{scene}} {{physics_log}}");
            let mut cmd = if action == "eval" {
                let mut cmd = Command::new(env!("CARGO_BIN_EXE_efferent-eval"));
                cmd.arg("--out").arg(error);
                cmd
            } else {
                let mut cmd = Command::new(env!("CARGO_BIN_EXE_efferent"));
                cmd.arg(action);
                cmd
            };
            let output = cmd
                .current_dir(&dir)
                .args([
                    "--pack",
                    "universal",
                    "--robot",
                    "ext",
                    "--perception",
                    "vision",
                    "--provider",
                    "openai",
                    "--key",
                    "none",
                    "--base-url",
                    "http://localhost:1",
                    "--model",
                    "offline",
                    "--driver-cmd",
                    &driver,
                ])
                .output()
                .unwrap();
            let err = String::from_utf8_lossy(&output.stderr);
            assert!(
                !output.status.success() && err.contains(error),
                "{action}: {err}"
            );
        }
    }
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn vision_rejects_scripted_before_launch() {
    let output = Command::new(env!("CARGO_BIN_EXE_efferent-eval"))
        .args([
            "--pack",
            "universal",
            "--robot",
            "ext",
            "--perception",
            "vision",
            "--scripted",
        ])
        .output()
        .unwrap();
    assert!(!output.status.success());
    assert!(String::from_utf8_lossy(&output.stderr).contains("unsupported: --scripted"));
}
