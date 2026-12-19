//! Exercise each CLI's handshake with no model or simulator dependency.
#![cfg(unix)]

use serde_json::json;
use std::process::{Command, Stdio};

#[test]
fn strike_requires_explicit_simulation_before_the_first_request() {
    let dir = std::env::temp_dir().join(format!("strike-guard-{}", std::process::id()));
    std::fs::create_dir(&dir).unwrap();
    let mut hello = json!({"op":"hello","version":1,"driver":"stub","deadman_ms":500,
        "capabilities":{"commands":[],"observations":[]}});
    for simulated in [None, Some(false)] {
        if let Some(flag) = simulated {
            hello["capabilities"]["simulated"] = flag.into();
        }
        for entry in ["run", "serve", "eval"] {
            let mut cli = if entry == "eval" {
                let mut cmd = Command::new(env!("CARGO_BIN_EXE_efferent-eval"));
                cmd.args([
                    "--scripted",
                    "--out",
                    if simulated.is_none() {
                        "missing"
                    } else {
                        "hardware"
                    },
                ]);
                cmd
            } else {
                let mut cmd = Command::new(env!("CARGO_BIN_EXE_efferent"));
                cmd.args([
                    entry,
                    "--hardware-ack",
                    "--provider",
                    "openai",
                    "--base-url",
                    "http://127.0.0.1:9",
                    "--model",
                    "m",
                    "--key",
                    "none",
                ]);
                cmd
            };
            let driver = format!(
                "echo '{hello}'; if read -r line; then echo received > request; fi # {{scene}} {{physics_log}}"
            );
            let out = cli
                .current_dir(&dir)
                .stdin(Stdio::null())
                .args([
                    "--pack",
                    "strike",
                    "--robot",
                    "ext",
                    "--driver-cmd",
                    &driver,
                ])
                .output()
                .unwrap();
            let err = String::from_utf8_lossy(&out.stderr);
            assert!(
                !out.status.success() && err.contains("capabilities.simulated=true"),
                "{entry}: {err}"
            );
            assert!(!dir.join("request").exists(), "{entry} sent a request");
        }
    }
    std::fs::remove_dir_all(dir).unwrap();
}
