//! CLI guards run before opening a driver, log, or model connection.
use std::process::Command;

#[test]
fn raw_control_requires_the_room_pack_on_run_and_serve() {
    for command in ["run", "serve"] {
        for pack in ["g1d", "universal", "tabletop"] {
            let output = Command::new(env!("CARGO_BIN_EXE_efferent"))
                .args([
                    command,
                    "--pack",
                    pack,
                    "--control",
                    "raw",
                    "--robot",
                    "ext",
                    "--driver-cmd",
                    "this-driver-must-not-start",
                    "--provider",
                    "openai",
                    "--key",
                    "none",
                    "--base-url",
                    "http://127.0.0.1:1",
                    "--model",
                    "offline",
                ])
                .output()
                .unwrap();
            let error = String::from_utf8_lossy(&output.stderr);
            assert!(!output.status.success());
            assert!(
                error.contains("--control raw requires --pack room_tidy"),
                "{command}/{pack}: {error}"
            );
        }
    }
}

#[test]
fn raw_control_does_not_relax_room_driver_requirements() {
    for command in ["run", "serve"] {
        let output = Command::new(env!("CARGO_BIN_EXE_efferent"))
            .args([
                command,
                "--pack",
                "room_tidy",
                "--control",
                "raw",
                "--robot",
                "sim",
                "--provider",
                "openai",
                "--key",
                "none",
                "--base-url",
                "http://127.0.0.1:1",
                "--model",
                "offline",
            ])
            .output()
            .unwrap();
        let error = String::from_utf8_lossy(&output.stderr);
        assert!(!output.status.success());
        assert!(
            error.contains("--pack room_tidy requires --robot ext"),
            "{command}: {error}"
        );
    }
}
