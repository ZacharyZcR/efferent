//! External robot driver client (`--robot ext --driver-cmd '<command>'`).
//!
//! Speaks the stdio JSONL v1 protocol specified in `docs/driver-protocol.md`
//! over [`JsonlProcess`] and maintains a background `alive` heartbeat task at
//! half the driver's declared `deadman_ms`.

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use serde_json::{Value, json};
use tokio::task::JoinHandle;

use crate::Error;
use crate::robot::{Arm, Camera, GoalState, Robot, SceneObject};
use crate::stdio::JsonlProcess;

pub const PROTOCOL_VERSION: u64 = 1;
const MIN_DEADMAN_MS: u64 = 100;
const MAX_DEADMAN_MS: u64 = 10_000;
const MIN_HEARTBEAT_MS: u64 = 20;
const STARTUP_TIMEOUT: Duration = Duration::from_secs(15);
const REQUEST_TIMEOUT: Duration = Duration::from_secs(10);
const POLL_STEP: Duration = Duration::from_millis(20);

/// Metadata reported by an external driver in its `hello` line.
#[derive(Clone, Debug)]
pub struct Hello {
    pub driver: String,
    pub robot: Option<String>,
    pub deadman_ms: u64,
    pub capabilities: Value,
}

fn parse_hello(v: &Value) -> Result<Hello, Error> {
    if v["op"].as_str() != Some("hello") {
        return Err(Error::new("driver: startup line must have op=\"hello\""));
    }
    let version = v["version"]
        .as_u64()
        .ok_or_else(|| Error::new("driver: hello missing integer version"))?;
    if version != PROTOCOL_VERSION {
        return Err(Error::new(format!(
            "driver: unsupported protocol version {version} (expected {PROTOCOL_VERSION})"
        )));
    }
    let driver = v["driver"]
        .as_str()
        .filter(|s| !s.is_empty())
        .ok_or_else(|| Error::new("driver: hello missing driver name"))?
        .to_string();
    let deadman_ms = v["deadman_ms"]
        .as_u64()
        .ok_or_else(|| Error::new("driver: hello missing integer deadman_ms"))?;
    if !(MIN_DEADMAN_MS..=MAX_DEADMAN_MS).contains(&deadman_ms) {
        return Err(Error::new(format!(
            "driver: deadman_ms {deadman_ms} out of range ({MIN_DEADMAN_MS}..={MAX_DEADMAN_MS})"
        )));
    }
    Ok(Hello {
        driver,
        robot: v["robot"].as_str().map(String::from),
        deadman_ms,
        capabilities: v["capabilities"].clone(),
    })
}

fn valid_status(s: &str) -> bool {
    matches!(
        s,
        "accepted" | "executing" | "succeeded" | "canceled" | "aborted" | "preempted"
    )
}

fn final_status(s: &str) -> bool {
    matches!(s, "succeeded" | "canceled" | "aborted" | "preempted")
}

/// [`Robot`] backed by an external process speaking stdio JSONL v1.
pub struct ExtRobot {
    proc: Arc<JsonlProcess>,
    hello: Hello,
    heartbeat: Mutex<Option<JoinHandle<()>>>,
    commands: Mutex<Vec<String>>,
}

impl ExtRobot {
    /// Launch `command` via `sh -c`, verify its `hello` handshake, and start the
    /// deadman heartbeat task.
    pub async fn start(command: &str) -> Result<Self, Error> {
        Self::start_with_timeouts(command, STARTUP_TIMEOUT, REQUEST_TIMEOUT).await
    }

    pub async fn start_with_timeouts(
        command: &str,
        startup: Duration,
        timeout: Duration,
    ) -> Result<Self, Error> {
        let (proc, greeting) = JsonlProcess::start("driver", command, startup, timeout).await?;
        let hello = parse_hello(&greeting)?;
        let proc = Arc::new(proc);
        let period = Duration::from_millis((hello.deadman_ms / 2).max(MIN_HEARTBEAT_MS));
        let weak = Arc::downgrade(&proc);
        // Runs on the runtime's own executor: if the runtime stalls, deadlocks,
        // or dies, heartbeats stop and the driver's deadman switch trips.
        let heartbeat = tokio::spawn(async move {
            let mut ticker = tokio::time::interval(period);
            ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Delay);
            ticker.tick().await; // first tick is immediate; wait one period
            loop {
                ticker.tick().await;
                let Some(proc) = weak.upgrade() else {
                    break;
                };
                if proc.ask(json!({"op": "alive"})).await.is_err() {
                    break;
                }
            }
        });
        Ok(Self {
            proc,
            hello,
            heartbeat: Mutex::new(Some(heartbeat)),
            commands: Mutex::new(Vec::new()),
        })
    }

    pub fn hello(&self) -> &Hello {
        &self.hello
    }

    fn note_command(&self, op: &str) -> Result<(), Error> {
        if self.proc.is_dead() {
            self.commands
                .lock()
                .unwrap()
                .push(format!("{op} while lost"));
            return Err(Error::new("driver: the process failed earlier"));
        }
        self.commands.lock().unwrap().push(op.to_string());
        Ok(())
    }

    #[cfg(test)]
    fn commands(&self) -> Vec<String> {
        self.commands.lock().unwrap().clone()
    }

    #[cfg(test)]
    fn stop_heartbeat(&self) {
        if let Some(h) = self.heartbeat.lock().unwrap().take() {
            h.abort();
        }
    }

    #[cfg(test)]
    fn kill_driver(&self) {
        self.stop_heartbeat();
        self.proc.kill();
    }
}

impl Drop for ExtRobot {
    fn drop(&mut self) {
        if let Some(h) = self
            .heartbeat
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .take()
        {
            h.abort();
        }
    }
}

impl Robot for ExtRobot {
    async fn move_ee(&self, arm: Arm, pos: [f64; 3], quat_xyzw: [f64; 4]) -> Result<String, Error> {
        self.note_command("move_ee")?;
        let ans = self
            .proc
            .ask(json!({
                "op": "move_ee",
                "arm": arm.name(),
                "pos": pos,
                "quat_xyzw": quat_xyzw,
            }))
            .await?;
        ans["goal_id"]
            .as_str()
            .filter(|s| !s.is_empty())
            .map(String::from)
            .ok_or_else(|| Error::new("driver: move_ee reply missing goal_id"))
    }

    async fn goal(&self, id: &str, wait: Duration) -> Result<GoalState, Error> {
        let deadline = Instant::now() + wait;
        loop {
            // Non-blocking poll on the wire so cancel and alive heartbeats are never
            // queued behind a long poll on the shared stdio pipe.
            let ans = self
                .proc
                .ask(json!({
                    "op": "goal",
                    "goal_id": id,
                    "wait_ms": 0,
                }))
                .await?;
            let status = ans["status"]
                .as_str()
                .filter(|s| valid_status(s))
                .ok_or_else(|| Error::new(format!("driver: invalid goal status for {id}")))?;
            let state = GoalState {
                status: status.to_string(),
                message: ans["message"].as_str().unwrap_or("").to_string(),
                pos_err_mm: ans["pos_err_mm"].clone(),
                result: ans["result"].clone(),
            };
            if state.is_final() || Instant::now() >= deadline {
                return Ok(state);
            }
            let left = deadline.saturating_duration_since(Instant::now());
            if left.is_zero() {
                continue;
            }
            tokio::time::sleep(left.min(POLL_STEP)).await;
        }
    }

    async fn cancel_goal(&self, id: &str) -> Result<String, Error> {
        self.note_command("cancel_goal")?;
        let ans = self
            .proc
            .ask(json!({
                "op": "cancel",
                "goal_id": id,
            }))
            .await?;
        let status = ans["status"]
            .as_str()
            .filter(|s| final_status(s))
            .ok_or_else(|| {
                Error::new(format!(
                    "driver: cancel reply for {id} did not report a final status"
                ))
            })?;
        Ok(status.to_string())
    }

    async fn grip(&self, arm: Arm, close: bool) -> Result<String, Error> {
        self.note_command("grip")?;
        let ans = self
            .proc
            .ask(json!({
                "op": "grip",
                "arm": arm.name(),
                "close": close,
            }))
            .await?;
        ans["goal_id"]
            .as_str()
            .filter(|s| !s.is_empty())
            .map(String::from)
            .ok_or_else(|| Error::new("driver: grip reply missing goal_id"))
    }

    async fn drive(&self, forward_m: f64, turn_rad: f64) -> Result<String, Error> {
        self.note_command("drive")?;
        let ans = self
            .proc
            .ask(json!({
                "op": "drive",
                "forward_m": forward_m,
                "turn_rad": turn_rad,
            }))
            .await?;
        ans["goal_id"]
            .as_str()
            .filter(|s| !s.is_empty())
            .map(String::from)
            .ok_or_else(|| Error::new("driver: drive reply missing goal_id"))
    }

    async fn find(&self, query: &str) -> Result<Vec<SceneObject>, Error> {
        let ans = self
            .proc
            .ask(json!({
                "op": "find",
                "query": query,
            }))
            .await?;
        let objs = ans["objects"]
            .as_array()
            .ok_or_else(|| Error::new("driver: find reply missing objects array"))?;
        let mut out = Vec::with_capacity(objs.len());
        for o in objs {
            let name = o["name"]
                .as_str()
                .ok_or_else(|| Error::new("driver: object missing name"))?
                .to_string();
            let pos_base: [f64; 3] = serde_json::from_value(o["pos_base"].clone())
                .map_err(|_| Error::new("driver: object missing pos_base"))?;
            out.push(SceneObject { name, pos_base });
        }
        Ok(out)
    }

    async fn state(&self) -> Result<Value, Error> {
        let ans = self.proc.ask(json!({"op": "state"})).await?;
        let state = ans
            .get("state")
            .filter(|v| v.is_object())
            .ok_or_else(|| Error::new("driver: state reply missing state object"))?;
        Ok(state.clone())
    }

    async fn image(&self, _camera: Camera) -> Result<Vec<u8>, Error> {
        Err(Error::new(
            "ext: the external driver protocol does not carry camera frames",
        ))
    }

    async fn alive(&self) -> Result<(), Error> {
        let ans = self.proc.ask(json!({"op": "alive"})).await?;
        if ans["ok"].as_bool() == Some(true) {
            Ok(())
        } else {
            Err(Error::new("driver: alive did not return ok=true"))
        }
    }
}

#[cfg(test)]
mod tests {
    use std::path::PathBuf;
    use std::sync::atomic::{AtomicU64, Ordering};

    use super::*;
    use crate::conformance;
    use crate::pack::g1d_supermarket::skills;
    use crate::runner::Runner;
    use tokio::io::AsyncBufReadExt;
    use tokio::sync::mpsc;

    fn fake_arm_cmd(extra: &str) -> String {
        let script = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("tools/drivers/fake_arm.py")
            .display()
            .to_string();
        format!("python3 {script} {extra}")
    }

    fn temp_state_path(tag: &str) -> PathBuf {
        static SEQ: AtomicU64 = AtomicU64::new(0);
        let n = SEQ.fetch_add(1, Ordering::Relaxed);
        std::env::temp_dir().join(format!(
            "efferent-ext-{tag}-{}-{n}.json",
            std::process::id()
        ))
    }

    #[tokio::test]
    async fn hello_validation_rejects_bad_version_and_missing_deadman() {
        let bad_ver = ExtRobot::start_with_timeouts(
            r#"echo '{"op":"hello","version":99,"driver":"x","deadman_ms":500}'"#,
            Duration::from_secs(2),
            Duration::from_secs(2),
        )
        .await;
        assert!(
            bad_ver
                .err()
                .unwrap()
                .to_string()
                .contains("unsupported protocol version")
        );

        let no_deadman = ExtRobot::start_with_timeouts(
            r#"echo '{"op":"hello","version":1,"driver":"x"}'"#,
            Duration::from_secs(2),
            Duration::from_secs(2),
        )
        .await;
        assert!(no_deadman.err().unwrap().to_string().contains("deadman_ms"));
    }

    #[tokio::test]
    async fn python_reference_driver_passes_conformance_suite() {
        let ext = Arc::new(
            ExtRobot::start_with_timeouts(
                &fake_arm_cmd("--deadman-ms 1000 --brake-ms 250"),
                Duration::from_secs(5),
                Duration::from_secs(5),
            )
            .await
            .expect("start fake_arm.py"),
        );
        assert_eq!(ext.hello().driver, "fake-arm");
        assert_eq!(ext.hello().deadman_ms, 1000);
        assert!(ext.find("apple").await.unwrap().len() == 1);

        let drv = Arc::new(crate::driver::LegacyRobotAdapter::g1d(
            ext, "ext-fake", true,
        ));
        let report = tokio::time::timeout(
            Duration::from_secs(10),
            conformance::run_driver_suite(drv, |dt| {
                // Real wall-clock driver: sleep briefly so motions/brakes progress.
                std::thread::sleep(dt.min(Duration::from_millis(320)));
            }),
        )
        .await
        .expect("conformance suite timed out");
        assert_eq!(report.passed().len(), 5);
        assert!(report.skipped().is_empty());
    }

    #[tokio::test]
    async fn python_reference_driver_fault_checks_fail_closed() {
        // 1. Refused cancel locks out Runner.
        let ext_refuse = Arc::new(
            ExtRobot::start_with_timeouts(
                &fake_arm_cmd("--deadman-ms 500 --refuse-cancel"),
                Duration::from_secs(5),
                Duration::from_secs(5),
            )
            .await
            .unwrap(),
        );
        let (tx, _rx) = mpsc::unbounded_channel();
        let driver = Arc::new(crate::driver::LegacyRobotAdapter::g1d(
            ext_refuse.clone(),
            "ext",
            false,
        ));
        let runner = Runner::new(driver, tx).cancel_timeout(Duration::from_secs(1));
        let plan =
            skills::reach(Arm::Left, [0.40, 0.15, 0.78], [0.0, 0.5736, 0.0, 0.8192]).unwrap();
        let _job = runner.start(runner.epoch(), plan.clone()).unwrap();
        tokio::time::sleep(Duration::from_millis(120)).await;
        let stopped = runner.stop().await.unwrap();
        assert!(!stopped.confirmed);
        assert!(runner.start(runner.epoch(), plan).is_err());

        // 2. Missing goal status fails closed.
        let ext_missing = Arc::new(
            ExtRobot::start_with_timeouts(
                &fake_arm_cmd("--deadman-ms 1000 --missing-goal-after 18"),
                Duration::from_secs(5),
                Duration::from_secs(5),
            )
            .await
            .unwrap(),
        );
        let ext_missing = Arc::new(crate::driver::LegacyRobotAdapter::g1d(
            ext_missing,
            "ext",
            false,
        ));
        tokio::time::timeout(
            Duration::from_secs(5),
            conformance::missing_goal_status_fails_closed(ext_missing, || {}, |_| {}),
        )
        .await
        .expect("missing goal test timed out");

        // 3. Process death stops outgoing commands and aborts job.
        let ext_lost = Arc::new(
            ExtRobot::start_with_timeouts(
                &fake_arm_cmd("--deadman-ms 500"),
                Duration::from_secs(5),
                Duration::from_secs(5),
            )
            .await
            .unwrap(),
        );
        let e1 = ext_lost.clone();
        let e2 = ext_lost.clone();
        let ext_lost = Arc::new(crate::driver::LegacyRobotAdapter::g1d(
            ext_lost, "ext", false,
        ));
        tokio::time::timeout(
            Duration::from_secs(5),
            conformance::robot_loss_stops_outgoing_commands(
                ext_lost,
                move || e1.kill_driver(),
                move || e2.commands(),
                |_| {},
            ),
        )
        .await
        .expect("robot loss test timed out");
    }

    #[tokio::test]
    async fn deadman_stops_arm_when_runtime_stalls_or_is_killed() {
        // Case A: runtime stalls (stdin stays open, heartbeats stop).
        let state_a = temp_state_path("stall");
        let ext = Arc::new(
            ExtRobot::start_with_timeouts(
                &fake_arm_cmd(&format!(
                    "--deadman-ms 250 --state-file {}",
                    state_a.display()
                )),
                Duration::from_secs(5),
                Duration::from_secs(5),
            )
            .await
            .unwrap(),
        );
        // With heartbeats running, the driver stays alive past deadman_ms.
        tokio::time::sleep(Duration::from_millis(400)).await;
        ext.alive()
            .await
            .expect("heartbeats should keep driver alive");

        // Start a slow arm motion, then simulate a hung runtime by stopping heartbeats.
        let _gid = ext
            .move_ee(Arm::Left, [0.30, 0.25, 0.72], [0.0, 0.5736, 0.0, 0.8192])
            .await
            .unwrap();
        let stalled_at = Instant::now();
        ext.stop_heartbeat();

        let stopped_state = loop {
            if let Ok(text) = std::fs::read_to_string(&state_a)
                && let Ok(v) = serde_json::from_str::<Value>(&text)
                && v["deadman_tripped"].as_bool() == Some(true)
            {
                break v;
            }
            assert!(
                stalled_at.elapsed() < Duration::from_millis(600),
                "deadman did not trip within timeout"
            );
            tokio::time::sleep(Duration::from_millis(15)).await;
        };
        assert_eq!(stopped_state["moving"], false);
        assert_eq!(stopped_state["stop_reason"], "deadman timeout");
        assert!(
            ext.alive().await.is_err(),
            "driver must fail closed once deadman trips"
        );
        drop(ext);
        let _ = std::fs::remove_file(&state_a);

        // Case B: runtime is SIGKILLed while the arm is moving; driver must stop within deadman_ms.
        let state_b = temp_state_path("sigkill");
        let script = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("tools/drivers/fake_arm.py")
            .display()
            .to_string();
        // A separate Python parent acts as the runtime process that gets SIGKILLed mid-motion.
        let holder_py = format!(
            r#"
import json, subprocess, sys, time
p = subprocess.Popen(
    ["python3", {script:?}, "--deadman-ms", "250", "--state-file", {state_b:?}],
    stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True
)
hello = p.stdout.readline()
assert json.loads(hello)["op"] == "hello"
p.stdin.write(json.dumps({{"id": 1, "op": "move_ee", "arm": "left", "pos": [0.30, 0.25, 0.72], "quat_xyzw": [0.0, 0.5736, 0.0, 0.8192]}}) + "\n")
p.stdin.flush()
reply = json.loads(p.stdout.readline())
assert "goal_id" in reply
print("MOVING", flush=True)
time.sleep(30)
"#,
            script = script,
            state_b = state_b.display().to_string(),
        );
        let mut runtime = tokio::process::Command::new("python3")
            .arg("-c")
            .arg(holder_py)
            .stdout(std::process::Stdio::piped())
            .spawn()
            .expect("spawn runtime holder");
        let mut lines = tokio::io::BufReader::new(runtime.stdout.take().unwrap()).lines();
        let ready = tokio::time::timeout(Duration::from_secs(5), lines.next_line())
            .await
            .unwrap()
            .unwrap();
        assert_eq!(ready.as_deref(), Some("MOVING"));

        let killed_at = Instant::now();
        runtime.kill().await.expect("SIGKILL runtime holder");
        let _ = runtime.wait().await;

        let stopped = loop {
            if let Ok(text) = std::fs::read_to_string(&state_b)
                && let Ok(v) = serde_json::from_str::<Value>(&text)
                && v["moving"].as_bool() == Some(false)
                && v["stop_reason"].is_string()
            {
                break v;
            }
            assert!(
                killed_at.elapsed() < Duration::from_millis(500),
                "driver did not stop within deadman_ms after runtime SIGKILL"
            );
            tokio::time::sleep(Duration::from_millis(15)).await;
        };
        assert_eq!(stopped["moving"], false);
        let _ = std::fs::remove_file(&state_b);
    }
}
