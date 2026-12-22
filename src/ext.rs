//! External robot driver client (`--robot ext --driver-cmd '<command>'`).
//!
//! Speaks the stdio JSONL v1 protocol specified in `docs/driver-protocol.md`
//! over [`JsonlProcess`] and maintains a background `alive` heartbeat task at
//! half the driver's declared `deadman_ms`. An `alive` error keeps the
//! driver's `fault` class; a driver that died or broke the protocol is a fatal
//! fault. A fault a heartbeat sees is reported through [`Driver::fault`].

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use serde_json::{Value, json};
use tokio::sync::watch;
use tokio::task::JoinHandle;

use crate::Error;
use crate::conformance::CheckOutcome;
use crate::driver::{
    Capabilities as DriverCapabilities, CommandSpec, Driver, FaultKind, Observation, ProbeSpec,
};
use crate::robot::{GoalState, clip};
use crate::stdio::JsonlProcess;

pub const PROTOCOL_VERSION: u64 = 1;
const MIN_DEADMAN_MS: u64 = 100;
const MAX_DEADMAN_MS: u64 = 10_000;
/// The longest `deadman_ms` a hardware session accepts: the device stops within it once the runtime is gone.
pub const HARDWARE_MAX_DEADMAN_MS: u64 = 1_000;
const MIN_HEARTBEAT_MS: u64 = 20;
const STARTUP_TIMEOUT: Duration = Duration::from_secs(15);
const REQUEST_TIMEOUT: Duration = Duration::from_secs(10);
const POLL_STEP: Duration = Duration::from_millis(20);

/// External-only extensions to the v1 command and observation contract.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct HelloCapabilities {
    #[serde(flatten)]
    pub base: DriverCapabilities,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub workspace: Option<Workspace>,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub impact: bool,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub drawer: bool,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub force_control: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, serde::Deserialize, serde::Serialize)]
pub struct Workspace {
    pub x: [f64; 2],
    pub y: [f64; 2],
    pub z: [f64; 2],
    pub arms: u8,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub left_x: Option<[f64; 2]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub right_x: Option<[f64; 2]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub left_y: Option<[f64; 2]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub right_y: Option<[f64; 2]>,
}

/// Metadata reported by an external driver in its `hello` line.
#[derive(Clone, Debug)]
pub struct Hello {
    pub driver: String,
    pub robot: Option<String>,
    pub deadman_ms: u64,
    pub capabilities: HelloCapabilities,
    /// The driver declared the `recover` op (`capabilities.recover`).
    pub recover: bool,
    /// The connected target is a simulator (`capabilities.simulated`).
    pub simulated: bool,
}

#[derive(serde::Deserialize)]
struct HelloCaps {
    #[serde(default)]
    driver: Option<String>,
    #[serde(default)]
    robot: Option<String>,
    commands: Vec<CommandSpec>,
    #[serde(default)]
    observations: Vec<String>,
    #[serde(default)]
    probe: Option<ProbeSpec>,
    #[serde(default)]
    recover: bool,
    #[serde(default)]
    simulated: bool,
    workspace: Option<Workspace>,
    #[serde(default)]
    impact: bool,
    #[serde(default)]
    drawer: bool,
    #[serde(default)]
    force_control: bool,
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
    let robot = v["robot"].as_str().map(String::from);
    let raw_caps = v
        .get("capabilities")
        .filter(|c| c.is_object())
        .ok_or_else(|| Error::new("driver: hello missing capabilities object"))?;
    let parsed_caps: HelloCaps = serde_json::from_value(raw_caps.clone())
        .map_err(|e| Error::new(format!("driver: invalid hello capabilities: {e}")))?;
    if parsed_caps.workspace.is_some_and(|w| !w.valid()) {
        return Err(Error::new("driver: invalid hello.capabilities.workspace"));
    }
    let capabilities = HelloCapabilities {
        workspace: parsed_caps.workspace,
        impact: parsed_caps.impact,
        drawer: parsed_caps.drawer,
        force_control: parsed_caps.force_control,
        base: DriverCapabilities {
            driver: parsed_caps.driver.unwrap_or_else(|| driver.clone()),
            robot: parsed_caps
                .robot
                .or_else(|| robot.clone())
                .unwrap_or_else(|| "external".into()),
            commands: parsed_caps.commands,
            observations: parsed_caps.observations,
            probe: parsed_caps.probe,
            one_hand_contact_at_a_time: false,
        },
    };
    Ok(Hello {
        driver,
        robot,
        deadman_ms,
        capabilities,
        recover: parsed_caps.recover,
        simulated: parsed_caps.simulated,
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

/// [`Driver`] backed by an external process speaking stdio JSONL v1.
pub struct ExtRobot {
    proc: Arc<JsonlProcess>,
    hello: Hello,
    heartbeat: Mutex<Option<JoinHandle<()>>>,
    /// Heartbeats the driver answered.
    beats: Arc<AtomicU64>,
    /// A shared cursor keeps unconsumed heartbeat reports across cancelled waits.
    health: tokio::sync::Mutex<watch::Receiver<Option<Error>>>,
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
        let beats = Arc::new(AtomicU64::new(0));
        let answered = beats.clone();
        let (seen, health) = watch::channel(None);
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
                // An error reply (a protective stop, say) still proves the
                // runtime is alive: keep beating so the driver's deadman does
                // not turn a fault a person may still clear into a fatal one.
                let (error, gone) = match proc.ask_reply(json!({"op": "alive"})).await {
                    Ok(reply) => {
                        answered.fetch_add(1, Ordering::SeqCst);
                        (classify(reply).err(), false)
                    }
                    Err(e) => (Some(lost(e)), true),
                };
                seen.send_if_modified(|last| {
                    let changed =
                        last.as_ref().map(Error::fault) != error.as_ref().map(Error::fault);
                    if changed {
                        *last = error;
                    }
                    changed
                });
                if gone {
                    break;
                }
            }
        });
        Ok(Self {
            proc,
            hello,
            heartbeat: Mutex::new(Some(heartbeat)),
            beats,
            health: tokio::sync::Mutex::new(health),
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

    /// `ask`, keeping the fault class of an error reply (`fault`:
    /// `"recoverable"` or `"fatal"`; any other value counts as fatal). A
    /// driver that died, hung or broke the protocol is a fatal fault: it
    /// cannot come back in this session.
    async fn ask_classified(&self, request: Value) -> Result<Value, Error> {
        classify(self.proc.ask_reply(request).await.map_err(lost)?)
    }

    #[cfg(test)]
    fn commands(&self) -> Vec<String> {
        self.commands.lock().unwrap().clone()
    }

    /// Pre-flight check before a hardware session, short of tripping the
    /// deadman (a tripped driver must be restarted; `efferent conformance`
    /// trips it): `deadman_ms` is at most [`HARDWARE_MAX_DEADMAN_MS`] and the
    /// driver answers a heartbeat within one `deadman_ms`.
    pub async fn check_heartbeat(&self) -> Result<CheckOutcome, Error> {
        let deadman = self.hello.deadman_ms;
        if deadman > HARDWARE_MAX_DEADMAN_MS {
            return Err(Error::new(format!(
                "driver: deadman_ms {deadman} is above the hardware limit {HARDWARE_MAX_DEADMAN_MS}"
            )));
        }
        let seen = self.beats.load(Ordering::SeqCst);
        let end = Instant::now() + Duration::from_millis(deadman);
        while self.beats.load(Ordering::SeqCst) == seen {
            if Instant::now() >= end {
                return Err(Error::new(format!(
                    "driver: no heartbeat answered within deadman_ms {deadman}"
                )));
            }
            tokio::time::sleep(POLL_STEP).await;
        }
        Ok(CheckOutcome::Passed("deadman_heartbeat"))
    }

    /// Final external conformance check. Trip the watchdog intentionally, then
    /// verify the latch and, if still readable, the probe's terminal state.
    pub async fn check_deadman(&self) -> Result<CheckOutcome, Error> {
        self.alive().await?;
        let id = if let Some(probe) = &self.capabilities().probe {
            let id = self
                .start(&probe.start.command, probe.start.args.clone())
                .await?;
            if self.goal(&id, Duration::ZERO).await?.is_final() {
                return Err(Error::new("deadman probe ended before heartbeat stopped"));
            }
            Some(id)
        } else {
            None
        };
        self.stop_heartbeat();
        // Leave a margin for the driver's watchdog tick. Require two
        // application errors so the first request cannot reset the latch.
        tokio::time::sleep(Duration::from_millis(self.hello.deadman_ms + 100)).await;
        for _ in 0..2 {
            match self.proc.ask(json!({"op": "alive"})).await {
                Err(e) if self.proc.is_dead() => return Err(e),
                Err(_) => continue,
                Ok(_) => {
                    if let Some(id) = &id {
                        self.cancel_goal(id).await?;
                    }
                    return Err(Error::new("driver accepted alive after deadman timeout"));
                }
            }
        }

        let check = "deadman_stop";
        let Some(id) = id else {
            return Ok(CheckOutcome::Skipped {
                check,
                reason: "driver declared no conformance probe",
            });
        };
        match self
            .proc
            .ask(json!({"op": "goal", "goal_id": id, "wait_ms": 0}))
            .await
        {
            Ok(reply) if reply["status"] == "aborted" => Ok(CheckOutcome::Passed(check)),
            Ok(reply) => Err(Error::new(format!(
                "expected aborted after deadman timeout, got {}",
                reply["status"]
            ))),
            Err(e) if self.proc.is_dead() => Err(e),
            Err(_) => Ok(CheckOutcome::Skipped {
                check,
                reason: "driver refuses goal queries after deadman timeout",
            }),
        }
    }

    /// End the driver: stop the heartbeat, close its stdin and wait up to `wait` for it to exit on its own, so
    /// anything it writes on EOF (such as a physics log) is complete. Killed after `wait`.
    pub async fn close(self, wait: Duration) -> Result<(), Error> {
        self.stop_heartbeat();
        self.proc.close(wait).await
    }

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

impl Driver for ExtRobot {
    fn capabilities(&self) -> &DriverCapabilities {
        &self.hello.capabilities.base
    }

    async fn start(&self, command: &str, args: Value) -> Result<String, Error> {
        self.note_command(command)?;
        let ans = self
            .proc
            .ask(json!({
                "op": "start",
                "command": command,
                "args": args,
            }))
            .await?;
        ans["goal_id"]
            .as_str()
            .filter(|s| !s.is_empty())
            .map(String::from)
            .ok_or_else(|| Error::new(format!("driver: start({command}) reply missing goal_id")))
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

    async fn observe(&self, what: &str, args: Value) -> Result<Observation, Error> {
        let ans = self
            .proc
            .ask(json!({
                "op": "observe",
                "what": what,
                "args": args,
            }))
            .await?;
        let data = ans
            .get("data")
            .ok_or_else(|| Error::new(format!("driver: observe({what}) reply missing data")))?;
        decode_observation(what, data)
    }

    async fn alive(&self) -> Result<(), Error> {
        let ans = self.ask_classified(json!({"op": "alive"})).await?;
        if ans["ok"].as_bool() == Some(true) {
            Ok(())
        } else {
            Err(Error::new("driver: alive did not return ok=true"))
        }
    }

    /// The next unconsumed heartbeat fault, including one reported before
    /// this wait. Consumed faults are not replayed.
    async fn fault(&self) -> Error {
        let mut health = self.health.lock().await;
        while health.changed().await.is_ok() {
            let last = health.borrow_and_update().clone();
            if let Some(e) = last.filter(|e| e.fault().is_some()) {
                return e;
            }
        }
        std::future::pending().await
    }

    /// Sent only to a driver that declared `capabilities.recover`.
    async fn recover(&self) -> Result<(), Error> {
        if !self.hello.recover {
            return Err(Error::new(format!(
                "unsupported: driver `{}` did not declare recover",
                self.hello.driver
            )));
        }
        self.note_command("recover")?;
        let ans = self.ask_classified(json!({"op": "recover"})).await?;
        if ans["ok"].as_bool() == Some(true) {
            Ok(())
        } else {
            Err(Error::new("driver: recover did not return ok=true"))
        }
    }
}

/// A reply, or its error with the driver's fault class.
fn classify(reply: Value) -> Result<Value, Error> {
    let Some(e) = reply["error"].as_str() else {
        return Ok(reply);
    };
    let message = format!("driver: {}", clip(e, 200));
    let fault = match reply.get("fault") {
        None | Some(Value::Null) => None,
        Some(f) if f == "recoverable" => Some(FaultKind::Recoverable),
        Some(_) => Some(FaultKind::Fatal),
    };
    Err(match fault {
        Some(fault) => Error::with_fault(fault, message),
        None => Error::new(message),
    })
}

/// A driver that died, hung or broke the protocol cannot come back.
fn lost(e: Error) -> Error {
    Error::with_fault(FaultKind::Fatal, e.to_string())
}

fn decode_observation(what: &str, data: &Value) -> Result<Observation, Error> {
    if what == "image"
        && let Some(image) = data.get("image_base64")
    {
        let encoded = image
            .as_str()
            .ok_or_else(|| Error::new("image: expected image_base64 string"))?;
        let bytes = crate::vision::base64_decode(encoded)?;
        if bytes.is_empty() || crate::session::base64(&bytes) != encoded {
            return Err(Error::new("image: invalid image_base64"));
        }
        return Ok(Observation::Bytes(bytes));
    }
    Ok(Observation::Json(data.clone()))
}

#[cfg(test)]
mod tests {
    use std::path::PathBuf;
    use std::sync::atomic::{AtomicU64, Ordering};

    use super::*;
    use crate::conformance;
    use crate::pack::g1d_supermarket::skills;
    use crate::robot::Arm;
    use crate::runner::{Event, Outcome, Runner};
    use tokio::io::AsyncBufReadExt;
    use tokio::sync::mpsc;

    #[test]
    fn image_decodes_only_explicit_image_payloads() {
        let frame = json!({"image_base64": "/9j/2Q=="});
        assert_eq!(
            decode_observation("image", &frame)
                .unwrap()
                .into_bytes()
                .unwrap(),
            [255, 216, 255, 217]
        );
        assert_eq!(
            decode_observation("state", &frame)
                .unwrap()
                .into_json()
                .unwrap(),
            frame
        );
        let depth = json!({"camera":"wrist","width":1,"height":1,"encoding":"png16","scale_m":0.001,"depth_png_base64":"AA=="});
        assert_eq!(
            decode_observation("depth", &depth)
                .unwrap()
                .into_json()
                .unwrap(),
            depth
        );
        let metadata = json!({"width": 320});
        assert_eq!(
            decode_observation("image", &metadata)
                .unwrap()
                .into_json()
                .unwrap(),
            metadata
        );
        for invalid in [
            json!(null),
            json!(""),
            json!("?"),
            json!("a"),
            json!("a=bcd"),
        ] {
            assert!(decode_observation("image", &json!({"image_base64": invalid})).is_err());
        }
    }

    #[test]
    fn optional_external_workspace_round_trip_and_legacy_defaults() {
        let mut v = json!({"op":"hello","driver":"sim","deadman_ms":500,"version":1,"capabilities":{"commands":[]}});
        let old = parse_hello(&v).unwrap();
        assert_eq!(old.capabilities.workspace, None);
        assert!(!old.capabilities.impact);
        assert!(!old.capabilities.force_control);
        assert_eq!(
            serde_json::to_vec(&old.capabilities).unwrap(),
            serde_json::to_vec(&old.capabilities.base).unwrap()
        );
        let w = json!({"x":[0.1,0.6],"y":[-0.3,0.3],"z":[0.02,0.35],"arms":2,"left_y":[-0.1,0.3],"right_y":[-0.3,0.1]});
        v["capabilities"]["workspace"] = w.clone();
        v["capabilities"]["impact"] = json!(true);
        v["capabilities"]["force_control"] = json!(true);
        let new = parse_hello(&v).unwrap();
        assert_eq!(new.capabilities.base, old.capabilities.base);
        assert!(new.capabilities.impact);
        assert!(new.capabilities.force_control);
        assert_eq!(json!(new.capabilities.workspace), w);
        let legacy = new.capabilities.workspace.unwrap();
        for arm in ["left", "right"] {
            assert_eq!(legacy.limits(arm)[0], legacy.x);
        }
        let workspace = &mut v["capabilities"]["workspace"];
        workspace["left_x"] = json!([0.1, 0.35]);
        workspace["right_x"] = json!([0.3, 0.6]);
        let parsed = parse_hello(&v).unwrap().capabilities.workspace.unwrap();
        assert_eq!(json!(parsed), v["capabilities"]["workspace"]);
        assert_eq!(parsed.limits("left"), [[0.1, 0.35], [-0.1, 0.3], parsed.z]);
        assert_eq!(parsed.limits("right"), [[0.3, 0.6], [-0.3, 0.1], parsed.z]);
        for arm in ["left", "right"] {
            assert!(
                parsed
                    .home(arm)
                    .into_iter()
                    .zip(parsed.limits(arm))
                    .all(|(v, [lo, hi])| (lo..=hi).contains(&v))
            );
        }
        for (field, bounds) in [
            ("left_x", [0., 0.3]),
            ("right_x", [0.4, 0.7]),
            ("right_x", [0.5, 0.3]),
            ("left_x", [0.2, 0.2]),
        ] {
            let mut bad = v.clone();
            bad["capabilities"]["workspace"][field] = json!(bounds);
            assert!(parse_hello(&bad).is_err());
        }
        v["capabilities"]["workspace"] =
            json!({"x":[0.1,0.6],"y":[-0.3,0.3],"z":[0.02,0.35],"arms":1});
        assert!(parse_hello(&v).is_ok());
        v["capabilities"]["workspace"]["left_x"] = json!([0.1, 0.4]);
        assert!(parse_hello(&v).is_err());
        v["capabilities"]["workspace"] = w;
        v["capabilities"]["workspace"]["x"] = json!([1]);
        assert!(parse_hello(&v).is_err());
    }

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
            r#"echo '{"op":"hello","version":99,"driver":"x","deadman_ms":500,"capabilities":{"commands":[]}}'"#,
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
            r#"echo '{"op":"hello","version":1,"driver":"x","capabilities":{"commands":[]}}'"#,
            Duration::from_secs(2),
            Duration::from_secs(2),
        )
        .await;
        assert!(no_deadman.err().unwrap().to_string().contains("deadman_ms"));

        let no_caps = ExtRobot::start_with_timeouts(
            r#"echo '{"op":"hello","version":1,"driver":"x","deadman_ms":500}'"#,
            Duration::from_secs(2),
            Duration::from_secs(2),
        )
        .await;
        assert!(no_caps.err().unwrap().to_string().contains("capabilities"));
    }

    #[tokio::test(flavor = "current_thread")]
    async fn close_lets_the_driver_finish_after_eof_and_kills_one_that_hangs() {
        let hello = r#"{"op":"hello","version":1,"driver":"x","deadman_ms":500,"capabilities":{"commands":[]}}"#;
        let flushed = temp_state_path("close");
        let _ = std::fs::remove_file(&flushed);
        let cmd = format!(
            "echo '{hello}'; cat > /dev/null; sleep 0.2; echo done > '{}'",
            flushed.display()
        );
        let robot = ExtRobot::start(&cmd).await.unwrap();
        robot.close(Duration::from_secs(5)).await.unwrap();
        assert_eq!(std::fs::read_to_string(&flushed).unwrap(), "done\n");
        std::fs::remove_file(&flushed).unwrap();

        let robot = ExtRobot::start(&format!("echo '{hello}'; exec sleep 30"))
            .await
            .unwrap();
        let err = robot
            .close(Duration::from_millis(200))
            .await
            .unwrap_err()
            .to_string();
        assert!(err.contains("killed"), "{err}");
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
        let found = ext
            .observe("find", json!({"query": "apple"}))
            .await
            .unwrap()
            .into_json()
            .unwrap();
        assert_eq!(found.as_array().unwrap().len(), 1);

        let report = tokio::time::timeout(
            Duration::from_secs(10),
            conformance::run_driver_suite(ext, |dt| {
                // Real wall-clock driver: sleep briefly so motions/brakes progress.
                std::thread::sleep(dt.min(Duration::from_millis(320)));
            }),
        )
        .await
        .expect("conformance suite timed out");
        assert_eq!(report.passed().len(), 6);
        assert!(report.skipped().is_empty(), "{report:?}");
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
        let runner = Runner::new(ext_refuse, tx).cancel_timeout(Duration::from_secs(1));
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
            .start(
                "move_ee",
                json!({
                    "arm": "left",
                    "pos": [0.30, 0.25, 0.72],
                    "quat_xyzw": [0.0, 0.5736, 0.0, 0.8192],
                }),
            )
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
p.stdin.write(json.dumps({{"id": 1, "op": "start", "command": "move_ee", "args": {{"arm": "left", "pos": [0.30, 0.25, 0.72], "quat_xyzw": [0.0, 0.5736, 0.0, 0.8192]}}}}) + "\n")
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

    async fn ext(extra: &str) -> Arc<ExtRobot> {
        Arc::new(
            ExtRobot::start_with_timeouts(
                &fake_arm_cmd(extra),
                Duration::from_secs(5),
                Duration::from_secs(5),
            )
            .await
            .unwrap(),
        )
    }

    /// Run one reach on `robot` until it ends; returns the runner and outcome.
    async fn reach_until_end(robot: Arc<ExtRobot>) -> (Runner<ExtRobot>, Outcome) {
        let (tx, mut rx) = mpsc::unbounded_channel();
        let runner = Runner::new(robot, tx).cancel_timeout(Duration::from_secs(1));
        let plan =
            skills::reach(Arm::Left, [0.30, 0.25, 0.72], [0.0, 0.5736, 0.0, 0.8192]).unwrap();
        let job = runner.start(runner.epoch(), plan).unwrap();
        let outcome = tokio::time::timeout(Duration::from_secs(5), async {
            loop {
                if let Some(Event::Ended { job: j, outcome }) = rx.recv().await
                    && j == job
                {
                    return outcome;
                }
            }
        })
        .await
        .expect("job never ended");
        runner.finish(job);
        (runner, outcome)
    }

    #[tokio::test]
    async fn a_healthy_external_driver_passes_preflight_and_keeps_moving() {
        let robot = ext("--deadman-ms 500").await;
        assert_eq!(
            robot.check_heartbeat().await.unwrap(),
            CheckOutcome::Passed("deadman_heartbeat")
        );
        // over 1.4 s of blocking waits on a 500 ms deadman: the heartbeat must keep running
        let report = conformance::run_preflight_wall(robot.clone())
            .await
            .unwrap();
        assert_eq!(report.passed().len(), 7, "{report:?}");
        assert!(report.skipped().is_empty(), "{report:?}");
        let (_, outcome) = reach_until_end(robot.clone()).await;
        assert!(matches!(outcome, Outcome::Done { .. }), "{outcome:?}");
        robot.alive().await.unwrap();
    }

    #[tokio::test]
    async fn preflight_refuses_a_long_deadman_or_a_stopped_heartbeat() {
        let slow = ext("--deadman-ms 1500").await;
        let e = slow.check_heartbeat().await.unwrap_err();
        assert!(
            e.to_string().contains("above the hardware limit 1000"),
            "{e}"
        );

        let quiet = ext("--deadman-ms 500").await;
        quiet.stop_heartbeat();
        let e = quiet.check_heartbeat().await.unwrap_err();
        assert!(e.to_string().contains("no heartbeat answered"), "{e}");
    }

    #[tokio::test]
    async fn a_protective_stop_from_an_external_driver_is_recovered_only_through_recover() {
        let robot = ext("--protective-stop-after 3 --recover").await;
        assert!(robot.hello().recover);
        let (runner, outcome) = reach_until_end(robot.clone()).await;
        assert!(
            matches!(&outcome, Outcome::Aborted { error, fault: Some(FaultKind::Recoverable) } if error.contains("protective stop")),
            "{outcome:?}"
        );
        let e = robot.alive().await.unwrap_err();
        assert_eq!(e.fault(), Some(FaultKind::Recoverable), "{e}");
        assert!(runner.confirm().await.is_err());
        assert_eq!(robot.commands(), ["move_ee"], "nothing was retried");

        runner.recover().await.unwrap();
        assert!(runner.blocked().is_none());
        assert_eq!(robot.commands(), ["move_ee", "recover"]);
        robot.alive().await.unwrap();
        let plan =
            skills::reach(Arm::Left, [0.40, 0.15, 0.78], [0.0, 0.5736, 0.0, 0.8192]).unwrap();
        runner.start(runner.epoch(), plan).unwrap();
        assert!(runner.stop().await.unwrap().confirmed);
    }

    #[tokio::test]
    async fn a_protective_stop_keeps_the_heartbeat_going_while_a_person_approves() {
        let robot = ext("--deadman-ms 250 --protective-stop-after 3 --recover").await;
        let (runner, outcome) = reach_until_end(robot.clone()).await;
        assert!(
            matches!(
                outcome,
                Outcome::Aborted {
                    fault: Some(FaultKind::Recoverable),
                    ..
                }
            ),
            "{outcome:?}"
        );
        let beats = robot.beats.load(Ordering::SeqCst);
        // The person takes more than two deadman periods to type the approval code.
        tokio::time::sleep(Duration::from_millis(2 * 250 + 150)).await;
        let answered = robot.beats.load(Ordering::SeqCst) - beats;
        assert!(
            answered >= 3,
            "the heartbeat stopped on the fault ({answered} beats)"
        );
        // A tripped deadman would have latched a fatal fault by now.
        runner.recover().await.unwrap();
        assert!(runner.blocked().is_none());
        robot.alive().await.unwrap();
    }

    /// A driver that answers its first `healthy` heartbeats, then either exits
    /// (`then` is `exit`) or answers everything with the error reply `then`
    /// until a `recover` clears a recoverable one.
    const FLAKY: &str = r#"
import json, sys
healthy, then = int(sys.argv[1]), sys.argv[2]
print(json.dumps({"op": "hello", "version": 1, "driver": "flaky", "deadman_ms": 200,
                  "capabilities": {"commands": [], "recover": True}}), flush=True)
fault, beats = None, 0
for line in sys.stdin:
    req = json.loads(line)
    if req["op"] == "alive" and fault is None:
        beats += 1
        if beats == healthy + 1:
            if then == "exit":
                sys.exit(1)
            fault = json.loads(then)
    if req["op"] == "recover" and fault is not None and fault.get("fault") == "recoverable":
        fault = None
    print(json.dumps({**(fault or {"ok": True}), "id": req["id"]}), flush=True)
"#;

    async fn flaky(healthy: u32, then: &str) -> Arc<ExtRobot> {
        let cmd = format!("python3 -c '{FLAKY}' {healthy} '{then}'");
        Arc::new(ExtRobot::start(&cmd).await.unwrap())
    }

    async fn until(what: &str, mut cond: impl FnMut() -> bool) {
        let end = Instant::now() + Duration::from_secs(3);
        while !cond() {
            assert!(Instant::now() < end, "timed out waiting until {what}");
            tokio::time::sleep(POLL_STEP).await;
        }
    }

    #[tokio::test]
    async fn the_heartbeat_stops_only_when_the_driver_process_is_gone() {
        let robot = flaky(2, "exit").await;
        let stopped = || {
            let h = robot.heartbeat.lock().unwrap();
            h.as_ref().is_some_and(|h| h.is_finished())
        };
        until("the heartbeat stops", stopped).await;
        assert_eq!(robot.beats.load(Ordering::SeqCst), 2);
        assert!(robot.proc.is_dead());
        let e = robot.alive().await.unwrap_err();
        assert_eq!(e.fault(), Some(FaultKind::Fatal), "{e}");
    }

    #[tokio::test]
    async fn faults_reported_before_listening_are_not_lost() {
        for (then, kind) in [
            (
                r#"{"error": "protective stop", "fault": "recoverable"}"#,
                FaultKind::Recoverable,
            ),
            (
                r#"{"error": "emergency stop", "fault": "fatal"}"#,
                FaultKind::Fatal,
            ),
            ("exit", FaultKind::Fatal),
        ] {
            let robot = flaky(0, then).await;
            // The failed heartbeat has recorded its report before the first listener exists.
            until("the first faulty heartbeat", || {
                robot.beats.load(Ordering::SeqCst) > 0 || robot.proc.is_dead()
            })
            .await;
            let (tx, mut rx) = mpsc::unbounded_channel();
            let runner = Runner::new(robot.clone(), tx);
            let report = tokio::time::timeout(Duration::from_millis(300), rx.recv()).await;
            runner.shutdown().await;
            match report {
                Ok(Some(Event::Fault(e))) => assert_eq!(e.fault(), Some(kind), "{then}: {e}"),
                other => panic!(
                    "a fault reported before listening must reach the runner: {then}: {other:?}"
                ),
            }
            assert!(runner.blocked().is_some(), "{then}");
        }
    }

    #[tokio::test]
    async fn faults_survive_a_cancelled_wait_and_are_consumed_once() {
        let robot = flaky(0, "exit").await;
        let mut waiting = Box::pin(robot.fault());
        let first =
            std::future::poll_fn(|cx| std::task::Poll::Ready(waiting.as_mut().poll(cx))).await;
        assert!(first.is_pending());
        drop(waiting);
        until("the driver exits", || robot.proc.is_dead()).await;

        let report = tokio::time::timeout(Duration::from_millis(300), robot.fault())
            .await
            .expect("cancelling a fault wait must not discard a later report");
        assert_eq!(report.fault(), Some(FaultKind::Fatal));
        let mut next = Box::pin(robot.fault());
        let repeated =
            std::future::poll_fn(|cx| std::task::Poll::Ready(next.as_mut().poll(cx))).await;
        assert!(
            repeated.is_pending(),
            "a consumed fault must not be replayed"
        );
    }

    #[tokio::test]
    async fn faults_repeat_after_health_and_escalate_without_duplicate_reports() {
        let script = r#"
import json, sys
print(json.dumps({"op": "hello", "version": 1, "driver": "sequence", "deadman_ms": 200,
                  "capabilities": {"commands": [], "observations": ["next"]}}), flush=True)
replies = [{"error": "protective stop", "fault": "recoverable"}, {"ok": True},
           {"error": "protective stop", "fault": "recoverable"},
           {"error": "emergency stop", "fault": "fatal"}]
state = 0
for line in sys.stdin:
    req = json.loads(line)
    if req["op"] == "observe":
        state += 1
        reply = {"data": state}
    else:
        reply = replies[state]
    print(json.dumps({**reply, "id": req["id"]}), flush=True)
"#;
        let robot = ExtRobot::start(&format!("python3 -c '{script}'"))
            .await
            .unwrap();
        for (index, expected) in [
            Some(FaultKind::Recoverable),
            None,
            Some(FaultKind::Recoverable),
            Some(FaultKind::Fatal),
        ]
        .into_iter()
        .enumerate()
        {
            if index > 0 {
                robot.observe("next", json!({})).await.unwrap();
            }
            let seen = robot.beats.load(Ordering::SeqCst);
            until("the heartbeat observes the next state", || {
                robot.beats.load(Ordering::SeqCst) > seen
            })
            .await;
            if let Some(kind) = expected {
                let report = tokio::time::timeout(Duration::from_millis(300), robot.fault())
                    .await
                    .expect("each new fault must be reported even between listeners");
                assert_eq!(report.fault(), Some(kind), "state {index}: {report}");
            }
            let mut waiting = Box::pin(robot.fault());
            let duplicate =
                std::future::poll_fn(|cx| std::task::Poll::Ready(waiting.as_mut().poll(cx))).await;
            assert!(
                duplicate.is_pending(),
                "state {index}: no duplicate or healthy fault"
            );
        }
    }

    /// Wait for the runner's idle fault report; returns it and how long it took.
    async fn idle_fault(rx: &mut mpsc::UnboundedReceiver<Event>) -> (Error, Duration) {
        let t0 = Instant::now();
        loop {
            match tokio::time::timeout(Duration::from_secs(3), rx.recv()).await {
                Ok(Some(Event::Fault(e))) => return (e, t0.elapsed()),
                Ok(Some(_)) => {}
                other => panic!("no fault reported: {other:?}"),
            }
        }
    }

    #[tokio::test]
    async fn faults_while_idle_lock_the_runner_within_a_heartbeat() {
        // deadman_ms 200: a beat every 100 ms; two answered, then the fault.
        let cases = [
            (
                r#"{"error": "protective stop", "fault": "recoverable"}"#,
                FaultKind::Recoverable,
            ),
            (
                r#"{"error": "emergency stop", "fault": "fatal"}"#,
                FaultKind::Fatal,
            ),
            ("exit", FaultKind::Fatal),
        ];
        for (then, kind) in cases {
            let robot = flaky(2, then).await;
            let (tx, mut rx) = mpsc::unbounded_channel();
            let runner = Runner::new(robot.clone(), tx);
            let (e, after) = idle_fault(&mut rx).await;
            assert_eq!(e.fault(), Some(kind), "{then}: {e}");
            // Three heartbeat periods to the faulty beat, plus one of slack.
            assert!(
                after < Duration::from_millis(400 + 300),
                "{then}: {after:?}"
            );
            assert!(runner.blocked().is_some(), "{then}");
            let plan =
                skills::reach(Arm::Left, [0.40, 0.15, 0.78], [0.0, 0.5736, 0.0, 0.8192]).unwrap();
            let refused = runner.start(runner.epoch(), plan).unwrap_err();
            assert!(
                refused.to_string().contains("rejected"),
                "{then}: {refused}"
            );
            match kind {
                FaultKind::Recoverable => {
                    // The person takes longer than the deadman to approve.
                    tokio::time::sleep(Duration::from_millis(2 * 200 + 100)).await;
                    runner.recover().await.unwrap();
                    assert!(runner.blocked().is_none());
                }
                FaultKind::Fatal => assert!(runner.recover().await.is_err(), "{then}"),
            }
        }
    }

    #[tokio::test]
    async fn a_driver_that_did_not_declare_recover_stays_locked() {
        let robot = ext("--protective-stop-after 3").await;
        assert!(!robot.hello().recover);
        let (runner, outcome) = reach_until_end(robot.clone()).await;
        assert!(
            matches!(
                outcome,
                Outcome::Aborted {
                    fault: Some(FaultKind::Recoverable),
                    ..
                }
            ),
            "{outcome:?}"
        );
        let e = runner.recover().await.unwrap_err();
        assert!(e.to_string().contains("did not declare recover"), "{e}");
        assert!(runner.blocked().is_some());
        assert_eq!(robot.commands(), ["move_ee"], "recover was never sent");
    }

    #[tokio::test]
    async fn an_external_emergency_stop_or_a_dead_driver_is_fatal() {
        let robot = ext("--estop-after 3 --recover").await;
        let (runner, outcome) = reach_until_end(robot.clone()).await;
        assert!(
            matches!(&outcome, Outcome::Aborted { error, fault: Some(FaultKind::Fatal) } if error.contains("emergency stop")),
            "{outcome:?}"
        );
        assert!(runner.recover().await.is_err());
        assert!(runner.confirm().await.is_err());
        assert_eq!(robot.commands(), ["move_ee"], "nothing more was sent");
        // Even if asked directly, the driver refuses to clear it.
        let e = robot.recover().await.unwrap_err();
        assert_eq!(e.fault(), Some(FaultKind::Fatal), "{e}");

        let dead = ext("").await;
        dead.kill_driver();
        let e = dead.alive().await.unwrap_err();
        assert_eq!(e.fault(), Some(FaultKind::Fatal), "{e}");
    }

    #[test]
    fn ur_driver_classifies_protective_stops_apart_from_fatal_faults() {
        let out = std::process::Command::new("python3")
            .args([
                "-B",
                "-m",
                "unittest",
                "-q",
                "tools.drivers.test_ur_rtde_driver",
            ])
            .current_dir(env!("CARGO_MANIFEST_DIR"))
            .output()
            .expect("python3");
        assert!(
            out.status.success(),
            "{}",
            String::from_utf8_lossy(&out.stderr)
        );
    }
}
