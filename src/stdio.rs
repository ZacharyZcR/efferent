//! Cancellation-safe JSON-lines RPC over a child process's stdin/stdout.
//!
//! Shared by external object detectors (`vision::ProcessDetector`) and
//! external robot drivers (`ext::ExtRobot`).
//!
//! Each request carries a monotonically increasing `id` echoed back by the
//! child process. Dropping a request future mid-flight is safe:
//! - If dropped mid-write (`torn`), the next request finishes the partial line
//!   with `\n` and expects one id-less error reply from the child (`garbled`).
//! - If dropped while waiting for a reply, the late reply (`id < current`) is
//!   skipped on the next exchange.
//! - Any framing error, unexpected `id`, EOF, broken pipe, or request timeout
//!   tears down the pipe so all later calls fail closed.

use std::process::Stdio;
use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use serde_json::{Value, json};
use tokio::io::{AsyncBufReadExt, AsyncWriteExt, BufReader, Lines};
use tokio::process::{Child, ChildStdin, ChildStdout, Command};

use crate::Error;

/// A child process launched via `sh -c <command>` speaking JSON lines on stdin/stdout.
pub struct JsonlProcess {
    label: &'static str,
    io: tokio::sync::Mutex<Option<Pipe>>,
    child: Mutex<Option<Child>>,
    dead: AtomicBool,
    timeout: Duration,
}

struct Pipe {
    stdin: ChildStdin,
    lines: Lines<BufReader<ChildStdout>>,
    /// The id of the last request sent.
    sent: u64,
    /// A request was dropped while being written: its line is still open.
    torn: bool,
    /// Lines ended by us after a torn write: the peer answers each with an error without an id.
    garbled: u32,
}

impl Pipe {
    /// Send `request` as request `id` and read its answer, skipping the answers to dropped
    /// requests. Cancel-safe: dropped at any point, the next exchange still reads the right
    /// answer. `Err`: the pipe cannot be used again.
    async fn exchange(&mut self, id: u64, request: &str) -> Result<Value, String> {
        let io = |e: std::io::Error| e.to_string();
        if self.torn {
            self.stdin.write_all(b"\n").await.map_err(io)?;
            self.torn = false;
            self.garbled += 1;
        }
        self.torn = true;
        self.stdin.write_all(request.as_bytes()).await.map_err(io)?;
        self.stdin.write_all(b"\n").await.map_err(io)?;
        self.torn = false;
        self.stdin.flush().await.map_err(io)?;
        loop {
            // next_line is cancel-safe: a partly read line stays buffered
            let line = self
                .lines
                .next_line()
                .await
                .map_err(io)?
                .ok_or("the process ended")?;
            let answer: Value =
                serde_json::from_str(&line).map_err(|_| "an answer is not JSON".to_string())?;
            match answer["id"].as_u64() {
                Some(n) if n == id => return Ok(answer),
                Some(n) if n < id => {} // a dropped request's answer
                None if self.garbled > 0 && answer["error"].is_string() => self.garbled -= 1,
                _ => {
                    return Err(format!(
                        "an answer for another request: {}",
                        crate::robot::clip(&line, 80)
                    ));
                }
            }
        }
    }
}

impl JsonlProcess {
    /// Start `sh -c <command>` and read its first JSON greeting line within `startup`.
    pub async fn start(
        label: &'static str,
        command: &str,
        startup: Duration,
        timeout: Duration,
    ) -> Result<(Self, Value), Error> {
        let mut child = Command::new("sh")
            .arg("-c")
            .arg(command)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .kill_on_drop(true)
            .spawn()
            .map_err(|e| Error::new(format!("{label}: cannot start: {e}")))?;
        let stdin = child
            .stdin
            .take()
            .ok_or_else(|| Error::new(format!("{label}: no stdin")))?;
        let mut lines = BufReader::new(
            child
                .stdout
                .take()
                .ok_or_else(|| Error::new(format!("{label}: no stdout")))?,
        )
        .lines();
        let first = tokio::time::timeout(startup, lines.next_line())
            .await
            .map_err(|_| Error::new(format!("{label}: not ready within {} s", startup.as_secs())))?
            .map_err(|e| Error::new(format!("{label}: {e}")))?
            .ok_or_else(|| Error::new(format!("{label}: the process ended before it was ready")))?;
        let greeting: Value = serde_json::from_str(&first)
            .map_err(|_| Error::new(format!("{label}: startup line is not JSON")))?;
        let proc = Self {
            label,
            io: tokio::sync::Mutex::new(Some(Pipe {
                stdin,
                lines,
                sent: 0,
                torn: false,
                garbled: 0,
            })),
            child: Mutex::new(Some(child)),
            dead: AtomicBool::new(false),
            timeout,
        };
        Ok((proc, greeting))
    }

    pub fn is_dead(&self) -> bool {
        self.dead.load(Ordering::SeqCst)
    }

    /// Close the pipe and kill the child process immediately.
    pub fn kill(&self) {
        self.dead.store(true, Ordering::SeqCst);
        self.kill_child();
    }

    /// Close stdin so the child sees EOF, and wait up to `wait` for it to exit on its own (to flush what it
    /// writes on exit); kill it after that. Later requests fail.
    pub async fn close(&self, wait: Duration) -> Result<(), Error> {
        self.dead.store(true, Ordering::SeqCst);
        *self.io.lock().await = None;
        let child = self.child.lock().unwrap_or_else(|e| e.into_inner()).take();
        let Some(mut child) = child else {
            return Err(Error::new(format!(
                "{}: the process is already gone",
                self.label
            )));
        };
        match tokio::time::timeout(wait, child.wait()).await {
            Ok(Ok(_)) => Ok(()),
            Ok(Err(e)) => Err(Error::new(format!("{}: {e}", self.label))),
            Err(_) => {
                let _ = child.start_kill();
                Err(Error::new(format!(
                    "{}: did not exit within {} s of EOF; killed",
                    self.label,
                    wait.as_secs_f64()
                )))
            }
        }
    }

    /// Send one request with an assigned monotonic `id` using the default request timeout.
    pub async fn ask(&self, request: Value) -> Result<Value, Error> {
        self.ask_with_timeout(request, self.timeout).await
    }

    /// Like `ask`, but an application error comes back as the reply object
    /// (with its `error` field) instead of an `Err`. Transport failures still
    /// fail and mark the process dead.
    pub async fn ask_reply(&self, request: Value) -> Result<Value, Error> {
        self.round_trip(request, self.timeout).await
    }

    /// Send one request with an assigned monotonic `id` and explicit timeout.
    pub async fn ask_with_timeout(
        &self,
        request: Value,
        timeout: Duration,
    ) -> Result<Value, Error> {
        let answer = self.round_trip(request, timeout).await?;
        if let Some(e) = answer["error"].as_str() {
            return Err(Error::new(format!(
                "{}: {}",
                self.label,
                crate::robot::clip(e, 200)
            )));
        }
        Ok(answer)
    }

    async fn round_trip(&self, mut request: Value, timeout: Duration) -> Result<Value, Error> {
        let mut io = self.io.lock().await;
        if self.dead.load(Ordering::SeqCst) {
            *io = None;
        }
        let pipe = io
            .as_mut()
            .ok_or_else(|| Error::new(format!("{}: the process failed earlier", self.label)))?;
        pipe.sent += 1;
        let id = pipe.sent;
        request["id"] = json!(id);
        let answer =
            match tokio::time::timeout(timeout, pipe.exchange(id, &request.to_string())).await {
                Ok(Ok(answer)) => answer,
                Ok(Err(e)) => {
                    *io = None;
                    self.dead.store(true, Ordering::SeqCst);
                    return Err(Error::new(format!("{}: {e}", self.label)));
                }
                Err(_) => {
                    // A process that hangs is not asked again.
                    *io = None;
                    self.dead.store(true, Ordering::SeqCst);
                    self.kill_child();
                    return Err(Error::new(format!(
                        "{}: no answer within {} s",
                        self.label,
                        timeout.as_secs()
                    )));
                }
            };
        Ok(answer)
    }

    fn kill_child(&self) {
        if let Some(mut c) = self.child.lock().unwrap_or_else(|e| e.into_inner()).take() {
            let _ = c.start_kill();
        }
    }
}
