//! One simulated axis, stdio JSONL v1. Keep diagnostics on stderr.

use std::collections::HashMap;
use std::io::{self, BufRead, Write};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use serde_json::{Value, json};

const DEADMAN_MS: u64 = 500;

struct Motion {
    id: String,
    started: Instant,
    origin: f64,
    target: f64,
}

struct Axis {
    x: f64,
    active: Option<Motion>,
    goals: HashMap<String, Value>,
    last_rx: Instant,
    tripped: bool,
}

impl Axis {
    fn stop(&mut self, status: &str, message: &str) {
        // Clearing active freezes this simulation. With an SDK, confirm hold
        // here before changing status. Report an error if unconfirmed.
        if let Some(motion) = self.active.take() {
            self.goals
                .insert(motion.id, json!({"status": status, "message": message}));
        }
    }

    fn tick(&mut self, now: Instant) {
        if now.duration_since(self.last_rx) >= Duration::from_millis(DEADMAN_MS) {
            self.tripped = true;
            self.stop("aborted", "deadman timeout");
        }
        if let Some(m) = &self.active {
            // Replace the two-second interpolation with device feedback.
            let fraction = (now.duration_since(m.started).as_secs_f64() / 2.0).min(1.0);
            self.x = m.origin + fraction * (m.target - m.origin);
            if fraction == 1.0 {
                self.stop("succeeded", "at target");
            }
        }
    }

    fn start(&mut self, args: &Value) -> Value {
        let Some(target) = args["x"].as_f64().filter(|x| (-1.0..=1.0).contains(x)) else {
            return json!({"error": "move requires x in [-1, 1] metres"});
        };
        if args.as_object().is_none_or(|obj| obj.len() != 1) {
            return json!({"error": "unexpected move argument"});
        }
        if self.active.is_some() {
            return json!({"error": "axis busy"});
        }
        // Issue a non-blocking SDK start here, after validating the target.
        let id = (self.goals.len() + 1).to_string();
        self.active = Some(Motion {
            id: id.clone(),
            started: self.last_rx,
            origin: self.x,
            target,
        });
        self.goals
            .insert(id.clone(), json!({"status": "executing"}));
        json!({"goal_id": id})
    }

    fn handle(&mut self, req: &Value) -> Value {
        let now = Instant::now();
        self.tick(now); // A late request cannot reset an expired deadline.
        self.last_rx = now;
        match req["op"].as_str() {
            _ if self.tripped && req["op"] != "goal" => {
                json!({"error": "deadman tripped: restart driver"})
            }
            Some("alive") => json!({"ok": true}),
            Some("observe") if req["what"] == "state" && req["args"] == json!({}) => {
                json!({"data": {"pos": [self.x, 0, 0]}})
            }
            Some("start") if req["command"] == "move" => self.start(&req["args"]),
            Some("goal" | "cancel") => {
                let id = req["goal_id"].as_str().unwrap_or_default();
                if req["op"] == "cancel" && self.active.as_ref().is_some_and(|m| m.id == id) {
                    self.stop("canceled", "holding");
                }
                self.goals
                    .get(id)
                    .cloned()
                    .unwrap_or_else(|| json!({"error": "unknown goal"}))
            }
            _ => json!({"error": "unsupported request"}),
        }
    }
}

fn serve(axis: &Mutex<Axis>) -> io::Result<()> {
    let mut out = io::stdout().lock();
    let hello = json!({
        "op": "hello", "version": 1, "driver": "starter-rust", "robot": "sim-axis",
        "deadman_ms": DEADMAN_MS,
        "capabilities": {
            "commands": [{"name": "move", "resumable": true}],
            "observations": ["state"],
            "probe": {"start": {"command": "move", "args": {"x": 0.1}}, "hold_pos": "/pos"}
        }
    });
    writeln!(out, "{hello}")?;
    out.flush()?;
    for line in io::stdin().lock().split(b'\n') {
        let req: Value = serde_json::from_slice(&line?).unwrap_or_default();
        let reply = if let Some(id) = req["id"].as_u64().filter(|id| *id > 0) {
            let mut reply = axis.lock().unwrap().handle(&req);
            reply["id"] = id.into();
            reply
        } else {
            json!({"error": "invalid request"})
        };
        writeln!(out, "{reply}")?;
        out.flush()?;
    }
    Ok(())
}

fn main() -> io::Result<()> {
    let axis = Arc::new(Mutex::new(Axis {
        x: 0.0,
        active: None,
        goals: HashMap::new(),
        last_rx: Instant::now(),
        tripped: false,
    }));
    // Keep the watchdog running even if the runtime stops reading stdout.
    let watchdog = axis.clone();
    thread::spawn(move || {
        loop {
            thread::sleep(Duration::from_millis(10));
            watchdog.lock().unwrap().tick(Instant::now());
        }
    });
    let result = serve(&axis);
    axis.lock().unwrap().stop("aborted", "runtime disconnected");
    result
}
