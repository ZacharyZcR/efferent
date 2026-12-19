//! One codec and sequence space per direction, independent of transport.
use std::io::Read;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use serde::Deserialize;
use serde_json::{Value, json};
use tokio::sync::{mpsc, watch};
use tokio::time::Instant;

pub(super) const LIMIT: usize = 64 * 1024;
const MAX: u64 = (1 << 53) - 1;
pub(super) const TIMEOUT: Duration = Duration::from_millis(1500);
pub(super) const PING: Duration = Duration::from_millis(500);

pub(crate) fn nonce() -> std::io::Result<String> {
    let mut bytes = [0; 16];
    std::fs::File::open("/dev/urandom")?.read_exact(&mut bytes)?;
    Ok(format!("{:032x}", u128::from_be_bytes(bytes)))
}

#[derive(Deserialize)]
struct Envelope {
    sid: String,
    seq: u64,
    #[serde(flatten)]
    command: Command,
}

#[derive(Deserialize)]
#[serde(tag = "type", rename_all = "lowercase", deny_unknown_fields)]
pub(crate) enum Command {
    Open {
        version: u64,
    },
    Input {
        epoch: u64,
        #[serde(deserialize_with = "Deserialize::deserialize")]
        turn_id: Option<u64>,
        text: String,
    },
    Steer {
        epoch: u64,
        turn_id: u64,
        text: String,
    },
    Interrupt {
        turn_id: u64,
    },
    Approve {
        epoch: u64,
        turn_id: u64,
        request_id: String,
        allow: bool,
    },
    Confirm {
        epoch: u64,
        #[serde(deserialize_with = "Deserialize::deserialize")]
        turn_id: Option<u64>,
        lock_id: u64,
    },
    Recover {
        epoch: u64,
        #[serde(deserialize_with = "Deserialize::deserialize")]
        turn_id: Option<u64>,
        lock_id: u64,
    },
    Pong {
        reply_to: u64,
    },
    #[serde(skip)]
    Duplicate,
}

impl Command {
    fn valid(&self) -> bool {
        use Command::*;
        let words = |s: &str| s.len() <= 8192 && !s.trim().is_empty();
        match self {
            Open { version } => *version == 1,
            Input {
                epoch,
                turn_id,
                text,
            } => *epoch <= MAX && turn_id.unwrap_or(0) <= MAX && words(text),
            Steer {
                epoch,
                turn_id,
                text,
            } => *epoch <= MAX && *turn_id <= MAX && words(text),
            Interrupt { turn_id } => *turn_id <= MAX,
            Approve {
                epoch,
                turn_id,
                request_id,
                ..
            } => {
                *epoch <= MAX
                    && *turn_id <= MAX
                    && request_id.len() == 32
                    && request_id
                        .bytes()
                        .all(|c| c.is_ascii_hexdigit() && !c.is_ascii_uppercase())
            }
            Confirm {
                epoch,
                turn_id,
                lock_id,
            }
            | Recover {
                epoch,
                turn_id,
                lock_id,
            } => *epoch <= MAX && turn_id.unwrap_or(0) <= MAX && *lock_id <= MAX,
            Pong { reply_to } => (1..=MAX).contains(reply_to),
            Duplicate => false,
        }
    }
}

pub(crate) type Message = (u64, Command);

pub(super) struct Reader {
    next: u64,
    wire: Wire,
    ordinary: mpsc::Sender<Message>,
    urgent: mpsc::Sender<Message>,
}

impl Reader {
    pub(super) fn receive(&mut self, bytes: &[u8]) -> Option<()> {
        if bytes.len() > LIMIT || self.wire.lost() {
            return None;
        }
        let Envelope { sid, seq, command } = serde_json::from_slice(bytes).ok()?;
        if sid != self.wire.0.sid || seq == 0 || seq > self.next || seq >= MAX || !command.valid() {
            return None;
        }
        if seq < self.next {
            return self.ordinary.try_send((seq, Command::Duplicate)).ok();
        }
        if (seq == 1) != matches!(command, Command::Open { .. }) {
            return None;
        }
        self.next += 1;
        match command {
            Command::Pong { reply_to } => {
                let mut tx = self.wire.0.tx.lock().unwrap();
                if tx
                    .ping
                    .is_some_and(|(id, by)| id == reply_to && Instant::now() < by)
                {
                    tx.ping = None;
                }
                Some(())
            }
            Command::Interrupt { .. } => self.urgent.try_send((seq, command)).ok(),
            _ => self.ordinary.try_send((seq, command)).ok(),
        }
    }
}

#[derive(Clone)]
pub(crate) struct Wire(Arc<Link>);

struct Link {
    sid: String,
    tx: Mutex<Outbound>,
    lost: watch::Sender<bool>,
    close: Box<dyn Fn() + Send + Sync>,
}

struct Outbound {
    seq: u64,
    frames: mpsc::Sender<String>,
    opened: bool,
    ping: Option<(u64, Instant)>,
    epoch: u64,
    turn: Option<u64>,
}

impl Outbound {
    fn send(&mut self, sid: &str, mut frame: Value) -> Option<()> {
        frame["sid"] = json!(sid);
        frame["seq"] = json!(self.seq);
        let line = frame.to_string();
        if line.len() > LIMIT || self.seq >= MAX {
            return None;
        }
        self.frames.try_send(line).ok()?;
        self.seq += 1;
        Some(())
    }
}

pub(crate) struct Inbox {
    pub wire: Wire,
    pub commands: mpsc::Receiver<Message>,
    pub interrupts: mpsc::Receiver<Message>,
}

impl Wire {
    pub(super) fn pair(
        close: impl Fn() + Send + Sync + 'static,
    ) -> std::io::Result<(Inbox, Reader, mpsc::Receiver<String>)> {
        let (frames, out) = mpsc::channel(64);
        let (ordinary, commands) = mpsc::channel(16);
        let (urgent, interrupts) = mpsc::channel(8);
        let wire = Wire(Arc::new(Link {
            sid: nonce()?,
            lost: watch::channel(false).0,
            close: Box::new(close),
            tx: Mutex::new(Outbound {
                seq: 1,
                frames,
                opened: false,
                ping: None,
                epoch: 0,
                turn: None,
            }),
        }));
        let reader = Reader {
            next: 1,
            wire: wire.clone(),
            ordinary,
            urgent,
        };
        Ok((
            Inbox {
                wire,
                commands,
                interrupts,
            },
            reader,
            out,
        ))
    }

    pub(crate) fn loss(&self) -> watch::Receiver<bool> {
        self.0.lost.subscribe()
    }
    pub(crate) fn lost(&self) -> bool {
        *self.0.lost.borrow()
    }
    pub(crate) fn disconnect(&self) {
        (self.0.close)();
        self.0.lost.send_replace(true);
    }

    pub(super) async fn heartbeat(&self) {
        let open_by = Instant::now() + Duration::from_secs(5);
        loop {
            tokio::time::sleep(PING).await;
            let mut tx = self.0.tx.lock().unwrap();
            if self.lost() {
                return;
            }
            if !tx.opened {
                if Instant::now() >= open_by {
                    break;
                }
            } else if let Some((_, expiry)) = tx.ping {
                if Instant::now() >= expiry {
                    break;
                }
            } else {
                tx.ping = Some((tx.seq, Instant::now() + TIMEOUT));
                if tx.send(&self.0.sid, json!({"type":"ping"})).is_none() {
                    break;
                }
            }
        }
        self.disconnect();
    }

    pub(crate) fn opened(&self) {
        self.0.tx.lock().unwrap().opened = true;
    }

    pub(crate) fn send(&self, frame: Value) {
        if !self.lost() && self.0.tx.lock().unwrap().send(&self.0.sid, frame).is_none() {
            self.disconnect();
        }
    }

    pub(crate) fn snapshot(
        &self,
        epoch: u64,
        turn: Option<u64>,
        state: Value,
        reject: Option<Value>,
    ) {
        let mut tx = self.0.tx.lock().unwrap();
        if self.lost() {
            return;
        }
        // During a stop the events still belong to the interrupted epoch.
        if state["phase"] != "stopping" {
            tx.epoch = epoch;
            tx.turn = turn;
        }
        if epoch >= MAX
            || turn.unwrap_or(0) >= MAX
            || reject.is_some_and(|r| tx.send(&self.0.sid, r).is_none())
            || tx.send(&self.0.sid, state).is_none()
        {
            self.disconnect();
        }
    }

    pub(crate) fn event(&self, record: &Value) {
        if self.lost() {
            return;
        }
        let (epoch, turn) = {
            let tx = self.0.tx.lock().unwrap();
            (tx.epoch, tx.turn)
        };
        let mut frame = json!({"type":"event","epoch":epoch,"turn_id":turn,"record":{"t":record["t"],"kind":record["kind"]}});
        let public = &mut frame["record"];
        let fields: &[&str] = match record["kind"].as_str().unwrap_or("") {
            "answer" | "say" | "person" => &["text", "part", "last"],
            "model" => &["s", "text", "calls"],
            "abandon" | "rejected" => &["why"],
            "plan" => &["plan"],
            "tool" => &["out"],
            "refused" => &["skill"],
            "start" => &["job", "skill", "since_utterance_ms"],
            "progress" => &["job", "phase", "status", "pos_err_mm"],
            "job" | "stale" => &["job", "outcome"],
            "reflex" => &["reason", "detected"],
            "hold" => &["by", "stopped", "reason", "from_reflex_ms"],
            "fault" | "recover" => &["fault"],
            "preflight" => &["passed"],
            "turn_end" => &["status"],
            "approval_end" => &["action", "status"],
            "hush" | "end" | "recovered" => &[],
            "error" => {
                public["error"] = json!("operation failed");
                &[]
            }
            _ => return,
        };
        for key in fields {
            if let Some(v) = record.get(key) {
                public[key] = v.clone();
            }
        }
        if matches!(record["kind"].as_str(), Some("answer" | "say"))
            && let Some(mut text) = record["text"].as_str()
            && frame.to_string().len() > LIMIT - 128
        {
            // Even a control character escaped as six bytes fits.
            let mut part = 0;
            while !text.is_empty() && !self.lost() {
                let chunk = crate::robot::clip(text, 10_000);
                text = &text[chunk.len()..];
                frame["record"]["text"] = json!(chunk);
                frame["record"]["part"] = json!(part);
                frame["record"]["last"] = json!(text.is_empty());
                self.send(frame.clone());
                part += 1;
            }
            return;
        }
        self.send(frame);
    }
}
