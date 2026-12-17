//! The full-duplex session: a person speaks, the model plans, skills run as
//! jobs. When the person speaks the order is fixed: abandon the model turn,
//! stop the motion (the robot holds), then let the model plan again.

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use serde::Deserialize;
use serde_json::{Value, json};
use tokio::sync::mpsc;
use tokio::task::JoinHandle;

use crate::approval::Approver;
use crate::log::Log;
use crate::model::{self, Model};
use crate::robot::{Arm, Camera, Robot, clip};
use crate::runner::{Event, Outcome, Runner};
use crate::skill;

const SYSTEM: &str = include_str!("system.md");
const ROUNDS_PER_TURN: usize = 8;

/// A tool call from the model, parsed and typed before anything runs.
#[derive(Debug, Deserialize)]
#[serde(
    tag = "name",
    content = "args",
    rename_all = "snake_case",
    deny_unknown_fields
)]
pub enum Call {
    Look {
        camera: Camera,
    },
    Find {
        query: String,
    },
    State {},
    Pick {
        object: String,
    },
    Reach {
        arm: Arm,
        pos: [f64; 3],
        quat_xyzw: [f64; 4],
    },
    Home {
        arm: Arm,
    },
    Grip {
        arm: Arm,
        action: GripAction,
    },
    Hold {},
    Say {
        text: String,
    },
}

#[derive(Debug, Deserialize, Clone, Copy)]
#[serde(rename_all = "lowercase")]
pub enum GripAction {
    Open,
    Close,
}

impl Call {
    fn is_motion(&self) -> bool {
        matches!(
            self,
            Call::Pick { .. } | Call::Reach { .. } | Call::Home { .. } | Call::Grip { .. }
        )
    }
}

/// Parse a whole reply. One bad call, or more than one motion, and none of
/// it runs.
pub fn parse_batch(calls: &[Value]) -> Result<Vec<(String, Call)>, String> {
    let mut parsed = Vec::new();
    for c in calls {
        let id = c["id"].as_str().ok_or("a tool call has no id")?.to_string();
        let name = c["function"]["name"].as_str().unwrap_or("");
        let raw = c["function"]["arguments"].as_str().unwrap_or("");
        let args: Value = if raw.trim().is_empty() {
            json!({})
        } else {
            serde_json::from_str(raw).map_err(|_| format!("{name}: arguments are not JSON"))?
        };
        let call: Call = serde_json::from_value(json!({"name": name, "args": args}))
            .map_err(|e| format!("{name}: {}", clip(&e.to_string(), 200)))?;
        parsed.push((id, call));
    }
    if parsed.iter().filter(|(_, c)| c.is_motion()).count() > 1 {
        return Err("more than one motion in one reply".into());
    }
    Ok(parsed)
}

pub fn tools() -> Value {
    let arm = json!({"type": "string", "enum": ["left", "right"]});
    let vec = |n: usize| json!({"type": "array", "items": {"type": "number"}, "minItems": n, "maxItems": n});
    let tool = |name: &str, description: &str, properties: Value, required: Value| {
        json!({"type": "function", "function": {"name": name, "description": description,
            "parameters": {"type": "object", "properties": properties, "required": required}}})
    };
    json!([
        tool(
            "look",
            "Take a picture with a camera (head: stereo pair side by side; left_wrist; right_wrist). The image is attached to the next message.",
            json!({"camera": {"type": "string", "enum": ["head", "left_wrist", "right_wrist"]}}),
            json!(["camera"])
        ),
        tool(
            "find",
            "Ground-truth positions of scene objects matching a word (e.g. apple, tangerine, basket), in the robot base frame [m]. Simulator only.",
            json!({"query": {"type": "string"}}),
            json!(["query"])
        ),
        tool(
            "state",
            "Current TCP poses of both arms, lift height and waist angles.",
            json!({}),
            json!([])
        ),
        tool(
            "pick",
            "START the pick skill for one object type (apple, tangerine, ...): open gripper, approach from above, grasp, lift 12 cm, using the arm on the object's side. Returns at once; an event reports the result (gripper.holding). Preemptible: if the person speaks, it stops and the arm holds.",
            json!({"object": {"type": "string"}}),
            json!(["object"])
        ),
        tool(
            "reach",
            "START moving one arm's TCP to a pose (the other arm holds). Returns at once; an event reports the result.",
            json!({"arm": arm, "pos": vec(3), "quat_xyzw": vec(4)}),
            json!(["arm", "pos", "quat_xyzw"])
        ),
        tool(
            "home",
            "START bringing one arm back to its rest pose (opens the gripper first, so it drops what it holds).",
            json!({"arm": arm}),
            json!(["arm"])
        ),
        tool(
            "grip",
            "START opening or closing a gripper. An event reports the measured opening and whether it holds something.",
            json!({"arm": arm, "action": {"type": "string", "enum": ["open", "close"]}}),
            json!(["arm", "action"])
        ),
        tool(
            "hold",
            "Stop the current motion; the arms hold where they are.",
            json!({}),
            json!([])
        ),
        tool(
            "say",
            "Say one short sentence to the person.",
            json!({"text": {"type": "string"}}),
            json!(["text"])
        ),
    ])
}

pub struct Ctx<R, M> {
    pub robot: Arc<R>,
    pub runner: Arc<Runner<R>>,
    pub model: M,
    pub approver: Approver,
    pub log: Log,
    pub messages: Mutex<Vec<Value>>,
}

impl<R: Robot, M: Model> Ctx<R, M> {
    pub fn new(
        robot: Arc<R>,
        runner: Arc<Runner<R>>,
        model: M,
        approver: Approver,
        log: Log,
    ) -> Self {
        let messages = Mutex::new(vec![json!({"role": "system", "content": SYSTEM})]);
        Ctx {
            robot,
            runner,
            model,
            approver,
            log,
            messages,
        }
    }

    fn push(&self, message: Value) {
        self.messages.lock().unwrap().push(message);
    }
}

/// One model turn: ask, run the tool calls, ask again, until the model stops
/// calling tools or a motion has started. Can be aborted at any await.
async fn turn<R: Robot, M: Model>(ctx: Arc<Ctx<R, M>>, epoch: u64) {
    let tools = tools();
    for _ in 0..ROUNDS_PER_TURN {
        let messages = ctx.messages.lock().unwrap().clone();
        let asked = Instant::now();
        let reply = match ctx.model.complete(&messages, &tools).await {
            Ok(reply) => reply,
            Err(e) => return ctx.log.event("error", json!({"error": e.to_string()})),
        };
        let calls = reply["tool_calls"].as_array().cloned().unwrap_or_default();
        ctx.log.event("model", json!({
            "s": round(asked.elapsed().as_secs_f64()),
            "text": clip(reply["content"].as_str().unwrap_or(""), 200),
            "calls": calls.iter().map(|c| json!([c["function"]["name"], clip(c["function"]["arguments"].as_str().unwrap_or(""), 160)])).collect::<Vec<_>>(),
        }));
        ctx.push(reply);
        if calls.is_empty() {
            return;
        }
        let batch = match parse_batch(&calls) {
            Ok(batch) => batch,
            Err(why) => {
                ctx.log.event("rejected", json!({"why": why}));
                for c in &calls {
                    ctx.push(json!({"role": "tool", "tool_call_id": c["id"], "content": format!("not run, nothing in this reply ran: {why}")}));
                }
                continue;
            }
        };
        let mut images = Vec::new();
        let mut started = false;
        for (id, call) in batch {
            let (out, motion) = run_call(&ctx, epoch, call, &mut images).await;
            started |= motion;
            ctx.log.event("tool", json!({"out": clip(&out, 200)}));
            ctx.push(json!({"role": "tool", "tool_call_id": id, "content": out}));
        }
        if !images.is_empty() {
            ctx.push(json!({"role": "user", "content": images}));
        }
        if started {
            return; // wait for the job's event or the person
        }
    }
}

/// Run one call. Returns the text for the model and whether a motion started.
async fn run_call<R: Robot, M: Model>(
    ctx: &Ctx<R, M>,
    epoch: u64,
    call: Call,
    images: &mut Vec<Value>,
) -> (String, bool) {
    let text = |r: Result<Value, crate::Error>| match r {
        Ok(v) => v.to_string(),
        Err(e) => format!("error: {e}"),
    };
    let out = match call {
        Call::Look { camera } => match ctx.robot.image(camera).await {
            Ok(jpg) => {
                images.push(json!({"type": "text", "text": camera.name()}));
                images.push(json!({"type": "image_url", "image_url": {"url": format!("data:image/jpeg;base64,{}", base64(&jpg))}}));
                "image attached below".into()
            }
            Err(e) => format!("error: {e}"),
        },
        Call::Find { query } => text(ctx.robot.find(&query).await.map(|objects| json!(objects))),
        Call::State {} => text(ctx.robot.state().await),
        Call::Hold {} => match ctx.runner.stop().await {
            Some(stopped) => {
                ctx.log
                    .event("hold", json!({"by": "model", "stopped": stopped}));
                json!(stopped).to_string()
            }
            None => "nothing was moving".into(),
        },
        Call::Say { text } => {
            ctx.log.event("say", json!({"text": text}));
            "said".into()
        }
        motion => return motion_call(ctx, epoch, motion).await,
    };
    (out, false)
}

async fn motion_call<R: Robot, M: Model>(
    ctx: &Ctx<R, M>,
    epoch: u64,
    call: Call,
) -> (String, bool) {
    if let Some(kind) = ctx.runner.busy() {
        return (
            format!("rejected: a {kind} is still running; call hold first"),
            false,
        );
    }
    let plan = match call {
        Call::Pick { object } => skill::pick(&*ctx.robot, &object).await,
        Call::Reach {
            arm,
            pos,
            quat_xyzw,
        } => skill::reach(arm, pos, quat_xyzw),
        Call::Home { arm } => skill::home(arm),
        Call::Grip { arm, action } => skill::gripper(arm, matches!(action, GripAction::Close)),
        _ => unreachable!("not a motion"),
    };
    let plan = match plan {
        Ok(plan) => plan,
        Err(e) => return (format!("not started, nothing moved: {e}"), false),
    };
    ctx.log.event("plan", json!({"plan": plan}));
    if !ctx.approver.approve(&plan.describe()).await {
        ctx.log.event("refused", json!({"kind": plan.kind()}));
        return ("refused by the person; nothing moved".into(), false);
    }
    let kind = plan.kind();
    let info = plan.info().clone();
    match ctx.runner.start(epoch, plan) {
        Ok(job) => (format!("started {kind} (job {job}): {info}"), true),
        Err(e) => (e.to_string(), false),
    }
}

pub struct Session<R, M> {
    ctx: Arc<Ctx<R, M>>,
    turn: Option<JoinHandle<()>>,
    spoke: Option<Instant>,
    last_progress: Option<(u64, &'static str, String)>,
}

impl<R: Robot, M: Model> Session<R, M> {
    pub fn new(ctx: Arc<Ctx<R, M>>) -> Self {
        Session {
            ctx,
            turn: None,
            spoke: None,
            last_progress: None,
        }
    }

    pub async fn run(
        mut self,
        mut said: mpsc::Receiver<String>,
        mut events: mpsc::UnboundedReceiver<Event>,
    ) {
        let mut listening = true;
        loop {
            tokio::select! {
                line = said.recv(), if listening => match line {
                    Some(text) => self.person(text).await,
                    None => listening = false,
                },
                Some(event) = events.recv() => self.job_event(event),
                () = turn_done(&mut self.turn) => self.turn = None,
                _ = tokio::signal::ctrl_c() => {
                    self.ctx.log.event("interrupted", json!({"by": "ctrl-c"}));
                    break;
                }
            }
            if !listening && self.turn.is_none() && self.ctx.runner.busy().is_none() {
                break;
            }
        }
        self.abandon();
        if let Some(stopped) = self.ctx.runner.stop().await {
            self.ctx
                .log
                .event("hold", json!({"by": "session end", "stopped": stopped}));
        }
        self.ctx.runner.drain().await;
        self.ctx.log.event("end", json!({}));
    }

    async fn person(&mut self, text: String) {
        let spoke = Instant::now();
        self.spoke = Some(spoke);
        self.ctx.log.event("person", json!({"text": text}));
        // 1. The old turn can no longer start anything.
        self.abandon();
        // 2. Stop the motion; the robot holds.
        let stopped = self.ctx.runner.stop().await;
        let mut note = format!("[person, t={}s] {text}", self.ctx.log.t());
        if let Some(stopped) = &stopped {
            self.ctx.log.event(
                "hold",
                json!({"by": "person", "ms": ms(spoke), "stopped": stopped}),
            );
            note += &format!(
                "\n[runtime] Your {} was stopped the moment the person spoke; the arms hold. Cancelled: {}",
                stopped.kind,
                json!(stopped)
            );
        }
        // 3. Plan again with what was said and what was cancelled.
        self.ctx.push(json!({"role": "user", "content": note}));
        self.wake();
    }

    fn job_event(&mut self, event: Event) {
        let log = &self.ctx.log;
        match event {
            Event::Started { job, kind } => {
                let since = self.spoke.map(ms);
                log.event(
                    "start",
                    json!({"job": job, "kind": kind, "since_utterance_ms": since}),
                );
            }
            Event::Progress {
                job,
                phase,
                status,
                pos_err_mm,
            } => {
                let key = (job, phase, status.clone());
                if self.last_progress.as_ref() != Some(&key) {
                    log.event("progress", json!({"job": job, "phase": phase, "status": status, "pos_err_mm": pos_err_mm}));
                    self.last_progress = Some(key);
                }
            }
            Event::Ended { job, outcome } => {
                if !self.ctx.runner.finish(job) {
                    log.event("stale", json!({"job": job, "outcome": outcome}));
                    return;
                }
                log.event("job", json!({"job": job, "outcome": outcome}));
                let text = match &outcome {
                    Outcome::Done { result } => format!("done: {result}"),
                    Outcome::Failed { error } => format!("failed: {error}"),
                    Outcome::Cancelled => "cancelled".into(),
                };
                self.ctx.push(json!({"role": "user", "content": format!("[runtime, t={}s] job {job} {}", log.t(), clip(&text, 800))}));
                self.wake();
            }
        }
    }

    /// Abort the model turn in flight; nothing it asked for can start now.
    fn abandon(&mut self) {
        self.ctx.runner.next_epoch();
        if let Some(turn) = self.turn.take()
            && !turn.is_finished()
        {
            turn.abort();
            self.ctx.log.event("abandon", json!({"why": "newer event"}));
        }
    }

    fn wake(&mut self) {
        self.abandon();
        model::repair(&mut self.ctx.messages.lock().unwrap());
        let epoch = self.ctx.runner.epoch();
        self.turn = Some(tokio::spawn(turn(self.ctx.clone(), epoch)));
    }
}

async fn turn_done(turn: &mut Option<JoinHandle<()>>) {
    match turn {
        Some(handle) => {
            let _ = handle.await;
        }
        None => std::future::pending().await,
    }
}

/// Feed a script: `[{"say": …}, {"after": s, "say": …}, {"when_phase": p, "running": s, "say": …}]`.
pub async fn script<R: Robot>(
    steps: Vec<ScriptStep>,
    runner: Arc<Runner<R>>,
    said: mpsc::Sender<String>,
) {
    for step in steps {
        if let Some(after) = step.after {
            tokio::time::sleep(Duration::from_secs_f64(after)).await;
        }
        if let Some(phase) = &step.when_phase {
            let running = Duration::from_secs_f64(step.running.unwrap_or(1.0));
            while !runner
                .phase()
                .is_some_and(|(p, d)| p == phase && d >= running)
            {
                tokio::time::sleep(Duration::from_millis(20)).await;
            }
        }
        if said.send(step.say).await.is_err() {
            return;
        }
    }
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ScriptStep {
    pub say: String,
    pub after: Option<f64>,
    pub when_phase: Option<String>,
    pub running: Option<f64>,
}

/// Feed stdin lines. Stdin is speech only; it can never approve a motion.
pub async fn stdin(said: mpsc::Sender<String>) {
    use tokio::io::AsyncBufReadExt;
    let mut lines = tokio::io::BufReader::new(tokio::io::stdin()).lines();
    while let Ok(Some(line)) = lines.next_line().await {
        let line = line.trim().to_string();
        if !line.is_empty() && said.send(line).await.is_err() {
            return;
        }
    }
}

fn ms(since: Instant) -> u64 {
    since.elapsed().as_millis() as u64
}

fn round(s: f64) -> f64 {
    (s * 100.0).round() / 100.0
}

fn base64(bytes: &[u8]) -> String {
    const ABC: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(bytes.len().div_ceil(3) * 4);
    for chunk in bytes.chunks(3) {
        let n = chunk
            .iter()
            .enumerate()
            .fold(0u32, |n, (i, b)| n | (*b as u32) << (16 - 8 * i));
        for i in 0..4 {
            out.push(if i <= chunk.len() {
                ABC[(n >> (18 - 6 * i)) as usize & 63] as char
            } else {
                '='
            });
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn call(id: &str, name: &str, args: &str) -> Value {
        json!({"id": id, "type": "function", "function": {"name": name, "arguments": args}})
    }

    #[test]
    fn a_reply_runs_only_if_every_call_is_valid() {
        let ok = [
            call("1", "say", r#"{"text":"ok"}"#),
            call("2", "pick", r#"{"object":"apple"}"#),
        ];
        assert_eq!(parse_batch(&ok).unwrap().len(), 2);
        let bad_arm = [
            call("1", "say", r#"{"text":"ok"}"#),
            call("2", "home", r#"{"arm":"middle"}"#),
        ];
        assert!(parse_batch(&bad_arm).is_err());
        let two_motions = [
            call("1", "pick", r#"{"object":"apple"}"#),
            call("2", "home", r#"{"arm":"left"}"#),
        ];
        assert!(
            parse_batch(&two_motions)
                .unwrap_err()
                .contains("more than one motion")
        );
        let unknown = [call("1", "reset_sim", "{}")];
        assert!(parse_batch(&unknown).is_err());
        let extra = [call("1", "pick", r#"{"object":"apple","approve":true}"#)];
        assert!(parse_batch(&extra).is_err());
        let short_pos = [call(
            "1",
            "reach",
            r#"{"arm":"left","pos":[0.4,0.1],"quat_xyzw":[0,0,0,1]}"#,
        )];
        assert!(parse_batch(&short_pos).is_err());
        assert!(parse_batch(&[call("1", "hold", "")]).is_ok());
    }

    #[test]
    fn base64_matches_known_values() {
        assert_eq!(base64(b""), "");
        assert_eq!(base64(b"f"), "Zg==");
        assert_eq!(base64(b"fo"), "Zm8=");
        assert_eq!(base64(b"foobar"), "Zm9vYmFy");
    }

    #[test]
    fn the_demo_script_parses() {
        let demo = r#"[{"say":"a"},{"when_phase":"pregrasp","running":1.5,"say":"b"}]"#;
        let steps: Vec<ScriptStep> = serde_json::from_str(demo).unwrap();
        assert_eq!(steps[1].when_phase.as_deref(), Some("pregrasp"));
    }
}

#[cfg(test)]
#[path = "session_tests.rs"]
mod flow_tests;
