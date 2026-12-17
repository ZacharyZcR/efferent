//! The full-duplex session: a person speaks, the model plans, skills run as
//! jobs. When the person speaks the order is fixed: abandon the model turn,
//! stop the motion (the robot holds), then let the model plan again.

use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use serde::Deserialize;
use serde_json::{Value, json};
use tokio::sync::{mpsc, watch};
use tokio::task::JoinHandle;

use crate::approval::Approver;
use crate::log::Log;
use crate::model::{self, Model};
use crate::robot::{Arm, Camera, Robot, clip};
use crate::runner::{Event, Outcome, Runner, Stopped};
use crate::skill;

const SYSTEM: &str = include_str!("system.md");
const ROUNDS_PER_TURN: usize = 8;
/// After a hold on voice onset, how long to wait for words before telling the
/// model that nothing was understood. The ear closes every onset with an
/// utterance (possibly empty) well before this; it is a backstop.
pub const ONSET_TIMEOUT: Duration = Duration::from_secs(15);

/// What reaches the session from the person: typed lines, a script, or the ear.
#[derive(Debug, Clone)]
pub enum Heard {
    /// Voice activity began (only with hold-on-onset). The ear always follows
    /// it with a `Said`, whose text is empty when no words were recognised.
    Onset {
        detected: Instant,
    },
    Said(Utterance),
}

#[derive(Debug, Clone, Default)]
pub struct Utterance {
    pub text: String,
    /// When the voice started and ended, by the ear's clock; `None` for text.
    pub started: Option<Instant>,
    pub ended: Option<Instant>,
}

impl Heard {
    pub fn typed(text: impl Into<String>) -> Heard {
        Heard::Said(Utterance {
            text: text.into(),
            ..Utterance::default()
        })
    }
}

/// Messages to a speech output driver.
#[derive(Debug, Clone, PartialEq)]
pub enum Voice {
    Say(String),
    /// Stop talking now and drop anything queued.
    Hush,
}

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
    Drive {
        forward_m: f64,
        turn_deg: f64,
    },
    Resume {},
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
            Call::Pick { .. }
                | Call::Reach { .. }
                | Call::Home { .. }
                | Call::Grip { .. }
                | Call::Drive { .. }
                | Call::Resume {}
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
    let motions = parsed.iter().filter(|(_, c)| c.is_motion()).count();
    if motions > 1 {
        return Err("more than one motion in one reply".into());
    }
    if motions > 0 && parsed.iter().any(|(_, c)| matches!(c, Call::Hold {})) {
        return Err("cannot combine hold with a motion in one reply".into());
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
            "START bringing one arm back to its rest pose. Keeps the gripper as it is (holds whatever it is carrying); call grip open first to release an object.",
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
            "drive",
            "START moving the mobile base (simulation only, no obstacle detection): turn in place by turn_deg (positive: left), then drive forward_m straight (negative: backwards). At most 0.5 m and 90 deg per call, at 0.1 m/s. Not while an arm or gripper moves; the arms hold meanwhile. Returns at once; an event reports the result.",
            json!({"forward_m": {"type": "number"}, "turn_deg": {"type": "number"}}),
            json!(["forward_m", "turn_deg"])
        ),
        tool(
            "resume",
            "START resuming the just-interrupted task from the step where it was stopped (for example finishing a close or lift without dropping the object). Valid only when the person asks to continue and no other motion or unrelated speech happened since. A drive cannot be resumed: call drive again for what is left.",
            json!({}),
            json!([])
        ),
        tool(
            "hold",
            "Stop the current motion; the arms hold where they are and the base stops.",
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
    pub log: Arc<Log>,
    pub messages: Mutex<Vec<Value>>,
    mouth: Option<mpsc::UnboundedSender<Voice>>,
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
            log: Arc::new(log),
            messages,
            mouth: None,
        }
    }

    /// Also speak what the model says, through a speech output driver.
    pub fn with_mouth(mut self, mouth: mpsc::UnboundedSender<Voice>) -> Self {
        self.mouth = Some(mouth);
        self
    }

    fn voice(&self, voice: Voice) {
        if let Some(mouth) = &self.mouth {
            let _ = mouth.send(voice);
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
            ctx.voice(Voice::Say(text));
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
    if let Err(e) = ctx.runner.confirm().await {
        return (format!("rejected, nothing moved: {e}"), false);
    }
    let (plan, resume_job) = match call {
        Call::Pick { object } => (skill::pick(&*ctx.robot, &object).await, None),
        Call::Reach {
            arm,
            pos,
            quat_xyzw,
        } => (skill::reach(arm, pos, quat_xyzw), None),
        Call::Home { arm } => (skill::home(arm), None),
        Call::Grip { arm, action } => (
            skill::gripper(arm, matches!(action, GripAction::Close)),
            None,
        ),
        Call::Drive {
            forward_m,
            turn_deg,
        } => (skill::drive(forward_m, turn_deg.to_radians()), None),
        Call::Resume {} => {
            if let Err(e) = ctx.robot.state().await {
                return (format!("not started, nothing moved: {e}"), false);
            }
            match ctx.runner.resume_plan() {
                Ok((job, plan)) => (Ok(plan), Some(job)),
                Err(e) => (Err(e), None),
            }
        }
        _ => unreachable!("not a motion"),
    };
    let plan = match plan {
        Ok(plan) => plan,
        Err(e) => return (format!("not started, nothing moved: {e}"), false),
    };
    ctx.log.event("plan", json!({"plan": plan}));
    if !ctx.approver.approve(&plan.describe()).await {
        if resume_job.is_some() {
            ctx.runner.clear_paused();
        }
        ctx.log.event("refused", json!({"skill": plan.kind()}));
        return ("refused by the person; nothing moved".into(), false);
    }
    let kind = plan.kind();
    let info = plan.info().clone();
    let started = match resume_job {
        Some(paused_job) => ctx.runner.start_resume(epoch, paused_job, plan),
        None => ctx.runner.start(epoch, plan),
    };
    match started {
        Ok(job) => (format!("started {kind} (job {job}): {info}"), true),
        Err(e) => (e.to_string(), false),
    }
}

pub struct Session<R, M> {
    ctx: Arc<Ctx<R, M>>,
    turn: Option<JoinHandle<()>>,
    spoke: Option<Instant>,
    last_progress: Option<(u64, &'static str, String)>,
    onset: Option<OnsetHold>,
    onset_timeout: Duration,
    /// Set on Ctrl+C: the session ends and nothing new starts.
    quit: watch::Sender<bool>,
}

/// A hold made on voice onset, waiting for the words.
struct OnsetHold {
    held: Instant,
    deadline: Instant,
    stopped: Option<Stopped>,
    /// Whether a motion was stopped or a model turn abandoned.
    interrupted: bool,
}

impl<R: Robot, M: Model> Session<R, M> {
    pub fn new(ctx: Arc<Ctx<R, M>>) -> Self {
        Session {
            ctx,
            turn: None,
            spoke: None,
            last_progress: None,
            onset: None,
            onset_timeout: ONSET_TIMEOUT,
            quit: watch::channel(false).0,
        }
    }

    /// Ends the session like Ctrl+C does.
    pub fn quit_handle(&self) -> watch::Sender<bool> {
        self.quit.clone()
    }

    pub async fn run(
        mut self,
        mut said: mpsc::Receiver<Heard>,
        mut events: mpsc::UnboundedReceiver<Event>,
    ) {
        let ctrl_c = tokio::spawn({
            let quit = self.quit.clone();
            async move {
                if tokio::signal::ctrl_c().await.is_ok() {
                    quit.send_replace(true);
                }
            }
        });
        let mut quit = self.quit.subscribe();
        let mut listening = true;
        loop {
            tokio::select! {
                heard = said.recv(), if listening => match heard {
                    Some(Heard::Said(utterance)) => self.person(utterance).await,
                    Some(Heard::Onset { detected }) => self.onset(detected).await,
                    None => listening = false,
                },
                () = onset_deadline(&self.onset) => self.no_words("timeout"),
                Some(event) = events.recv() => self.job_event(event),
                () = turn_done(&mut self.turn) => self.turn = None,
                () = quitting(&mut quit) => {
                    self.ctx.log.event("interrupted", json!({"by": "ctrl-c"}));
                    break;
                }
            }
            if !listening
                && self.turn.is_none()
                && self.onset.is_none()
                && self.ctx.runner.busy().is_none()
            {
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
        ctrl_c.abort();
        self.ctx.log.event("end", json!({}));
    }

    /// Hold on voice onset, before the words are known. What was said, if
    /// anything, arrives later as a `Said`.
    async fn onset(&mut self, detected: Instant) {
        let log = &self.ctx.log;
        log.event("onset", json!({"detected": log.at(detected)}));
        if self.onset.is_some() {
            return;
        }
        let abandoned = self.abandon();
        self.ctx.voice(Voice::Hush);
        let Some(stopped) = self.stop_unless_quit().await else {
            return;
        };
        let held = Instant::now();
        if let Some(stopped) = &stopped {
            self.ctx.log.event(
                "hold",
                json!({"by": "onset", "from_onset_ms": ms(detected), "stopped": stopped}),
            );
        }
        self.onset = Some(OnsetHold {
            held,
            deadline: held + self.onset_timeout,
            interrupted: abandoned || stopped.is_some(),
            stopped,
        });
    }

    /// An onset hold ended without words: tell the model, so the robot is not
    /// left holding for good.
    fn no_words(&mut self, why: &str) {
        let Some(hold) = self.onset.take() else {
            return;
        };
        self.ctx
            .log
            .event("no_words", json!({"why": why, "stopped": hold.stopped}));
        if !hold.interrupted {
            return;
        }
        let mut note = format!(
            "[runtime, t={}s] The person started to speak but no words were recognised ({why}); maybe a cough or noise.",
            self.ctx.log.t()
        );
        if let Some(stopped) = &hold.stopped {
            note += &format!(
                " {} Decide whether to continue.",
                stopped_note(stopped, "when the voice began")
            );
        }
        self.ctx.push(json!({"role": "user", "content": note}));
        self.wake();
    }

    async fn person(&mut self, utterance: Utterance) {
        let Utterance {
            text,
            started,
            ended,
        } = utterance;
        if text.is_empty() {
            return self.no_words("no words in the utterance");
        }
        let onset = self.onset.take();
        let spoke = ended.unwrap_or_else(Instant::now);
        self.spoke = Some(spoke);
        let log = &self.ctx.log;
        log.event(
            "person",
            json!({
                "text": text,
                "speech_start": started.map(|i| log.at(i)),
                "speech_end": ended.map(|i| log.at(i)),
                "after_end_ms": ended.map(ms),
                "onset_hold_ms": onset.as_ref().zip(started).map(|(o, s)| since(s, o.held)),
            }),
        );
        // 1. The old turn can no longer start anything.
        self.abandon();
        self.ctx.voice(Voice::Hush);
        // 2. Stop the motion; the robot holds.
        let Some(mut stopped) = self.stop_unless_quit().await else {
            return; // quitting: the stop still goes out, nothing new starts
        };
        let mut note = format!("[person, t={}s] {text}", self.ctx.log.t());
        if let Some(stopped) = &stopped {
            self.ctx.log.event(
                "hold",
                json!({"by": "person", "ms": ms(spoke), "from_start_ms": started.map(ms), "stopped": stopped}),
            );
        } else if let Some(onset_stopped) = onset.and_then(|o| o.stopped) {
            stopped = Some(onset_stopped);
        } else {
            self.ctx.runner.note_speech();
        }
        if let Some(stopped) = &stopped {
            note += &format!(
                "\n[runtime] {}",
                stopped_note(stopped, "the moment the person spoke")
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
                    json!({"job": job, "skill": kind, "since_utterance_ms": since}),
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
                    Outcome::Aborted { error } => format!(
                        "aborted: {error}. Nothing more was sent and the arm state is unknown; motions are refused until the robot answers again. Tell the person."
                    ),
                    Outcome::Cancelled => "cancelled".into(),
                };
                self.ctx.push(json!({"role": "user", "content": format!("[runtime, t={}s] job {job} {}", log.t(), clip(&text, 800))}));
                self.wake();
            }
        }
    }

    /// Stop the motion, unless quit comes first: then `None`, and the caller
    /// must not wake the model. The stop itself still goes out (`stop` is
    /// cancel-safe) and the session end waits for it.
    async fn stop_unless_quit(&self) -> Option<Option<Stopped>> {
        let mut quit = self.quit.subscribe();
        tokio::select! {
            stopped = self.ctx.runner.stop() => Some(stopped),
            () = quitting(&mut quit) => None,
        }
    }

    /// Abort the model turn in flight; nothing it asked for can start now.
    /// Returns whether a turn was still running.
    fn abandon(&mut self) -> bool {
        self.ctx.runner.next_epoch();
        if let Some(turn) = self.turn.take()
            && !turn.is_finished()
        {
            turn.abort();
            self.ctx.log.event("abandon", json!({"why": "newer event"}));
            return true;
        }
        false
    }

    fn wake(&mut self) {
        self.abandon();
        model::repair(&mut self.ctx.messages.lock().unwrap());
        let epoch = self.ctx.runner.epoch();
        self.turn = Some(tokio::spawn(turn(self.ctx.clone(), epoch)));
    }
}

/// What the model is told about a stop. It hears "the arms hold" only when
/// the robot confirmed it.
fn stopped_note(stopped: &Stopped, when: &str) -> String {
    let kind = stopped.kind;
    let what = json!(stopped);
    if stopped.confirmed {
        let mut msg = format!("Your {kind} was stopped {when}; the arms hold. Cancelled: {what}.");
        if stopped.resumable && !stopped.phase.is_empty() {
            msg += &format!(
                " If the person asks to continue, call `resume` to finish from phase '{}' without restarting.",
                stopped.phase
            );
        }
        msg
    } else {
        format!(
            "Your {kind} was stopped {when}, but the robot did not confirm it: the arm may still be moving. No motion can start until the runtime confirms it is safe. Cancelled: {what}."
        )
    }
}

/// Resolves once quit is set.
async fn quitting(quit: &mut watch::Receiver<bool>) {
    let _ = quit.wait_for(|q| *q).await.is_ok();
}

async fn onset_deadline(onset: &Option<OnsetHold>) {
    match onset {
        Some(hold) => tokio::time::sleep_until(hold.deadline.into()).await,
        None => std::future::pending().await,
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

/// Sends a recording to the ear (a script's `wav` step).
pub type Play = Box<dyn Fn(&std::path::Path) + Send + Sync>;

/// Feed a script: `[{"say": …}, {"after": s, "say": …}, {"when_phase": p, "running": s, "say": …}]`.
/// A step may give `"wav": path` instead of `"say"`; `play` then sends that
/// recording to the ear, which hears it like a microphone.
pub async fn script<R: Robot>(
    steps: Vec<ScriptStep>,
    runner: Arc<Runner<R>>,
    said: mpsc::Sender<Heard>,
    play: Option<Play>,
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
        if let (Some(wav), Some(play)) = (&step.wav, &play) {
            play(wav);
        } else if let Some(text) = step.say
            && said.send(Heard::typed(text)).await.is_err()
        {
            return;
        }
    }
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ScriptStep {
    pub say: Option<String>,
    pub wav: Option<PathBuf>,
    pub after: Option<f64>,
    pub when_phase: Option<String>,
    pub running: Option<f64>,
}

/// Check that every step says or plays exactly one thing.
pub fn check_script(steps: &[ScriptStep]) -> Result<(), String> {
    for (i, step) in steps.iter().enumerate() {
        if step.say.is_some() == step.wav.is_some() {
            return Err(format!("step {i}: give exactly one of \"say\" or \"wav\""));
        }
    }
    Ok(())
}

/// Feed stdin lines. Stdin is speech only; it can never approve a motion.
pub async fn stdin(said: mpsc::Sender<Heard>) {
    use tokio::io::AsyncBufReadExt;
    let mut lines = tokio::io::BufReader::new(tokio::io::stdin()).lines();
    while let Ok(Some(line)) = lines.next_line().await {
        let line = line.trim().to_string();
        if !line.is_empty() && said.send(Heard::typed(line)).await.is_err() {
            return;
        }
    }
}

fn ms(since: Instant) -> u64 {
    since.elapsed().as_millis() as u64
}

/// Milliseconds from `a` to `b`, negative if `b` came first.
fn since(a: Instant, b: Instant) -> i64 {
    match b.checked_duration_since(a) {
        Some(d) => d.as_millis() as i64,
        None => -(a.duration_since(b).as_millis() as i64),
    }
}

fn round(s: f64) -> f64 {
    (s * 100.0).round() / 100.0
}

pub(crate) fn base64(bytes: &[u8]) -> String {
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
        let drive_and_home = [
            call("1", "drive", r#"{"forward_m":-0.2,"turn_deg":30}"#),
            call("2", "home", r#"{"arm":"left"}"#),
        ];
        assert!(parse_batch(&drive_and_home).is_err());
        let drive = [call("1", "drive", r#"{"forward_m":-0.2,"turn_deg":30}"#)];
        assert!(matches!(
            parse_batch(&drive).unwrap()[0].1,
            Call::Drive { forward_m, turn_deg } if forward_m == -0.2 && turn_deg == 30.0
        ));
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
    fn parse_batch_rejects_motion_combined_with_hold() {
        let pick_then_hold = [
            call("1", "pick", r#"{"object":"apple"}"#),
            call("2", "hold", "{}"),
        ];
        assert!(parse_batch(&pick_then_hold).is_err());
        let hold_then_pick = [
            call("1", "hold", "{}"),
            call("2", "pick", r#"{"object":"apple"}"#),
        ];
        assert!(parse_batch(&hold_then_pick).is_err());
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
        assert!(check_script(&steps).is_ok());
        let wav: Vec<ScriptStep> = serde_json::from_str(r#"[{"wav":"x.wav","after":1}]"#).unwrap();
        assert!(check_script(&wav).is_ok());
        for bad in [r#"[{"after":1}]"#, r#"[{"say":"a","wav":"x.wav"}]"#] {
            let steps: Vec<ScriptStep> = serde_json::from_str(bad).unwrap();
            assert!(check_script(&steps).is_err(), "{bad}");
        }
    }

    use crate::runner::tests::Fake;
    use std::sync::atomic::{AtomicUsize, Ordering};

    /// A model that always fails at once.
    struct Absent;

    impl Model for Absent {
        fn name(&self) -> &str {
            "absent"
        }

        async fn complete(&self, _: &[Value], _: &Value) -> Result<Value, crate::Error> {
            Err(crate::Error::new("no model"))
        }
    }

    struct Rig {
        ctx: Arc<Ctx<Fake, Absent>>,
        runner: Arc<Runner<Fake>>,
        events: mpsc::UnboundedReceiver<Event>,
        voices: mpsc::UnboundedReceiver<Voice>,
    }

    /// A session against a fake robot. Every model turn ends at once with an error.
    fn rig() -> Rig {
        static N: AtomicUsize = AtomicUsize::new(0);
        let dir = std::env::temp_dir().join(format!(
            "efferent-session-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        std::fs::create_dir_all(&dir).unwrap();
        let robot = Arc::new(Fake::default());
        let (tx, events) = mpsc::unbounded_channel();
        let runner = Arc::new(Runner::new(robot.clone(), tx));
        let log = Log::create(&dir.join("log.jsonl")).unwrap();
        let (mouth, voices) = mpsc::unbounded_channel();
        let ctx = Ctx::new(robot, runner.clone(), Absent, Approver::Off, log).with_mouth(mouth);
        Rig {
            ctx: Arc::new(ctx),
            runner,
            events,
            voices,
        }
    }

    async fn reaching(runner: &Runner<Fake>) {
        let plan = skill::pick_plan("apple", "apple_b01_00", [0.4258, 0.1474, 0.6696]).unwrap();
        runner.start(0, plan).unwrap();
        for _ in 0..400 {
            if runner.phase().is_some_and(|p| p.0 == "pregrasp") {
                return;
            }
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        panic!("the pick never reached pregrasp");
    }

    /// Run a session on `heard`, then return what was told to the model.
    async fn session(rig: Rig, timeout: Duration, heard: Vec<Heard>) -> (Vec<String>, Vec<Voice>) {
        let Rig {
            ctx,
            runner,
            events,
            mut voices,
        } = rig;
        let (tx, rx) = mpsc::channel(8);
        for h in heard {
            tx.send(h).await.unwrap();
        }
        drop(tx);
        let mut session = Session::new(ctx.clone());
        session.onset_timeout = timeout;
        session.run(rx, events).await;
        assert!(runner.busy().is_none(), "the robot holds");
        let notes = ctx.messages.lock().unwrap()[1..]
            .iter()
            .filter(|m| m["role"] == "user")
            .map(|m| m["content"].as_str().unwrap_or("").to_string())
            .collect();
        let mut said = Vec::new();
        while let Ok(v) = voices.try_recv() {
            said.push(v);
        }
        (notes, said)
    }

    fn onset() -> Heard {
        Heard::Onset {
            detected: Instant::now(),
        }
    }

    #[tokio::test]
    async fn an_onset_holds_and_an_empty_utterance_tells_the_model() {
        let rig = rig();
        reaching(&rig.runner).await;
        let heard = vec![onset(), Heard::Said(Utterance::default())];
        let (notes, voices) = session(rig, ONSET_TIMEOUT, heard).await;
        let note = notes
            .iter()
            .find(|n| n.contains("no words were recognised"))
            .expect("the model hears that nothing was understood");
        assert!(
            note.contains("pick was stopped when the voice began"),
            "{note}"
        );
        assert_eq!(voices, vec![Voice::Hush]);
    }

    #[tokio::test]
    async fn an_onset_without_words_times_out_and_tells_the_model() {
        let rig = rig();
        reaching(&rig.runner).await;
        let (notes, _) = session(rig, Duration::from_millis(50), vec![onset()]).await;
        assert!(
            notes
                .iter()
                .any(|n| n.contains("(timeout)") && n.contains("was stopped")),
            "{notes:?}"
        );
    }

    #[tokio::test]
    async fn words_after_an_onset_carry_what_the_onset_stopped() {
        let rig = rig();
        reaching(&rig.runner).await;
        let words = Heard::Said(Utterance {
            text: "停下".into(),
            started: Some(Instant::now()),
            ended: Some(Instant::now()),
        });
        let (notes, _) = session(rig, ONSET_TIMEOUT, vec![onset(), words]).await;
        let note = notes.iter().find(|n| n.contains("停下")).unwrap();
        assert!(note.contains("Your pick was stopped"), "{note}");
        assert!(!notes.iter().any(|n| n.contains("no words")), "{notes:?}");
    }

    #[tokio::test]
    async fn an_onset_with_nothing_running_and_no_words_does_not_wake_the_model() {
        let (notes, _) = session(
            rig(),
            ONSET_TIMEOUT,
            vec![onset(), Heard::Said(Utterance::default())],
        )
        .await;
        assert!(notes.is_empty(), "{notes:?}");
    }
}

#[cfg(test)]
#[path = "session_tests.rs"]
mod flow_tests;
