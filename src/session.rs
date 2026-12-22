//! The full-duplex session: a person speaks, the model plans, skills run as
//! jobs. Speech always interrupts the model. By default it also stops motion.

mod control;
use control::Control;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use serde::Deserialize;
use serde_json::{Value, json};
use tokio::sync::{mpsc, watch};
use tokio::task::JoinHandle;

use crate::Error;
use crate::approval::Approver;
use crate::driver::Driver;
use crate::driver::FaultKind;
use crate::log::Log;
use crate::model::{self, Model};
use crate::pack::g1d_supermarket::G1dSupermarket;
use crate::pack::{Pack, ToolCall};
use crate::robot::clip;
use crate::runner::{Event, Outcome, Runner, Stopped};

pub(crate) const ROUNDS_PER_TURN: usize = 16;
/// After a hold on voice onset, how long to wait for words before telling the
/// model that nothing was understood. The ear closes every onset with an
/// utterance (possibly empty) well before this; it is a backstop.
pub const ONSET_TIMEOUT: Duration = Duration::from_secs(15);

/// Session input from a person or a local sentinel.
#[derive(Debug, Clone)]
pub enum Heard {
    /// Voice activity began (only with hold-on-onset). The ear always follows
    /// it with a `Said`, whose text is empty when no words were recognised.
    Onset {
        detected: Instant,
    },
    Said(Utterance),
    /// A stop-only signal. Never interpreted as speech or a model tool.
    Reflex {
        reason: String,
        detected: Instant,
    },
}

#[derive(Debug, Clone, Default)]
pub struct Utterance {
    pub text: String,
    /// When the voice started and ended, by the ear's clock; `None` for text.
    pub started: Option<Instant>,
    pub ended: Option<Instant>,
    /// A stop word or an explicit interrupt from the input device.
    pub stop: bool,
}

impl Utterance {
    pub fn new(text: impl Into<String>) -> Self {
        let text = text.into();
        Self {
            stop: stop_word(&text),
            text,
            ..Self::default()
        }
    }
}

/// Conservative substring matching at the input edge. This can only request a stop.
pub fn stop_word(text: &str) -> bool {
    const WORDS: &[&str] = &[
        "停",
        "别动",
        "不要",
        "等等",
        "等一下",
        "暂停",
        "松手",
        "放手",
        "小心",
        "危险",
        "够了",
        "住手",
        "stop",
        "wait",
        "hold on",
        "pause",
        "enough",
        "careful",
        "don't",
        "let go",
        "no no",
    ];
    let text = text.to_ascii_lowercase().replace('’', "'");
    WORDS.iter().any(|word| text.contains(word))
}

/// Added to the system prompt in steer mode: the pack prompts assume every
/// utterance stops motion.
pub(crate) const STEER_PROMPT: &str = "\nException for steer mode: when the runtime reports a job still running, it has not stopped. Call hold to stop it or reply without tools to let it continue.";

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Listen {
    #[default]
    Stop,
    Steer {
        due: Duration,
    },
}

impl Heard {
    pub fn typed(text: impl Into<String>) -> Heard {
        Heard::Said(Utterance::new(text))
    }
}

/// Messages to a speech output driver.
#[derive(Debug, Clone, PartialEq)]
pub enum Voice {
    Say(String),
    /// Stop talking now and drop anything queued.
    Hush,
}

/// A validated batch of `(tool_call_id, parsed_call)` pairs from one model reply.
pub type Batch<C> = Vec<(String, ToolCall<C>)>;

/// Parse a whole reply through `pack`. One bad call, more than one motion, or
/// combining `hold` with a motion, and none of it runs. `recover` counts as a
/// motion here: it changes what the robot may do next.
pub fn parse_batch<P: Pack>(pack: &P, calls: &[Value]) -> Result<Batch<P::Call>, String> {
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
        let call = match crate::pack::parse_control(name, &args) {
            Some(control) => control?,
            None => pack.parse_call(name, args)?,
        };
        parsed.push((id, call));
    }
    let motions = parsed
        .iter()
        .filter(|(_, c)| {
            matches!(
                c,
                ToolCall::Motion(_) | ToolCall::Resume | ToolCall::Recover
            )
        })
        .count();
    if motions > 1 {
        return Err("more than one motion in one reply".into());
    }
    if motions > 0 && parsed.iter().any(|(_, c)| matches!(c, ToolCall::Hold)) {
        return Err("cannot combine hold with a motion in one reply".into());
    }
    Ok(parsed)
}

pub struct Ctx<D, P = G1dSupermarket> {
    pub robot: Arc<D>,
    pub runner: Arc<Runner<D>>,
    pub pack: P,
    pub approver: Approver,
    pub log: Arc<Log>,
    pub messages: Mutex<Vec<Value>>,
    mouth: Option<mpsc::UnboundedSender<Voice>>,
    refused: std::sync::atomic::AtomicBool,
}

impl<D: Driver> Ctx<D, G1dSupermarket> {
    pub fn new(robot: Arc<D>, runner: Arc<Runner<D>>, approver: Approver, log: Log) -> Self {
        Self::with_pack(robot, runner, G1dSupermarket, approver, log)
    }
}

impl<D: Driver, P: Pack> Ctx<D, P> {
    pub fn with_pack(
        robot: Arc<D>,
        runner: Arc<Runner<D>>,
        pack: P,
        approver: Approver,
        log: Log,
    ) -> Self {
        let messages = Mutex::new(vec![
            json!({"role": "system", "content": pack.system_prompt()}),
        ]);
        Ctx {
            robot,
            runner,
            pack,
            approver,
            log: Arc::new(log),
            messages,
            mouth: None,
            refused: Default::default(),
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

    async fn approve(&self, epoch: u64, action: &'static str, what: &str) -> bool {
        let allowed = self.approver.request(epoch, action, what).await;
        if !allowed && self.log.wire.is_some() {
            self.refused
                .store(true, std::sync::atomic::Ordering::Relaxed);
        }
        allowed
    }

    fn grasp_job(&self) -> Option<u64> {
        let (job, kind, phase) = self.runner.active_phase()?;
        (self.pack.expects_holding(kind, phase)
            && self.robot.capabilities().supports_observation("state"))
        .then_some(job)
    }

    fn push(&self, message: Value) {
        self.messages.lock().unwrap().push(message);
    }
}

/// One model turn: ask, run the tool calls, ask again, until the model stops
/// calling tools or a motion has started. Can be aborted at any await.
async fn turn<D: Driver, M: Model, P: Pack>(
    ctx: Arc<Ctx<D, P>>,
    model: Arc<M>,
    epoch: u64,
    due: Option<Instant>,
) -> &'static str {
    let tools = crate::pack::tools(&ctx.pack);
    for _ in 0..ROUNDS_PER_TURN {
        if ctx.log.wire.as_ref().is_some_and(|w| w.lost()) {
            return "interrupted";
        }
        let messages = ctx.messages.lock().unwrap().clone();
        let asked = Instant::now();
        let reply = match model.complete(&messages, &tools).await {
            Ok(reply) => reply,
            Err(e) => {
                ctx.log.event("error", json!({"error": e.to_string()}));
                return "failed";
            }
        };
        if due.is_some_and(|d| tokio::time::Instant::now() >= d.into())
            && ctx.runner.busy().is_some()
        {
            return "failed";
        }
        let calls = reply["tool_calls"].as_array().cloned().unwrap_or_default();
        ctx.log.event("model", json!({
            "s": round(asked.elapsed().as_secs_f64()),
            "text": clip(reply["content"].as_str().unwrap_or(""), 200),
            "calls": calls.iter().map(|c| json!([c["function"]["name"], clip(c["function"]["arguments"].as_str().unwrap_or(""), 160)])).collect::<Vec<_>>(),
        }));
        if ctx.log.wire.is_some()
            && let Some(text) = reply["content"].as_str().filter(|s| !s.is_empty())
        {
            ctx.log.event("answer", json!({"text": text}));
        }
        ctx.push(reply);
        if calls.is_empty() {
            return "done";
        }
        let batch = match parse_batch(&ctx.pack, &calls) {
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
            if ctx.log.wire.as_ref().is_some_and(|w| w.lost()) {
                return "interrupted";
            }
            let (out, motion) = run_call(&ctx, epoch, call, &mut images).await;
            started |= motion;
            ctx.log.event("tool", json!({"out": clip(&out, 200)}));
            ctx.push(json!({"role": "tool", "tool_call_id": id, "content": out}));
            if ctx.refused.load(std::sync::atomic::Ordering::Relaxed) {
                return "refused";
            }
        }
        if !images.is_empty() {
            ctx.push(json!({"role": "user", "content": images}));
        }
        if started {
            return "running"; // wait for the job's event or the person
        }
    }
    ctx.log.event(
        "error",
        json!({"error": "too many tool rounds without motion"}),
    );
    "exhausted"
}

/// Run one call. Returns the text for the model and whether a motion started.
pub(crate) async fn run_call<D: Driver, P: Pack>(
    ctx: &Ctx<D, P>,
    epoch: u64,
    call: ToolCall<P::Call>,
    images: &mut Vec<Value>,
) -> (String, bool) {
    let out = match call {
        ToolCall::Motion(_) | ToolCall::Resume | ToolCall::Recover
            if ctx.runner.reflex_at().is_some() =>
        {
            "refused: wait for a new instruction from the person after a reflex stop".into()
        }
        ToolCall::Read(call) => ctx.pack.read(&*ctx.robot, call, images).await,
        ToolCall::Hold => match ctx.runner.stop().await {
            Some(stopped) => {
                ctx.log
                    .event("hold", json!({"by": "model", "stopped": stopped}));
                stop_report(&ctx.pack, &stopped).to_string()
            }
            None => "nothing was moving".into(),
        },
        ToolCall::Say(text) => {
            ctx.log.event("say", json!({"text": text}));
            ctx.voice(Voice::Say(text));
            "said".into()
        }
        ToolCall::Recover if ctx.log.wire.is_some() => {
            "not recovered: the controller must request recovery for the current lock".into()
        }
        ToolCall::Recover => recover_call(ctx, epoch, None).await,
        ToolCall::Resume => return motion_call(ctx, epoch, None).await,
        ToolCall::Motion(call) => return motion_call(ctx, epoch, Some(call)).await,
    };
    (out, false)
}

async fn motion_call<D: Driver, P: Pack>(
    ctx: &Ctx<D, P>,
    epoch: u64,
    call: Option<P::Call>,
) -> (String, bool) {
    if let Some(kind) = ctx.runner.busy() {
        return (
            format!("rejected: a {kind} is still running; call hold first"),
            false,
        );
    }
    if ctx.log.wire.is_some() && ctx.runner.blocked().is_some() {
        return (
            "rejected: controller must resolve the motion lock first".into(),
            false,
        );
    }
    if let Err(e) = ctx.runner.confirm().await {
        return (format!("rejected, nothing moved: {e}"), false);
    }
    let (plan, resume_job) = match call {
        Some(call) => (ctx.pack.plan(&*ctx.robot, call).await, None),
        None => {
            if let Err(e) = ctx.robot.observe("state", json!({})).await {
                return (format!("not started, nothing moved: {e}"), false);
            }
            match ctx.runner.resume_plan() {
                Ok((job, plan)) => (Ok(plan), Some(job)),
                Err(e) => (Err(e), None),
            }
        }
    };
    let plan = match plan {
        Ok(plan) => plan,
        Err(e) => return (format!("not started, nothing moved: {e}"), false),
    };
    ctx.log.event("plan", json!({"plan": plan}));
    let action = if resume_job.is_some() {
        "resume"
    } else {
        "motion"
    };
    if !ctx.approve(epoch, action, &plan.describe()).await {
        if resume_job.is_some() {
            ctx.runner.clear_paused();
        }
        ctx.log.event("refused", json!({"skill": plan.kind()}));
        return ("refused by the person; nothing moved".into(), false);
    }
    let kind = plan.kind();
    let mut info = plan.info().clone();
    ctx.pack.redact_for_model(&mut info);
    let started = match resume_job {
        Some(paused_job) => ctx.runner.start_resume(epoch, paused_job, plan),
        None => ctx.runner.start(epoch, plan),
    };
    match started {
        Ok(job) => (format!("started {kind} (job {job}): {info}"), true),
        Err(e) => (e.to_string(), false),
    }
}

/// Clear a recoverable fault, only with a fresh approval for that fault.
/// Nothing moves: a new motion still needs its own call and approval.
async fn recover_call<D: Driver, P: Pack>(
    ctx: &Ctx<D, P>,
    epoch: u64,
    expected: Option<u64>,
) -> String {
    if let Some(kind) = ctx.runner.busy() {
        return format!("not recovered: a {kind} is still running");
    }
    let (id, fault) = match ctx.runner.recovery_target() {
        Ok(target) if expected.is_none_or(|id| id == target.0) => target,
        Ok(_) => return "not recovered: the fault changed".into(),
        Err(e) => return format!("not recovered, motions stay locked: {e}"),
    };
    ctx.log.event("recover", json!({"fault": fault}));
    let what = format!("clear this robot fault and allow motions again: {fault}\n");
    if !ctx.approve(epoch, "recover", &what).await {
        ctx.log.event("refused", json!({"skill": "recover"}));
        return "refused by the person; the fault stays and motions stay locked".into();
    }
    match ctx.runner.recover_if(epoch, id).await {
        Ok(()) => {
            ctx.log.event("recovered", json!({}));
            "recovered: the robot answers and new motions are allowed again; nothing moved".into()
        }
        Err(e) => {
            ctx.log.event("error", json!({"error": e.to_string()}));
            format!("not recovered, motions stay locked: {e}")
        }
    }
}

#[derive(Default)]
struct GraspWatch {
    job: Option<u64>,
    held: bool,
    next: Option<tokio::time::Instant>,
}

impl GraspWatch {
    // Keep the sample across select iterations, but drop any pending read
    // before a stop so it cannot hold the driver's I/O lock during cancel.
    async fn watch<D: Driver, P: Pack>(&mut self, ctx: &Ctx<D, P>) -> Heard {
        loop {
            let job = ctx.grasp_job();
            if self.job != job {
                *self = Self {
                    job,
                    ..Self::default()
                };
            }
            if job.is_none() {
                return std::future::pending().await;
            }
            if let Some(next) = self.next
                && next > tokio::time::Instant::now()
            {
                tokio::time::sleep_until(next).await;
                continue;
            }
            let state = ctx.robot.observe("state", json!({})).await;
            self.next = Some(tokio::time::Instant::now() + Duration::from_millis(50));
            if let Ok(state) = state.and_then(|o| o.into_json())
                && let Some(holding) = state["gripper"]["holding"].as_bool()
                && ctx.grasp_job() == job
            {
                if self.held && !holding {
                    return Heard::Reflex {
                        reason: "grasp lost".into(),
                        detected: Instant::now(),
                    };
                }
                self.held = holding;
            }
        }
    }
}

pub struct Session<R, M, P = G1dSupermarket> {
    ctx: Arc<Ctx<R, P>>,
    model: Arc<M>,
    turn: Option<JoinHandle<&'static str>>,
    on_turn_done: Option<mpsc::UnboundedSender<&'static str>>,
    listen: Listen,
    steer_due: Option<Instant>,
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

impl<D: Driver, M: Model, P: Pack> Session<D, M, P> {
    pub fn new(ctx: Arc<Ctx<D, P>>, model: Arc<M>) -> Self {
        Session {
            ctx,
            model,
            turn: None,
            on_turn_done: None,
            listen: Listen::Stop,
            steer_due: None,
            spoke: None,
            last_progress: None,
            onset: None,
            onset_timeout: ONSET_TIMEOUT,
            quit: watch::channel(false).0,
        }
    }

    pub(crate) fn on_turn_done(mut self, tx: mpsc::UnboundedSender<&'static str>) -> Self {
        self.on_turn_done = Some(tx);
        self
    }

    pub fn with_listen(mut self, listen: Listen) -> Self {
        self.listen = listen;
        if matches!(listen, Listen::Steer { .. }) {
            // The default pack prompts assume every utterance stops motion.
            let mut messages = self.ctx.messages.lock().unwrap();
            if let Some(Value::String(prompt)) =
                messages.first_mut().and_then(|m| m.get_mut("content"))
            {
                prompt.push_str(STEER_PROMPT);
            }
        }
        self
    }

    /// Ends the session like Ctrl+C does.
    pub fn quit_handle(&self) -> watch::Sender<bool> {
        self.quit.clone()
    }

    pub async fn run(self, said: mpsc::Receiver<Heard>, events: mpsc::UnboundedReceiver<Event>) {
        let ctrl_c = tokio::spawn({
            let quit = self.quit.clone();
            async move {
                if tokio::signal::ctrl_c().await.is_ok() {
                    quit.send_replace(true);
                }
            }
        });
        let _ = self.drive(Some(said), events, None).await;
        ctrl_c.abort();
    }

    async fn drive(
        mut self,
        mut said: Option<mpsc::Receiver<Heard>>,
        mut events: mpsc::UnboundedReceiver<Event>,
        mut control: Option<Control>,
    ) -> Result<(), String> {
        let mut quit = control
            .as_ref()
            .map_or_else(|| self.quit.subscribe(), |c| c.wire().loss());
        let mut grasp = GraspWatch::default();
        loop {
            tokio::select! {
                biased;
                () = quitting(&mut quit) => break,
                () = deadline(self.steer_due) => self.steer_timeout().await,
                heard = async { said.as_mut().unwrap().recv().await }, if said.is_some() => match heard {
                    Some(input) => self.heard(input).await,
                    None => said = None,
                },
                Heard::Reflex { reason, detected } = grasp.watch(&self.ctx),
                    if control.as_ref().is_none_or(Control::watching) => {
                    if let Some(c) = &mut control {
                        self.controller_reflex(c, reason, detected);
                    } else {
                        self.reflex(reason, detected).await;
                    }
                },
                Some(input) = control::next(&mut control) => {
                    let c = control.as_mut().unwrap();
                    if !self.handle(c, input, &mut events).await { break; }
                },
                () = deadline(self.onset.as_ref().map(|o| o.deadline)) => self.no_words("timeout"),
                Some(event) = events.recv(), if control.as_ref().is_none_or(|c| c.opened()) => {
                    let fault = matches!(event, Event::Fault(_));
                    let active = control.as_ref().is_none_or(|c| !fault && c.can_wake());
                    self.job_event(event, active).await;
                    if let Some(c) = &mut control {
                        if fault && !self.controller_fault(c) { break; }
                        self.snapshot(c, None);
                    }
                },
                status = turn_done(&mut self.turn) => {
                    if let Some(tx) = &self.on_turn_done {
                        let _ = tx.send(status);
                    }
                    self.turn = None;
                    if matches!(status, "done" | "running") || self.ctx.runner.busy().is_none() {
                        self.steer_due = None;
                    }
                    if let Some(c) = &mut control && !self.completed(c, status) { break; }
                },
            }
            if control.is_none()
                && said.is_none()
                && self.turn.is_none()
                && self.onset.is_none()
                && self.ctx.runner.busy().is_none()
            {
                break;
            }
        }
        if let Some(c) = control {
            let result = self.shutdown(c, &mut events).await;
            self.ctx.runner.shutdown().await;
            return result;
        }
        if *quit.borrow() {
            self.ctx.log.event("interrupted", json!({"by":"ctrl-c"}));
        }
        let turn = self.abort_turn();
        self.steer_due = None;
        if let Some(stopped) = self.ctx.runner.stop().await {
            self.ctx
                .log
                .event("hold", json!({"by": "session end", "stopped": stopped}));
        }
        self.ctx.runner.drain().await;
        if let Some(turn) = turn {
            let _ = turn.await;
        }
        self.ctx.runner.shutdown().await;
        self.ctx.log.event("end", json!({}));
        Ok(())
    }

    async fn heard(&mut self, input: Heard) {
        match input {
            Heard::Said(utterance) => self.person(utterance).await,
            Heard::Onset { detected } => self.onset(detected).await,
            Heard::Reflex { reason, detected } => self.reflex(reason, detected).await,
        }
    }

    async fn reflex(&mut self, reason: String, detected: Instant) {
        self.abandon();
        self.ctx.voice(Voice::Hush);
        self.ctx.runner.require_speech();
        let Some(stopped) = self.stop_unless_quit().await else {
            return;
        };
        if stopped.is_none() {
            // An abandoned model hold may already own the cancel.
            self.ctx.runner.drain().await;
        }
        self.report_reflex(reason, detected, stopped);
        self.wake();
    }

    fn report_reflex(&self, reason: String, detected: Instant, stopped: Option<Stopped>) {
        let elapsed = ms(detected);
        let log = &self.ctx.log;
        log.event(
            "reflex",
            json!({"reason": reason, "detected": log.at(detected)}),
        );
        let mut note = format!("[runtime, t={}s] Reflex stop ({reason}).", log.t());
        if let Some(stopped) = stopped {
            log.event("hold", json!({"by": "reflex", "reason": reason, "from_reflex_ms": elapsed, "stopped": stopped}));
            note += &format!(" {}", stopped_note(&self.ctx.pack, &stopped, "by reflex"));
        } else if let Some(why) = self.ctx.runner.blocked() {
            note += &format!(" Motions remain locked ({why}).");
        }
        note += " Tell the person and wait for a new instruction.";
        self.ctx.push(json!({"role": "user", "content": note}));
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
                stopped_note(&self.ctx.pack, stopped, "when the voice began")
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
            stop,
        } = utterance;
        if text.is_empty() && !stop {
            return self.no_words("no words in the utterance");
        }
        let onset = self.onset.take();
        let spoke = ended.unwrap_or_else(|| tokio::time::Instant::now().into_std());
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
        if let Listen::Steer { due } = self.listen
            && !stop
            && let Some(kind) = self.ctx.runner.busy()
        {
            self.steer_due.get_or_insert(spoke + due);
            let phase = self
                .ctx
                .runner
                .phase()
                .map_or("starting", |(phase, _)| phase);
            let note = format!(
                "[person, t={}s] {text}\n[runtime] Your {kind} is still running, phase {phase}. It was NOT stopped. Reply without tools to let it continue, or call hold.",
                self.ctx.log.t()
            );
            self.ctx.push(json!({"role": "user", "content": note}));
            self.wake();
            return;
        }
        // 2. Stop the motion; the robot holds.
        let Some(mut stopped) = self.stop_unless_quit().await else {
            return; // quitting: the stop still goes out, nothing new starts
        };
        if let Some(stopped) = &stopped {
            self.ctx.log.event(
                "hold",
                json!({"by": "person", "ms": ms(spoke), "from_start_ms": started.map(ms), "stopped": stopped}),
            );
        } else if let Some(onset_stopped) = onset.and_then(|o| o.stopped) {
            stopped = Some(onset_stopped);
        } else if self.ctx.runner.reflex_at().is_none_or(|at| {
            // A delayed transcript may have started before the reflex.
            !stop && !text.trim().is_empty() && started.or(ended).is_none_or(|t| t > at)
        }) {
            self.ctx.runner.note_speech();
        }
        self.plan_words(&text, stopped.as_ref());
    }

    fn plan_words(&mut self, text: &str, stopped: Option<&Stopped>) {
        let mut note = format!("[person, t={}s] {text}", self.ctx.log.t());
        if let Some(stopped) = stopped {
            note += &format!(
                "\n[runtime] {}",
                stopped_note(&self.ctx.pack, stopped, "the moment the person spoke")
            );
        }
        // 3. Plan again with what was said and what was cancelled.
        self.ctx.push(json!({"role": "user", "content": note}));
        self.wake();
    }

    async fn steer_timeout(&mut self) {
        self.steer_due = None;
        // A model hold may already own the cancellation and still be awaiting confirmation.
        if self.ctx.runner.busy().is_none() {
            return;
        }
        self.abandon();
        if let Some(Some(stopped)) = self.stop_unless_quit().await {
            self.ctx
                .log
                .event("hold", json!({"by": "steer timeout", "stopped": stopped}));
            let note = stopped_note(&self.ctx.pack, &stopped, "on steer timeout");
            self.ctx.push(json!({"role": "user", "content": format!("[runtime, t={}s] {note}", self.ctx.log.t())}));
            self.wake();
        }
    }

    async fn job_event(&mut self, event: Event, active: bool) {
        if matches!(event, Event::Ended { .. } | Event::Fault(_)) {
            self.steer_due = None;
        }
        let (runner, log) = (&self.ctx.runner, &self.ctx.log);
        if !active && let Event::Ended { job, outcome } = event {
            runner.finish(job);
            log.event("stale", json!({"job": job, "outcome": outcome}));
            return;
        }
        let follow_up = match &event {
            Event::Ended {
                job,
                outcome: Outcome::Done { result },
            } if active && runner.job() == Some(*job) => runner
                .busy()
                .and_then(|kind| self.ctx.pack.follow_up(kind, result)),
            _ => None,
        };
        let Some(mut note) = job_note(&self.ctx, &mut self.last_progress, self.spoke, event) else {
            return;
        };
        if !active {
            return;
        }
        let mut images = Vec::new();
        if let Some(call) = follow_up {
            let out = self
                .ctx
                .pack
                .read(&*self.ctx.robot, call, &mut images)
                .await;
            note.push('\n');
            note.push_str(&out);
        }
        self.ctx.push(json!({"role": "user", "content": note}));
        if !images.is_empty() {
            self.ctx.push(json!({"role": "user", "content": images}));
        }
        self.wake();
    }

    /// Stop the motion, unless quit comes first: then `None`, and the caller
    /// must not wake the model. The stop itself still goes out (`stop` is
    /// cancel-safe) and the session end waits for it.
    async fn stop_unless_quit(&mut self) -> Option<Option<Stopped>> {
        self.steer_due = None;
        let mut quit = self.quit.subscribe();
        tokio::select! {
            stopped = self.ctx.runner.stop() => Some(stopped),
            () = quitting(&mut quit) => None,
        }
    }

    /// Abort the model turn in flight; nothing it asked for can start now.
    /// Returns whether a turn was still running.
    fn abandon(&mut self) -> bool {
        self.abort_turn().is_some()
    }

    fn abort_turn(&mut self) -> Option<JoinHandle<&'static str>> {
        self.ctx.runner.next_epoch();
        if let Some(turn) = self.turn.take()
            && !turn.is_finished()
        {
            turn.abort();
            self.ctx.log.event("abandon", json!({"why": "newer event"}));
            return Some(turn);
        }
        None
    }

    fn wake(&mut self) {
        self.abandon();
        if self.ctx.log.wire.as_ref().is_some_and(|w| w.lost()) {
            return;
        }
        model::repair(&mut self.ctx.messages.lock().unwrap());
        let epoch = self.ctx.runner.epoch();
        self.ctx
            .refused
            .store(false, std::sync::atomic::Ordering::Relaxed);
        let model = self.model.clone();
        self.turn = Some(tokio::spawn(turn(
            self.ctx.clone(),
            model,
            epoch,
            self.steer_due,
        )));
    }
}

/// What both session loops do with a runner event: log it (a repeated
/// progress only once) and return the note for the model, if it must hear it.
/// `spoke` is when the person last finished speaking, if known.
pub(crate) fn job_note<D: Driver, P: Pack>(
    ctx: &Ctx<D, P>,
    last_progress: &mut Option<(u64, &'static str, String)>,
    spoke: Option<Instant>,
    event: Event,
) -> Option<String> {
    let (runner, log) = (&ctx.runner, &ctx.log);
    let note = match event {
        Event::Started { job, kind } => {
            let since = spoke.map(ms);
            log.event(
                "start",
                json!({"job": job, "skill": kind, "since_utterance_ms": since}),
            );
            return None;
        }
        Event::Progress {
            job,
            phase,
            status,
            pos_err_mm,
        } => {
            let key = (job, phase, status.clone());
            if last_progress.as_ref() != Some(&key) {
                log.event(
                    "progress",
                    json!({"job": job, "phase": phase, "status": status, "pos_err_mm": pos_err_mm}),
                );
                *last_progress = Some(key);
            }
            return None;
        }
        Event::Ended { job, mut outcome } => {
            if !runner.finish(job) {
                log.event("stale", json!({"job": job, "outcome": outcome}));
                return None;
            }
            log.event("job", json!({"job": job, "outcome": outcome}));
            if let Outcome::Done { result } = &mut outcome {
                ctx.pack.redact_for_model(result);
            }
            format!("job {job} {}", clip(&outcome_note(&outcome), 800))
        }
        Event::Fault(e) => {
            log.event("fault", json!({"error": e.to_string(), "fault": e.fault()}));
            clip(&fault_note(&e), 800).to_string()
        }
    };
    Some(format!("[runtime, t={}s] {note}", log.t()))
}

/// What the model is told about a fault the robot reported while idle.
fn fault_note(e: &Error) -> String {
    match e.fault() {
        None => format!(
            "the robot stopped answering while nothing was running: {e}. Motions are refused until it answers again. Tell the person."
        ),
        Some(FaultKind::Recoverable) => format!(
            "the robot reported a recoverable fault while nothing was running: {e}. The controller stopped the robot and every motion is refused. Tell the person. Only if the person asks to clear the fault, call recover, which they must approve at the terminal."
        ),
        Some(FaultKind::Fatal) => format!(
            "the robot reported a fatal fault while nothing was running: {e}. Every motion is refused for the rest of this session; it cannot be recovered here. Tell the person to check the robot and restart."
        ),
    }
}

/// What the model is told about how a job ended.
pub(crate) fn outcome_note(outcome: &Outcome) -> String {
    match outcome {
        Outcome::Done { result } => format!("done: {result}"),
        Outcome::Failed { error } => format!("failed: {error}"),
        Outcome::Aborted { error, fault: None } => format!(
            "aborted: {error}. Nothing more was sent and the arm state is unknown; motions are refused until the robot answers again. Tell the person."
        ),
        Outcome::Aborted {
            error,
            fault: Some(FaultKind::Recoverable),
        } => format!(
            "aborted by a recoverable robot fault: {error}. The controller stopped the robot; nothing more was sent and every motion is refused. Tell the person. Do not retry; only if the person asks to clear the fault, call recover, which they must approve at the terminal."
        ),
        Outcome::Aborted {
            error,
            fault: Some(FaultKind::Fatal),
        } => format!(
            "aborted by a fatal robot fault: {error}. Nothing more was sent and every motion is refused for the rest of this session; it cannot be recovered here. Tell the person to check the robot and restart."
        ),
        Outcome::Cancelled => "cancelled".into(),
    }
}

fn stop_report(pack: &impl Pack, stopped: &Stopped) -> Value {
    let mut report = json!(stopped);
    pack.redact_for_model(&mut report);
    report
}

/// What the model is told about a stop. It hears "the arms hold" only when
/// the robot confirmed it.
pub(crate) fn stopped_note(pack: &impl Pack, stopped: &Stopped, when: &str) -> String {
    let kind = stopped.kind;
    let what = stop_report(pack, stopped);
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

pub(crate) async fn deadline(at: Option<Instant>) {
    match at {
        Some(at) => tokio::time::sleep_until(at.into()).await,
        None => std::future::pending().await,
    }
}

async fn turn_done(turn: &mut Option<JoinHandle<&'static str>>) -> &'static str {
    match turn {
        Some(handle) => handle.await.unwrap_or("failed"),
        None => std::future::pending().await,
    }
}

/// Sends a recording to the ear (a script's `wav` step).
pub type Play = Box<dyn Fn(&std::path::Path) + Send + Sync>;

/// Feed a script: `[{"say": …}, {"after": s, "say": …}, {"when_phase": p, "running": s, "say": …}]`.
/// A step may give `"wav": path` instead of `"say"`; `play` then sends that
/// recording to the ear, which hears it like a microphone.
pub async fn script<D: Driver>(
    steps: Vec<ScriptStep>,
    runner: Arc<Runner<D>>,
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
    use crate::pack::g1d_supermarket::skills as skill;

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
        ctx: Arc<Ctx<Fake>>,
        runner: Arc<Runner<Fake>>,
        events: mpsc::UnboundedReceiver<Event>,
        voices: mpsc::UnboundedReceiver<Voice>,
    }

    fn test_log() -> Log {
        static N: AtomicUsize = AtomicUsize::new(0);
        let dir = std::env::temp_dir().join(format!(
            "efferent-session-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        std::fs::create_dir_all(&dir).unwrap();
        Log::create(&dir.join("log.jsonl")).unwrap()
    }

    /// A session against a fake robot. Every model turn ends at once with an error.
    fn rig() -> Rig {
        let robot = Arc::new(Fake::default());
        let (tx, events) = mpsc::unbounded_channel();
        let runner = Arc::new(Runner::new(robot.clone(), tx));
        let log = test_log();
        let (mouth, voices) = mpsc::unbounded_channel();
        let ctx = Ctx::new(robot, runner.clone(), Approver::Off, log).with_mouth(mouth);
        Rig {
            ctx: Arc::new(ctx),
            runner,
            events,
            voices,
        }
    }

    const STEER: Listen = Listen::Steer {
        due: Duration::from_millis(1500),
    };

    #[test]
    fn the_input_edge_only_requests_stops() {
        for text in [
            "请停一下",
            "别动",
            "先松手吧",
            "放手",
            "BuS StOp",
            "WAIT!",
            "Don’t",
            "Careful!",
        ] {
            assert!(matches!(Heard::typed(text), Heard::Said(u) if u.stop));
        }
        for text in [
            "继续",
            "continue",
            "That'll do, right there.",
            "He left his scarf on that bus, too.",
        ] {
            assert!(!Utterance::new(text).stop);
        }
    }

    struct Gated(tokio::sync::Semaphore);

    impl Model for Gated {
        fn name(&self) -> &str {
            "gated"
        }

        async fn complete(&self, messages: &[Value], _: &Value) -> Result<Value, crate::Error> {
            if messages.len() == 2 {
                self.0.acquire().await.unwrap().forget();
            }
            Ok(json!({"role":"assistant","content":"Understood."}))
        }
    }

    fn home() -> crate::skill::Plan {
        skill::home(crate::robot::Arm::Left).unwrap()
    }

    async fn moving<M: Model>(rig: &mut Rig, model: M) -> Session<Fake, M> {
        rig.runner.start(0, home()).unwrap();
        assert!(matches!(
            rig.events.recv().await,
            Some(Event::Started { .. })
        ));
        Session::new(rig.ctx.clone(), Arc::new(model)).with_listen(STEER)
    }

    async fn ended(events: &mut mpsc::UnboundedReceiver<Event>) -> Event {
        loop {
            let event = events.recv().await.unwrap();
            if matches!(event, Event::Ended { .. }) {
                return event;
            }
        }
    }

    #[tokio::test(flavor = "current_thread", start_paused = true)]
    async fn reflex_skips_steering_and_keeps_resume_fresh() {
        let mut rig = rig();
        let mut session = moving(&mut rig, Gated(tokio::sync::Semaphore::new(0))).await;
        session.person(Utterance::new("A little to the left")).await;
        assert_eq!(rig.voices.recv().await, Some(Voice::Hush));
        assert_eq!(rig.ctx.robot.goal_status("g1"), "executing");
        assert!(rig.runner.reflex_at().is_none());
        assert!(session.steer_due.is_some());

        let (tx, rx) = mpsc::channel(1);
        tx.send(Heard::Reflex {
            reason: "hand in workspace".into(),
            detected: Instant::now(),
        })
        .await
        .unwrap();
        drop(tx);
        let now = tokio::time::Instant::now();
        session.run(rx, rig.events).await;
        assert_eq!(now.elapsed(), Duration::ZERO);
        assert_eq!(rig.voices.try_recv().unwrap(), Voice::Hush);
        assert_eq!(rig.ctx.robot.goal_status("g1"), "canceled");
        assert!(
            rig.runner
                .resume_plan()
                .unwrap_err()
                .to_string()
                .contains("only after")
        );
        let messages = rig.ctx.messages.lock().unwrap();
        let note = messages[2]["content"].as_str().unwrap();
        assert!(
            note.starts_with("[runtime, t=") && note.contains("Reflex stop (hand in workspace).")
        );
        assert!(note.contains("the arms hold"));
        assert_eq!(messages[3]["content"], "Understood.");
    }

    #[tokio::test(flavor = "current_thread", start_paused = true)]
    async fn reflex_renews_a_pause_and_never_waives_terminal_approval() {
        let mut rig = rig();
        Arc::get_mut(&mut rig.ctx).unwrap().approver = Approver::Terminal {
            path: "/dev/null".into(),
            code: || "1234".into(),
        };
        let mut session = moving(&mut rig, Absent).await.with_listen(Listen::Stop);
        session.reflex("grasp lost".into(), Instant::now()).await;
        session.person(Utterance::new("continue")).await;
        assert!(rig.runner.resume_plan().is_ok());

        session.reflex("still unsafe".into(), Instant::now()).await;
        assert!(rig.runner.resume_plan().is_err());
        session.person(Utterance::new("continue")).await;
        let (out, started) =
            run_call(&rig.ctx, rig.runner.epoch(), ToolCall::Resume, &mut vec![]).await;
        assert!(!started && out.contains("refused by the person"), "{out}");
        assert_eq!(rig.ctx.robot.commands().last().unwrap(), "cancel_goal g1");
    }

    #[tokio::test(flavor = "current_thread", start_paused = true)]
    async fn grasp_reflex_only_guards_carry_and_pick_raise() {
        use crate::pack::tabletop::{
            Tabletop,
            fake::{FakeTable, block},
            skills,
        };

        let tcp = [0.36, 0.0, 0.2];
        let target = [0.5, 0.0, 0.1];
        let pick = || skills::pick(tcp, true, false, "r1", block().pos, None).unwrap();
        let carry = || skills::carry(tcp, target, Some(0.25), None).unwrap();
        for (plan, holding, lose_in) in [
            (carry(), true, Some("traverse")),
            (pick(), false, Some("raise")),
            (
                skills::place(tcp, true, block().pos, None).unwrap(),
                true,
                None,
            ),
            (skills::grip(false).unwrap(), true, None),
            (skills::move_to(target, None).unwrap(), false, None),
            (carry(), false, None),
            (pick(), false, None),
        ] {
            let fake = FakeTable::new(vec![block()]);
            let robot = Arc::new(if holding { fake.holding(0) } else { fake });
            let (tx, events) = mpsc::unbounded_channel();
            let runner = Arc::new(Runner::new(robot.clone(), tx));
            let ctx = Arc::new(Ctx::with_pack(
                robot.clone(),
                runner.clone(),
                Tabletop::default(),
                Approver::Off,
                test_log(),
            ));
            let steps = plan.steps().len();
            runner.start(0, plan).unwrap();
            let session = Session::new(ctx.clone(), Arc::new(Absent));
            let inject = async {
                if let Some(phase) = lose_in {
                    while runner.phase().is_none_or(|(p, _)| p != phase) {
                        tokio::time::sleep(Duration::from_millis(10)).await;
                    }
                    tokio::time::sleep(Duration::from_millis(60)).await;
                    robot.lose_grasp();
                }
            };
            let run = session.run(mpsc::channel(1).1, events);
            tokio::time::timeout(Duration::from_secs(5), async { tokio::join!(run, inject) })
                .await
                .unwrap();
            let statuses = robot.goal_statuses();
            let messages = ctx.messages.lock().unwrap();
            let note = messages[1]["content"].as_str().unwrap();
            if let Some(phase) = lose_in {
                assert!(
                    note.contains("Reflex stop (grasp lost).") && note.contains(phase),
                    "{note}"
                );
                assert_eq!(statuses.last(), Some(&"canceled"));
                assert_eq!(statuses.len(), if phase == "traverse" { 2 } else { 5 });
                assert!(runner.reflex_at().is_some());
            } else {
                assert!(note.contains("job 1 done"), "{note}");
                assert_eq!(statuses, vec!["succeeded"; steps]);
                assert!(runner.reflex_at().is_none());
            }
        }
    }

    #[tokio::test(flavor = "current_thread", start_paused = true)]
    async fn steer_keeps_the_first_deadline_and_hushes_on_every_line() {
        let mut rig = rig();
        let mut session = moving(&mut rig, Absent).await;
        let end = Instant::now() - Duration::from_millis(700);
        for offset in [0, 500] {
            session
                .person(Utterance {
                    ended: Some(end + Duration::from_millis(offset)),
                    ..Utterance::new("Nice scarf.")
                })
                .await;
            assert_eq!(rig.voices.try_recv().unwrap(), Voice::Hush);
            assert_eq!(rig.runner.busy(), Some("home"));
            assert_eq!(session.steer_due, Some(end + Duration::from_millis(1500)));
        }
        assert!(
            rig.ctx.messages.lock().unwrap()[1]["content"]
                .as_str()
                .unwrap()
                .contains("NOT stopped")
        );
        assert!(rig.runner.start(0, home()).is_err());
        session.person(Utterance::new("Hey, STOP!")).await;
        assert_eq!(session.steer_due, None);
        assert_eq!(rig.ctx.robot.goal_status("g1"), "canceled");
        assert!(
            rig.runner
                .resume_plan()
                .unwrap_err()
                .to_string()
                .contains("only after")
        );
    }

    #[tokio::test(start_paused = true)]
    async fn expired_steer_reply_is_failed_without_round_exhaustion() {
        let mut rig = rig();
        let mut session = moving(&mut rig, Gated(tokio::sync::Semaphore::new(1))).await;
        session
            .person(Utterance {
                ended: Some(Instant::now() - Duration::from_secs(2)),
                ..Utterance::new("Nice scarf.")
            })
            .await;
        assert_eq!(turn_done(&mut session.turn).await, "failed");
        assert_eq!(rig.runner.busy(), Some("home"));
        rig.runner.stop().await;
    }

    #[tokio::test(flavor = "current_thread", start_paused = true)]
    async fn steer_ended_in_transit_refuses_start_and_hold_then_reasks() {
        let mut rig = rig();
        let mut session = moving(&mut rig, Gated(tokio::sync::Semaphore::new(0))).await;
        session.person(Utterance::new("Beautiful.")).await;
        let epoch = rig.runner.epoch();
        rig.ctx.robot.set_goal_status("g1", "succeeded");
        let event = ended(&mut rig.events).await;
        assert!(
            rig.runner
                .start(epoch, home())
                .unwrap_err()
                .to_string()
                .contains("still running")
        );
        let (out, _) = run_call(&rig.ctx, epoch, ToolCall::Hold, &mut vec![]).await;
        assert_eq!(out, "nothing was moving");
        assert!(!session.turn.as_ref().unwrap().is_finished());
        session.job_event(event, true).await;
        assert_eq!(session.steer_due, None);
        assert!(rig.runner.busy().is_none());
        assert_eq!(turn_done(&mut session.turn).await, "done");
        let messages = rig.ctx.messages.lock().unwrap();
        assert_eq!(messages.len(), 4);
        assert!(
            messages[1]["content"]
                .as_str()
                .unwrap()
                .contains("Beautiful.")
        );
        assert!(
            messages[2]["content"]
                .as_str()
                .unwrap()
                .contains("job 1 done")
        );
        assert_eq!(messages[3]["content"], "Understood.");
    }

    #[tokio::test(flavor = "current_thread", start_paused = true)]
    async fn steer_cannot_clear_a_fatal_fault() {
        let mut rig = rig();
        let mut session = moving(&mut rig, Absent).await;
        session.person(Utterance::new("Nice.")).await;
        *rig.ctx.robot.fault.lock().unwrap() = Some(FaultKind::Fatal);
        rig.ctx.robot.goal_errors.store(1, Ordering::SeqCst);
        session.job_event(ended(&mut rig.events).await, true).await;
        assert_eq!(session.steer_due, None);
        session.person(Utterance::new("Try again.")).await;
        assert!(rig.runner.confirm().await.is_err());
        assert!(
            rig.runner
                .start(rig.runner.epoch(), home())
                .unwrap_err()
                .to_string()
                .contains("fatal")
        );
    }

    #[tokio::test(flavor = "current_thread", start_paused = true)]
    async fn steer_error_and_silence_both_time_out_and_keep_resume_fresh() {
        async fn check<M: Model>(model: M) {
            let mut rig = rig();
            let session = moving(&mut rig, model).await;
            let (tx, rx) = mpsc::channel(1);
            tx.send(Heard::typed("That'll do.")).await.unwrap();
            drop(tx);
            let start = tokio::time::Instant::now();
            tokio::time::timeout(Duration::from_secs(2), session.run(rx, rig.events))
                .await
                .unwrap();
            assert!(start.elapsed() >= Duration::from_millis(1500));
            assert_eq!(rig.ctx.robot.goal_status("g1"), "canceled");
            assert!(
                rig.runner
                    .resume_plan()
                    .unwrap_err()
                    .to_string()
                    .contains("only after")
            );
            assert!(
                rig.ctx.messages.lock().unwrap()[2]["content"]
                    .as_str()
                    .unwrap()
                    .contains("was stopped on steer timeout")
            );
        }
        check(Absent).await;
        check(Gated(tokio::sync::Semaphore::new(0))).await;
    }

    #[tokio::test(flavor = "current_thread", start_paused = true)]
    async fn steer_answer_clears_the_timer_and_explicit_interrupt_still_stops() {
        let mut rig = rig();
        let session = moving(&mut rig, Gated(tokio::sync::Semaphore::new(1))).await;
        let (tx, rx) = mpsc::channel(1);
        let running = tokio::spawn(session.run(rx, rig.events));
        tx.send(Heard::typed("Nice scarf.")).await.unwrap();
        assert_eq!(rig.voices.recv().await, Some(Voice::Hush));
        tokio::task::yield_now().await;
        tokio::time::advance(Duration::from_secs(2)).await;
        tokio::task::yield_now().await;
        assert_eq!(rig.runner.busy(), Some("home"));
        tx.send(Heard::Said(Utterance {
            stop: true,
            ..Utterance::default()
        }))
        .await
        .unwrap();
        drop(tx);
        running.await.unwrap();
        assert_eq!(rig.ctx.robot.goal_status("g1"), "canceled");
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
        let mut session = Session::new(ctx.clone(), Arc::new(Absent));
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
            stop: true,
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
