//! A realtime speech model over a WebSocket: the OpenAI Realtime API
//! (`--provider openai-realtime`) or Gemini Live (`--provider gemini-live`).
//! The model hears the microphone, speaks, and calls the pack's tools. Its
//! tool calls go through the same batch validation, approval and runner as a
//! chat session ([`session::run_call`]).
//!
//! One loop ([`run`]) owns the socket, the floor and every safety rule. A
//! [`Wire`] only translates the provider's messages to [`Down`] and [`Up`]
//! to the provider's messages.
//!
//! Barge-in is the server's voice activity detection, or the loop's loudness
//! gate for a server that has none the client can use. The microphone first
//! goes through an echo canceller ([`crate::aec`], 24 kHz) fed with the voice
//! sent to the speaker, so the robot's own voice is not the person; when both
//! speak at once the person still gets through. The moment the person
//! speaks: everything asked for before can no longer start (a new epoch), the
//! output audio is hushed and any audio of an older response is dropped, and
//! the motion is stopped (the robot holds, or motions stay locked if it did
//! not confirm). The model is asked again only once the person finished, with
//! the stop already in its conversation.
//!
//! With `--listen steer` (simulator only, [`Listen::Steer`]) a running job is
//! not stopped when the person starts to speak. A stop word
//! ([`session::stop_word`]) in the transcript of what they say stops it at
//! once; otherwise the model must answer by the steer deadline, or the job is
//! stopped.
//!
//! Tested only against loopback mock servers, `--robot sim` and synthetic
//! audio; never against the real APIs or a live microphone. See
//! docs/realtime.md.

pub mod gemini;
pub mod openai;

pub use gemini::GeminiWire;
pub use openai::OpenAiWire;

use std::collections::{HashSet, VecDeque};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use futures_util::stream::FuturesUnordered;
use futures_util::{SinkExt, StreamExt};
use serde_json::{Value, json};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpStream;
use tokio::process::{Child, ChildStdin, Command};
use tokio::sync::{mpsc, watch};
use tokio::task::JoinHandle;
use tokio_tungstenite::tungstenite::client::IntoClientRequest;
use tokio_tungstenite::tungstenite::http::{HeaderName, HeaderValue};
use tokio_tungstenite::tungstenite::{self, Message};
use tokio_tungstenite::{MaybeTlsStream, WebSocketStream};

use crate::Error;
use crate::aec::Aec;
use crate::driver::Driver;
use crate::model::{self, Endpoint};
use crate::pack::Pack;
use crate::robot::clip;
use crate::runner::{Event, Outcome};
use crate::session::{self, Ctx, Listen};

/// Audio both ways is 16-bit little-endian mono PCM at this rate.
pub const RATE: usize = 24_000;
const CONNECT_TIMEOUT: Duration = Duration::from_secs(10);
const SPOKEN: &str = "\n\nYou hear the person directly and answer with your own voice; keep it short. You do not need the `say` tool.";

pub type Socket = WebSocketStream<MaybeTlsStream<TcpStream>>;

/// To the audio output.
#[derive(Debug, Clone, PartialEq)]
pub enum Playback {
    Pcm(Vec<u8>),
    /// Stop playing now and drop anything buffered.
    Hush,
}

/// What the loop tells the server. The wire turns each into the provider's
/// messages.
#[derive(Debug, Clone, PartialEq)]
pub enum Up {
    /// Microphone PCM, [`RATE`] mono s16le.
    Audio(Vec<u8>),
    /// Ask for one response, in this epoch. Nothing else may make the model
    /// answer.
    Ask { epoch: u64 },
    /// Stop every open response (`None`), or one stale response.
    Cancel(Option<String>),
    /// A runtime note, added to the conversation as the person's text. Does
    /// not ask.
    Note(String),
    /// The result of one tool call. Does not ask.
    Output { call: String, said: String },
    /// Images from `look`, as chat content parts. Does not ask.
    Images(Vec<Value>),
}

/// What the server said, in the loop's terms.
#[derive(Debug, Clone, PartialEq)]
pub enum Down {
    /// The person started to speak (the server's voice activity detection).
    SpeechStarted {
        audio_start_ms: Option<u64>,
    },
    /// The person's audio is complete; the loop asks.
    Committed {
        item: Option<String>,
    },
    /// What the person said so far in this utterance; `is_final` once the
    /// transcript is complete.
    Transcript {
        text: String,
        is_final: bool,
    },
    /// A response began, answering the [`Up::Ask`] of `epoch`. `None` if the
    /// server does not say: then it is taken as the current epoch.
    Created {
        id: String,
        epoch: Option<u64>,
    },
    /// The voice of a response.
    Audio {
        id: String,
        pcm: Vec<u8>,
    },
    /// A response ended. `calls` are chat-format tool calls; they run, as
    /// one batch, only if the response is current and `status` is
    /// `completed`.
    Done {
        id: String,
        status: String,
        said: String,
        calls: Vec<Value>,
    },
    Error(String),
}

/// How a provider's socket is opened, and who hears the person.
pub struct Dialect {
    /// The header that carries the key, and what goes before the key in it.
    pub key_header: &'static str,
    pub key_prefix: &'static str,
    /// Whether `?model=` is appended to the URL; otherwise the wire puts the
    /// model in its setup.
    pub model_in_url: bool,
    /// Setup fields `--extra` may not set.
    pub reserved: &'static [&'static str],
    /// Whether the server reports [`Down::SpeechStarted`] and
    /// [`Down::Committed`]. If not, the loop's loudness gate finds them in
    /// the microphone audio.
    pub server_vad: bool,
}

/// A provider's realtime protocol, Sans-IO: messages in, messages out, no
/// socket, no runner, no epoch check. The loop owns all of those.
///
/// # Safety contract
///
/// The server never starts a response by itself: a response begins only in
/// answer to an [`Up::Ask`], and everything the loop sent before that ask
/// (above all the [`Up::Note`] that tells the model its motion was stopped)
/// is in the model's context before the model answers. `configure` must set
/// the server up so, and `encode` must keep it:
///
/// - OpenAI Realtime: `server_vad` with `create_response: false`. The
///   server's voice detection interrupts a response but never creates one;
///   only `response.create` does, and conversation items before it are in
///   the context.
/// - Gemini Live: `automaticActivityDetection.disabled: true`, and the wire
///   sends no `activityStart` / `activityEnd` (the end of an activity starts
///   a turn). The loop's loudness gate stands in for the server's voice
///   detection. Notes and asks are both `clientContent`, which Gemini adds to
///   the context in order; only `turnComplete: true` starts a turn.
///
/// A provider that cannot be set up to honour this must not implement
/// `Wire`.
///
/// The wire says which ask a response answers ([`Down::Created`]); the loop
/// drops the audio and tool calls of any response not asked in the current
/// epoch.
pub trait Wire: Send + 'static {
    const DIALECT: Dialect;

    /// The first messages: the prompt, the tools (`name`, `description`,
    /// `parameters` as JSON schema), audio formats, and the setup the safety
    /// contract needs. With `transcribe` (steer mode only), the server also
    /// transcribes the person ([`Down::Transcript`]).
    fn configure(&mut self, prompt: &str, tools: &[Value], transcribe: bool) -> Vec<Message>;

    /// Whether the server accepted the setup. Nothing but `configure` is
    /// sent before.
    fn ready(&self) -> bool {
        true
    }

    fn encode(&mut self, up: Up) -> Vec<Message>;

    fn decode(&mut self, message: &Message) -> Vec<Down>;
}

/// Keys and credential headers only go over wss, or plain ws to this machine.
/// Returns the URL to connect to.
fn check<W: Wire>(endpoint: &Endpoint) -> Result<String, Error> {
    let dialect = &W::DIALECT;
    let mut url = reqwest::Url::parse(&endpoint.base_url)
        .map_err(|_| Error::new("realtime: URL is not a URL"))?;
    let plain = match url.scheme() {
        "wss" => false,
        "ws" => true,
        _ => return Err(Error::new("realtime: URL must be ws or wss")),
    };
    let headers = || endpoint.headers.iter().map(|(n, _)| n);
    let has_secret = endpoint.key.is_some() || headers().any(|n| model::is_auth_header(n));
    if plain && !model::loopback(&url) && has_secret {
        return Err(Error::new(
            "realtime: a key or credential header is only sent over wss, or over ws to localhost",
        ));
    }
    if endpoint.key.is_some() && headers().any(|n| n.eq_ignore_ascii_case(dialect.key_header)) {
        return Err(Error::new(format!(
            "realtime: cannot set both a key and an {} header",
            dialect.key_header
        )));
    }
    if let Some(field) = dialect
        .reserved
        .iter()
        .find(|f| endpoint.extra.contains_key(**f))
    {
        return Err(Error::new(format!("realtime: extra cannot set `{field}`")));
    }
    if dialect.model_in_url {
        url.query_pairs_mut().append_pair("model", &endpoint.model);
    }
    Ok(url.into())
}

/// Open the socket. The handshake follows no redirects, and no environment
/// proxy is used.
pub async fn connect<W: Wire>(endpoint: &Endpoint) -> Result<Socket, Error> {
    let url = check::<W>(endpoint)?;
    let mut request = url
        .into_client_request()
        .map_err(|_| Error::new("realtime: URL is not a WebSocket URL"))?;
    let bad = || Error::new("realtime: a header is not valid");
    let headers = request.headers_mut();
    if let Some(key) = &endpoint.key {
        let dialect = &W::DIALECT;
        let value = format!("{}{}", dialect.key_prefix, key.0);
        let mut value = HeaderValue::from_str(&value).map_err(|_| bad())?;
        value.set_sensitive(true);
        headers.insert(HeaderName::from_static(dialect.key_header), value);
    }
    for (name, value) in &endpoint.headers {
        let mut value = HeaderValue::from_str(value).map_err(|_| bad())?;
        value.set_sensitive(model::is_auth_header(name));
        headers.append(HeaderName::try_from(name).map_err(|_| bad())?, value);
    }
    let connected =
        tokio::time::timeout(CONNECT_TIMEOUT, tokio_tungstenite::connect_async(request))
            .await
            .map_err(|_| Error::new("realtime: timed out"))?;
    match connected {
        Ok((socket, _)) => Ok(socket),
        Err(tungstenite::Error::Http(response)) => Err(Error::new(format!(
            "realtime: HTTP {}",
            response.status().as_u16()
        ))),
        Err(_) => Err(Error::new("realtime: could not connect")),
    }
}

/// Connect to `endpoint` and [`run`] a session over it.
pub async fn start<D: Driver, P: Pack, W: Wire>(
    ctx: Arc<Ctx<D, P>>,
    wire: W,
    endpoint: &Endpoint,
    listen: Listen,
    mic: mpsc::Receiver<Vec<u8>>,
    speaker: mpsc::UnboundedSender<Playback>,
    events: mpsc::UnboundedReceiver<Event>,
) -> Result<(), Error> {
    let socket = connect::<W>(endpoint).await?;
    run(ctx, wire, socket, listen, mic, speaker, events).await;
    Ok(())
}

/// The pack's tool table as plain functions: `name`, `description`,
/// `parameters`.
fn functions<P: Pack>(pack: &P) -> Vec<Value> {
    crate::pack::tools(pack)
        .as_array()
        .into_iter()
        .flatten()
        .map(|t| t["function"].clone())
        .collect()
}

/// Send every message; `false` if the connection is lost.
async fn send_all(socket: &mut Socket, messages: Vec<Message>) -> bool {
    for message in messages {
        if socket.send(message).await.is_err() {
            return false;
        }
    }
    true
}

/// Run a realtime session until the socket closes or Ctrl+C. `mic` carries
/// PCM chunks of 100 ms, `speaker` gets the model's voice and the hushes.
/// `listen` must be [`Listen::Stop`] unless the robot is simulated.
pub async fn run<D: Driver, P: Pack, W: Wire>(
    ctx: Arc<Ctx<D, P>>,
    mut wire: W,
    mut socket: Socket,
    listen: Listen,
    mut mic: mpsc::Receiver<Vec<u8>>,
    speaker: mpsc::UnboundedSender<Playback>,
    mut events: mpsc::UnboundedReceiver<Event>,
) {
    let steering = matches!(listen, Listen::Steer { .. });
    let steer = if steering { session::STEER_PROMPT } else { "" };
    let prompt = format!("{}{steer}{SPOKEN}", ctx.pack.system_prompt());
    let setup = wire.configure(&prompt, &functions(&ctx.pack), steering);
    let (out, mut outbox) = mpsc::unbounded_channel();
    let mut rt = Realtime {
        ctx,
        wire,
        out,
        speaker,
        echo: Echo::default(),
        gate: (!W::DIALECT.server_vad).then(Gate::default),
        responses: HashSet::new(),
        batch: None,
        follow_up: None,
        cancelled: FuturesUnordered::new(),
        rounds: 0,
        last_progress: None,
        listen,
        steer_due: None,
        speaking: false,
        stop_heard: false,
    };
    let (quit_tx, mut quit) = watch::channel(false);
    let ctrl_c = tokio::spawn({
        let quit = quit_tx.clone();
        async move {
            if tokio::signal::ctrl_c().await.is_ok() {
                quit.send_replace(true);
            }
        }
    });
    let mut lost = !send_all(&mut socket, setup).await;
    let mut listening = true;
    while !lost {
        tokio::select! {
            message = socket.next() => match message {
                Some(Ok(message)) => {
                    for down in rt.wire.decode(&message) {
                        rt.down(down).await;
                    }
                    if message.is_close() {
                        break;
                    }
                }
                Some(Err(_)) => lost = true,
                None => break,
            },
            Some(queued) = outbox.recv(), if rt.wire.ready() => {
                if let Some(up) = rt.current(queued) {
                    lost = !send_all(&mut socket, rt.wire.encode(up)).await;
                }
            }
            result = follow_up_done(&mut rt.follow_up) => rt.finish_follow_up(result),
            Some(_) = rt.cancelled.next() => {}
            pcm = mic.recv(), if listening => match pcm {
                Some(pcm) => rt.hear(pcm).await,
                None => listening = false,
            },
            Some(event) = events.recv() => rt.job_event(event),
            () = session::deadline(rt.steer_due) => rt.steer_timeout().await,
            started = batch_done(&mut rt.batch) => {
                rt.batch = None;
                if !started {
                    rt.ask();
                }
            }
            () = quitting(&mut quit) => {
                rt.ctx.log.event("interrupted", json!({"by": "ctrl-c"}));
                break;
            }
        }
    }
    if lost {
        rt.ctx
            .log
            .event("error", json!({"error": "realtime: connection lost"}));
    }
    rt.shutdown().await;
    ctrl_c.abort();
    rt.ctx.log.event("end", json!({}));
}

/// A follow-up expires with its epoch, even if already queued behind audio.
type Queued = (Option<u64>, Up);

type Capture = (String, Vec<Value>);

struct FollowUp {
    epoch: u64,
    /// Once joined, the epoch still owns the queued frames through their Ask.
    task: Option<JoinHandle<Capture>>,
}

impl Drop for FollowUp {
    fn drop(&mut self) {
        // The caller can also drop the whole session future without shutdown.
        if let Some(task) = &self.task {
            task.abort();
        }
    }
}

struct Realtime<D, P, W> {
    ctx: Arc<Ctx<D, P>>,
    wire: W,
    /// What goes to the server, in order.
    out: mpsc::UnboundedSender<Queued>,
    speaker: mpsc::UnboundedSender<Playback>,
    /// Takes the robot's own voice out of the microphone.
    echo: Echo,
    /// Hears the person when the server does not.
    gate: Option<Gate>,
    /// Responses of the current epoch that have not ended. Audio and tool
    /// calls of any other response are dropped.
    responses: HashSet<String>,
    batch: Option<Batch>,
    follow_up: Option<FollowUp>,
    /// Reap aborted reads without delaying a stop.
    cancelled: FuturesUnordered<JoinHandle<Capture>>,
    /// Responses asked for since the person or a job last spoke.
    rounds: usize,
    last_progress: Option<(u64, &'static str, String)>,
    listen: Listen,
    /// Steer mode: the job is stopped unless the model answered by then.
    steer_due: Option<Instant>,
    /// The person started to speak and has not finished.
    speaking: bool,
    /// A stop word already stopped the motion in this utterance.
    stop_heard: bool,
}

/// The tool calls of one response, running. Resolves to whether a motion started.
struct Batch {
    task: JoinHandle<bool>,
    unanswered: Arc<Mutex<Vec<String>>>,
}

impl<D: Driver, P: Pack, W: Wire> Realtime<D, P, W> {
    async fn shutdown(&mut self) {
        self.abandon();
        self.hush();
        if let Some(stopped) = self.ctx.runner.stop().await {
            self.ctx
                .log
                .event("hold", json!({"by": "session end", "stopped": stopped}));
        }
        self.ctx.runner.drain().await;
        while self.cancelled.next().await.is_some() {}
    }

    fn send(&self, up: Up) {
        let _ = self.out.send((None, up));
    }

    fn current(&mut self, (capture, up): Queued) -> Option<Up> {
        let runner = &self.ctx.runner;
        if let Some(epoch) = capture {
            if self.follow_up.as_ref()?.epoch != epoch {
                return None;
            }
            let stale = epoch != runner.epoch()
                || self.speaking
                || runner.job().is_some()
                || runner.blocked().is_some();
            if stale || matches!(up, Up::Ask { .. }) {
                self.follow_up = None;
            }
            return (!stale).then_some(up);
        }
        if matches!(up, Up::Ask { epoch } if epoch != runner.epoch()) {
            return None;
        }
        Some(up)
    }

    async fn down(&mut self, down: Down) {
        match down {
            Down::SpeechStarted { audio_start_ms } => {
                self.barge_in("server_vad", audio_start_ms).await;
            }
            Down::Committed { item } => self.committed(item),
            Down::Transcript { text, is_final } => self.transcript(&text, is_final).await,
            Down::Created { id, epoch } => self.created(id, epoch),
            Down::Audio { id, pcm } => {
                if self.responses.contains(&id) {
                    self.echo.play(&pcm);
                    let _ = self.speaker.send(Playback::Pcm(pcm));
                }
            }
            Down::Done {
                id,
                status,
                said,
                calls,
            } => self.done(&id, &status, &said, &calls),
            Down::Error(error) => self.ctx.log.event(
                "error",
                json!({"error": format!("realtime: {}", clip(&error, 200))}),
            ),
        }
    }

    /// One microphone chunk, without the robot's voice: up to the server,
    /// and through the loudness gate if the server does not hear the person.
    async fn hear(&mut self, pcm: Vec<u8>) {
        let pcm = self.echo.cancel(pcm);
        let flipped = self.gate.as_mut().and_then(|g| g.hear(&pcm));
        self.send(Up::Audio(pcm));
        match flipped {
            Some(true) => self.barge_in("loudness", None).await,
            Some(false) => self.committed(None),
            None => {}
        }
    }

    /// The person finished: ask, after any stop note. In steer mode a job
    /// still running keeps running, and the model must answer by the steer
    /// deadline.
    fn committed(&mut self, item: Option<String>) {
        self.ctx.log.event("person", json!({"item": item}));
        self.rounds = 0;
        self.speaking = false;
        // A provider can commit an utterance without a separate onset.
        if self.follow_up.is_some() {
            self.abandon();
        }
        if let Listen::Steer { due } = self.listen
            && let Some(kind) = self.ctx.runner.busy()
        {
            // Only an answer to what the person just said may clear the
            // deadline, not one to a note that came while they spoke.
            if self.abandon() {
                self.hush();
            }
            let now = tokio::time::Instant::now().into_std();
            self.steer_due.get_or_insert(now + due);
            let phase = self.ctx.runner.phase().map_or("starting", |(p, _)| p);
            let note = format!(
                "[runtime, t={}s] Your {kind} is still running, phase {phase}. It was NOT stopped. Reply without tools to let it continue, or call hold.",
                self.ctx.log.t()
            );
            self.send(Up::Note(note));
        }
        self.ask();
    }

    /// The person started to speak: drop everything asked for before, hush,
    /// and stop the motion, or in steer mode leave a running job to the
    /// model. The model is asked again once the person finished.
    async fn barge_in(&mut self, by: &str, audio_start_ms: Option<u64>) {
        self.ctx
            .log
            .event("onset", json!({"by": by, "audio_start_ms": audio_start_ms}));
        (self.speaking, self.stop_heard) = (true, false);
        if matches!(self.listen, Listen::Steer { .. }) && self.ctx.runner.busy().is_some() {
            self.abandon();
            self.hush();
        } else if !self.halt("person", "the moment the person spoke").await {
            self.ctx.runner.note_speech();
        }
    }

    /// Steer mode: a stop word stops a running job at once, even in a
    /// partial transcript. It only ever stops; with no job it does nothing.
    /// A transcript late enough to come after the person finished may have
    /// cancelled the answer to them: then ask again.
    async fn transcript(&mut self, text: &str, is_final: bool) {
        if is_final {
            self.ctx
                .log
                .event("heard", json!({"text": clip(text, 200)}));
        }
        if matches!(self.listen, Listen::Steer { .. })
            && !self.stop_heard
            && session::stop_word(text)
            && self.ctx.runner.busy().is_some()
        {
            self.stop_heard = true;
            let answering = !self.responses.is_empty() || self.batch.is_some();
            let stopped = self
                .halt("stop word", "when the person said a stop word")
                .await;
            if !self.speaking && (stopped || answering) {
                self.rounds = 0;
                self.ask();
            }
        }
    }

    /// The model did not answer by the steer deadline: stop the job, and ask
    /// the model to tell the person.
    async fn steer_timeout(&mut self) {
        self.steer_due = None;
        if self.ctx.runner.busy().is_some() && self.halt("steer timeout", "on steer timeout").await
        {
            self.rounds = 0;
            self.ask();
        }
    }

    /// Drop everything asked for before, hush, and stop the motion; the stop
    /// goes into the conversation. Returns whether a job was stopped.
    async fn halt(&mut self, by: &str, when: &str) -> bool {
        self.steer_due = None;
        self.abandon();
        self.hush();
        let Some(stopped) = self.ctx.runner.stop().await else {
            return false;
        };
        self.ctx
            .log
            .event("hold", json!({"by": by, "stopped": stopped}));
        let note = format!(
            "[runtime, t={}s] {}",
            self.ctx.log.t(),
            session::stopped_note(&self.ctx.pack, &stopped, when)
        );
        self.send(Up::Note(note));
        true
    }

    /// Stop the speaker. What it had not played yet is no echo to cancel,
    /// and the next player may have another delay.
    fn hush(&mut self) {
        self.echo = Echo::default();
        let _ = self.speaker.send(Playback::Hush);
    }

    /// Nothing asked for before now can start or be heard. Returns whether a
    /// response was still open; it is cancelled.
    fn abandon(&mut self) -> bool {
        self.ctx.runner.next_epoch();
        self.cancel_follow_up();
        if let Some(batch) = self.batch.take() {
            batch.task.abort();
            self.ctx.log.event("abandon", json!({"why": "newer event"}));
            let unanswered = std::mem::take(&mut *batch.unanswered.lock().unwrap());
            for call in unanswered {
                let said = "abandoned: a newer event arrived before this ran".into();
                self.send(Up::Output { call, said });
            }
        }
        let open = !self.responses.is_empty();
        self.responses.clear();
        if open {
            self.send(Up::Cancel(None));
        }
        open
    }

    /// Ask the model for a response in the current epoch.
    fn ask(&mut self) {
        if self.follow_up.is_none() {
            self.request(None);
        }
    }

    fn request(&mut self, capture: Option<u64>) {
        if self.rounds >= session::ROUNDS_PER_TURN {
            self.ctx.log.event(
                "error",
                json!({"error": "realtime: too many responses without the person or a job"}),
            );
            return;
        }
        self.rounds += 1;
        let epoch = capture.unwrap_or_else(|| self.ctx.runner.epoch());
        let _ = self.out.send((capture, Up::Ask { epoch }));
    }

    /// A response began. One asked for in an older epoch is cancelled at once.
    fn created(&mut self, id: String, asked: Option<u64>) {
        let epoch = self.ctx.runner.epoch();
        if asked.unwrap_or(epoch) == epoch {
            self.responses.insert(id);
        } else {
            self.ctx.log.event("stale", json!({"response": id}));
            self.send(Up::Cancel(Some(id)));
        }
    }

    /// A response ended: run its tool calls as one batch, if it is current
    /// and complete.
    fn done(&mut self, id: &str, status: &str, said: &str, calls: &[Value]) {
        if !self.responses.remove(id) {
            self.ctx
                .log
                .event("stale", json!({"response": id, "status": status}));
            return;
        }
        self.ctx.log.event("model", json!({
            "status": status,
            "text": clip(said, 200),
            "calls": calls.iter().map(|c| json!([c["function"]["name"], clip(c["function"]["arguments"].as_str().unwrap_or(""), 160)])).collect::<Vec<_>>(),
        }));
        if calls.is_empty() {
            if status == "completed" && self.batch.is_none() {
                // The model answered in steer mode: the job goes on.
                self.steer_due = None;
            }
            return;
        }
        if status != "completed" {
            return self.refuse(calls, &format!("the response ended {}", clip(status, 40)));
        }
        match session::parse_batch(&self.ctx.pack, calls) {
            Ok(batch) => {
                let ids = batch.iter().map(|(id, _)| id.clone()).collect();
                let unanswered = Arc::new(Mutex::new(ids));
                let epoch = self.ctx.runner.epoch();
                let task = tokio::spawn(run_batch(
                    self.ctx.clone(),
                    self.out.clone(),
                    epoch,
                    batch,
                    unanswered.clone(),
                ));
                self.batch = Some(Batch { task, unanswered });
            }
            Err(why) => {
                self.refuse(calls, &why);
                self.ask();
            }
        }
    }

    /// Answer every call of a response that runs nothing.
    fn refuse(&self, calls: &[Value], why: &str) {
        self.ctx.log.event("rejected", json!({"why": why}));
        for c in calls {
            let call = c["id"].as_str().unwrap_or("").into();
            let said = format!("not run, nothing in this reply ran: {why}");
            self.send(Up::Output { call, said });
        }
    }

    fn job_event(&mut self, event: Event) {
        if matches!(event, Event::Ended { .. } | Event::Fault(_)) {
            self.steer_due = None;
        }
        let runner = &self.ctx.runner;
        let follow_up = match &event {
            Event::Started { job, .. } if runner.job() == Some(*job) => {
                self.cancel_follow_up();
                None
            }
            Event::Ended {
                job,
                outcome: Outcome::Done { result },
            } if runner.job() == Some(*job) => runner
                .busy()
                .and_then(|kind| self.ctx.pack.follow_up(kind, result)),
            _ => None,
        };
        let Some(note) = session::job_note(&self.ctx, &mut self.last_progress, None, event) else {
            return;
        };
        if self.abandon() {
            self.hush();
        }
        // The completion belongs in the conversation even if speech cancels the read.
        self.send(Up::Note(note));
        self.rounds = 0;
        let Some(call) = follow_up else {
            return self.ask();
        };
        if self.speaking || self.ctx.runner.blocked().is_some() {
            return;
        }
        let ctx = self.ctx.clone();
        self.follow_up = Some(FollowUp {
            epoch: ctx.runner.epoch(),
            task: Some(tokio::spawn(async move {
                let mut images = Vec::new();
                let text = ctx.pack.read(&*ctx.robot, call, &mut images).await;
                (text, images)
            })),
        });
    }

    fn cancel_follow_up(&mut self) {
        if let Some(mut read) = self.follow_up.take()
            && let Some(task) = read.task.take()
        {
            task.abort();
            self.cancelled.push(task);
        }
    }

    fn finish_follow_up(&mut self, result: Result<Capture, tokio::task::JoinError>) {
        let read = self
            .follow_up
            .as_mut()
            .expect("only a pending read can finish");
        read.task = None;
        let epoch = Some(read.epoch);
        let (text, images) =
            result.unwrap_or_else(|e| (format!("follow-up read failed: {e}"), Vec::new()));
        let _ = self.out.send((epoch, Up::Note(text)));
        if !images.is_empty() {
            let _ = self.out.send((epoch, Up::Images(images)));
        }
        self.request(epoch);
    }
}

async fn follow_up_done(read: &mut Option<FollowUp>) -> Result<Capture, tokio::task::JoinError> {
    match read.as_mut().and_then(|r| r.task.as_mut()) {
        Some(task) => task.await,
        None => std::future::pending().await,
    }
}

/// Run one response's calls in order and answer each as it ends. Returns
/// whether a motion started.
async fn run_batch<D: Driver, P: Pack>(
    ctx: Arc<Ctx<D, P>>,
    out: mpsc::UnboundedSender<Queued>,
    epoch: u64,
    batch: session::Batch<P::Call>,
    unanswered: Arc<Mutex<Vec<String>>>,
) -> bool {
    let mut images = Vec::new();
    let mut started = false;
    for (call, tool) in batch {
        let (said, motion) = session::run_call(&ctx, epoch, tool, &mut images).await;
        started |= motion;
        ctx.log.event("tool", json!({"out": clip(&said, 200)}));
        // The job may end before this batch tail runs. Either it or abandon
        // answers the call, never both.
        let mut pending = unanswered.lock().unwrap();
        let Some(index) = pending.iter().position(|id| *id == call) else {
            return started;
        };
        pending.remove(index);
        let _ = out.send((None, Up::Output { call, said }));
    }
    if !images.is_empty() {
        let _ = out.send((None, Up::Images(images)));
    }
    started
}

/// Resolves once Ctrl+C was pressed.
async fn quitting(quit: &mut watch::Receiver<bool>) {
    let _ = quit.wait_for(|q| *q).await.is_ok();
}

async fn batch_done(batch: &mut Option<Batch>) -> bool {
    match batch {
        Some(b) => (&mut b.task).await.unwrap_or(true),
        None => std::future::pending().await,
    }
}

/// RMS of a loud chunk, as a fraction of full scale (about -34 dBFS).
const LOUD: f64 = 0.02;
/// Loud chunks in a row before the person started (200 ms).
const ONSET: usize = 2;
/// Quiet chunks in a row before the person finished (600 ms).
const OFFSET: usize = 6;

/// Voice activity by loudness, for a server whose own detection cannot be
/// used. It hears the microphone after [`Echo`]: the robot's voice is
/// cancelled only as far as the echo path is learned and fits in 128 ms.
#[derive(Default)]
struct Gate {
    speaking: bool,
    /// Chunks in a row that disagree with `speaking`.
    run: usize,
}

impl Gate {
    /// Hear one chunk of 100 ms; `Some(speaking)` when that flips.
    fn hear(&mut self, pcm: &[u8]) -> Option<bool> {
        let loud = rms(pcm) >= LOUD;
        self.run = if loud == self.speaking {
            0
        } else {
            self.run + 1
        };
        if self.run < if self.speaking { OFFSET } else { ONSET } {
            return None;
        }
        self.run = 0;
        self.speaking = !self.speaking;
        Some(self.speaking)
    }
}

/// Echo cancellation block: 20 ms, five to a microphone chunk.
const ECHO_BLOCK: usize = RATE / 50;

/// The voice sent to the speaker, cancelled from the microphone. The voice is
/// aligned to the microphone by sample count from the next chunk after it
/// arrives; the canceller learns the rest of the delay (player, device and
/// room), up to 128 ms.
struct Echo {
    aec: Aec,
    /// Voice the microphone has not heard yet.
    far: VecDeque<f32>,
    /// Microphone samples left until the last voice is out of the echo path.
    tail: usize,
}

impl Default for Echo {
    fn default() -> Echo {
        Echo {
            aec: Aec::new(RATE, ECHO_BLOCK),
            far: VecDeque::new(),
            tail: 0,
        }
    }
}

impl Echo {
    fn play(&mut self, pcm: &[u8]) {
        self.far.extend(samples(pcm));
    }

    /// One microphone chunk without the echo. Untouched while nothing played.
    fn cancel(&mut self, pcm: Vec<u8>) -> Vec<u8> {
        if self.far.is_empty() && self.tail == 0 {
            return pcm;
        }
        let mut mic = samples(&pcm);
        let n = mic.len().min(self.far.len());
        let mut reference: Vec<f32> = self.far.drain(..n).collect();
        reference.resize(mic.len(), 0.0);
        self.tail = if n > 0 {
            RATE * 128 / 1000
        } else {
            self.tail.saturating_sub(mic.len())
        };
        self.aec.process(&mut mic, &reference);
        mic.iter()
            .flat_map(|x| ((x * 32768.0).round().clamp(-32768.0, 32767.0) as i16).to_le_bytes())
            .collect()
    }
}

/// s16le PCM as samples in [-1, 1).
fn samples(pcm: &[u8]) -> Vec<f32> {
    let pcm = pcm.as_chunks().0.iter();
    pcm.map(|&b| f32::from(i16::from_le_bytes(b)) / 32768.0)
        .collect()
}

/// Root mean square of s16le PCM, as a fraction of full scale.
fn rms(pcm: &[u8]) -> f64 {
    let (sum, n) = pcm.as_chunks().0.iter().fold((0.0, 0u32), |(sum, n), &b| {
        let x = f64::from(i16::from_le_bytes(b)) / 32768.0;
        (sum + x * x, n + 1)
    });
    (sum / f64::from(n.max(1))).sqrt()
}

/// Standard base64, padded; `None` if it is not.
fn unbase64(s: &str) -> Option<Vec<u8>> {
    let s = s.as_bytes();
    if !s.len().is_multiple_of(4) {
        return None;
    }
    let digit = |c: u8| match c {
        b'A'..=b'Z' => Some(c - b'A'),
        b'a'..=b'z' => Some(c - b'a' + 26),
        b'0'..=b'9' => Some(c - b'0' + 52),
        b'+' => Some(62),
        b'/' => Some(63),
        _ => None,
    };
    let mut out = Vec::with_capacity(s.len() / 4 * 3);
    for (i, quad) in s.chunks(4).enumerate() {
        let pad = quad.iter().rev().take_while(|&&c| c == b'=').count();
        if pad > 2 || (pad > 0 && i + 1 < s.len() / 4) {
            return None;
        }
        let mut n = 0u32;
        for &c in &quad[..4 - pad] {
            n = n << 6 | u32::from(digit(c)?);
        }
        n <<= 6 * pad;
        out.extend_from_slice(&n.to_be_bytes()[1..4 - pad]);
    }
    Some(out)
}

/// The microphone: a shell command writing 24 kHz mono s16le PCM to stdout,
/// read in 100 ms chunks. The command is killed when the session ends.
pub fn mic(cmd: &str) -> Result<mpsc::Receiver<Vec<u8>>, Error> {
    let mut child = Command::new("sh")
        .arg("-c")
        .arg(format!("exec {cmd}"))
        .stdin(std::process::Stdio::null())
        .stdout(std::process::Stdio::piped())
        .kill_on_drop(true)
        .spawn()
        .map_err(|e| Error::new(format!("--mic-cmd: {e}")))?;
    let mut stdout = child.stdout.take().expect("stdout is piped");
    let (tx, rx) = mpsc::channel(64);
    tokio::spawn(async move {
        let _child = child;
        let mut chunk = vec![0u8; RATE / 10 * 2];
        while stdout.read_exact(&mut chunk).await.is_ok() {
            if tx.send(chunk.clone()).await.is_err() {
                return;
            }
        }
    });
    Ok(rx)
}

/// The speaker: a shell command reading 24 kHz mono s16le PCM on stdin. A
/// hush kills it, dropping what it buffered; the next audio starts a new one.
pub fn speaker(cmd: &str) -> mpsc::UnboundedSender<Playback> {
    let (tx, rx) = mpsc::unbounded_channel();
    tokio::spawn(play(format!("exec {cmd}"), rx));
    tx
}

async fn play(cmd: String, mut rx: mpsc::UnboundedReceiver<Playback>) {
    let mut player: Option<(Child, ChildStdin)> = None;
    let mut queue = VecDeque::<Vec<u8>>::new();
    let mut written = 0;
    loop {
        let item = match queue.front() {
            None => rx.recv().await,
            Some(pcm) => {
                if player.is_none() {
                    player = start_player(&cmd);
                }
                let Some((_, stdin)) = player.as_mut() else {
                    queue.clear();
                    continue;
                };
                // `write` is cancel-safe: a hush in between loses no byte.
                let wrote = tokio::select! {
                    biased;
                    item = rx.recv() => Err(item),
                    n = stdin.write(&pcm[written..]) => Ok(n),
                };
                match wrote {
                    Err(item) => item,
                    Ok(Ok(n)) if n > 0 => {
                        written += n;
                        if written == queue[0].len() {
                            queue.pop_front();
                            written = 0;
                        }
                        continue;
                    }
                    Ok(_) => {
                        (player, written) = (None, 0);
                        queue.clear();
                        continue;
                    }
                }
            }
        };
        match item {
            None => return,
            Some(Playback::Hush) => {
                (player, written) = (None, 0);
                queue.clear();
            }
            Some(Playback::Pcm(pcm)) => queue.push_back(pcm),
        }
    }
}

fn start_player(cmd: &str) -> Option<(Child, ChildStdin)> {
    let mut child = Command::new("sh")
        .arg("-c")
        .arg(cmd)
        .stdin(std::process::Stdio::piped())
        .stdout(std::process::Stdio::null())
        .kill_on_drop(true)
        .spawn()
        .map_err(|e| eprintln!("efferent: --speaker-cmd: {e}"))
        .ok()?;
    let stdin = child.stdin.take()?;
    Some((child, stdin))
}

#[cfg(test)]
mod follow_up_tests;
#[cfg(test)]
mod gemini_tests;
#[cfg(test)]
mod tests;
