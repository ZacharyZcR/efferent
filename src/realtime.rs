//! A realtime speech model: the OpenAI Realtime API over a WebSocket. The
//! model hears the microphone, speaks, and calls the pack's tools. Its tool
//! calls go through the same batch validation, approval and runner as a chat
//! session ([`session::run_call`]).
//!
//! Barge-in is the server's voice activity detection. The moment the person
//! speaks: everything asked for before can no longer start (a new epoch), the
//! output audio is hushed and any audio of an older response is dropped, and
//! the motion is stopped (the robot holds, or motions stay locked if it did
//! not confirm). The model is asked again only once the person's audio is
//! committed, with the stop already in its conversation.
//!
//! Tested only against a loopback mock server and `--robot sim`; see
//! docs/realtime.md.

use std::collections::{HashSet, VecDeque};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use futures_util::{SinkExt, StreamExt};
use serde_json::{Value, json};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpStream;
use tokio::process::{Child, ChildStdin, Command};
use tokio::sync::{mpsc, watch};
use tokio::task::JoinHandle;
use tokio_tungstenite::tungstenite::client::IntoClientRequest;
use tokio_tungstenite::tungstenite::http::{HeaderName, HeaderValue, header};
use tokio_tungstenite::tungstenite::{self, Message};
use tokio_tungstenite::{MaybeTlsStream, WebSocketStream};

use crate::Error;
use crate::driver::Driver;
use crate::model::{self, Endpoint, Model};
use crate::pack::Pack;
use crate::robot::clip;
use crate::runner::Event;
use crate::session::{self, Ctx};

pub const URL: &str = "wss://api.openai.com/v1/realtime";
pub const MODEL: &str = "gpt-realtime";
/// Audio both ways is 16-bit little-endian mono PCM at this rate.
pub const RATE: usize = 24_000;
const CONNECT_TIMEOUT: Duration = Duration::from_secs(10);
/// Session fields the driver owns; `extra` may not set them.
const RESERVED: &[&str] = &[
    "type",
    "model",
    "instructions",
    "tools",
    "tool_choice",
    "audio",
    "output_modalities",
];
const SPOKEN: &str = "\n\nYou hear the person directly and answer with your own voice; keep it short. You do not need the `say` tool.";

pub type Socket = WebSocketStream<MaybeTlsStream<TcpStream>>;

/// To the audio output.
#[derive(Debug, Clone, PartialEq)]
pub enum Playback {
    Pcm(Vec<u8>),
    /// Stop playing now and drop anything buffered.
    Hush,
}

/// The model in a realtime session's [`Ctx`]. Its turns run over the socket,
/// so `complete` is never called.
pub struct Live(String);

impl Live {
    pub fn new(model: &str) -> Live {
        Live(model.into())
    }
}

impl Model for Live {
    fn name(&self) -> &str {
        &self.0
    }

    async fn complete(&self, _: &[Value], _: &Value) -> Result<Value, Error> {
        Err(Error::new("realtime: turns run over the socket"))
    }
}

/// Keys and credential headers only go over wss, or plain ws to this machine.
/// Returns the URL to connect to.
fn check(endpoint: &Endpoint) -> Result<String, Error> {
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
    if endpoint.key.is_some() && headers().any(|n| n.eq_ignore_ascii_case("authorization")) {
        return Err(Error::new(
            "realtime: cannot set both a key and an authorization header",
        ));
    }
    if let Some(field) = RESERVED.iter().find(|f| endpoint.extra.contains_key(**f)) {
        return Err(Error::new(format!("realtime: extra cannot set `{field}`")));
    }
    url.query_pairs_mut().append_pair("model", &endpoint.model);
    Ok(url.into())
}

/// Open the socket. The handshake follows no redirects, and no environment
/// proxy is used.
pub async fn connect(endpoint: &Endpoint) -> Result<Socket, Error> {
    let url = check(endpoint)?;
    let mut request = url
        .into_client_request()
        .map_err(|_| Error::new("realtime: URL is not a WebSocket URL"))?;
    let bad = || Error::new("realtime: a header is not valid");
    let headers = request.headers_mut();
    if let Some(key) = &endpoint.key {
        let mut value = HeaderValue::from_str(&format!("Bearer {}", key.0)).map_err(|_| bad())?;
        value.set_sensitive(true);
        headers.insert(header::AUTHORIZATION, value);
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

/// The `session.update` that configures the model: the pack's prompt and
/// tool table, PCM audio both ways, and server voice activity detection that
/// interrupts the model but leaves asking it again to us.
pub fn session_update<P: Pack>(pack: &P, extra: &serde_json::Map<String, Value>) -> Value {
    let tools: Vec<Value> = crate::pack::tools(pack)
        .as_array()
        .into_iter()
        .flatten()
        .map(|t| {
            let f = &t["function"];
            json!({"type": "function", "name": f["name"], "description": f["description"], "parameters": f["parameters"]})
        })
        .collect();
    let format = json!({"type": "audio/pcm", "rate": RATE});
    let mut session = json!({
        "type": "realtime",
        "instructions": format!("{}{SPOKEN}", pack.system_prompt()),
        "output_modalities": ["audio"],
        "audio": {
            "input": {
                "format": format,
                "turn_detection": {"type": "server_vad", "create_response": false, "interrupt_response": true},
            },
            "output": {"format": format},
        },
        "tools": tools,
        "tool_choice": "auto",
    });
    session.as_object_mut().unwrap().extend(extra.clone());
    json!({"type": "session.update", "session": session})
}

/// Run a realtime session until the socket closes or Ctrl+C. `update` is the
/// [`session_update`], `mic` carries PCM chunks, `speaker` gets the model's
/// voice and the hushes.
pub async fn run<D: Driver, P: Pack>(
    ctx: Arc<Ctx<D, Live, P>>,
    update: Value,
    mut socket: Socket,
    mut mic: mpsc::Receiver<Vec<u8>>,
    speaker: mpsc::UnboundedSender<Playback>,
    mut events: mpsc::UnboundedReceiver<Event>,
) {
    let (out, mut outbox) = mpsc::unbounded_channel();
    let mut rt = Realtime {
        ctx,
        out,
        speaker,
        responses: HashSet::new(),
        batch: None,
        rounds: 0,
        last_progress: None,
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
    rt.send(update);
    let mut listening = true;
    loop {
        tokio::select! {
            message = socket.next() => match message {
                Some(Ok(Message::Text(text))) => match serde_json::from_str(&text) {
                    Ok(event) => rt.server(event).await,
                    Err(_) => rt.ctx.log.event("error", json!({"error": "realtime: an event is not JSON"})),
                },
                Some(Ok(Message::Close(_))) | None => break,
                Some(Err(_)) => {
                    rt.ctx.log.event("error", json!({"error": "realtime: connection lost"}));
                    break;
                }
                Some(Ok(_)) => {}
            },
            Some(event) = outbox.recv() => {
                if socket.send(Message::text(event.to_string())).await.is_err() {
                    rt.ctx.log.event("error", json!({"error": "realtime: connection lost"}));
                    break;
                }
            }
            pcm = mic.recv(), if listening => match pcm {
                Some(pcm) => {
                    let append = json!({"type": "input_audio_buffer.append", "audio": session::base64(&pcm)});
                    rt.send(append);
                }
                None => listening = false,
            },
            Some(event) = events.recv() => rt.job_event(event),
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
    rt.abandon();
    let _ = rt.speaker.send(Playback::Hush);
    if let Some(stopped) = rt.ctx.runner.stop().await {
        rt.ctx
            .log
            .event("hold", json!({"by": "session end", "stopped": stopped}));
    }
    rt.ctx.runner.drain().await;
    ctrl_c.abort();
    rt.ctx.log.event("end", json!({}));
}

struct Realtime<D, P> {
    ctx: Arc<Ctx<D, Live, P>>,
    /// Events for the server.
    out: mpsc::UnboundedSender<Value>,
    speaker: mpsc::UnboundedSender<Playback>,
    /// Responses of the current epoch that have not ended. Audio and tool
    /// calls of any other response are dropped.
    responses: HashSet<String>,
    batch: Option<Batch>,
    /// Responses asked for since the person or a job last spoke.
    rounds: usize,
    last_progress: Option<(u64, &'static str, String)>,
}

/// The tool calls of one response, running. Resolves to whether a motion started.
struct Batch {
    task: JoinHandle<bool>,
    unanswered: Arc<Mutex<Vec<String>>>,
}

impl<D: Driver, P: Pack> Realtime<D, P> {
    fn send(&self, event: Value) {
        let _ = self.out.send(event);
    }

    async fn server(&mut self, event: Value) {
        match event["type"].as_str().unwrap_or("") {
            "input_audio_buffer.speech_started" => self.barge_in(&event).await,
            "input_audio_buffer.committed" => {
                self.ctx
                    .log
                    .event("person", json!({"item": event["item_id"]}));
                self.rounds = 0;
                self.ask();
            }
            "response.created" => self.created(&event["response"]),
            "response.output_audio.delta" | "response.audio.delta" => {
                let current = event["response_id"]
                    .as_str()
                    .is_some_and(|id| self.responses.contains(id));
                if let Some(pcm) = event["delta"]
                    .as_str()
                    .filter(|_| current)
                    .and_then(unbase64)
                {
                    let _ = self.speaker.send(Playback::Pcm(pcm));
                }
            }
            "response.done" => self.done(&event["response"]),
            "error" => {
                let message = event["error"]["message"].as_str().unwrap_or("unknown");
                self.ctx.log.event(
                    "error",
                    json!({"error": format!("realtime: {}", clip(message, 200))}),
                );
            }
            _ => {}
        }
    }

    /// The person started to speak: drop everything asked for before, hush,
    /// and stop the motion. The model is asked again once the audio is committed.
    async fn barge_in(&mut self, event: &Value) {
        self.ctx.log.event(
            "onset",
            json!({"by": "server_vad", "audio_start_ms": event["audio_start_ms"]}),
        );
        self.abandon();
        let _ = self.speaker.send(Playback::Hush);
        match self.ctx.runner.stop().await {
            Some(stopped) => {
                self.ctx
                    .log
                    .event("hold", json!({"by": "person", "stopped": stopped}));
                let note = format!(
                    "[runtime, t={}s] {}",
                    self.ctx.log.t(),
                    session::stopped_note(&stopped, "the moment the person spoke")
                );
                self.send(user(vec![text(&note)]));
            }
            None => self.ctx.runner.note_speech(),
        }
    }

    /// Nothing asked for before now can start or be heard. Returns whether a
    /// response was still open; it is cancelled.
    fn abandon(&mut self) -> bool {
        self.ctx.runner.next_epoch();
        if let Some(batch) = self.batch.take() {
            batch.task.abort();
            self.ctx.log.event("abandon", json!({"why": "newer event"}));
            let unanswered = std::mem::take(&mut *batch.unanswered.lock().unwrap());
            for id in unanswered {
                self.send(output(
                    &id,
                    "abandoned: a newer event arrived before this ran",
                ));
            }
        }
        let open = !self.responses.is_empty();
        self.responses.clear();
        if open {
            self.send(json!({"type": "response.cancel"}));
        }
        open
    }

    /// Ask the model for a response in the current epoch.
    fn ask(&mut self) {
        if self.rounds >= session::ROUNDS_PER_TURN {
            self.ctx.log.event(
                "error",
                json!({"error": "realtime: too many responses without the person or a job"}),
            );
            return;
        }
        self.rounds += 1;
        let epoch = self.ctx.runner.epoch().to_string();
        self.send(json!({"type": "response.create", "response": {"metadata": {"epoch": epoch}}}));
    }

    /// A response began. One asked for in an older epoch is cancelled at once.
    fn created(&mut self, response: &Value) {
        let Some(id) = response["id"].as_str() else {
            return;
        };
        let epoch = self.ctx.runner.epoch();
        let asked = response["metadata"]["epoch"]
            .as_str()
            .and_then(|e| e.parse().ok())
            .unwrap_or(epoch);
        if asked == epoch {
            self.responses.insert(id.into());
        } else {
            self.ctx.log.event("stale", json!({"response": id}));
            self.send(json!({"type": "response.cancel", "response_id": id}));
        }
    }

    /// A response ended: run its tool calls as one batch, if it is current
    /// and complete.
    fn done(&mut self, response: &Value) {
        let id = response["id"].as_str().unwrap_or("");
        let status = response["status"].as_str().unwrap_or("missing");
        if !self.responses.remove(id) {
            self.ctx
                .log
                .event("stale", json!({"response": id, "status": status}));
            return;
        }
        let output = response["output"].as_array().map_or(&[][..], Vec::as_slice);
        let calls: Vec<Value> = output
            .iter()
            .filter(|o| o["type"] == "function_call")
            .map(|o| json!({"id": o["call_id"], "type": "function", "function": {"name": o["name"], "arguments": o["arguments"]}}))
            .collect();
        let said: Vec<&str> = output
            .iter()
            .flat_map(|o| o["content"].as_array().into_iter().flatten())
            .filter_map(|c| c["transcript"].as_str().or(c["text"].as_str()))
            .collect();
        self.ctx.log.event("model", json!({
            "status": status,
            "text": clip(&said.join(" "), 200),
            "calls": calls.iter().map(|c| json!([c["function"]["name"], clip(c["function"]["arguments"].as_str().unwrap_or(""), 160)])).collect::<Vec<_>>(),
        }));
        if calls.is_empty() {
            return;
        }
        if status != "completed" {
            return self.refuse(&calls, &format!("the response ended {}", clip(status, 40)));
        }
        match session::parse_batch(&self.ctx.pack, &calls) {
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
                self.refuse(&calls, &why);
                self.ask();
            }
        }
    }

    /// Answer every call of a response that runs nothing.
    fn refuse(&self, calls: &[Value], why: &str) {
        self.ctx.log.event("rejected", json!({"why": why}));
        for c in calls {
            let id = c["id"].as_str().unwrap_or("");
            self.send(output(
                id,
                &format!("not run, nothing in this reply ran: {why}"),
            ));
        }
    }

    fn job_event(&mut self, event: Event) {
        let log = &self.ctx.log;
        match event {
            Event::Started { job, kind } => log.event("start", json!({"job": job, "skill": kind})),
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
                let note = format!(
                    "[runtime, t={}s] job {job} {}",
                    log.t(),
                    clip(&session::outcome_note(&outcome), 800)
                );
                if self.abandon() {
                    let _ = self.speaker.send(Playback::Hush);
                }
                self.send(user(vec![text(&note)]));
                self.rounds = 0;
                self.ask();
            }
        }
    }
}

/// Run one response's calls in order and answer each as it ends. Returns
/// whether a motion started.
async fn run_batch<D: Driver, P: Pack>(
    ctx: Arc<Ctx<D, Live, P>>,
    out: mpsc::UnboundedSender<Value>,
    epoch: u64,
    batch: session::Batch<P::Call>,
    unanswered: Arc<Mutex<Vec<String>>>,
) -> bool {
    let mut images = Vec::new();
    let mut started = false;
    for (id, call) in batch {
        let (said, motion) = session::run_call(&ctx, epoch, call, &mut images).await;
        started |= motion;
        ctx.log.event("tool", json!({"out": clip(&said, 200)}));
        unanswered.lock().unwrap().retain(|u| *u != id);
        let _ = out.send(output(&id, &said));
    }
    if !images.is_empty() {
        let _ = out.send(user(images.iter().map(input_part).collect()));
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

fn output(call: &str, said: &str) -> Value {
    json!({"type": "conversation.item.create", "item": {"type": "function_call_output", "call_id": call, "output": said}})
}

fn user(content: Vec<Value>) -> Value {
    json!({"type": "conversation.item.create", "item": {"type": "message", "role": "user", "content": content}})
}

fn text(said: &str) -> Value {
    json!({"type": "input_text", "text": said})
}

/// A chat content part (text, or an image as a data URL) as realtime input.
fn input_part(part: &Value) -> Value {
    match part["type"].as_str() {
        Some("image_url") => json!({"type": "input_image", "image_url": part["image_url"]["url"]}),
        _ => text(part["text"].as_str().unwrap_or("")),
    }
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
#[path = "realtime_tests.rs"]
mod tests;
