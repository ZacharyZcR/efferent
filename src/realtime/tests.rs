//! A realtime session against a scripted server on loopback and the
//! built-in simulator on a manual clock. The test plays the server: it sends
//! the events the Realtime API would send and checks what the client sends
//! back, while the simulated arm moves only when the test advances the clock.

use std::path::PathBuf;
use std::sync::atomic::{AtomicUsize, Ordering};

use tokio::net::TcpListener;
use tokio_tungstenite::tungstenite::handshake::server::{Request, Response};

use super::openai::{MODEL, URL};
use super::*;
use crate::approval::Approver;
use crate::log::Log;
use crate::model::Key;
use crate::pack::g1d_supermarket::G1dSupermarket;
use crate::runner::Runner;
use crate::sim::{Clock, Faults, SimRobot, supermarket_objects};

const LIMIT: Duration = Duration::from_secs(20);

/// The server side of the socket. Every client event it read is kept.
struct Mock {
    ws: WebSocketStream<TcpStream>,
    seen: Vec<Value>,
}

impl Mock {
    async fn send(&mut self, event: Value) {
        self.ws
            .send(Message::text(event.to_string()))
            .await
            .unwrap();
    }

    async fn vad(&mut self, what: &str) {
        self.send(json!({"type": format!("input_audio_buffer.{what}"), "item_id": "i"}))
            .await;
    }

    /// The person says something: voice starts, ends and is committed.
    async fn utterance(&mut self) {
        for what in ["speech_started", "speech_stopped", "committed"] {
            self.vad(what).await;
        }
    }

    /// The next client event of type `kind`.
    async fn until(&mut self, kind: &str) -> Value {
        loop {
            let message = self.ws.next().await.expect("the client hung up").unwrap();
            let Message::Text(text) = message else {
                continue;
            };
            let event: Value = serde_json::from_str(&text).unwrap();
            self.seen.push(event.clone());
            if event["type"] == kind {
                return event;
            }
        }
    }

    /// Like `until`, while the simulated clock runs.
    async fn until_moving(&mut self, sim: &SimRobot, kind: &str) -> Value {
        let mut tick = tokio::time::interval(Duration::from_millis(2));
        let wanted = self.until(kind);
        tokio::pin!(wanted);
        loop {
            tokio::select! {
                event = &mut wanted => return event,
                _ = tick.tick() => sim.advance(Duration::from_millis(100)),
            }
        }
    }

    /// The text of every message the client added to the conversation.
    fn notes(&self) -> Vec<String> {
        self.seen
            .iter()
            .filter(|e| e["item"]["type"] == "message")
            .map(|e| {
                e["item"]["content"][0]["text"]
                    .as_str()
                    .unwrap()
                    .to_string()
            })
            .collect()
    }

    /// The next note the client added to the conversation.
    async fn note(&mut self) -> String {
        loop {
            let event = self.until("conversation.item.create").await;
            if let Some(text) = event["item"]["content"][0]["text"].as_str() {
                return text.into();
            }
        }
    }

    /// What the input transcription heard so far in item `i2`.
    async fn heard(&mut self, delta: &str) {
        let kind = "conversation.item.input_audio_transcription.delta";
        self.send(json!({"type": kind, "item_id": "i2", "delta": delta}))
            .await;
    }

    fn outputs(&self, call: &str) -> Vec<&str> {
        self.seen
            .iter()
            .filter(|e| e["item"]["call_id"] == call)
            .map(|e| e["item"]["output"].as_str().unwrap())
            .collect()
    }
}

fn created(id: &str, asked: &Value) -> Value {
    json!({"type": "response.created", "response": {"id": id, "status": "in_progress",
        "metadata": asked["response"]["metadata"]}})
}

fn audio(id: &str, pcm: &[u8]) -> Value {
    json!({"type": "response.output_audio.delta", "response_id": id, "item_id": "a",
        "delta": session::base64(pcm)})
}

fn done(id: &str, status: &str, said: &str, calls: &[(&str, &str, Value)]) -> Value {
    let mut output =
        vec![json!({"type": "message", "content": [{"type": "output_audio", "transcript": said}]})];
    output.extend(calls.iter().map(|(call, name, args)| {
        json!({"type": "function_call", "call_id": call, "name": name, "arguments": args.to_string()})
    }));
    json!({"type": "response.done", "response": {"id": id, "status": status, "output": output}})
}

struct Rig {
    sim: Arc<SimRobot>,
    runner: Arc<Runner<SimRobot>>,
    mock: Mock,
    /// The Authorization header and the path of the handshake.
    handshake: (Option<String>, String),
    mic: mpsc::Sender<Vec<u8>>,
    speaker: mpsc::UnboundedReceiver<Playback>,
    /// Runner events, as the runner would send them.
    events: mpsc::UnboundedSender<Event>,
    session: JoinHandle<()>,
    log: PathBuf,
}

async fn rig() -> Rig {
    rig_with(Listen::Stop).await
}

async fn rig_with(listen: Listen) -> Rig {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let url = format!("ws://{}/v1/realtime", listener.local_addr().unwrap());
    let endpoint = Endpoint::openai(&url, MODEL, Some(Key("sk-test".into())));
    let handshake = Arc::new(Mutex::new((None, String::new())));
    let accept = async {
        let (stream, _) = listener.accept().await.unwrap();
        let seen = handshake.clone();
        let record = move |request: &Request, response: Response| {
            let auth = request.headers().get("authorization");
            *seen.lock().unwrap() = (
                auth.map(|v| v.to_str().unwrap().to_string()),
                request.uri().to_string(),
            );
            Ok(response)
        };
        tokio_tungstenite::accept_hdr_async(stream, record)
            .await
            .unwrap()
    };
    let (socket, ws) = tokio::join!(connect::<OpenAiWire>(&endpoint), accept);
    let sim = Arc::new(SimRobot::with_clock(Clock::manual(), supermarket_objects()));
    let (events_tx, events) = mpsc::unbounded_channel();
    let runner = Arc::new(Runner::new(sim.clone(), events_tx.clone()));
    static RUN: AtomicUsize = AtomicUsize::new(0);
    let log = std::env::temp_dir().join(format!(
        "efferent-realtime-{}-{}.jsonl",
        std::process::id(),
        RUN.fetch_add(1, Ordering::SeqCst)
    ));
    let ctx = Ctx::with_pack(
        sim.clone(),
        runner.clone(),
        G1dSupermarket,
        Approver::Off,
        Log::create(&log).unwrap(),
    );
    let (mic, mic_rx) = mpsc::channel(8);
    let (speaker_tx, speaker) = mpsc::unbounded_channel();
    let session = tokio::spawn(run(
        Arc::new(ctx),
        OpenAiWire::new(&endpoint),
        socket.unwrap(),
        listen,
        mic_rx,
        speaker_tx,
        events,
    ));
    let handshake = handshake.lock().unwrap().clone();
    Rig {
        sim,
        runner,
        mock: Mock {
            ws,
            seen: Vec::new(),
        },
        handshake,
        mic,
        speaker,
        events: events_tx,
        session,
        log,
    }
}

impl Rig {
    /// Wait for the voice of the pick's answer, then the hush after it: the
    /// loop heard the person speak during the pick.
    async fn hushed(&mut self) {
        while !matches!(self.speaker.recv().await.unwrap(), Playback::Pcm(_)) {}
        while self.speaker.recv().await.unwrap() != Playback::Hush {}
    }

    /// Run the clock until the pick has been in pregrasp for 0.3 s: the arm is moving.
    async fn reaching(&self) {
        for _ in 0..2000 {
            if self.runner.phase().is_some_and(|(p, _)| p == "pregrasp") {
                self.sim.advance(Duration::from_millis(300));
                return;
            }
            self.sim.advance(Duration::from_millis(100));
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        panic!("the pick never reached pregrasp: {:?}", self.sim.commands());
    }

    /// The person asks, the model answers `id` with a pick, the pick starts.
    async fn pick(&mut self, id: &str, call: &str, object: &str) {
        let asked = self.mock.until("response.create").await;
        self.mock.send(created(id, &asked)).await;
        self.mock.send(audio(id, &[1, 1])).await;
        let calls = [(call, "pick", json!({"object": object}))];
        self.mock
            .send(done(id, "completed", "Picking it.", &calls))
            .await;
        let out = self.mock.until("conversation.item.create").await;
        assert_eq!(out["item"]["call_id"], call);
        let said = out["item"]["output"].as_str().unwrap();
        assert!(said.starts_with("started pick"), "{said}");
    }

    async fn left_pos(&self) -> Value {
        let state = self.sim.observe("state", json!({})).await.unwrap();
        let crate::driver::Observation::Json(state) = state else {
            panic!("state is JSON");
        };
        state["left"]["pos"].clone()
    }

    /// Hang up and wait for the session to end; then what it logged and played.
    async fn end(mut self) -> (Vec<Value>, Vec<Playback>) {
        self.mock.ws.close(None).await.unwrap();
        self.session.await.unwrap();
        let log = std::fs::read_to_string(&self.log)
            .unwrap()
            .lines()
            .map(|l| serde_json::from_str(l).unwrap())
            .collect();
        let _ = std::fs::remove_file(&self.log);
        let played = std::iter::from_fn(|| self.speaker.try_recv().ok()).collect();
        (log, played)
    }
}

pub(super) fn kind<'a>(log: &'a [Value], kind: &'a str) -> impl Iterator<Item = &'a Value> {
    log.iter().filter(move |e| e["kind"] == kind)
}

/// `command args` of a simulator command line, without its goal id.
pub(super) fn sent(line: &str) -> String {
    let mut parts = line.splitn(3, ' ');
    let command = parts.next().unwrap_or("");
    let _goal = parts.next();
    format!("{command} {}", parts.next().unwrap_or(""))
}

#[tokio::test(flavor = "current_thread")]
async fn barge_in_during_a_pick_holds_drops_stale_audio_and_replans() {
    let mut r = tokio::time::timeout(LIMIT, rig()).await.unwrap();
    let body = async {
        assert_eq!(r.handshake.0.as_deref(), Some("Bearer sk-test"));
        assert_eq!(r.handshake.1, "/v1/realtime?model=gpt-realtime");
        let update = r.mock.until("session.update").await;
        let session = &update["session"];
        let input = &session["audio"]["input"];
        assert_eq!(input["format"], json!({"type": "audio/pcm", "rate": 24000}));
        assert_eq!(input["turn_detection"]["type"], "server_vad");
        assert_eq!(input["turn_detection"]["create_response"], false);
        assert!(
            input.get("transcription").is_none(),
            "no transcription unless steering"
        );
        let tools: Vec<&str> = session["tools"]
            .as_array()
            .unwrap()
            .iter()
            .map(|t| t["name"].as_str().unwrap())
            .collect();
        assert!(
            tools.contains(&"pick") && tools.contains(&"hold"),
            "{tools:?}"
        );

        // 1. "Pick the apple": the audio goes up, the model picks.
        r.mic.send(vec![1, 0, 2, 0]).await.unwrap();
        let append = r.mock.until("input_audio_buffer.append").await;
        assert_eq!(append["audio"], session::base64(&[1, 0, 2, 0]));
        r.mock.utterance().await;
        r.pick("r1", "c1", "apple").await;
        r.reaching().await;
        let before = r.sim.commands();

        // 2. The person speaks during the motion: the arm holds before the
        // model hears anything more.
        r.mock.vad("speech_started").await;
        let note = r.mock.until("conversation.item.create").await;
        let note = note["item"]["content"][0]["text"].as_str().unwrap();
        assert!(
            note.contains("Your pick was stopped the moment the person spoke; the arms hold"),
            "{note}"
        );
        let held = r.left_pos().await;
        r.sim.advance(Duration::from_secs(1));
        assert_eq!(r.left_pos().await, held, "the arm holds");
        r.mock.vad("speech_stopped").await;
        r.mock.vad("committed").await;

        // 3. The model starts to answer and the person speaks again: what is
        // still in flight of that answer is stale, even a completed tool call.
        let asked = r.mock.until("response.create").await;
        r.mock.send(created("r2", &asked)).await;
        r.mock.send(audio("r2", &[2, 2])).await;
        r.mock.vad("speech_started").await;
        r.mock.send(audio("r2", &[9, 9])).await;
        let stale = [("c2", "pick", json!({"object": "apple"}))];
        r.mock
            .send(done("r2", "completed", "Okay, the apple", &stale))
            .await;
        r.mock.vad("speech_stopped").await;
        r.mock.vad("committed").await;

        // 4. The model's new plan runs to the end, and the model hears it.
        let asked = r.mock.until("response.create").await;
        r.mock.send(created("r3", &asked)).await;
        r.mock.send(audio("r3", &[3, 3])).await;
        let calls = [("c3", "pick", json!({"object": "tangerine"}))];
        r.mock
            .send(done("r3", "completed", "The tangerine, then.", &calls))
            .await;
        let out = r.mock.until("conversation.item.create").await;
        assert_eq!(out["item"]["call_id"], "c3");
        let asked = r.mock.until_moving(&r.sim, "response.create").await;
        let notes = r.mock.notes();
        let last = notes.last().unwrap();
        assert!(last.contains("done:"), "{last}");
        r.mock.send(created("r4", &asked)).await;
        r.mock
            .send(done("r4", "completed", "Here it is.", &[]))
            .await;
        before
    };
    let before = tokio::time::timeout(LIMIT, body).await.expect("timed out");

    assert!(
        r.mock.seen.iter().any(|e| e["type"] == "response.cancel"),
        "the interrupted answer is cancelled"
    );
    assert!(r.mock.outputs("c2").is_empty(), "the stale call never ran");
    let commands = r.sim.commands();
    let cancels: Vec<_> = commands
        .iter()
        .filter(|c| c.starts_with("cancel_goal"))
        .collect();
    assert_eq!(cancels.len(), 1, "{commands:?}");
    let after = &commands[before.len() + 1..];
    let resent: Vec<_> = after
        .iter()
        .filter(|c| before.iter().any(|b| sent(b) == sent(c)))
        .collect();
    assert!(resent.is_empty(), "stale commands sent again: {resent:?}");

    let (log, played) = r.end().await;
    assert_eq!(
        played,
        [
            Playback::Hush,
            Playback::Pcm(vec![1, 1]),
            Playback::Hush,
            Playback::Pcm(vec![2, 2]),
            Playback::Hush,
            Playback::Pcm(vec![3, 3]),
            Playback::Hush,
        ],
        "no audio of an interrupted answer after its hush"
    );
    let holds: Vec<_> = kind(&log, "hold").collect();
    assert_eq!(holds.len(), 1, "{holds:?}");
    assert_eq!(holds[0]["stopped"]["confirmed"], true);
    assert_eq!(kind(&log, "plan").count(), 2, "only c1 and c3 were planned");
    let jobs: Vec<_> = kind(&log, "job").collect();
    assert_eq!(jobs.len(), 1, "{jobs:?}");
    assert_eq!(jobs[0]["outcome"]["outcome"], "done");
    let stale: Vec<_> = kind(&log, "stale")
        .filter_map(|e| e["response"].as_str())
        .collect();
    assert_eq!(stale, ["r2"]);
}

#[tokio::test(flavor = "current_thread")]
async fn an_unconfirmed_stop_on_barge_in_locks_out_every_later_motion() {
    let mut r = tokio::time::timeout(LIMIT, rig()).await.unwrap();
    let body = async {
        r.mock.until("session.update").await;
        r.mock.utterance().await;
        r.pick("r1", "c1", "apple").await;
        r.reaching().await;
        r.sim.set_faults(Faults {
            refuse_cancel: true,
            ..Faults::default()
        });

        r.mock.vad("speech_started").await;
        let note = r.mock.until("conversation.item.create").await;
        let note = note["item"]["content"][0]["text"].as_str().unwrap();
        assert!(note.contains("the robot did not confirm it"), "{note}");
        assert!(r.runner.blocked().is_some());
        r.mock.vad("speech_stopped").await;
        r.mock.vad("committed").await;

        let asked = r.mock.until("response.create").await;
        r.mock.send(created("r2", &asked)).await;
        let calls = [("c2", "pick", json!({"object": "tangerine"}))];
        r.mock
            .send(done("r2", "completed", "The tangerine.", &calls))
            .await;
        let out = r.mock.until("conversation.item.create").await;
        assert_eq!(out["item"]["call_id"], "c2");
        let said = out["item"]["output"].as_str().unwrap();
        assert!(said.starts_with("rejected, nothing moved"), "{said}");
    };
    tokio::time::timeout(LIMIT, body).await.expect("timed out");

    let commands = r.sim.commands();
    let refused = commands
        .iter()
        .position(|c| c.ends_with("refused"))
        .unwrap();
    assert!(
        commands[refused..]
            .iter()
            .all(|c| c.starts_with("cancel_goal") && c.ends_with("refused")),
        "nothing moved after the unconfirmed stop: {commands:?}"
    );
    assert!(r.runner.blocked().is_some(), "motions stay locked");
    let (log, _) = r.end().await;
    assert_eq!(kind(&log, "plan").count(), 1, "{log:?}");
}

fn steer(ms: u64) -> Listen {
    Listen::Steer {
        due: Duration::from_millis(ms),
    }
}

/// The arm moves while the clock runs.
async fn assert_moving(r: &Rig) {
    let before = r.left_pos().await;
    r.sim.advance(Duration::from_millis(200));
    assert_ne!(r.left_pos().await, before, "the arm moves");
    assert!(r.runner.busy().is_some());
}

#[tokio::test(flavor = "current_thread")]
async fn steer_a_stop_word_in_a_partial_transcript_stops_the_pick_at_once() {
    let mut r = tokio::time::timeout(LIMIT, rig_with(steer(10_000)))
        .await
        .unwrap();
    let body = async {
        let update = r.mock.until("session.update").await;
        let session = &update["session"];
        let instructions = session["instructions"].as_str().unwrap();
        assert!(instructions.contains("Exception for steer mode"));
        let transcription = &session["audio"]["input"]["transcription"];
        assert_eq!(transcription["model"], super::openai::TRANSCRIBE);
        r.mock.utterance().await;
        r.pick("r1", "c1", "apple").await;
        r.reaching().await;

        // The person starts to speak: hushed, but the pick goes on.
        r.mock.vad("speech_started").await;
        r.hushed().await;
        assert_moving(&r).await;

        // "please st" + "op": the stop word is in the words so far.
        r.mock.heard("please st").await;
        r.mock.heard("op").await;
        let note = r.mock.note().await;
        assert!(
            note.contains("Your pick was stopped when the person said a stop word; the arms hold"),
            "{note}"
        );
        assert!(r.runner.busy().is_none());
        let held = r.left_pos().await;
        r.sim.advance(Duration::from_secs(1));
        assert_eq!(r.left_pos().await, held, "the arm holds");

        // The complete transcript stops nothing more; the model is asked.
        let done = "conversation.item.input_audio_transcription.completed";
        r.mock
            .send(json!({"type": done, "item_id": "i2", "transcript": "please stop"}))
            .await;
        r.mock.vad("speech_stopped").await;
        r.mock.vad("committed").await;
        r.mock.until("response.create").await;
    };
    tokio::time::timeout(LIMIT, body).await.expect("timed out");

    let (log, _) = r.end().await;
    let holds: Vec<_> = kind(&log, "hold").collect();
    assert_eq!(holds.len(), 1, "{holds:?}");
    assert_eq!(holds[0]["by"], "stop word");
    assert_eq!(holds[0]["stopped"]["confirmed"], true);
    let heard: Vec<_> = kind(&log, "heard").map(|e| &e["text"]).collect();
    assert_eq!(heard, [&json!("please stop")]);
}

#[tokio::test(flavor = "current_thread")]
async fn steer_a_late_stop_word_with_no_job_running_cancels_nothing() {
    let mut r = tokio::time::timeout(LIMIT, rig_with(steer(10_000)))
        .await
        .unwrap();
    let body = async {
        r.mock.until("session.update").await;
        r.mock.utterance().await;
        let asked = r.mock.until("response.create").await;
        r.mock.send(created("r1", &asked)).await;
        let late = "conversation.item.input_audio_transcription.completed";
        r.mock
            .send(json!({"type": late, "item_id": "i", "transcript": "go to the bus stop"}))
            .await;
        let calls = [("c1", "pick", json!({"object": "apple"}))];
        r.mock
            .send(done("r1", "completed", "On my way.", &calls))
            .await;
        let out = r.mock.until("conversation.item.create").await;
        assert_eq!(out["item"]["call_id"], "c1");
        let said = out["item"]["output"].as_str().unwrap();
        assert!(said.starts_with("started pick"), "{said}");
    };
    tokio::time::timeout(LIMIT, body).await.expect("timed out");

    assert!(
        !r.mock.seen.iter().any(|e| e["type"] == "response.cancel"),
        "the answer is not cancelled"
    );
    let (log, _) = r.end().await;
    assert_eq!(kind(&log, "abandon").count(), 0, "{log:?}");
    let heard: Vec<_> = kind(&log, "heard").map(|e| &e["text"]).collect();
    assert_eq!(heard, [&json!("go to the bus stop")]);
}

#[tokio::test(flavor = "current_thread")]
async fn steer_small_talk_answered_in_time_lets_the_pick_finish() {
    let mut r = tokio::time::timeout(LIMIT, rig_with(steer(1000)))
        .await
        .unwrap();
    let body = async {
        r.mock.until("session.update").await;
        r.mock.utterance().await;
        r.pick("r1", "c1", "apple").await;
        r.reaching().await;

        r.mock.vad("speech_started").await;
        r.hushed().await;
        r.mock.heard("nice weather").await;
        r.mock.vad("speech_stopped").await;
        r.mock.vad("committed").await;
        let note = r.mock.note().await;
        assert!(
            note.contains("Your pick is still running") && note.contains("It was NOT stopped"),
            "{note}"
        );

        // The model only talks: the deadline is off, the pick goes on.
        let asked = r.mock.until("response.create").await;
        r.mock.send(created("r2", &asked)).await;
        r.mock
            .send(done("r2", "completed", "Yes, lovely.", &[]))
            .await;
        tokio::time::sleep(Duration::from_millis(1300)).await;
        assert_moving(&r).await;

        let asked = r.mock.until_moving(&r.sim, "response.create").await;
        let notes = r.mock.notes();
        let last = notes.last().unwrap();
        assert!(last.contains("done:"), "{last}");
        r.mock.send(created("r3", &asked)).await;
        r.mock
            .send(done("r3", "completed", "Here it is.", &[]))
            .await;
    };
    tokio::time::timeout(LIMIT, body).await.expect("timed out");

    assert!(
        !r.sim
            .commands()
            .iter()
            .any(|c| c.starts_with("cancel_goal")),
        "{:?}",
        r.sim.commands()
    );
    let (log, _) = r.end().await;
    assert_eq!(kind(&log, "hold").count(), 0);
    let jobs: Vec<_> = kind(&log, "job").collect();
    assert_eq!(jobs.len(), 1, "{jobs:?}");
    assert_eq!(jobs[0]["outcome"]["outcome"], "done");
}

#[tokio::test(flavor = "current_thread")]
async fn steer_without_an_answer_by_the_deadline_stops_the_pick() {
    let mut r = tokio::time::timeout(LIMIT, rig_with(steer(300)))
        .await
        .unwrap();
    let body = async {
        r.mock.until("session.update").await;
        r.mock.utterance().await;
        r.pick("r1", "c1", "apple").await;
        r.reaching().await;

        r.mock.utterance().await;
        let note = r.mock.note().await;
        assert!(note.contains("It was NOT stopped"), "{note}");
        let asked = r.mock.until("response.create").await;
        r.mock.send(created("r2", &asked)).await;

        // The model says nothing more: the pick is stopped, and the model is
        // asked to tell the person.
        let note = r.mock.note().await;
        assert!(
            note.contains("Your pick was stopped on steer timeout; the arms hold"),
            "{note}"
        );
        assert!(r.runner.busy().is_none());
        r.mock.until("response.create").await;
    };
    tokio::time::timeout(LIMIT, body).await.expect("timed out");

    assert!(
        r.mock
            .seen
            .iter()
            .any(|e| e["type"] == "response.cancel" && e.get("response_id").is_none()),
        "the late answer is cancelled"
    );
    let (log, _) = r.end().await;
    let holds: Vec<_> = kind(&log, "hold").collect();
    assert_eq!(holds.len(), 1, "{holds:?}");
    assert_eq!(holds[0]["by"], "steer timeout");
}

#[tokio::test(flavor = "current_thread")]
async fn steer_only_an_answer_to_the_person_clears_the_deadline() {
    let mut r = tokio::time::timeout(LIMIT, rig_with(steer(300)))
        .await
        .unwrap();
    let body = async {
        r.mock.until("session.update").await;
        r.mock.utterance().await;
        r.pick("r1", "c1", "apple").await;
        r.reaching().await;

        // While the person speaks, the runtime tells the model something
        // (a fault report stands in for any runner note) and asks.
        r.mock.vad("speech_started").await;
        r.hushed().await;
        let fault = crate::Error::new("simulated fault report");
        r.events.send(Event::Fault(fault)).unwrap();
        let asked = r.mock.until("response.create").await;
        r.mock.send(created("r2", &asked)).await;

        // The person finished; then the answer to the runner note completes
        // without tools. It did not hear the person: the deadline holds.
        r.mock.vad("speech_stopped").await;
        r.mock.vad("committed").await;
        r.mock.until("response.create").await;
        r.mock.send(done("r2", "completed", "Noted.", &[])).await;
        let note = loop {
            let note = r.mock.note().await;
            if note.contains("steer timeout") {
                break note;
            }
        };
        assert!(
            note.contains("Your pick was stopped on steer timeout; the arms hold"),
            "{note}"
        );
        assert!(r.runner.busy().is_none());
    };
    tokio::time::timeout(LIMIT, body).await.expect("timed out");

    let (log, _) = r.end().await;
    let holds: Vec<_> = kind(&log, "hold").collect();
    assert_eq!(holds.len(), 1, "{holds:?}");
    assert_eq!(holds[0]["by"], "steer timeout");
    let stale: Vec<_> = kind(&log, "stale")
        .filter_map(|e| e["response"].as_str())
        .collect();
    assert_eq!(stale, ["r2"], "only the answer to the runner note is stale");
}

#[test]
fn input_transcription_is_set_up_only_for_steering() {
    let mut w = OpenAiWire::new(&Endpoint::openai(URL, MODEL, None));
    let input = |m: Vec<Message>| {
        let update: Value = serde_json::from_str(m[0].to_text().unwrap()).unwrap();
        update["session"]["audio"]["input"].clone()
    };
    assert!(
        input(w.configure("p", &[], false))
            .get("transcription")
            .is_none()
    );
    let steer = input(w.configure("p", &[], true));
    assert_eq!(
        steer["transcription"],
        json!({"model": super::openai::TRANSCRIBE})
    );
    assert_eq!(steer["turn_detection"]["create_response"], false);
}

#[test]
fn input_transcription_deltas_add_up_per_item() {
    let mut w = OpenAiWire::new(&Endpoint::openai(URL, MODEL, None));
    let mut decode = |event: Value| w.decode(&Message::text(event.to_string()));
    let delta = |item: &str, d: &str| json!({"type": "conversation.item.input_audio_transcription.delta", "item_id": item, "delta": d});
    let heard = |text: &str, is_final: bool| {
        vec![Down::Transcript {
            text: text.into(),
            is_final,
        }]
    };
    assert_eq!(decode(delta("a", "hold ")), heard("hold ", false));
    assert_eq!(decode(delta("a", "on")), heard("hold on", false));
    assert_eq!(decode(delta("b", "ok")), heard("ok", false), "a new item");
    let done = json!({"type": "conversation.item.input_audio_transcription.completed",
        "item_id": "b", "transcript": "okay"});
    assert_eq!(decode(done), heard("okay", true));
    assert_eq!(decode(delta("c", "x")), heard("x", false));
}

#[test]
fn keys_go_only_over_wss_or_to_loopback() {
    let check_url = |url: &str, key: bool, header: Option<&str>| {
        let mut endpoint = Endpoint::openai(url, MODEL, key.then(|| Key("sk-test".into())));
        endpoint
            .headers
            .extend(header.map(|h| (h.to_string(), "secret".to_string())));
        check::<OpenAiWire>(&endpoint)
    };
    let remote = "ws://192.0.2.10/v1/realtime";
    assert!(
        check_url(remote, true, None).is_err(),
        "a key over plain ws"
    );
    assert!(check_url(remote, false, Some("X-Api-Key")).is_err());
    assert!(check_url(remote, false, Some("X-Session-Token")).is_err());
    assert!(check_url(remote, false, Some("X-Trace")).is_ok());
    assert_eq!(
        check_url(URL, true, None).unwrap(),
        "wss://api.openai.com/v1/realtime?model=gpt-realtime"
    );
    for local in [
        "ws://127.0.0.1:9/v1/realtime",
        "ws://localhost:9/v1/realtime",
        "ws://[::1]:9/v1/realtime",
    ] {
        assert!(check_url(local, true, None).is_ok(), "{local}");
    }
    for other in ["https://api.openai.com/v1/realtime", "http://127.0.0.1:9/"] {
        assert!(check_url(other, true, None).is_err(), "{other}");
    }
    assert!(check_url(URL, true, Some("Authorization")).is_err());
    let mut endpoint = Endpoint::openai(URL, MODEL, None);
    endpoint.extra.insert("audio".into(), json!({}));
    let err = check::<OpenAiWire>(&endpoint).unwrap_err();
    assert!(err.to_string().contains("audio"));
}

#[tokio::test(flavor = "current_thread")]
async fn a_redirect_is_not_followed() {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let url = format!("ws://{}/v1/realtime", listener.local_addr().unwrap());
    let endpoint = Endpoint::openai(&url, MODEL, Some(Key("sk-test".into())));
    let server = async {
        let (mut stream, _) = listener.accept().await.unwrap();
        let mut request = Vec::new();
        let mut buf = [0u8; 1024];
        while !request.ends_with(b"\r\n\r\n") {
            let n = stream.read(&mut buf).await.unwrap();
            assert!(n > 0);
            request.extend_from_slice(&buf[..n]);
        }
        let redirect = "HTTP/1.1 307 Temporary Redirect\r\nLocation: ws://192.0.2.10/v1/realtime\r\nContent-Length: 0\r\n\r\n";
        stream.write_all(redirect.as_bytes()).await.unwrap();
    };
    let (connected, ()) = tokio::time::timeout(LIMIT, async {
        tokio::join!(connect::<OpenAiWire>(&endpoint), server)
    })
    .await
    .unwrap();
    assert_eq!(connected.err().unwrap().to_string(), "realtime: HTTP 307");
}

#[test]
fn base64_decodes_what_it_encodes() {
    for bytes in [&b""[..], b"f", b"fo", b"foo", b"foobar", &[0, 255, 128, 7]] {
        assert_eq!(unbase64(&session::base64(bytes)).as_deref(), Some(bytes));
    }
    for bad in ["Zg=", "Z===", "Zg==Zg==", "Z!=="] {
        assert_eq!(unbase64(bad), None, "{bad}");
    }
}
