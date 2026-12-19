//! Gemini Live against a scripted server on loopback and the built-in
//! simulator on a manual clock, and [`GeminiWire`] on its own. The server
//! has no voice detection the client uses, so the test speaks through the
//! microphone: loud chunks for the person's voice, silent ones after it.

use std::path::PathBuf;
use std::sync::atomic::{AtomicUsize, Ordering};

use tokio::net::TcpListener;
use tokio_tungstenite::tungstenite::handshake::server::{Request, Response};

use super::gemini::{MODEL, URL};
use super::tests::{kind, sent};
use super::*;
use crate::approval::Approver;
use crate::log::Log;
use crate::model::Key;
use crate::pack::g1d_supermarket::G1dSupermarket;
use crate::runner::Runner;
use crate::sim::{Clock, SimRobot, supermarket_objects};

const LIMIT: Duration = Duration::from_secs(20);

/// The server side of the socket. Every client message it read is kept.
struct Mock {
    ws: WebSocketStream<TcpStream>,
    seen: Vec<Value>,
}

impl Mock {
    /// Gemini sends its JSON in binary frames.
    async fn send(&mut self, event: Value) {
        let frame = Message::binary(event.to_string().into_bytes());
        self.ws.send(frame).await.unwrap();
    }

    async fn next(&mut self) -> Value {
        loop {
            let message = self.ws.next().await.expect("the client hung up").unwrap();
            let Message::Text(text) = message else {
                continue;
            };
            let event: Value = serde_json::from_str(&text).unwrap();
            self.seen.push(event.clone());
            return event;
        }
    }

    /// The next client message that has `key`, other than an audio chunk.
    async fn until(&mut self, key: &str) -> Value {
        loop {
            let event = self.next().await;
            if event.get(key).is_some() && event["realtimeInput"]["audio"].is_null() {
                return event;
            }
        }
    }

    /// The next ask: a `clientContent` that completes the turn.
    async fn ask(&mut self) {
        while self.until("clientContent").await["clientContent"]["turnComplete"] != true {}
    }

    /// Like `ask`, while the simulated clock runs.
    async fn ask_moving(&mut self, sim: &SimRobot) {
        let mut tick = tokio::time::interval(Duration::from_millis(2));
        let wanted = self.ask();
        tokio::pin!(wanted);
        loop {
            tokio::select! {
                () = &mut wanted => return,
                _ = tick.tick() => sim.advance(Duration::from_millis(100)),
            }
        }
    }

    async fn voice(&mut self, pcm: &[u8]) {
        let audio = json!({"mimeType": "audio/pcm;rate=24000", "data": session::base64(pcm)});
        self.send(json!({"serverContent": {"modelTurn": {"parts": [{"inlineData": audio}]}}}))
            .await;
    }

    /// One turn of the model: its voice, its transcript, its tool calls.
    async fn turn(&mut self, pcm: &[u8], said: &str, calls: &[(&str, &str, Value)]) {
        if !pcm.is_empty() {
            self.voice(pcm).await;
        }
        self.send(json!({"serverContent": {"outputTranscription": {"text": said}}}))
            .await;
        if !calls.is_empty() {
            let calls: Vec<Value> = calls
                .iter()
                .map(|(id, name, args)| json!({"id": id, "name": name, "args": args}))
                .collect();
            self.send(json!({"toolCall": {"functionCalls": calls}}))
                .await;
        }
        self.send(json!({"serverContent": {"turnComplete": true}}))
            .await;
    }

    /// The text of every note the client added to the conversation.
    fn notes(&self) -> Vec<&str> {
        self.seen
            .iter()
            .filter(|e| e["clientContent"]["turnComplete"] == false)
            .filter_map(|e| e["clientContent"]["turns"][0]["parts"][0]["text"].as_str())
            .collect()
    }

    fn outputs(&self, call: &str) -> Vec<&Value> {
        self.seen
            .iter()
            .flat_map(|e| e["toolResponse"]["functionResponses"].as_array())
            .flatten()
            .filter(|r| r["id"] == call)
            .collect()
    }
}

struct Rig {
    sim: Arc<SimRobot>,
    runner: Arc<Runner<SimRobot>>,
    mock: Mock,
    /// The headers and the path of the handshake.
    handshake: (Option<String>, Option<String>, String),
    mic: mpsc::Sender<Vec<u8>>,
    speaker: mpsc::UnboundedReceiver<Playback>,
    played: Vec<Playback>,
    session: JoinHandle<()>,
    log: PathBuf,
}

async fn rig() -> Rig {
    rig_with(Listen::Stop).await
}

async fn rig_with(listen: Listen) -> Rig {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let url = format!("ws://{}/ws/live", listener.local_addr().unwrap());
    let endpoint = Endpoint::openai(&url, MODEL, Some(Key("gk-test".into())));
    let handshake = Arc::new(Mutex::new((None, None, String::new())));
    let accept = async {
        let (stream, _) = listener.accept().await.unwrap();
        let seen = handshake.clone();
        let record = move |request: &Request, response: Response| {
            let header = |name: &str| {
                let value = request.headers().get(name);
                value.map(|v: &HeaderValue| v.to_str().unwrap().to_string())
            };
            *seen.lock().unwrap() = (
                header("x-goog-api-key"),
                header("authorization"),
                request.uri().to_string(),
            );
            Ok(response)
        };
        tokio_tungstenite::accept_hdr_async(stream, record)
            .await
            .unwrap()
    };
    let (socket, ws) = tokio::join!(connect::<GeminiWire>(&endpoint), accept);
    let sim = Arc::new(SimRobot::with_clock(Clock::manual(), supermarket_objects()));
    let (events_tx, events) = mpsc::unbounded_channel();
    let runner = Arc::new(Runner::new(sim.clone(), events_tx));
    static RUN: AtomicUsize = AtomicUsize::new(0);
    let log = std::env::temp_dir().join(format!(
        "efferent-gemini-{}-{}.jsonl",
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
        GeminiWire::new(&endpoint),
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
        played: Vec::new(),
        session,
        log,
    }
}

/// 100 ms of the microphone: a voice, or silence.
fn chunk(loud: bool) -> Vec<u8> {
    let sample: i16 = if loud { 8000 } else { 0 };
    sample.to_le_bytes().repeat(RATE / 10)
}

impl Rig {
    async fn hear(&self, loud: bool, chunks: usize) {
        for _ in 0..chunks {
            self.mic.send(chunk(loud)).await.unwrap();
        }
    }

    /// The person starts to speak.
    async fn speak(&self) {
        self.hear(true, ONSET).await;
    }

    /// The person falls silent.
    async fn silence(&self) {
        self.hear(false, OFFSET).await;
    }

    /// Wait until the speaker got `wanted`.
    async fn until_played(&mut self, wanted: Playback) {
        loop {
            let next = self.speaker.recv().await.unwrap();
            self.played.push(next.clone());
            if next == wanted {
                return;
            }
        }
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
        self.played
            .extend(std::iter::from_fn(|| self.speaker.try_recv().ok()));
        (log, self.played)
    }
}

#[tokio::test(flavor = "current_thread")]
async fn barge_in_during_a_pick_holds_drops_stale_audio_and_replans() {
    let mut r = tokio::time::timeout(LIMIT, rig()).await.unwrap();
    let body = async {
        let (key, auth, path) = &r.handshake;
        assert_eq!(key.as_deref(), Some("gk-test"));
        assert_eq!(*auth, None);
        assert_eq!(
            path, "/ws/live",
            "the key and the model stay out of the URL"
        );
        let setup = &r.mock.next().await["setup"];
        assert_eq!(setup["model"], "models/gemini-live-1");
        assert_eq!(
            setup["generationConfig"]["responseModalities"],
            json!(["AUDIO"])
        );
        let input = &setup["realtimeInputConfig"];
        assert_eq!(input["automaticActivityDetection"]["disabled"], true);
        assert_eq!(input["turnCoverage"], "TURN_INCLUDES_ALL_INPUT");
        let declared = setup["tools"][0]["functionDeclarations"]
            .as_array()
            .unwrap();
        let tool = |name: &str| declared.iter().find(|d| d["name"] == name).unwrap();
        assert_eq!(tool("pick")["parameters"]["required"], json!(["object"]));
        assert!(tool("hold").get("parameters").is_none());
        assert!(declared.iter().all(|d| d["behavior"] == "NON_BLOCKING"));

        // Nothing goes up before the server accepted the setup.
        r.mic.send(chunk(false)).await.unwrap();
        let early = tokio::time::timeout(Duration::from_millis(200), r.mock.ws.next()).await;
        assert!(early.is_err(), "sent before setupComplete: {early:?}");
        r.mock.send(json!({"setupComplete": {}})).await;
        let audio = &r.mock.next().await["realtimeInput"]["audio"];
        assert_eq!(audio["mimeType"], "audio/pcm;rate=24000");
        assert_eq!(audio["data"], session::base64(&chunk(false)));

        // 1. "Pick the apple": the model is asked only once the person is silent.
        r.speak().await;
        r.silence().await;
        r.mock.ask().await;
        let calls = [("c1", "pick", json!({"object": "apple"}))];
        r.mock.turn(&[1, 1], "Picking it.", &calls).await;
        let out = r.mock.until("toolResponse").await;
        let out = &out["toolResponse"]["functionResponses"][0];
        assert_eq!((&out["id"], &out["name"]), (&json!("c1"), &json!("pick")));
        assert_eq!(out["response"]["scheduling"], "SILENT");
        let said = out["response"]["result"].as_str().unwrap();
        assert!(said.starts_with("started pick"), "{said}");
        r.reaching().await;
        let before = r.sim.commands();

        // 2. The person speaks during the motion: the arm holds, and the stop
        // is in the conversation before the model is asked again.
        r.speak().await;
        let note = r.mock.until("clientContent").await;
        let content = &note["clientContent"];
        assert_eq!(content["turnComplete"], false, "a note does not ask");
        let note = content["turns"][0]["parts"][0]["text"].as_str().unwrap();
        assert!(
            note.contains("Your pick was stopped the moment the person spoke; the arms hold"),
            "{note}"
        );
        let held = r.left_pos().await;
        r.sim.advance(Duration::from_secs(1));
        assert_eq!(r.left_pos().await, held, "the arm holds");
        r.silence().await;
        r.mock.ask().await;

        // 3. The model starts to answer and the person speaks again: the rest
        // of that answer is stale, even a completed tool call.
        r.mock.voice(&[2, 2]).await;
        r.until_played(Playback::Pcm(vec![2, 2])).await;
        r.speak().await;
        r.until_played(Playback::Hush).await;
        let stale = [("c2", "pick", json!({"object": "apple"}))];
        r.mock.turn(&[9, 9], "Okay, the apple", &stale).await;
        r.silence().await;
        r.mock.ask().await;

        // 4. The model's new plan runs to the end, and the model hears it.
        let calls = [("c3", "pick", json!({"object": "tangerine"}))];
        r.mock.turn(&[3, 3], "The tangerine, then.", &calls).await;
        let out = r.mock.until("toolResponse").await;
        assert_eq!(out["toolResponse"]["functionResponses"][0]["id"], "c3");
        r.mock.ask_moving(&r.sim).await;
        let notes = r.mock.notes();
        let last = notes.last().unwrap();
        assert!(last.contains("done:"), "{last}");
        r.mock.turn(&[], "Here it is.", &[]).await;
        before
    };
    let before = tokio::time::timeout(LIMIT, body).await.expect("timed out");

    assert!(r.mock.outputs("c2").is_empty(), "the stale call never ran");
    let signals = r.mock.seen.iter().filter(|e| {
        let input = &e["realtimeInput"];
        input.get("activityStart").is_some() || input.get("activityEnd").is_some()
    });
    assert_eq!(signals.count(), 0, "no activity signal starts a turn");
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
    assert_eq!(stale, ["turn-2"]);
    let onsets: Vec<_> = kind(&log, "onset").map(|e| &e["by"]).collect();
    assert_eq!(onsets, [&json!("loudness"); 3]);
}

/// Samples as s16le PCM.
fn pcm(samples: &[f32]) -> Vec<u8> {
    let sample = |x: &f32| ((x * 32768.0) as i16).to_le_bytes();
    samples.iter().flat_map(sample).collect()
}

#[tokio::test(flavor = "current_thread")]
async fn the_robots_own_voice_is_no_barge_in_but_the_person_over_it_is() {
    use crate::aec::tests::room;
    let mut r = tokio::time::timeout(LIMIT, rig()).await.unwrap();
    // 1.2 s of the robot's voice, and its echo in the microphone.
    let (voice, echo) = room(RATE, ECHO_BLOCK, 60);
    let chunks: Vec<&[f32]> = echo.chunks(RATE / 10).collect();
    assert!(
        chunks[1..].iter().all(|c| rms(&pcm(c)) > 2.0 * LOUD),
        "without echo cancellation every chunk is a voice"
    );
    let body = async {
        let setup = &r.mock.next().await["setup"];
        assert!(
            setup.get("inputAudioTranscription").is_none(),
            "no transcription unless steering"
        );
        r.mock.send(json!({"setupComplete": {}})).await;
        r.speak().await;
        r.silence().await;
        r.mock.ask().await;
        r.mock.voice(&pcm(&voice)).await;
        r.until_played(Playback::Pcm(pcm(&voice))).await;

        // 800 ms of echo alone: the gate hears nothing.
        for c in &chunks[..8] {
            r.mic.send(pcm(c)).await.unwrap();
        }
        // The person speaks over the robot: barge-in.
        for (i, c) in chunks[8..].iter().enumerate() {
            let start = (8 + i) * c.len();
            let both: Vec<f32> = c
                .iter()
                .enumerate()
                .map(|(j, y)| {
                    let t = (start + j) as f32 * std::f32::consts::TAU / RATE as f32;
                    y + 0.18 * (231.0 * t).sin() + 0.06 * (462.0 * t).sin()
                })
                .collect();
            r.mic.send(pcm(&both)).await.unwrap();
        }
        r.until_played(Playback::Hush).await;
        r.silence().await;
        r.mock.ask().await;
    };
    tokio::time::timeout(LIMIT, body).await.expect("timed out");

    let sent: Vec<f64> = r
        .mock
        .seen
        .iter()
        .filter_map(|e| e["realtimeInput"]["audio"]["data"].as_str())
        .map(|data| rms(&unbase64(data).unwrap()))
        .collect();
    let echoed = &sent[ONSET + OFFSET..][..8];
    assert!(
        echoed.iter().all(|&x| x < LOUD / 2.0),
        "the echo goes up cancelled: {echoed:?}"
    );
    let (log, _) = r.end().await;
    let onsets: Vec<_> = kind(&log, "onset").map(|e| &e["by"]).collect();
    assert_eq!(
        onsets.len(),
        2,
        "the first request and the person over the echo"
    );
}

fn wire() -> GeminiWire {
    GeminiWire::new(&Endpoint::openai(URL, MODEL, None))
}

fn decode(wire: &mut GeminiWire, event: Value) -> Vec<Down> {
    wire.decode(&Message::text(event.to_string()))
}

fn sent_json(messages: Vec<Message>) -> Vec<Value> {
    messages
        .iter()
        .map(|m| serde_json::from_str(m.to_text().unwrap()).unwrap())
        .collect()
}

fn created(id: &str, epoch: u64) -> Down {
    Down::Created {
        id: id.into(),
        epoch: Some(epoch),
    }
}

fn done(id: &str, status: &str, said: &str) -> Down {
    Down::Done {
        id: id.into(),
        status: status.into(),
        said: said.into(),
        calls: Vec::new(),
    }
}

#[test]
fn each_turn_answers_the_oldest_open_ask() {
    let mut w = wire();
    let said = |t: &str| json!({"serverContent": {"outputTranscription": {"text": t}}});
    let complete = json!({"serverContent": {"turnComplete": true}});
    assert!(decode(&mut w, said("Unasked.")).is_empty());
    assert_eq!(
        decode(&mut w, complete.clone()),
        [done("turn-1", "completed", "Unasked.")],
        "a turn nobody asked for is never created, so it is stale"
    );
    w.encode(Up::Ask { epoch: 4 });
    w.encode(Up::Ask { epoch: 5 });
    assert_eq!(decode(&mut w, said("A")), [created("turn-2", 4)]);
    assert_eq!(
        decode(&mut w, json!({"serverContent": {"interrupted": true}})),
        [done("turn-2", "interrupted", "A")]
    );
    assert!(
        decode(&mut w, complete.clone()).is_empty(),
        "the end of the interrupted turn"
    );
    assert_eq!(decode(&mut w, said("B")), [created("turn-3", 5)]);
    assert_eq!(
        decode(&mut w, complete.clone()),
        [done("turn-3", "completed", "B")]
    );
    w.encode(Up::Ask { epoch: 6 });
    assert_eq!(
        decode(&mut w, complete),
        [created("turn-4", 6), done("turn-4", "completed", "")],
        "a turn the model declined still answers its ask"
    );
}

#[test]
fn input_transcription_is_set_up_only_for_steering() {
    let setup = |transcribe: bool| {
        let sent = sent_json(wire().configure("p", &[], transcribe));
        sent[0]["setup"].clone()
    };
    assert!(setup(false).get("inputAudioTranscription").is_none());
    let steer = setup(true);
    assert_eq!(steer["inputAudioTranscription"], json!({}));
    assert_eq!(steer["outputAudioTranscription"], json!({}));
    let detection = &steer["realtimeInputConfig"]["automaticActivityDetection"];
    assert_eq!(detection["disabled"], true);
}

#[test]
fn the_input_transcript_adds_up_until_its_turn_ends() {
    let mut w = wire();
    let heard = |t: &str| json!({"serverContent": {"inputTranscription": {"text": t}}});
    let transcript = |text: &str, is_final: bool| Down::Transcript {
        text: text.into(),
        is_final,
    };
    w.encode(Up::Ask { epoch: 1 });
    assert_eq!(decode(&mut w, heard("wait ")), [transcript("wait ", false)]);
    assert_eq!(
        decode(&mut w, heard("a moment")),
        [transcript("wait a moment", false)],
        "the person's words open no turn"
    );
    assert_eq!(
        decode(&mut w, json!({"serverContent": {"turnComplete": true}})),
        [
            transcript("wait a moment", true),
            created("turn-1", 1),
            done("turn-1", "completed", "")
        ]
    );
    assert_eq!(decode(&mut w, heard("ok")), [transcript("ok", false)]);
}

#[test]
fn withdrawn_calls_end_their_turn_cancelled() {
    let mut w = wire();
    w.encode(Up::Ask { epoch: 1 });
    let calls = json!({"toolCall": {"functionCalls": [
        {"id": "a", "name": "pick", "args": {"object": "apple"}},
        {"id": "b", "name": "hold"},
    ]}});
    assert_eq!(decode(&mut w, calls), [created("turn-1", 1)]);
    decode(&mut w, json!({"toolCallCancellation": {"ids": ["a"]}}));
    let ended = decode(&mut w, json!({"serverContent": {"turnComplete": true}}));
    let [Down::Done { status, calls, .. }] = &ended[..] else {
        panic!("{ended:?}");
    };
    assert_eq!(status, "cancelled");
    assert_eq!(
        *calls,
        [json!({"id": "b", "type": "function", "function": {"name": "hold", "arguments": "{}"}})]
    );
    let out = sent_json(w.encode(Up::Output {
        call: "b".into(),
        said: "not run".into(),
    }));
    assert_eq!(
        out,
        [
            json!({"toolResponse": {"functionResponses": [{"id": "b", "name": "hold",
            "response": {"result": "not run", "scheduling": "SILENT"}}]}})
        ]
    );
}

#[test]
fn only_an_ask_completes_a_turn() {
    let mut w = wire();
    let note = sent_json(w.encode(Up::Note("[runtime] stopped".into())));
    assert_eq!(note[0]["clientContent"]["turnComplete"], false);
    let image = json!({"type": "image_url", "image_url": {"url": "data:image/jpeg;base64,AAAA"}});
    let images = sent_json(w.encode(Up::Images(vec![image])));
    let part = &images[0]["clientContent"]["turns"][0]["parts"][0];
    assert_eq!(
        part,
        &json!({"inlineData": {"mimeType": "image/jpeg", "data": "AAAA"}})
    );
    assert_eq!(images[0]["clientContent"]["turnComplete"], false);
    assert!(w.encode(Up::Cancel(None)).is_empty());
    assert!(w.encode(Up::Cancel(Some("turn-1".into()))).is_empty());
    let ask = sent_json(w.encode(Up::Ask { epoch: 1 }));
    assert_eq!(ask, [json!({"clientContent": {"turnComplete": true}})]);
}

#[test]
fn frames_are_binary_or_text_and_a_close_is_reported() {
    let mut w = wire();
    assert!(!w.ready());
    let ok = Message::binary(br#"{"setupComplete": {}}"#.to_vec());
    assert!(w.decode(&ok).is_empty());
    assert!(w.ready());
    let garbage = Message::binary(vec![0xff, 0xfe]);
    assert_eq!(
        w.decode(&garbage),
        [Down::Error("an event is not JSON".into())]
    );
    let frame = tungstenite::protocol::CloseFrame {
        code: tungstenite::protocol::frame::coding::CloseCode::Policy,
        reason: "quota".into(),
    };
    assert_eq!(
        w.decode(&Message::Close(Some(frame))),
        [Down::Error("closed: 1008 quota".into())]
    );
}

#[test]
fn keys_go_only_in_a_header_over_wss_or_to_loopback() {
    let check_url = |url: &str, header: Option<&str>| {
        let mut endpoint = Endpoint::openai(url, MODEL, Some(Key("gk-test".into())));
        endpoint
            .headers
            .extend(header.map(|h| (h.to_string(), "secret".to_string())));
        check::<GeminiWire>(&endpoint)
    };
    assert_eq!(
        check_url(URL, None).unwrap(),
        URL,
        "no key or model in the URL"
    );
    assert!(check_url("ws://192.0.2.10/ws/live", None).is_err());
    assert!(check_url("ws://127.0.0.1:9/ws/live", None).is_ok());
    assert!(check_url("https://127.0.0.1:9/ws/live", None).is_err());
    let both = check_url(URL, Some("X-Goog-Api-Key")).unwrap_err();
    assert!(both.to_string().contains("x-goog-api-key"), "{both}");
    for field in ["model", "tools", "realtimeInputConfig", "systemInstruction"] {
        let mut endpoint = Endpoint::openai(URL, MODEL, None);
        endpoint.extra.insert(field.into(), json!({}));
        let err = check::<GeminiWire>(&endpoint).unwrap_err();
        assert!(err.to_string().contains(field), "{err}");
    }
}

#[test]
fn the_loudness_gate_needs_a_run_of_chunks() {
    let mut gate = Gate::default();
    assert_eq!(gate.hear(&chunk(true)), None);
    assert_eq!(gate.hear(&chunk(false)), None, "one loud chunk is a click");
    for _ in 1..ONSET {
        assert_eq!(gate.hear(&chunk(true)), None);
    }
    assert_eq!(gate.hear(&chunk(true)), Some(true));
    for _ in 1..OFFSET {
        assert_eq!(gate.hear(&chunk(false)), None);
    }
    assert_eq!(gate.hear(&chunk(true)), None, "a pause is not the end");
    for _ in 1..OFFSET {
        assert_eq!(gate.hear(&chunk(false)), None);
    }
    assert_eq!(gate.hear(&chunk(false)), Some(false));
    assert_eq!(gate.hear(&[]), None);
}
