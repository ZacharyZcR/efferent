//! Loopback providers exercise the real RoomTidy pack and realtime loop.
use std::{
    path::PathBuf,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicUsize, Ordering},
    },
    time::Duration,
};

use efferent::{
    Error,
    approval::Approver,
    driver::{Capabilities, Driver, Observation},
    ext::Hello,
    log::Log,
    model::Endpoint,
    pack::{
        room_tidy::{Control, RoomTidy},
        universal::Perception,
    },
    realtime::{self, GeminiWire, OpenAiWire},
    robot::GoalState,
    runner::Runner,
    session::{Ctx, Listen},
};
use futures_util::{SinkExt, StreamExt};
use serde_json::{Value, json};
use tokio::{
    net::{TcpListener, TcpStream},
    sync::{Notify, Semaphore, mpsc},
    task::JoinHandle,
};
use tokio_tungstenite::{WebSocketStream, tungstenite::Message};

const LIMIT: Duration = Duration::from_secs(10);
const JPEG: &[u8] = &[0xff, 0xd8, 0xff, 0xd9];

#[derive(Clone, Copy, Debug)]
enum Provider {
    OpenAi,
    Gemini,
}

struct CameraRobot {
    caps: Capabilities,
    finished: AtomicBool,
    changed: Notify,
    block_image: AtomicBool,
    image_error: AtomicBool,
    image_permits: Semaphore,
    cameras: Mutex<Vec<String>>,
}

impl CameraRobot {
    fn new(hello: &Hello) -> Self {
        Self {
            caps: hello.capabilities.base.clone(),
            finished: AtomicBool::new(false),
            changed: Notify::new(),
            block_image: AtomicBool::new(false),
            image_error: AtomicBool::new(false),
            image_permits: Semaphore::new(0),
            cameras: Mutex::new(Vec::new()),
        }
    }
    fn complete(&self) {
        self.finished.store(true, Ordering::SeqCst);
        self.changed.notify_waiters();
    }
}

impl Driver for CameraRobot {
    fn capabilities(&self) -> &Capabilities {
        &self.caps
    }
    async fn start(&self, _command: &str, _args: Value) -> Result<String, Error> {
        self.finished.store(false, Ordering::SeqCst);
        Ok("goal".into())
    }
    async fn goal(&self, _id: &str, wait: Duration) -> Result<GoalState, Error> {
        if !self.finished.load(Ordering::SeqCst) {
            let _ = tokio::time::timeout(wait, self.changed.notified()).await;
        }
        Ok(GoalState {
            status: if self.finished.load(Ordering::SeqCst) {
                "succeeded"
            } else {
                "executing"
            }
            .into(),
            message: String::new(),
            pos_err_mm: json!(0),
            result: json!({"holding":true}),
        })
    }
    async fn cancel_goal(&self, _id: &str) -> Result<String, Error> {
        self.complete();
        Ok("canceled".into())
    }
    async fn alive(&self) -> Result<(), Error> {
        Ok(())
    }
    async fn observe(&self, what: &str, args: Value) -> Result<Observation, Error> {
        match what {
            "state" => Ok(Observation::Json(json!({
                "base":{"x":0.,"y":0.,"yaw":0.,"lin":0.,"ang":0.},
                "left":{"tcp":{"pos":[0.3,0.18,0.9],"quat_xyzw":[0.,0.,0.,1.]}},
                "right":{"tcp":{"pos":[0.3,-0.18,0.9],"quat_xyzw":[0.,0.,0.,1.]}}
            }))),
            "image" => {
                self.cameras
                    .lock()
                    .unwrap()
                    .push(args["camera"].as_str().unwrap().into());
                if self.block_image.load(Ordering::SeqCst) {
                    self.image_permits.acquire().await.unwrap().forget();
                }
                if self.image_error.load(Ordering::SeqCst) {
                    return Err(Error::new("camera disconnected"));
                }
                Ok(Observation::Bytes(JPEG.into()))
            }
            "camera_info" => Ok(Observation::Json(json!({
                "camera":args["camera"],"width":2,"height":2,
                "intrinsics":{"fx":1.,"fy":1.,"cx":1.,"cy":1.},
                "extrinsics":{"pos":[0.3,0.18,0.9],"rot_world_from_cam":[[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]]}
            }))),
            _ => Err(Error::new("unsupported observation")),
        }
    }
}

struct Rig {
    provider: Provider,
    socket: WebSocketStream<TcpStream>,
    seen: Vec<Value>,
    mic: mpsc::Sender<Vec<u8>>,
    robot: Arc<CameraRobot>,
    session: JoinHandle<()>,
    log: PathBuf,
}

impl Rig {
    async fn new(provider: Provider) -> Self {
        let hello = Hello {
            driver:"camera-fixture".into(), robot:None, deadman_ms:500, recover:false, simulated:true,
            capabilities:serde_json::from_value(json!({
                "driver":"camera-fixture","robot":"room","drawer":true,
                "commands":(["drive","move_ee","grip","look_head"].map(|name|json!({"name":name,"resumable":true}))),
                "observations":["state","image","camera_info"],
                "workspace":{"arms":2,"x":[0.16,0.46],"y":[-0.31,0.31],"z":[0.67,1.1]}
            })).unwrap(),
        };
        let robot = Arc::new(CameraRobot::new(&hello));
        let pack = RoomTidy::with_control(&hello, Perception::Vision, Control::Raw).unwrap();
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let url = format!("ws://{}", listener.local_addr().unwrap());
        let (client, server) = tokio::join!(tokio_tungstenite::connect_async(&url), async {
            tokio_tungstenite::accept_async(listener.accept().await.unwrap().0)
                .await
                .unwrap()
        });
        let endpoint = Endpoint::openai(&url, "fixture", None);
        let (events_tx, events) = mpsc::unbounded_channel();
        let runner = Arc::new(Runner::new(robot.clone(), events_tx));
        static RUN: AtomicUsize = AtomicUsize::new(0);
        let log = std::env::temp_dir().join(format!(
            "efferent-room-feedback-{}-{}.jsonl",
            std::process::id(),
            RUN.fetch_add(1, Ordering::SeqCst)
        ));
        let ctx = Arc::new(Ctx::with_pack(
            robot.clone(),
            runner,
            pack,
            Approver::Off,
            Log::create(&log).unwrap(),
        ));
        let (mic, mic_rx) = mpsc::channel(16);
        let (speaker, _played) = mpsc::unbounded_channel();
        let socket = client.unwrap().0;
        let session = match provider {
            Provider::OpenAi => tokio::spawn(realtime::run(
                ctx,
                OpenAiWire::new(&endpoint),
                socket,
                Listen::Stop,
                mic_rx,
                speaker,
                events,
            )),
            Provider::Gemini => tokio::spawn(realtime::run(
                ctx,
                GeminiWire::new(&endpoint),
                socket,
                Listen::Stop,
                mic_rx,
                speaker,
                events,
            )),
        };
        let mut rig = Self {
            provider,
            socket: server,
            seen: Vec::new(),
            mic,
            robot,
            session,
            log,
        };
        rig.next().await;
        if matches!(provider, Provider::Gemini) {
            rig.send(json!({"setupComplete":{}})).await;
        }
        rig
    }
    async fn send(&mut self, event: Value) {
        self.socket
            .send(Message::text(event.to_string()))
            .await
            .unwrap();
    }
    async fn next(&mut self) -> Value {
        loop {
            let message = tokio::time::timeout(LIMIT, self.socket.next())
                .await
                .expect("client response timed out")
                .unwrap()
                .unwrap();
            if let Message::Text(text) = message {
                let event: Value = serde_json::from_str(&text).unwrap();
                self.seen.push(event.clone());
                return event;
            }
        }
    }
    fn is_ask(&self, event: &Value) -> bool {
        match self.provider {
            Provider::OpenAi => event["type"] == "response.create",
            Provider::Gemini => event["clientContent"]["turnComplete"] == true,
        }
    }
    async fn ask(&mut self) -> Value {
        loop {
            let event = self.next().await;
            if self.is_ask(&event) {
                return event;
            }
        }
    }
    async fn speak(&mut self, finish: bool) {
        match self.provider {
            Provider::OpenAi => {
                self.send(json!({"type":"input_audio_buffer.speech_started"}))
                    .await;
                if finish {
                    self.send(json!({"type":"input_audio_buffer.committed"}))
                        .await;
                }
            }
            Provider::Gemini => {
                let loud: Vec<u8> = (0..2400)
                    .flat_map(|i| (if i % 2 == 0 { 10000_i16 } else { -10000_i16 }).to_le_bytes())
                    .collect();
                for _ in 0..2 {
                    self.mic.send(loud.clone()).await.unwrap();
                }
                if finish {
                    for _ in 0..6 {
                        self.mic.send(vec![0; 4800]).await.unwrap();
                    }
                }
            }
        }
    }
    async fn motion(&mut self, asked: Option<Value>, id: &str, name: &str, args: Value) {
        let ask = match asked {
            Some(ask) => ask,
            None => {
                self.speak(true).await;
                self.ask().await
            }
        };
        match self.provider {
            Provider::OpenAi => {
                self.send(json!({"type":"response.created","response":{"id":id,"metadata":ask["response"]["metadata"]}})).await;
                self.send(json!({"type":"response.done","response":{"id":id,"status":"completed","output":[{"type":"function_call","call_id":id,"name":name,"arguments":args.to_string()}]}})).await;
            }
            Provider::Gemini => {
                self.send(
                    json!({"toolCall":{"functionCalls":[{"id":id,"name":name,"args":args}]}}),
                )
                .await;
                self.send(json!({"serverContent":{"turnComplete":true}}))
                    .await;
            }
        }
        loop {
            let event = self.next().await;
            if event["item"]["call_id"] == id
                || event["toolResponse"]["functionResponses"][0]["id"] == id
            {
                break;
            }
        }
    }
    fn parts<'a>(&self, event: &'a Value) -> Option<&'a Vec<Value>> {
        match self.provider {
            Provider::OpenAi => event.pointer("/item/content")?.as_array(),
            Provider::Gemini => event.pointer("/clientContent/turns/0/parts")?.as_array(),
        }
    }
    fn text(&self) -> String {
        self.seen
            .iter()
            .filter_map(|event| self.parts(event))
            .flatten()
            .filter_map(|part| part["text"].as_str())
            .collect::<Vec<_>>()
            .join("\n")
    }
    fn images(&self) -> Vec<&Value> {
        self.seen
            .iter()
            .filter_map(|event| self.parts(event))
            .flatten()
            .filter(|part| {
                part["type"] == "input_image" || part["inlineData"]["mimeType"] == "image/jpeg"
            })
            .collect()
    }
    async fn end(mut self) {
        self.socket.close(None).await.unwrap();
        tokio::time::timeout(LIMIT, &mut self.session)
            .await
            .expect("session failed to shut down")
            .unwrap();
        std::fs::remove_file(&self.log).unwrap();
    }
}

#[tokio::test]
async fn both_providers_receive_the_moving_arms_wrist_before_next_response() {
    for provider in [Provider::OpenAi, Provider::Gemini] {
        let mut rig = Rig::new(provider).await;
        let mut asked = None;
        for (id, name, args, camera) in [
            (
                "move",
                "delta_ee",
                json!({"arm":"left","dpos":[0.01,0.,0.],"frame":"tcp"}),
                "left_wrist",
            ),
            (
                "grip",
                "grip",
                json!({"arm":"right","action":"close"}),
                "right_wrist",
            ),
        ] {
            rig.motion(asked.take(), id, name, args).await;
            rig.robot.complete();
            asked = Some(rig.ask().await);
            assert!(
                rig.text().contains(camera),
                "{provider:?}: next response missed {camera}: {}",
                rig.text()
            );
            assert_eq!(rig.robot.cameras.lock().unwrap().last().unwrap(), camera);
        }
        assert_eq!(
            rig.images().len(),
            2,
            "{provider:?}: one image per completed motion"
        );
        for image in rig.images() {
            let encoded = "/9j/2Q==";
            match provider {
                Provider::OpenAi => assert_eq!(
                    image["image_url"],
                    format!("data:image/jpeg;base64,{encoded}")
                ),
                Provider::Gemini => assert_eq!(image["inlineData"]["data"], encoded),
            }
        }
        rig.end().await;
    }
}

#[tokio::test]
async fn camera_errors_reach_both_providers_without_losing_completion() {
    for provider in [Provider::OpenAi, Provider::Gemini] {
        let mut rig = Rig::new(provider).await;
        rig.robot.image_error.store(true, Ordering::SeqCst);
        rig.motion(
            None,
            "close",
            "grip",
            json!({"arm":"left","action":"close"}),
        )
        .await;
        rig.robot.complete();
        rig.ask().await;
        let note = rig.text();
        assert!(note.contains("camera disconnected"), "{provider:?}: {note}");
        assert!(
            note.contains("done:"),
            "{provider:?}: lost job outcome: {note}"
        );
        assert!(rig.images().is_empty());
        rig.end().await;
    }
}

#[tokio::test]
async fn both_providers_keep_listening_and_discard_a_barged_in_camera_read() {
    for provider in [Provider::OpenAi, Provider::Gemini] {
        let mut rig = Rig::new(provider).await;
        rig.robot.block_image.store(true, Ordering::SeqCst);
        rig.motion(
            None,
            "move",
            "move_ee",
            json!({"arm":"left","pos":[0.31,0.18,0.9]}),
        )
        .await;
        rig.robot.complete();
        tokio::time::timeout(LIMIT, async {
            while rig.robot.cameras.lock().unwrap().is_empty() {
                tokio::time::sleep(Duration::from_millis(2)).await;
            }
        })
        .await
        .expect("automatic camera read never began");
        rig.speak(true).await;
        rig.ask().await;
        assert!(
            rig.images().is_empty(),
            "{provider:?}: stale camera sent after barge-in"
        );
        rig.robot.image_permits.add_permits(1);
        // Use the audio pipeline as a barrier after releasing a stale read.
        rig.mic.send(vec![0; 2]).await.unwrap();
        loop {
            let event = rig.next().await;
            assert!(
                !rig.is_ask(&event),
                "{provider:?}: stale read asked for an extra response"
            );
            if event["audio"] == "AAA=" || event["realtimeInput"]["audio"]["data"] == "AAA=" {
                break;
            }
        }
        assert!(
            rig.images().is_empty(),
            "{provider:?}: late image leaked into the new utterance"
        );
        rig.end().await;
    }
}
