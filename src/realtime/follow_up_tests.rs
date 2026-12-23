//! Exercise the runner/event boundary independently of either provider's protocol.
use super::*;
use crate::approval::Approver;
use crate::driver::{Capabilities, Observation};
use crate::ext::Hello;
use crate::log::Log;
use crate::pack::room_tidy::{Control, RoomTidy};
use crate::pack::universal::Perception;
use crate::robot::GoalState;
use crate::runner::Runner;
use tokio::sync::oneshot;
use tokio::time::timeout;

const LIMIT: Duration = Duration::from_secs(2);
type Frame = oneshot::Sender<Result<Observation, Error>>;

struct Robot {
    caps: Capabilities,
    reads: mpsc::UnboundedSender<(String, Frame)>,
}

impl Driver for Robot {
    fn capabilities(&self) -> &Capabilities {
        &self.caps
    }
    async fn start(&self, command: &str, _: Value) -> Result<String, Error> {
        Ok(command.into())
    }
    async fn goal(&self, _: &str, _: Duration) -> Result<GoalState, Error> {
        Ok(GoalState {
            status: "succeeded".into(),
            message: String::new(),
            pos_err_mm: json!(0),
            result: json!({}),
        })
    }
    async fn cancel_goal(&self, _: &str) -> Result<String, Error> {
        Ok("canceled".into())
    }
    async fn alive(&self) -> Result<(), Error> {
        Ok(())
    }
    async fn observe(&self, what: &str, args: Value) -> Result<Observation, Error> {
        match what {
            "state" => Ok(Observation::Json(json!({
                "base":{"x":0.,"y":0.,"yaw":0.,"lin":0.,"ang":0.}
            }))),
            "image" => {
                let (tx, rx) = oneshot::channel();
                self.reads
                    .send((args["camera"].as_str().unwrap().into(), tx))
                    .unwrap();
                rx.await.unwrap()
            }
            "camera_info" => Ok(Observation::Json(json!({
                "camera":args["camera"],"intrinsics":{"fx":2.,"fy":2.,"cx":1.,"cy":1.},
                "extrinsics":{"pos":[0.,0.,0.],"rot_world_from_cam":[[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]]}
            }))),
            _ => panic!("unexpected observation {what}"),
        }
    }
}

struct Rig {
    rt: Realtime<Robot, RoomTidy, OpenAiWire>,
    events: mpsc::UnboundedReceiver<Event>,
    reads: mpsc::UnboundedReceiver<(String, Frame)>,
    out: mpsc::UnboundedReceiver<Queued>,
}

impl Rig {
    fn new(perception: Perception) -> Self {
        let hello = Hello {
            driver: "test".into(), robot: None, simulated: true, recover: false, deadman_ms: 500,
            capabilities: serde_json::from_value(json!({
                "driver":"test","robot":"room","drawer":true,
                "commands":(["drive","grip","move_ee","look_head"].map(|name|json!({"name":name,"resumable":true}))),
                "observations":["state","image","camera_info"],
                "workspace":{"arms":2,"x":[0.16,0.46],"y":[-0.31,0.31],"z":[0.67,1.1]}
            })).unwrap(),
        };
        let pack = RoomTidy::with_control(&hello, perception, Control::Raw).unwrap();
        let (tx, reads) = mpsc::unbounded_channel();
        let robot = Arc::new(Robot {
            caps: hello.capabilities.base,
            reads: tx,
        });
        let (tx, events) = mpsc::unbounded_channel();
        let runner = Arc::new(Runner::new(robot.clone(), tx));
        let log = Log::create(std::path::Path::new("/dev/null")).unwrap();
        let ctx = Arc::new(Ctx::with_pack(robot, runner, pack, Approver::Off, log));
        let (out, rx) = mpsc::unbounded_channel();
        let rt = Realtime {
            ctx,
            out,
            wire: OpenAiWire::new(&Endpoint::openai(openai::URL, openai::MODEL, None)),
            speaker: mpsc::unbounded_channel().0,
            echo: Echo::default(),
            gate: None,
            responses: HashSet::new(),
            batch: None,
            follow_up: None,
            cancelled: FuturesUnordered::new(),
            rounds: 0,
            last_progress: None,
            listen: Listen::Stop,
            steer_due: None,
            speaking: false,
            stop_heard: false,
        };
        Self {
            rt,
            events,
            reads,
            out: rx,
        }
    }

    async fn run_calls(&mut self, calls: &[Value]) -> Event {
        self.rt.created("r".into(), None);
        self.rt.done("r", "completed", "", calls);
        let event = timeout(LIMIT, async {
            loop {
                let event = self.events.recv().await.unwrap();
                if matches!(event, Event::Ended { .. }) {
                    break event;
                }
                self.rt.job_event(event);
            }
        })
        .await
        .unwrap();
        assert!(
            matches!(self.next(), Some(Up::Output { said, .. }) if said.starts_with("started grip"))
        );
        event
    }

    async fn pending(&mut self, arm: &str) -> Frame {
        let event = self.run_calls(&[grip(arm)]).await;
        self.rt.job_event(event);
        assert!(self.rt.ctx.runner.job().is_none());
        assert!(matches!(self.next(), Some(Up::Note(s)) if s.contains("done:")));
        assert!(self.out.is_empty(), "asked before the wrist read completed");
        let (camera, frame) = timeout(LIMIT, self.reads.recv()).await.unwrap().unwrap();
        assert_eq!(camera, format!("{arm}_wrist"));
        frame
    }

    async fn finish(&mut self) {
        let result = timeout(LIMIT, follow_up_done(&mut self.rt.follow_up))
            .await
            .unwrap();
        self.rt.finish_follow_up(result);
    }

    fn next(&mut self) -> Option<Up> {
        while let Ok(queued) = self.out.try_recv() {
            if let Some(up) = self.rt.current(queued) {
                return Some(up);
            }
        }
        None
    }

    fn only_ask(&mut self) {
        assert_eq!(
            self.next().unwrap(),
            Up::Ask {
                epoch: self.rt.ctx.runner.epoch()
            }
        );
        assert!(self.out.is_empty());
    }
}

fn grip(arm: &str) -> Value {
    let args = json!({"arm":arm,"action":"close"});
    json!({"id":"g","function":{"name":"grip","arguments":args.to_string()}})
}

#[tokio::test]
async fn barge_in_cancels_a_slow_read_but_keeps_the_completion_note() {
    let mut r = Rig::new(Perception::Vision);
    let mut frame = r.pending("right").await;
    r.rt.hear(vec![0; 4800]).await;
    assert!(matches!(r.next(), Some(Up::Audio(_))));
    r.rt.down(Down::SpeechStarted {
        audio_start_ms: None,
    })
    .await;
    timeout(LIMIT, frame.closed()).await.unwrap();
    assert!(r.out.is_empty());
    r.rt.committed(None);
    r.only_ask();
}

#[tokio::test]
async fn stale_and_unsuccessful_jobs_and_oracle_never_read_the_camera() {
    for outcome in [
        Some(Outcome::Failed {
            error: "stalled".into(),
        }),
        Some(Outcome::Cancelled),
        Some(Outcome::Aborted {
            error: "lost".into(),
            fault: None,
        }),
        None,
    ] {
        let perception = if outcome.is_some() {
            Perception::Vision
        } else {
            Perception::Oracle
        };
        let mut r = Rig::new(perception);
        let event = r.run_calls(&[grip("left")]).await;
        r.rt.job_event(Event::Ended {
            job: 99,
            outcome: Outcome::Done {
                result: json!({"plan":{"arm":"left"}}),
            },
        });
        assert_eq!(r.rt.ctx.runner.job(), Some(1));
        assert!(r.out.is_empty());
        r.rt.job_event(match outcome {
            Some(outcome) => Event::Ended { job: 1, outcome },
            None => event,
        });
        assert!(matches!(r.next(), Some(Up::Note(_))));
        r.only_ask();
        tokio::task::yield_now().await;
        assert!(r.reads.is_empty());
    }
}

fn jpeg() -> Observation {
    Observation::Bytes(vec![0xff, 0xd8, 0xff, 0xd9])
}

#[tokio::test]
async fn calibration_and_image_or_read_error_precede_one_ask() {
    for success in [true, false] {
        let mut r = Rig::new(Perception::Vision);
        let frame = r.pending("left").await;
        r.rt.ask(); // A batch tail must not wake the model ahead of the camera.
        assert!(r.out.is_empty());
        frame
            .send(if success {
                Ok(jpeg())
            } else {
                Err(Error::new("lens offline"))
            })
            .unwrap();
        r.finish().await;
        let Some(Up::Note(note)) = r.next() else {
            panic!("missing camera result")
        };
        if success {
            assert!(note.contains("left_wrist") && note.contains("intrinsics"));
            assert!(matches!(r.next(), Some(Up::Images(parts)) if parts.len() == 1));
        } else {
            assert!(note.contains("lens offline"));
        }
        r.only_ask();
    }
}

#[tokio::test]
async fn fault_and_commit_without_onset_cancel_the_read() {
    for fault in [true, false] {
        let mut r = Rig::new(Perception::Vision);
        let mut frame = r.pending("left").await;
        if fault {
            r.rt.job_event(Event::Fault(Error::new("lost robot")));
            assert!(matches!(r.next(), Some(Up::Note(s)) if s.contains("lost robot")));
        } else {
            r.rt.committed(None);
        }
        timeout(LIMIT, frame.closed()).await.unwrap();
        r.only_ask();
    }
}

#[tokio::test]
async fn a_new_job_replaces_a_pending_capture() {
    let mut r = Rig::new(Perception::Vision);
    let old = r.pending("left").await;
    let new = r.pending("right").await;
    assert!(old.is_closed());
    new.send(Ok(jpeg())).unwrap();
    r.finish().await;
    assert!(matches!(r.next(), Some(Up::Note(s)) if s.contains("right_wrist")));
    assert!(matches!(r.next(), Some(Up::Images(_))));
    r.only_ask();
}

#[tokio::test]
async fn newer_epoch_discards_even_queued_images_and_ask() {
    for onset in [true, false] {
        let mut r = Rig::new(Perception::Vision);
        r.pending("right").await.send(Ok(jpeg())).unwrap();
        r.finish().await;
        assert!(matches!(r.next(), Some(Up::Note(_))));
        if onset {
            r.rt.barge_in("server_vad", None).await;
        }
        r.rt.committed(None);
        r.only_ask();
    }
}

#[tokio::test]
async fn shutdown_joins_the_read_without_a_camera_reply() {
    let mut r = Rig::new(Perception::Vision);
    let frame = r.pending("left").await;
    timeout(LIMIT, r.rt.shutdown()).await.unwrap();
    assert!(frame.is_closed());
    assert!(r.out.is_empty());
}

#[tokio::test]
async fn job_end_can_abandon_a_batch_tail_without_aborting_its_own_follow_up() {
    let mut r = Rig::new(Perception::Vision);
    let look = json!({"id":"look","function":{"name":"look","arguments":r#"{"camera":"head"}"#}});
    let ended = r.run_calls(&[grip("right"), look]).await;
    let (camera, mut head) = timeout(LIMIT, r.reads.recv()).await.unwrap().unwrap();
    assert_eq!(camera, "head");
    r.rt.job_event(ended);
    timeout(LIMIT, head.closed()).await.unwrap();
    assert!(
        matches!(r.next(), Some(Up::Output {call, said}) if call == "look" && said.starts_with("abandoned"))
    );
    assert!(matches!(r.next(), Some(Up::Note(note)) if note.contains("job 1 done")));
    let (camera, wrist) = timeout(LIMIT, r.reads.recv()).await.unwrap().unwrap();
    assert_eq!(camera, "right_wrist");
    wrist.send(Ok(jpeg())).unwrap();
    r.finish().await;
    assert!(matches!(r.next(), Some(Up::Note(s)) if s.contains("right_wrist")));
    assert!(matches!(r.next(), Some(Up::Images(parts)) if parts.len() == 1));
    r.only_ask();
}
