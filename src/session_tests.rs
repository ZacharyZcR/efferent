//! Session flow against a scripted model and the fake robot. The model writes
//! to the robot's command log, so one timeline shows model requests, dropped
//! turns and robot commands in the order they happened.

use std::collections::VecDeque;
use std::path::PathBuf;
use std::sync::atomic::{AtomicUsize, Ordering};

use super::*;
use crate::robot::SceneObject;
use crate::runner::tests::Fake;

/// Answers from a script, each reply after a delay in ms.
struct Scripted {
    robot: Arc<Fake>,
    replies: Mutex<VecDeque<(u64, Value)>>,
    asked: Mutex<Vec<Vec<Value>>>,
}

/// Notes on the timeline when a request is dropped before it answered.
struct Pending<'a> {
    robot: &'a Fake,
    n: usize,
    answered: bool,
}

impl Drop for Pending<'_> {
    fn drop(&mut self) {
        if !self.answered {
            note(self.robot, format!("model {} dropped", self.n));
        }
    }
}

fn note(robot: &Fake, line: String) {
    robot.log.lock().unwrap().push(line);
}

impl Model for Scripted {
    fn name(&self) -> &str {
        "scripted"
    }

    async fn complete(&self, messages: &[Value], _tools: &Value) -> Result<Value, crate::Error> {
        let n = {
            let mut asked = self.asked.lock().unwrap();
            asked.push(messages.to_vec());
            asked.len()
        };
        note(&self.robot, format!("model {n} asked"));
        let (delay, reply) = self
            .replies
            .lock()
            .unwrap()
            .pop_front()
            .unwrap_or((0, text("script over")));
        let mut pending = Pending {
            robot: &self.robot,
            n,
            answered: false,
        };
        tokio::time::sleep(Duration::from_millis(delay)).await;
        pending.answered = true;
        Ok(reply)
    }
}

fn text(content: &str) -> Value {
    json!({"role": "assistant", "content": content})
}

fn calls(calls: &[(&str, &str, Value)]) -> Value {
    let calls: Vec<Value> = calls
        .iter()
        .map(|(id, name, args)| json!({"id": id, "type": "function", "function": {"name": name, "arguments": args.to_string()}}))
        .collect();
    json!({"role": "assistant", "content": null, "tool_calls": calls})
}

fn fruit() -> Fake {
    let object = |name: &str, y: f64| SceneObject {
        name: name.into(),
        pos_base: [0.43, y, 0.67],
    };
    Fake {
        objects: vec![
            object("apple_b01_00", 0.15),
            object("tangerine_b01_00", -0.13),
        ],
        ..Fake::default()
    }
}

struct Harness<M: Model = Scripted> {
    robot: Arc<Fake>,
    ctx: Arc<Ctx<Fake, M>>,
    said: mpsc::Sender<Heard>,
    session: JoinHandle<()>,
    log: PathBuf,
}

impl Harness {
    fn start(fake: Fake, replies: Vec<(u64, Value)>) -> Harness {
        let robot = Arc::new(fake);
        let model = Scripted {
            robot: robot.clone(),
            replies: Mutex::new(replies.into()),
            asked: Mutex::default(),
        };
        Harness::with_model(robot, model)
    }

    /// The conversation the model saw on its `n`th request (from 1).
    fn asked(&self, n: usize) -> Vec<Value> {
        self.ctx.model.asked.lock().unwrap()[n - 1].clone()
    }
}

impl<M: Model> Harness<M> {
    fn with_model(robot: Arc<Fake>, model: M) -> Harness<M> {
        static RUN: AtomicUsize = AtomicUsize::new(0);
        let (events_tx, events_rx) = mpsc::unbounded_channel();
        let runner = Arc::new(Runner::new(robot.clone(), events_tx));
        let log = std::env::temp_dir().join(format!(
            "efferent-session-{}-{}.jsonl",
            std::process::id(),
            RUN.fetch_add(1, Ordering::SeqCst)
        ));
        let ctx = Arc::new(Ctx::new(
            robot.clone(),
            runner,
            model,
            Approver::Off,
            Log::create(&log).unwrap(),
        ));
        let (said, said_rx) = mpsc::channel(16);
        let session = tokio::spawn(Session::new(ctx.clone()).run(said_rx, events_rx));
        Harness {
            robot,
            ctx,
            said,
            session,
            log,
        }
    }

    async fn say(&self, text: &str) {
        self.said.send(Heard::typed(text)).await.unwrap();
    }

    fn timeline(&self) -> Vec<String> {
        self.robot.commands()
    }

    /// Index of the first timeline line starting with `prefix`.
    fn at(&self, prefix: &str) -> Option<usize> {
        self.timeline().iter().position(|l| l.starts_with(prefix))
    }

    async fn until(&self, prefix: &str) -> usize {
        for _ in 0..400 {
            if let Some(i) = self.at(prefix) {
                return i;
            }
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        panic!("never saw {prefix:?} in {:?}", self.timeline());
    }

    fn kinds(&self) -> Vec<String> {
        std::fs::read_to_string(&self.log)
            .unwrap()
            .lines()
            .map(|l| {
                serde_json::from_str::<Value>(l).unwrap()["kind"]
                    .as_str()
                    .unwrap()
                    .to_string()
            })
            .collect()
    }
}

impl<M: Model> Drop for Harness<M> {
    fn drop(&mut self) {
        self.session.abort();
        let _ = std::fs::remove_file(&self.log);
    }
}

fn content(message: &Value) -> &str {
    message["content"].as_str().unwrap_or("")
}

#[tokio::test]
async fn speaking_during_motion_holds_before_the_model_plans_again() {
    let h = Harness::start(
        fruit(),
        vec![
            (0, calls(&[("c1", "pick", json!({"object": "apple"}))])),
            (0, calls(&[("c2", "pick", json!({"object": "tangerine"}))])),
        ],
    );
    h.say("bring me an apple").await;
    h.until("move_ee g1 returned").await;
    h.say("no, the tangerine").await;
    let second_move = h.until("move_ee g2").await;

    let cancel = h
        .at("cancel_goal g1")
        .expect("the apple goal was cancelled");
    let replan = h.at("model 2 asked").unwrap();
    assert!(
        cancel < replan && replan < second_move,
        "{:?}",
        h.timeline()
    );
    assert!(
        h.timeline()[second_move].contains("right"),
        "the tangerine is on the right"
    );

    let seen = h.asked(2);
    let last = content(seen.last().unwrap());
    assert!(
        last.contains("no, the tangerine") && last.contains("was stopped"),
        "{last}"
    );

    // The log tells the same story: the hold comes before the new plan.
    let kinds = h.kinds();
    let spoke = kinds.iter().rposition(|k| k == "person").unwrap();
    let rest: Vec<&str> = kinds[spoke..]
        .iter()
        .map(String::as_str)
        .filter(|k| ["person", "hold", "model"].contains(k))
        .collect();
    assert_eq!(rest[..3], ["person", "hold", "model"]);
}

#[tokio::test]
async fn a_call_left_dangling_by_an_abandoned_turn_is_answered_and_never_runs() {
    let fake = Fake {
        find_delay: Duration::from_millis(150),
        ..fruit()
    };
    let h = Harness::start(
        fake,
        vec![
            (
                0,
                calls(&[
                    ("c1", "say", json!({"text": "on it"})),
                    ("c2", "pick", json!({"object": "apple"})),
                ]),
            ),
            (0, text("ok, I stopped")),
        ],
    );
    h.say("bring me an apple").await;
    h.until("find apple").await; // the pick is planning: c1 answered, c2 not yet
    h.say("wait").await;
    h.until("model 2 asked").await;

    let seen = h.asked(2);
    let tail: Vec<(&str, &str, &str)> = seen
        .iter()
        .skip_while(|m| m["tool_calls"].is_null())
        .map(|m| {
            (
                m["role"].as_str().unwrap(),
                m["tool_call_id"].as_str().unwrap_or(""),
                content(m),
            )
        })
        .collect();
    assert_eq!(tail.len(), 4, "{tail:?}");
    assert_eq!(tail[1], ("tool", "c1", "said"));
    assert_eq!(tail[2].1, "c2");
    assert!(tail[2].2.starts_with("abandoned"), "{tail:?}");
    assert!(tail[3].2.contains("wait"));

    // Past the end of the slow find: the abandoned pick never started.
    tokio::time::sleep(Duration::from_millis(250)).await;
    assert!(
        h.timeline()
            .iter()
            .all(|l| !l.starts_with("grip") && !l.starts_with("move_ee")),
        "{:?}",
        h.timeline()
    );
    let messages = h.ctx.messages.lock().unwrap();
    let c2 = messages
        .iter()
        .filter(|m| m["tool_call_id"] == "c2")
        .count();
    assert_eq!(c2, 1, "exactly one answer for c2");
}

#[tokio::test]
async fn one_bad_call_and_nothing_in_the_reply_runs() {
    let h = Harness::start(
        fruit(),
        vec![
            (
                0,
                calls(&[
                    ("c1", "say", json!({"text": "going"})),
                    ("c2", "home", json!({"arm": "middle"})),
                ]),
            ),
            (
                0,
                calls(&[
                    ("c3", "pick", json!({"object": "apple"})),
                    ("c4", "home", json!({"arm": "left"})),
                ]),
            ),
            (0, text("sorry")),
        ],
    );
    h.say("go").await;
    h.until("model 3 asked").await;
    tokio::time::sleep(Duration::from_millis(20)).await;

    let timeline = h.timeline();
    assert!(
        timeline.iter().all(|l| l.starts_with("model")),
        "nothing reached the robot: {timeline:?}"
    );
    let kinds = h.kinds();
    assert_eq!(kinds.iter().filter(|k| *k == "rejected").count(), 2);
    assert!(
        !kinds.contains(&"say".to_string()),
        "the say in a rejected reply did not run"
    );
    let seen = h.asked(3);
    let results: Vec<&str> = seen
        .iter()
        .filter(|m| m["role"] == "tool")
        .map(content)
        .collect();
    assert_eq!(results.len(), 4);
    assert!(
        results.iter().all(|r| r.starts_with("not run")),
        "{results:?}"
    );
}

#[tokio::test]
async fn two_utterances_reach_the_model_in_order() {
    let h = Harness::start(
        fruit(),
        vec![
            (200, calls(&[("c1", "pick", json!({"object": "apple"}))])),
            (0, text("ok")),
        ],
    );
    h.say("bring me an apple").await;
    h.until("model 1 asked").await;
    h.say("actually, the tangerine").await;
    h.until("model 2 asked").await;
    tokio::time::sleep(Duration::from_millis(250)).await; // past the first reply's delay

    assert!(h.at("model 1 dropped").is_some(), "{:?}", h.timeline());
    assert!(h.at("find").is_none(), "the dropped turn's pick never ran");
    let seen = h.asked(2);
    let said: Vec<&str> = seen
        .iter()
        .filter(|m| m["role"] == "user")
        .map(content)
        .collect();
    assert_eq!(said.len(), 2);
    assert!(said[0].contains("bring me an apple"));
    assert!(said[1].contains("actually, the tangerine"));
    assert!(seen.iter().all(|m| m["role"] != "assistant"));
}

#[tokio::test]
async fn the_end_of_a_job_wakes_the_model() {
    let h = Harness::start(
        fruit(),
        vec![
            (
                0,
                calls(&[("c1", "grip", json!({"arm": "left", "action": "close"}))]),
            ),
            (0, text("I have it")),
        ],
    );
    h.say("close the left hand").await;
    let woke = h.until("model 2 asked").await;
    assert!(h.at("grip left close").unwrap() < woke);
    let seen = h.asked(2);
    let last = content(seen.last().unwrap());
    assert!(
        last.starts_with("[runtime") && last.contains("job 1 done"),
        "{last}"
    );
}

#[tokio::test]
async fn a_truncated_or_failed_model_reply_moves_nothing() {
    let pick = |finish: &str| {
        json!({"choices": [{"finish_reason": finish, "message": {"role": "assistant", "content": null,
            "tool_calls": [{"id": "c1", "type": "function", "function": {"name": "pick", "arguments": "{\"object\":\"apple\"}"}}]}}]})
    };
    let replies = vec![
        pick("length"),
        pick("content_filter"),
        json!({"error": {"message": "overloaded"}, "choices": [{"finish_reason": "tool_calls",
            "message": pick("tool_calls")["choices"][0]["message"]}]}),
    ];
    let base = crate::model::fake_api::serve(replies).await;
    let chat = crate::model::Chat::new(crate::model::Endpoint::openai(&base, "m", None)).unwrap();
    let h = Harness::with_model(Arc::new(fruit()), chat);
    for (n, said) in ["bring me an apple", "the apple, please", "apple"]
        .into_iter()
        .enumerate()
    {
        h.say(said).await;
        for _ in 0..400 {
            if h.kinds().iter().filter(|k| *k == "error").count() > n {
                break;
            }
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    }
    assert_eq!(
        h.kinds().iter().filter(|k| *k == "error").count(),
        3,
        "{:?}",
        h.kinds()
    );
    tokio::time::sleep(Duration::from_millis(30)).await;
    assert!(
        h.timeline().is_empty(),
        "nothing reached the robot: {:?}",
        h.timeline()
    );
    let messages = h.ctx.messages.lock().unwrap();
    assert!(
        messages.iter().all(|m| m["tool_calls"].is_null()),
        "no refused call entered the conversation"
    );
}

#[tokio::test]
async fn an_unconfirmed_stop_is_reported_as_such_and_blocks_the_next_motion() {
    let fake = Fake {
        refuse_cancel: std::sync::atomic::AtomicBool::new(true),
        ..fruit()
    };
    let h = Harness::start(
        fake,
        vec![
            (0, calls(&[("c1", "pick", json!({"object": "apple"}))])),
            (0, calls(&[("c2", "pick", json!({"object": "tangerine"}))])),
            (0, text("I cannot move until it is safe")),
        ],
    );
    h.say("bring me an apple").await;
    h.until("move_ee g1 returned").await;
    h.say("no, the tangerine").await;
    h.until("model 3 asked").await;

    let replan = h.asked(2);
    let note = content(replan.last().unwrap());
    assert!(note.contains("not confirmed"), "{note}");
    assert!(!note.contains("the arms hold"), "{note}");
    let seen = h.asked(3);
    let refused = seen.iter().find(|m| m["tool_call_id"] == "c2").unwrap();
    assert!(content(refused).contains("not confirmed"), "{refused}");
    assert!(h.at("move_ee g2").is_none(), "{:?}", h.timeline());
}

#[tokio::test]
async fn ctrl_c_while_a_spoken_stop_is_pending_wakes_nothing_and_starts_nothing() {
    quit_while_stopping(Heard::typed("no, the tangerine")).await;
}

#[tokio::test]
async fn ctrl_c_while_an_onset_stop_is_pending_wakes_nothing_and_starts_nothing() {
    quit_while_stopping(Heard::Onset {
        detected: Instant::now(),
    })
    .await;
}

/// `interrupt` arrives during a motion and its stop hangs in `cancel_goal`;
/// then Ctrl+C.
async fn quit_while_stopping(interrupt: Heard) {
    let fake = Fake {
        cancel_gate: Some(tokio::sync::Semaphore::new(0)),
        ..fruit()
    };
    let robot = Arc::new(fake);
    let model = Scripted {
        robot: robot.clone(),
        replies: Mutex::new(
            vec![
                (0, calls(&[("c1", "pick", json!({"object": "apple"}))])),
                (0, calls(&[("c2", "pick", json!({"object": "tangerine"}))])),
            ]
            .into(),
        ),
        asked: Mutex::default(),
    };
    let (events_tx, events_rx) = mpsc::unbounded_channel();
    let runner = Arc::new(Runner::new(robot.clone(), events_tx));
    static RUN: AtomicUsize = AtomicUsize::new(0);
    let log = std::env::temp_dir().join(format!(
        "efferent-quit-{}-{}.jsonl",
        std::process::id(),
        RUN.fetch_add(1, Ordering::SeqCst)
    ));
    let ctx = Arc::new(Ctx::new(
        robot.clone(),
        runner,
        model,
        Approver::Off,
        Log::create(&log).unwrap(),
    ));
    let session = Session::new(ctx);
    let quit = session.quit_handle();
    let (said, said_rx) = mpsc::channel(16);
    let running = tokio::spawn(session.run(said_rx, events_rx));
    let wait = |line: &'static str| {
        let robot = robot.clone();
        async move {
            for _ in 0..400 {
                if robot.commands().iter().any(|l| l.starts_with(line)) {
                    return;
                }
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            panic!("never saw {line:?}");
        }
    };

    said.send(Heard::typed("bring me an apple")).await.unwrap();
    wait("move_ee g1 returned").await;
    said.send(interrupt).await.unwrap();
    tokio::time::sleep(Duration::from_millis(30)).await; // the session waits on the cancel
    quit.send_replace(true);
    tokio::time::sleep(Duration::from_millis(30)).await;
    robot.cancel_gate.as_ref().unwrap().add_permits(10);
    tokio::time::timeout(Duration::from_secs(2), running)
        .await
        .expect("the session ends")
        .unwrap();
    let kinds: Vec<String> = std::fs::read_to_string(&log)
        .unwrap()
        .lines()
        .map(|l| {
            serde_json::from_str::<Value>(l).unwrap()["kind"]
                .as_str()
                .unwrap()
                .to_string()
        })
        .collect();
    let _ = std::fs::remove_file(&log);
    assert!(
        !kinds.iter().any(|k| k == "abandon"),
        "no model turn was even spawned after quit: {kinds:?}"
    );

    let timeline = robot.commands();
    assert!(
        !timeline.iter().any(|l| l == "model 2 asked"),
        "no model turn after quit: {timeline:?}"
    );
    assert!(
        !timeline.iter().any(|l| l.starts_with("move_ee g2")),
        "{timeline:?}"
    );
    assert!(
        timeline.iter().any(|l| l == "cancel_goal g1"),
        "the stop still went out"
    );
}

#[tokio::test]
async fn a_lost_robot_aborts_the_job_and_the_model_is_told() {
    let h = Harness::start(
        fruit(),
        vec![
            (0, calls(&[("c1", "pick", json!({"object": "apple"}))])),
            (0, calls(&[("c2", "pick", json!({"object": "tangerine"}))])),
            (0, text("The robot is not answering.")),
        ],
    );
    h.say("bring me an apple").await;
    h.until("move_ee g1 returned").await;
    h.robot.lost.store(true, Ordering::SeqCst);
    h.until("model 3 asked").await;

    let told = h.asked(2);
    let note = content(told.last().unwrap());
    assert!(
        note.contains("job 1 aborted") && note.contains("could not connect"),
        "{note}"
    );
    let seen = h.asked(3);
    let refused = seen.iter().find(|m| m["tool_call_id"] == "c2").unwrap();
    assert!(content(refused).contains("lost"), "{refused}");
    assert!(
        !h.timeline().iter().any(|l| l.ends_with("while lost")),
        "{:?}",
        h.timeline()
    );
}

#[tokio::test]
async fn speaking_during_grip_stops_immediately_and_replans() {
    let fake = Fake {
        grip_delay: Duration::from_secs(2),
        ..fruit()
    };
    let h = Harness::start(
        fake,
        vec![
            (
                0,
                calls(&[("c1", "grip", json!({"arm": "right", "action": "close"}))]),
            ),
            (0, calls(&[("c2", "home", json!({"arm": "left"}))])),
        ],
    );
    h.say("close the right gripper").await;
    h.until("grip returned").await;
    let t0 = Instant::now();
    h.say("stop, home the left arm instead").await;
    h.until("grip left open").await;
    assert!(
        t0.elapsed() < Duration::from_millis(500),
        "replan after interrupting a grip waited {:?}",
        t0.elapsed()
    );
    let cancel = h.at("cancel_goal grip1").expect("grip1 was cancelled");
    let next = h.at("grip left open").unwrap();
    assert!(
        cancel < next,
        "old grip cancelled before new job starts: {:?}",
        h.timeline()
    );
    assert_eq!(
        h.timeline()
            .iter()
            .filter(|l| l.starts_with("grip right "))
            .count(),
        1,
        "no further right-gripper commands after cancel: {:?}",
        h.timeline()
    );
}
