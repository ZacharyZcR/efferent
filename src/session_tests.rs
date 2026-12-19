//! Session flow against a scripted model and the fake robot. The model writes
//! to the robot's command log, so one timeline shows model requests, dropped
//! turns and robot commands in the order they happened.

use std::collections::VecDeque;
use std::path::PathBuf;
use std::sync::atomic::{AtomicUsize, Ordering};

use super::*;
use crate::driver::FaultKind;
use crate::pack::g1d_supermarket::skills;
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
    ctx: Arc<Ctx<Fake>>,
    model: Arc<M>,
    said: mpsc::Sender<Heard>,
    session: JoinHandle<()>,
    log: PathBuf,
    voices: Mutex<mpsc::UnboundedReceiver<Voice>>,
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
        self.model.asked.lock().unwrap()[n - 1].clone()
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
        let (mouth, voices) = mpsc::unbounded_channel();
        let ctx = Arc::new(
            Ctx::new(
                robot.clone(),
                runner,
                Approver::Off,
                Log::create(&log).unwrap(),
            )
            .with_mouth(mouth),
        );
        let model = Arc::new(model);
        let (said, said_rx) = mpsc::channel(16);
        let session =
            tokio::spawn(Session::new(ctx.clone(), model.clone()).run(said_rx, events_rx));
        Harness {
            robot,
            ctx,
            model,
            said,
            session,
            log,
            voices: Mutex::new(voices),
        }
    }

    /// Everything sent to the mouth so far.
    fn voices(&self) -> Vec<Voice> {
        let mut voices = self.voices.lock().unwrap();
        std::iter::from_fn(|| voices.try_recv().ok()).collect()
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
    let model = Arc::new(model);
    let ctx = Arc::new(Ctx::new(
        robot.clone(),
        runner,
        Approver::Off,
        Log::create(&log).unwrap(),
    ));
    let session = Session::new(ctx, model);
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
    h.until("move_ee g1 left").await;
    assert!(
        t0.elapsed() < Duration::from_millis(500),
        "replan after interrupting a grip waited {:?}",
        t0.elapsed()
    );
    let cancel = h.at("cancel_goal grip1").expect("grip1 was cancelled");
    let next = h.at("move_ee g1 left").unwrap();
    assert!(
        cancel < next,
        "old grip cancelled before new job starts: {:?}",
        h.timeline()
    );
    assert!(
        !h.timeline().iter().any(|l| l == "grip left open"),
        "home must keep the gripper as it is: {:?}",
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

#[tokio::test]
async fn stop_then_resume_continues_from_interrupted_step() {
    let h = Harness::start(
        fruit(),
        vec![
            (0, calls(&[("c1", "pick", json!({"object": "apple"}))])),
            (0, text("Holding.")),
            (0, calls(&[("c2", "resume", json!({}))])),
            (0, text("Done.")),
        ],
    );
    h.say("bring me an apple").await;
    h.until("move_ee g1 returned").await; // paused in `pregrasp`
    h.say("wait a second").await;
    h.until("cancel_goal g1").await;
    h.until("model 2 asked").await;
    // Let the resumed steps (pregrasp, approach, grasp, lift) complete automatically.
    h.robot.auto_succeed_moves.store(4, Ordering::SeqCst);
    h.say("okay, go on").await;
    h.until("model 4 asked").await;

    let timeline = h.timeline();
    let cancel = h.at("cancel_goal g1").unwrap();
    let after = &timeline[cancel + 1..];
    // Resumed from pregrasp (fresh goal g2), did NOT re-run `open` (grip left open).
    assert!(
        after.iter().any(|l| l.starts_with("move_ee g2 left ")),
        "{after:?}"
    );
    assert!(
        !after.iter().any(|l| l == "grip left open"),
        "resume from pregrasp must not reopen gripper: {after:?}"
    );
    assert!(
        after.iter().any(|l| l == "grip left close"),
        "resume must still close and lift: {after:?}"
    );
    let seen = h.asked(4);
    assert!(
        content(seen.last().unwrap()).contains("job 2 done"),
        "{:?}",
        seen.last()
    );
}

#[tokio::test]
async fn resume_after_another_action_is_rejected() {
    let fake = Fake {
        auto_succeed_moves: AtomicUsize::new(0),
        ..fruit()
    };
    let h = Harness::start(
        fake,
        vec![
            (0, calls(&[("c1", "pick", json!({"object": "apple"}))])),
            (0, calls(&[("c2", "home", json!({"arm": "right"}))])),
            (0, text("Right arm is home.")),
            (0, calls(&[("c3", "resume", json!({}))])),
            (0, text("Nothing to resume.")),
        ],
    );
    h.say("bring me an apple").await;
    h.until("move_ee g1 returned").await;
    h.robot.auto_succeed_moves.store(1, Ordering::SeqCst); // let home right finish
    h.say("stop, home the right arm first").await;
    h.until("model 3 asked").await;
    h.say("now resume").await;
    h.until("model 5 asked").await;

    let seen = h.asked(5);
    let result = seen.iter().find(|m| m["tool_call_id"] == "c3").unwrap();
    assert!(
        content(result).contains("no interrupted task to resume"),
        "{result}"
    );
}

#[tokio::test]
async fn resume_after_unrelated_speech_is_rejected() {
    let h = Harness::start(
        fruit(),
        vec![
            (0, calls(&[("c1", "pick", json!({"object": "apple"}))])),
            (0, text("Stopped.")),
            (0, text("Sure, never mind.")),
            (0, calls(&[("c2", "resume", json!({}))])),
            (0, text("Cannot resume anymore.")),
        ],
    );
    h.say("bring me an apple").await;
    h.until("move_ee g1 returned").await;
    h.say("wait").await;
    h.until("model 2 asked").await;
    // First utterance after pause does not resume.
    h.say("actually forget it").await;
    h.until("model 3 asked").await;
    // Second utterance after pause invalidates the saved paused task.
    h.say("wait, resume it").await;
    h.until("model 5 asked").await;

    let seen = h.asked(5);
    let result = seen.iter().find(|m| m["tool_call_id"] == "c2").unwrap();
    assert!(
        content(result).contains("no interrupted task to resume"),
        "{result}"
    );
}

#[tokio::test]
async fn resume_in_lift_finishes_lift_without_reopening_gripper() {
    let fake = Fake {
        // pregrasp (g1), approach (g2), grasp (g3) succeed; lift (g4) stays executing.
        auto_succeed_moves: AtomicUsize::new(3),
        ..fruit()
    };
    let h = Harness::start(
        fake,
        vec![
            (0, calls(&[("c1", "pick", json!({"object": "apple"}))])),
            (0, text("Holding mid-lift.")),
            (0, calls(&[("c2", "resume", json!({}))])),
            (0, text("Apple lifted.")),
        ],
    );
    h.say("bring me an apple").await;
    h.until("move_ee g4 returned").await; // paused in `lift`
    h.say("hold on").await;
    h.until("cancel_goal g4").await;
    h.until("model 2 asked").await;

    // Runtime tells the model it can call `resume` from `lift`.
    let asked2 = h.asked(2);
    let told = content(asked2.last().unwrap());
    assert!(
        told.contains("resume") && told.contains("lift"),
        "expected resume hint for lift: {told}"
    );

    h.robot.auto_succeed_moves.store(1, Ordering::SeqCst);
    h.say("go on").await;
    h.until("model 4 asked").await;

    let timeline = h.timeline();
    let cancel = h.at("cancel_goal g4").unwrap();
    let after = &timeline[cancel + 1..];
    // Only the lift move (g5, z = 0.67 + 0.036 + 0.12 = 0.826) is sent; no grip open/close.
    let moves: Vec<&String> = after
        .iter()
        .filter(|l| l.starts_with("move_ee ") && !l.ends_with("returned"))
        .collect();
    assert_eq!(moves.len(), 1, "only the lift step should run: {after:?}");
    assert!(
        moves[0].contains("g5 left") && moves[0].contains("0.826"),
        "{moves:?}"
    );
    assert!(
        !after.iter().any(|l| l.starts_with("grip ")),
        "must not open or re-close gripper during lift resume: {after:?}"
    );
}

#[tokio::test]
async fn resume_requires_approval() {
    let fake = Fake {
        auto_succeed_moves: AtomicUsize::new(3),
        ..fruit()
    };
    let robot = Arc::new(fake);
    let model = Scripted {
        robot: robot.clone(),
        replies: Mutex::new(
            vec![
                (0, calls(&[("c1", "resume", json!({}))])),
                (0, text("Refused.")),
            ]
            .into(),
        ),
        asked: Mutex::default(),
    };
    let (events_tx, events_rx) = mpsc::unbounded_channel();
    let runner = Arc::new(Runner::new(robot.clone(), events_tx));
    // Start and stop a pick at `lift` so `runner` has a resumable paused job.
    let job = runner
        .start(
            0,
            skills::pick_plan("apple", "apple_b01_00", [0.43, 0.15, 0.67]).unwrap(),
        )
        .unwrap();
    for _ in 0..400 {
        if robot.commands().iter().any(|l| l == "move_ee g4 returned") {
            break;
        }
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    let stopped = runner.stop().await.unwrap();
    assert!(stopped.resumable);
    let _ = job;

    let log = std::env::temp_dir().join(format!(
        "efferent-resume-approve-{}.jsonl",
        std::process::id()
    ));
    let approver = Approver::Terminal {
        path: "/dev/null".into(), // not a terminal -> always refuses
        code: || "1234".into(),
    };
    let model = Arc::new(model);
    let ctx = Arc::new(Ctx::new(
        robot.clone(),
        runner.clone(),
        approver,
        Log::create(&log).unwrap(),
    ));
    let (said, said_rx) = mpsc::channel(16);
    let session = tokio::spawn(Session::new(ctx.clone(), model.clone()).run(said_rx, events_rx));
    let before_cmds = robot.commands().len();
    said.send(Heard::typed("go on")).await.unwrap();
    for _ in 0..400 {
        if model.asked.lock().unwrap().len() >= 2 {
            break;
        }
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    let seen = model.asked.lock().unwrap()[1].clone();
    let reply = seen.iter().find(|m| m["tool_call_id"] == "c1").unwrap();
    assert!(content(reply).contains("refused by the person"), "{reply}");
    assert!(
        robot.commands()[before_cmds..]
            .iter()
            .all(|l| !l.starts_with("move_ee") && !l.starts_with("grip")),
        "refused resume must send no motion commands: {:?}",
        &robot.commands()[before_cmds..]
    );
    assert!(
        runner.resume_plan().is_err(),
        "refused resume clears the paused state"
    );
    drop(said);
    let _ = session.await;
    let _ = std::fs::remove_file(log);
}

#[tokio::test]
async fn immediate_resume_on_stop_turn_is_refused_until_person_asks() {
    let fake = Fake {
        auto_succeed_moves: AtomicUsize::new(3),
        ..fruit()
    };
    let h = Harness::start(
        fake,
        vec![
            (0, calls(&[("c1", "pick", json!({"object": "apple"}))])),
            // Model tries to override the person's "stop" by calling resume on the same turn.
            (0, calls(&[("c2", "resume", json!({}))])),
            (0, text("Okay, staying stopped.")),
            // After the person explicitly asks to continue, resume is allowed.
            (0, calls(&[("c3", "resume", json!({}))])),
            (0, text("Apple lifted.")),
        ],
    );
    h.say("bring me an apple").await;
    h.until("move_ee g4 returned").await; // paused in `lift`
    h.say("stop").await;
    h.until("cancel_goal g4").await;
    h.until("model 3 asked").await;

    let cancel = h.at("cancel_goal g4").unwrap();
    let seen3 = h.asked(3);
    let refused = seen3.iter().find(|m| m["tool_call_id"] == "c2").unwrap();
    assert!(
        content(refused).contains("resume only after the person asks"),
        "{refused}"
    );
    assert!(
        h.timeline()[cancel + 1..]
            .iter()
            .all(|l| !l.starts_with("move_ee") && !l.starts_with("grip")),
        "immediate resume on stop turn must send zero motion commands: {:?}",
        &h.timeline()[cancel + 1..]
    );

    // Now the person asks to continue; resume runs lift and reports prior gripper reading.
    h.robot.auto_succeed_moves.store(1, Ordering::SeqCst);
    h.say("go on").await;
    h.until("model 5 asked").await;

    let seen5 = h.asked(5);
    let done = content(seen5.last().unwrap());
    assert!(
        done.contains("job 2 done") && done.contains("\"holding\":true"),
        "expected carried gripper reading in done message: {done}"
    );
}

#[tokio::test]
async fn resume_works_with_hold_on_onset() {
    let fake = Fake {
        auto_succeed_moves: AtomicUsize::new(3),
        ..fruit()
    };
    let h = Harness::start(
        fake,
        vec![
            (0, calls(&[("c1", "pick", json!({"object": "apple"}))])),
            (0, text("Holding mid-lift.")),
            (0, calls(&[("c2", "resume", json!({}))])),
            (0, text("Apple lifted.")),
        ],
    );
    h.say("bring me an apple").await;
    h.until("move_ee g4 returned").await;

    // First utterance in --hold-on-onset mode stops the pick at onset.
    h.said
        .send(Heard::Onset {
            detected: Instant::now(),
        })
        .await
        .unwrap();
    h.say("stop").await;
    h.until("cancel_goal g4").await;
    h.until("model 2 asked").await;

    // Second utterance in --hold-on-onset mode also begins with an onset (nothing running).
    h.robot.auto_succeed_moves.store(1, Ordering::SeqCst);
    h.said
        .send(Heard::Onset {
            detected: Instant::now(),
        })
        .await
        .unwrap();
    h.say("go on").await;
    h.until("model 4 asked").await;

    let seen4 = h.asked(4);
    let done = content(seen4.last().unwrap());
    assert!(
        done.contains("job 2 done"),
        "expected resume to complete the interrupted pick under --hold-on-onset, got: {done}"
    );
}

/// Lets every task that could still run do so.
async fn settle() {
    for _ in 0..50 {
        tokio::task::yield_now().await;
    }
}

fn words(text: &str) -> Heard {
    Heard::typed(text)
}

fn voice_onset() -> Heard {
    Heard::Onset {
        detected: Instant::now(),
    }
}

/// A turn waits on a `find` held at its gate; `interrupt` arrives. The find
/// is dropped, and once the gate opens nothing of it reaches the conversation.
async fn a_slow_find_is_dropped(interrupt: Vec<Heard>) {
    let fake = Fake {
        find_gate: Some(tokio::sync::Semaphore::new(0)),
        ..fruit()
    };
    let h = Harness::start(
        fake,
        vec![
            (0, calls(&[("c1", "find", json!({"query": "apple"}))])),
            (0, text("ok, never mind")),
        ],
    );
    h.say("where is the apple?").await;
    h.until("find apple").await;
    for heard in interrupt {
        let onset = matches!(heard, Heard::Onset { .. });
        h.said.send(heard).await.unwrap();
        if onset {
            // The onset alone drops the find, before any words.
            h.until("find apple dropped").await;
            assert!(h.at("model 2 asked").is_none(), "{:?}", h.timeline());
        }
    }
    h.until("find apple dropped").await;
    h.until("model 2 asked").await;
    h.robot.find_gate.as_ref().unwrap().add_permits(10);
    settle().await;

    let timeline = h.timeline();
    assert!(
        !timeline.iter().any(|l| l == "find apple returned"),
        "{timeline:?}"
    );
    assert!(
        !timeline.iter().any(|l| l == "model 3 asked"),
        "{timeline:?}"
    );
    let seen = h.asked(2);
    assert!(
        content(seen.last().unwrap()).contains("never mind"),
        "{seen:?}"
    );
    let messages = h.ctx.messages.lock().unwrap();
    let answers: Vec<&str> = messages
        .iter()
        .filter(|m| m["tool_call_id"] == "c1")
        .map(content)
        .collect();
    assert_eq!(answers.len(), 1, "{answers:?}");
    assert!(answers[0].starts_with("abandoned"), "{answers:?}");
    assert!(
        messages
            .iter()
            .all(|m| !m.to_string().contains("apple_b01_00")),
        "no stale observation in the conversation: {messages:?}"
    );
    assert_eq!(messages.last().map(content), Some("ok, never mind"));
}

#[tokio::test(flavor = "current_thread")]
async fn an_onset_then_words_drop_a_slow_observation() {
    tokio::time::timeout(
        Duration::from_secs(5),
        a_slow_find_is_dropped(vec![voice_onset(), words("never mind")]),
    )
    .await
    .expect("the session moved on");
}

#[tokio::test(flavor = "current_thread")]
async fn new_words_drop_a_slow_observation() {
    tokio::time::timeout(
        Duration::from_secs(5),
        a_slow_find_is_dropped(vec![words("never mind")]),
    )
    .await
    .expect("the session moved on");
}

#[tokio::test(flavor = "current_thread")]
async fn nothing_an_abandoned_turn_says_reaches_the_mouth_after_the_hush() {
    let fake = Fake {
        find_gate: Some(tokio::sync::Semaphore::new(0)),
        ..fruit()
    };
    let h = Harness::start(
        fake,
        vec![
            (
                0,
                calls(&[
                    ("c1", "say", json!({"text": "on it"})),
                    ("c2", "find", json!({"query": "apple"})),
                    ("c3", "say", json!({"text": "found it"})),
                ]),
            ),
            (0, calls(&[("c4", "say", json!({"text": "stopping"}))])),
            (0, text("stopped")),
        ],
    );
    let run = async {
        h.say("bring me the apple").await;
        h.until("find apple").await;
        let mut voices = h.voices();
        assert_eq!(voices, [Voice::Hush, Voice::Say("on it".into())]);

        h.said.send(voice_onset()).await.unwrap();
        h.until("find apple dropped").await;
        voices.extend(h.voices());
        assert_eq!(voices.last(), Some(&Voice::Hush), "hushed at the onset");

        h.say("stop").await;
        h.until("model 3 asked").await;
        h.robot.find_gate.as_ref().unwrap().add_permits(10);
        settle().await;
        voices.extend(h.voices());
        voices
    };
    let voices = tokio::time::timeout(Duration::from_secs(5), run)
        .await
        .expect("the session moved on");
    assert_eq!(
        voices,
        [
            Voice::Hush,
            Voice::Say("on it".into()),
            Voice::Hush,
            Voice::Hush,
            Voice::Say("stopping".into()),
        ]
    );
    assert!(h.at("find apple returned").is_none(), "{:?}", h.timeline());
    let says = h.kinds().iter().filter(|k| *k == "say").count();
    assert_eq!(says, 2, "\"found it\" was never said: {:?}", h.kinds());
}

#[tokio::test(flavor = "current_thread")]
async fn words_during_a_slow_model_reply_hush_and_drop_what_it_would_say() {
    let h = Harness::start(
        fruit(),
        vec![
            (0, calls(&[("c1", "say", json!({"text": "let me think"}))])),
            (60_000, calls(&[("c2", "say", json!({"text": "stale"}))])),
            (0, text("ok")),
        ],
    );
    let run = async {
        h.say("hello").await;
        h.until("model 2 asked").await;
        h.say("stop").await;
        h.until("model 2 dropped").await;
        h.until("model 3 asked").await;
        settle().await;
    };
    tokio::time::timeout(Duration::from_secs(5), run)
        .await
        .expect("the session moved on");
    assert_eq!(
        h.voices(),
        [Voice::Hush, Voice::Say("let me think".into()), Voice::Hush]
    );
    let messages = h.ctx.messages.lock().unwrap();
    assert!(
        messages.iter().all(|m| !m.to_string().contains("stale")),
        "{messages:?}"
    );
}

#[test]
fn recover_counts_as_a_motion_in_a_reply() {
    let call = |id: &str, name: &str, args: &str| json!({"id": id, "type": "function", "function": {"name": name, "arguments": args}});
    let pack = G1dSupermarket;
    assert!(parse_batch(&pack, &[call("1", "recover", "{}")]).is_ok());
    let with_pick = [
        call("1", "recover", "{}"),
        call("2", "pick", r#"{"object":"apple"}"#),
    ];
    assert!(parse_batch(&pack, &with_pick).is_err());
    let with_hold = [call("1", "hold", "{}"), call("2", "recover", "{}")];
    assert!(parse_batch(&pack, &with_hold).is_err());
}

/// Pick, then the robot faults during the motion and the model asks to recover.
async fn fault_during_pick(fault: FaultKind) -> Harness {
    let h = Harness::start(
        fruit(),
        vec![
            (0, calls(&[("c1", "pick", json!({"object": "apple"}))])),
            (0, calls(&[("c2", "recover", json!({}))])),
            (0, calls(&[("c3", "pick", json!({"object": "tangerine"}))])),
            (0, text("The robot stays stopped.")),
        ],
    );
    h.say("bring me an apple").await;
    h.until("move_ee g1 returned").await;
    *h.robot.fault.lock().unwrap() = Some(fault);
    h.robot.goal_errors.store(1, Ordering::SeqCst);
    h.until("model 4 asked").await;
    h
}

fn reply_to<'a>(seen: &'a [Value], id: &str) -> &'a str {
    content(seen.iter().find(|m| m["tool_call_id"] == id).unwrap())
}

#[tokio::test]
async fn a_fault_while_idle_is_told_to_the_model_and_refuses_the_next_motion() {
    let h = Harness::start(
        fruit(),
        vec![
            (0, calls(&[("c1", "pick", json!({"object": "apple"}))])),
            (0, text("The robot stays stopped.")),
        ],
    );
    h.robot.report(FaultKind::Recoverable);
    h.until("model 2 asked").await;
    let told = h.asked(1);
    let note = content(told.last().unwrap());
    assert!(
        note.starts_with("[runtime, t=")
            && note.contains("recoverable fault while nothing was running")
            && note.contains("call recover"),
        "{note}"
    );
    let rejected = reply_to(&h.asked(2), "c1").to_string();
    assert!(
        rejected.contains("rejected, nothing moved") && rejected.contains("recoverable fault"),
        "{rejected}"
    );
    assert!(h.kinds().iter().any(|k| k == "fault"));
    let timeline = h.timeline();
    assert!(
        !timeline.iter().any(|l| l.starts_with("move_ee")),
        "{timeline:?}"
    );
}

#[tokio::test]
async fn a_recoverable_fault_is_reported_and_no_approval_never_clears_it() {
    let h = fault_during_pick(FaultKind::Recoverable).await;
    let told = h.asked(2);
    let note = content(told.last().unwrap());
    assert!(
        note.contains("job 1 aborted by a recoverable robot fault")
            && note.contains("Do not retry"),
        "{note}"
    );
    // --no-approval waives motion approval but never a recovery.
    let refused = reply_to(&h.asked(3), "c2").to_string();
    assert!(refused.contains("refused by the person"), "{refused}");
    let rejected = reply_to(&h.asked(4), "c3").to_string();
    assert!(
        rejected.contains("rejected, nothing moved") && rejected.contains("recoverable fault"),
        "{rejected}"
    );
    assert!(h.ctx.runner.blocked().is_some());
    let timeline = h.timeline();
    assert!(!timeline.iter().any(|l| l == "recover"), "{timeline:?}");
    assert_eq!(
        timeline
            .iter()
            .filter(|l| l.starts_with("move_ee g"))
            .count(),
        2,
        "only g1 was sent: {timeline:?}"
    );
}

#[tokio::test]
async fn a_fatal_fault_is_reported_and_recover_is_refused_without_asking() {
    let h = fault_during_pick(FaultKind::Fatal).await;
    let told = h.asked(2);
    let note = content(told.last().unwrap());
    assert!(
        note.contains("job 1 aborted by a fatal robot fault")
            && note.contains("cannot be recovered"),
        "{note}"
    );
    let refused = reply_to(&h.asked(3), "c2").to_string();
    assert!(
        refused.contains("a fatal fault cannot be recovered"),
        "{refused}"
    );
    assert!(reply_to(&h.asked(4), "c3").contains("rejected, nothing moved"));
    assert!(
        !h.kinds().iter().any(|k| k == "recover"),
        "the person was never asked"
    );
    let timeline = h.timeline();
    assert!(
        !timeline
            .iter()
            .any(|l| l == "recover" || l.starts_with("cancel_goal")),
        "{timeline:?}"
    );
}

#[tokio::test]
async fn a_refused_recovery_on_the_terminal_keeps_the_lock() {
    let (events_tx, mut events_rx) = mpsc::unbounded_channel();
    let robot = Arc::new(fruit());
    *robot.fault.lock().unwrap() = Some(FaultKind::Recoverable);
    let runner = Arc::new(Runner::new(robot.clone(), events_tx));
    // The fault is found when a motion fails.
    let plan = skills::reach(
        crate::robot::Arm::Left,
        [0.40, 0.15, 0.78],
        [0.0, 0.5736, 0.0, 0.8192],
    )
    .unwrap();
    robot.goal_errors.store(1, Ordering::SeqCst);
    let job = runner.start(runner.epoch(), plan).unwrap();
    let ended = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            if let Some(Event::Ended { job: j, outcome }) = events_rx.recv().await
                && j == job
            {
                return outcome;
            }
        }
    })
    .await
    .expect("the job never ended");
    assert!(
        matches!(
            ended,
            Outcome::Aborted {
                fault: Some(FaultKind::Recoverable),
                ..
            }
        ),
        "{ended:?}"
    );
    assert!(runner.finish(job));
    assert!(runner.recoverable().is_ok());

    let model = Scripted {
        robot: robot.clone(),
        replies: Mutex::new(
            vec![
                (0, calls(&[("c1", "recover", json!({}))])),
                (0, text("Still stopped.")),
            ]
            .into(),
        ),
        asked: Mutex::default(),
    };
    let log = std::env::temp_dir().join(format!(
        "efferent-recover-refused-{}.jsonl",
        std::process::id()
    ));
    let approver = Approver::Terminal {
        path: "/dev/null".into(), // not a terminal -> always refuses
        code: || "1234".into(),
    };
    let model = Arc::new(model);
    let ctx = Arc::new(Ctx::new(
        robot.clone(),
        runner.clone(),
        approver,
        Log::create(&log).unwrap(),
    ));
    let (said, said_rx) = mpsc::channel(16);
    let session = tokio::spawn(Session::new(ctx.clone(), model.clone()).run(said_rx, events_rx));
    said.send(Heard::typed("clear the stop")).await.unwrap();
    for _ in 0..400 {
        if model.asked.lock().unwrap().len() >= 2 {
            break;
        }
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    let seen = model.asked.lock().unwrap()[1].clone();
    assert!(reply_to(&seen, "c1").contains("refused by the person"));
    assert!(runner.blocked().is_some());
    assert!(!robot.commands().iter().any(|l| l == "recover"));
    drop(said);
    let _ = session.await;
    let _ = std::fs::remove_file(log);
}

fn reflex() -> Heard {
    Heard::Reflex {
        reason: "hand in workspace".into(),
        detected: Instant::now(),
    }
}

#[tokio::test(flavor = "current_thread", start_paused = true)]
async fn reflex_waits_for_cancel_and_never_retries_or_clears_an_unconfirmed_stop() {
    for confirmed in [true, false] {
        let fake = Fake {
            cancel_gate: Some(tokio::sync::Semaphore::new(0)),
            refuse_cancel: (!confirmed).into(),
            ..fruit()
        };
        let pick = || calls(&[("pick", "pick", json!({"object": "apple"}))]);
        let h = Harness::start(
            fake,
            vec![
                (0, pick()),
                (0, calls(&[("resume", "resume", json!({}))])),
                (0, pick()),
                (0, calls(&[("recover", "recover", json!({}))])),
            ],
        );
        h.say("pick the apple").await;
        h.until("move_ee g1 returned").await;
        h.said.send(reflex()).await.unwrap();
        tokio::time::advance(Duration::from_millis(100)).await;
        assert!(h.at("model 2 asked").is_none());
        assert!(!h.kinds().contains(&"hold".into()));
        h.robot.cancel_gate.as_ref().unwrap().add_permits(1);
        h.until("model 5 asked").await;
        let log: Vec<Value> = std::fs::read_to_string(&h.log)
            .unwrap()
            .lines()
            .map(|l| serde_json::from_str(l).unwrap())
            .collect();
        let hold = log.iter().find(|r| r["kind"] == "hold").unwrap();
        assert_eq!(hold["by"], "reflex");
        assert_eq!(hold["reason"], "hand in workspace");
        assert!(hold["from_reflex_ms"].is_u64());
        assert_eq!(hold["stopped"]["confirmed"], confirmed);
        assert_eq!(h.ctx.runner.blocked().is_some(), !confirmed);
        let seen = h.asked(5);
        let note = content(h.asked(2).last().unwrap()).to_owned();
        assert_eq!(note.contains("the arms hold"), confirmed);
        assert_eq!(note.contains("may still be moving"), !confirmed);
        assert_eq!(
            seen.iter()
                .filter(|m| content(m).contains("refused: wait for a new instruction"))
                .count(),
            3
        );
        assert_eq!(
            h.timeline()
                .iter()
                .filter(|s| s.starts_with("cancel_goal"))
                .count(),
            1
        );
        assert!(h.at("move_ee g2").is_none());
        assert!(h.at("recover").is_none());
        let home = skills::home(crate::robot::Arm::Left).unwrap();
        assert!(h.ctx.runner.start(h.ctx.runner.epoch(), home).is_err());
    }
}

#[tokio::test(flavor = "current_thread", start_paused = true)]
async fn idle_reflex_is_logged_and_only_new_person_input_releases_the_gate() {
    let h = Harness::start(
        fruit(),
        vec![
            (0, calls(&[("f", "reflex", json!({"reason":"test"}))])),
            (0, calls(&[("d", "disable_reflex", json!({}))])),
            (0, calls(&[("s", "say", json!({"text":"go on"}))])),
        ],
    );
    h.said.send(reflex()).await.unwrap();
    h.until("model 4 asked").await;
    assert!(content(h.asked(1).last().unwrap()).contains("Reflex stop (hand in workspace)."));
    let kinds = h.kinds();
    assert_eq!(kinds.iter().filter(|k| *k == "reflex").count(), 1);
    assert_eq!(kinds.iter().filter(|k| *k == "rejected").count(), 2);
    assert!(!kinds.contains(&"hold".into()));
    assert!(h.at("cancel_goal").is_none());
    assert!(h.ctx.runner.reflex_at().is_some());
    h.say("stop").await;
    h.until("model 5 asked").await;
    assert!(h.ctx.runner.reflex_at().is_some());
    h.said
        .send(Heard::Said(Utterance {
            started: Some(Instant::now() - Duration::from_secs(1)),
            ..Utterance::new("go on")
        }))
        .await
        .unwrap();
    h.until("model 6 asked").await;
    assert!(h.ctx.runner.reflex_at().is_some());
    h.say("go on").await;
    h.until("model 7 asked").await;
    assert!(h.ctx.runner.reflex_at().is_none());
}
