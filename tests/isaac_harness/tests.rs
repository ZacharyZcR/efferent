use super::*;
use std::collections::BTreeMap;
use std::sync::Mutex;

use efferent::robot::g1d_capabilities;
use efferent::sim::{Clock, SimRobot, SimScene};
use serde_json::json;

#[derive(Clone, Copy)]
enum Cancel {
    Confirm,
    RefuseFirst,
    HangFirst,
    NonfinalFirst,
    RefuseAll,
    FalseFinal,
}

#[derive(Clone)]
struct Fixture {
    caps: Capabilities,
    goals: Arc<Mutex<BTreeMap<String, bool>>>,
    cancels: Arc<Mutex<Vec<String>>>,
    cancel: Cancel,
    accept_unsupported: bool,
}

impl Fixture {
    fn new(cancel: Cancel, accept_unsupported: bool) -> Self {
        Self {
            caps: g1d_capabilities("fixture", vec!["state".into()], true),
            goals: Arc::default(),
            cancels: Arc::default(),
            cancel,
            accept_unsupported,
        }
    }
}

impl Driver for Fixture {
    fn capabilities(&self) -> &Capabilities {
        &self.caps
    }

    async fn alive(&self) -> Result<(), Error> {
        Ok(())
    }

    async fn start(&self, command: &str, _: Value) -> Result<String, Error> {
        if command == "__efferent_unsupported_command__" && !self.accept_unsupported {
            return Err(Error::new("unsupported"));
        }
        let mut goals = self.goals.lock().unwrap();
        let id = format!("fixture-{}", goals.len() + 1);
        goals.insert(id.clone(), false);
        Ok(id)
    }

    async fn goal(&self, id: &str, _: Duration) -> Result<GoalState, Error> {
        let goals = self.goals.lock().unwrap();
        let final_state = goals.get(id).ok_or_else(|| Error::new("unknown goal"))?;
        Ok(GoalState {
            status: if *final_state {
                "canceled"
            } else {
                "executing"
            }
            .into(),
            message: String::new(),
            pos_err_mm: Value::Null,
            result: Value::Null,
        })
    }

    async fn cancel_goal(&self, id: &str) -> Result<String, Error> {
        if !self.goals.lock().unwrap().contains_key(id) {
            return Err(Error::new("unknown goal"));
        }
        self.cancels.lock().unwrap().push(id.into());
        if matches!(self.cancel, Cancel::RefuseAll) {
            return Err(Error::new("all cancels refused"));
        }
        if id == "fixture-1" {
            match self.cancel {
                Cancel::RefuseFirst => return Err(Error::new("fixture cancel refused")),
                Cancel::HangFirst => return std::future::pending().await,
                Cancel::NonfinalFirst => return Ok("executing".into()),
                Cancel::FalseFinal => return Ok("canceled".into()),
                Cancel::Confirm | Cancel::RefuseAll => {}
            }
        }
        *self.goals.lock().unwrap().get_mut(id).unwrap() = true;
        Ok("canceled".into())
    }

    async fn observe(&self, _: &str, _: Value) -> Result<Observation, Error> {
        Ok(Observation::Json(json!({"left": {"pos": [0.0, 0.0, 0.0]}})))
    }
}

fn panic_text(panic: &(dyn std::any::Any + Send)) -> &str {
    if let Some(text) = panic.downcast_ref::<String>() {
        text
    } else if let Some(text) = panic.downcast_ref::<&str>() {
        text
    } else {
        "non-string panic"
    }
}

#[tokio::test]
async fn manual_clock_passes_all_six_checks() {
    let clock = Clock::manual();
    let driver = timed(SimRobot::with_scene(clock.clone(), SimScene::supermarket()));
    let report = checked_suite(driver, move |dt| clock.advance(dt), &ALL_CHECKS)
        .await
        .unwrap();
    assert_eq!(report.passed(), ALL_CHECKS);
    assert!(report.skipped().is_empty());
}

#[tokio::test]
async fn panic_cleans_up_an_unexpected_successful_start() {
    let fixture = Fixture::new(Cancel::Confirm, true);
    let failure = checked_suite(timed(fixture.clone()), |_| {}, &ALL_CHECKS)
        .await
        .unwrap_err();
    assert_eq!(panic_text(&*failure), "undeclared command must fail closed");
    assert_eq!(*fixture.cancels.lock().unwrap(), ["fixture-1"]);
    assert!(fixture.goals.lock().unwrap().values().all(|ended| *ended));
}

#[tokio::test]
async fn conflict_failure_cancels_both_live_goals() {
    let fixture = Fixture::new(Cancel::Confirm, false);
    let failure = checked_suite(timed(fixture.clone()), |_| {}, &ALL_CHECKS)
        .await
        .unwrap_err();
    assert_eq!(
        panic_text(&*failure),
        "conflicting command must be refused while primary motion runs"
    );
    assert!(fixture.goals.lock().unwrap().values().all(|ended| *ended));
    assert_eq!(
        *fixture.cancels.lock().unwrap(),
        ["fixture-1", "fixture-2", "fixture-3"]
    );
}

async fn cleanup_with_failure(cancel: Cancel) -> (String, Fixture) {
    let fixture = Fixture::new(cancel, false);
    let driver = timed(fixture.clone());
    driver.start("move_ee", json!({})).await.unwrap();
    driver.start("drive", json!({})).await.unwrap();
    let failure = tokio::time::timeout(
        Duration::from_secs(2),
        driver.cleanup(Duration::from_millis(20)),
    )
    .await
    .expect("cleanup must be bounded")
    .unwrap_err();
    assert_eq!(*fixture.cancels.lock().unwrap(), ["fixture-1", "fixture-2"]);
    assert!(!fixture.goals.lock().unwrap()["fixture-1"]);
    assert!(fixture.goals.lock().unwrap()["fixture-2"]);
    (failure.to_string(), fixture)
}

#[tokio::test]
async fn refused_cleanup_still_attempts_other_goals() {
    let (failure, _) = cleanup_with_failure(Cancel::RefuseFirst).await;
    assert!(
        failure.contains("fixture-1") && failure.contains("fixture cancel refused"),
        "{failure}"
    );
}

#[tokio::test]
async fn timed_out_cleanup_still_attempts_other_goals() {
    let (failure, _) = cleanup_with_failure(Cancel::HangFirst).await;
    assert!(
        failure.contains("fixture-1") && failure.contains("timed out"),
        "{failure}"
    );
}

#[tokio::test]
async fn cleanup_rejects_nonfinal_acknowledgements() {
    let (failure, _) = cleanup_with_failure(Cancel::NonfinalFirst).await;
    assert!(
        failure.contains("fixture-1") && failure.contains("not final"),
        "{failure}"
    );
}

#[tokio::test]
async fn cleanup_does_not_replace_the_original_panic() {
    let fixture = Fixture::new(Cancel::RefuseFirst, true);
    let failure = checked_suite(timed(fixture.clone()), |_| {}, &ALL_CHECKS)
        .await
        .unwrap_err();
    assert_eq!(panic_text(&*failure), "undeclared command must fail closed");
    assert_eq!(*fixture.cancels.lock().unwrap(), ["fixture-1"]);
}

#[tokio::test(flavor = "current_thread")]
async fn synchronous_advance_keeps_runtime_io_scheduled() {
    let clock = Clock::manual();
    let driver = timed(SimRobot::with_scene(clock.clone(), SimScene::supermarket()));
    let (send, mut receive) =
        tokio::sync::mpsc::unbounded_channel::<std::sync::mpsc::SyncSender<()>>();
    let heartbeat = tokio::spawn(async move {
        while let Some(reply) = receive.recv().await {
            let _ = reply.send(());
        }
    });
    let report = checked_suite(
        driver,
        move |dt| {
            let (reply, wait) = std::sync::mpsc::sync_channel(1);
            send.send(reply).unwrap();
            wait.recv_timeout(Duration::from_secs(1))
                .expect("runtime heartbeat must progress during advance");
            clock.advance(dt);
        },
        &ALL_CHECKS,
    )
    .await
    .unwrap();
    heartbeat.await.unwrap();
    assert_eq!(report.passed(), ALL_CHECKS);
}

#[tokio::test]
async fn cleanup_reports_every_failure() {
    let fixture = Fixture::new(Cancel::RefuseAll, false);
    let driver = timed(fixture.clone());
    driver.start("move_ee", json!({})).await.unwrap();
    driver.start("drive", json!({})).await.unwrap();
    let failure = driver
        .cleanup(Duration::from_millis(20))
        .await
        .unwrap_err()
        .to_string();
    assert!(
        failure.contains("fixture-1") && failure.contains("fixture-2"),
        "{failure}"
    );
    assert_eq!(*fixture.cancels.lock().unwrap(), ["fixture-1", "fixture-2"]);
}

#[tokio::test]
async fn final_ack_must_match_final_goal_state() {
    let (failure, _) = cleanup_with_failure(Cancel::FalseFinal).await;
    assert!(
        failure.contains("goal is not final after cancellation"),
        "{failure}"
    );
}

#[tokio::test]
async fn writer_drops_and_window_expires_before_live_lock_is_released() {
    use std::sync::atomic::{AtomicBool, Ordering};

    struct Writer(Arc<AtomicBool>);
    impl Drop for Writer {
        fn drop(&mut self) {
            self.0.store(true, Ordering::SeqCst);
        }
    }

    let dropped = Arc::new(AtomicBool::new(false));
    let writer = Writer(dropped.clone());
    let exclusive = ISAAC.lock().await;
    let task = tokio::spawn(async move {
        let _writer = writer;
        panic!("live suite failed");
    });
    let window = Duration::from_millis(40);
    let (entered, ready) = tokio::sync::oneshot::channel();
    let (resume, gate) = tokio::sync::oneshot::channel();
    let finish = tokio::spawn(async move {
        let _exclusive = exclusive;
        entered.send(()).unwrap();
        gate.await.unwrap();
        let started = Instant::now();
        let outcome = tokio::spawn(finish_live(task, window)).await;
        assert!(started.elapsed() >= window);
        if let Err(error) = outcome {
            std::panic::resume_unwind(error.into_panic());
        }
    });
    ready.await.unwrap();
    assert!(ISAAC.try_lock().is_err());
    resume.send(()).unwrap();
    let failure = finish.await.unwrap_err();
    assert_eq!(panic_text(&*failure.into_panic()), "live suite failed");
    assert!(dropped.load(Ordering::SeqCst));
    assert!(ISAAC.try_lock().is_ok());
}

#[tokio::test]
async fn cleanup_can_reconfirm_an_already_canceled_goal() {
    let fixture = Fixture::new(Cancel::Confirm, false);
    let driver = timed(fixture.clone());
    let id = driver.start("move_ee", json!({})).await.unwrap();
    assert_eq!(driver.cancel_goal(&id).await.unwrap(), "canceled");
    assert!(driver.active.lock().unwrap().contains(&id));
    driver.cleanup(Duration::from_millis(20)).await.unwrap();
    assert!(driver.active.lock().unwrap().is_empty());
    assert_eq!(*fixture.cancels.lock().unwrap(), [id.clone(), id]);
}

#[test]
fn both_live_entrypoints_hold_the_same_lock() {
    let source = include_str!("../isaac_conformance.rs");
    for name in ["isaac_launcher_conformance", "dds_robot_conformance"] {
        let body = source
            .split(&format!("async fn {name}() {{"))
            .nth(1)
            .unwrap();
        let lock = body.find("let _exclusive = ISAAC.lock().await;").unwrap();
        let task = body.find("let task = tokio::spawn").unwrap();
        assert!(lock < task, "{name} must lock before opening its driver");
        assert!(
            body[..lock]
                .lines()
                .all(|line| line.trim().is_empty() || line.trim().starts_with("use "))
        );
    }
}
