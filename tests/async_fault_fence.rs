//! Asynchronous fault reports must fence an already-running plan, not only the next job.

use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use efferent::Error;
use efferent::driver::{Capabilities, CommandSpec, Driver, FaultKind, Observation};
use efferent::robot::GoalState;
use efferent::runner::{Event, Outcome, Runner};
use efferent::skill::{Action, Plan, Step};
use serde_json::{Value, json};
use tokio::sync::{Notify, Semaphore, mpsc};

struct FaultDriver {
    caps: Capabilities,
    starts: AtomicUsize,
    polls: AtomicUsize,
    cancels: AtomicUsize,
    recoveries: AtomicUsize,
    observes: AtomicUsize,
    refuse_cancel: AtomicBool,
    fatal_start: AtomicBool,
    fail_goal: AtomicBool,
    reported: Notify,
    fault: Mutex<FaultKind>,
    start_gate: Semaphore,
    goal_gate: Semaphore,
    cancel_gate: Semaphore,
}

impl FaultDriver {
    fn new(start_permits: usize) -> Self {
        Self {
            caps: Capabilities {
                driver: "fault-lifecycle-test".into(),
                observations: vec!["snap".into()],
                commands: vec![CommandSpec {
                    name: "move".into(),
                    resumable: true,
                    result_key: None,
                }],
                ..Capabilities::default()
            },
            starts: AtomicUsize::new(0),
            polls: AtomicUsize::new(0),
            cancels: AtomicUsize::new(0),
            recoveries: AtomicUsize::new(0),
            observes: AtomicUsize::new(0),
            refuse_cancel: AtomicBool::new(false),
            fatal_start: AtomicBool::new(false),
            fail_goal: AtomicBool::new(false),
            reported: Notify::new(),
            fault: Mutex::new(FaultKind::Recoverable),
            start_gate: Semaphore::new(start_permits),
            goal_gate: Semaphore::new(0),
            cancel_gate: Semaphore::new(1),
        }
    }

    fn report(&self, kind: FaultKind) {
        *self.fault.lock().unwrap() = kind;
        self.reported.notify_one();
    }
}

impl Driver for FaultDriver {
    fn capabilities(&self) -> &Capabilities {
        &self.caps
    }

    async fn start(&self, _: &str, _: Value) -> Result<String, Error> {
        let id = self.starts.fetch_add(1, Ordering::SeqCst) + 1;
        self.start_gate.acquire().await.unwrap().forget();
        if self.fatal_start.load(Ordering::SeqCst) {
            return Err(Error::with_fault(FaultKind::Fatal, "fatal start failure"));
        }
        Ok(format!("goal-{id}"))
    }

    async fn goal(&self, _: &str, _: Duration) -> Result<GoalState, Error> {
        self.polls.fetch_add(1, Ordering::SeqCst);
        self.goal_gate.acquire().await.unwrap().forget();
        if self.fail_goal.load(Ordering::SeqCst) {
            return Err(Error::new("goal response failed"));
        }
        Ok(GoalState {
            status: "succeeded".into(),
            message: String::new(),
            pos_err_mm: Value::Null,
            result: Value::Null,
        })
    }

    async fn cancel_goal(&self, _: &str) -> Result<String, Error> {
        self.cancels.fetch_add(1, Ordering::SeqCst);
        self.cancel_gate.acquire().await.unwrap().forget();
        if self.refuse_cancel.load(Ordering::SeqCst) {
            return Err(Error::new("cancel not confirmed"));
        }
        Ok("canceled".into())
    }

    async fn observe(&self, what: &str, _: Value) -> Result<Observation, Error> {
        self.observes.fetch_add(1, Ordering::SeqCst);
        if what == "snap" {
            return std::future::pending().await;
        }
        Ok(Observation::Json(json!({})))
    }

    async fn alive(&self) -> Result<(), Error> {
        // A later healthy sample cannot clear a fault latched by Runner.
        Ok(())
    }

    async fn fault(&self) -> Error {
        self.reported.notified().await;
        Error::with_fault(*self.fault.lock().unwrap(), "asynchronous controller fault")
    }

    async fn recover(&self) -> Result<(), Error> {
        self.recoveries.fetch_add(1, Ordering::SeqCst);
        Ok(())
    }
}

fn plan() -> Plan {
    Plan::new(
        "two-moves",
        ["first", "second"]
            .into_iter()
            .map(|phase| Step {
                phase,
                action: Action::Command {
                    command: "move".into(),
                    args: json!({}),
                    description: phase.into(),
                },
                contact_ok_mm: None,
                contact_err_key: None,
            })
            .collect(),
        json!({}),
    )
    .unwrap()
}

async fn until(mut ready: impl FnMut() -> bool) {
    tokio::time::timeout(Duration::from_secs(2), async {
        while !ready() {
            tokio::task::yield_now().await;
        }
    })
    .await
    .expect("fixture did not reach the requested lifecycle boundary");
}

async fn ended(events: &mut mpsc::UnboundedReceiver<Event>) -> Option<Outcome> {
    tokio::time::timeout(Duration::from_secs(2), async {
        loop {
            if let Event::Ended { outcome, .. } = events.recv().await.unwrap() {
                return outcome;
            }
        }
    })
    .await
    .ok()
}

#[tokio::test]
async fn an_async_fault_fences_later_steps_even_when_the_driver_is_healthy_again() {
    let robot = Arc::new(FaultDriver::new(2));
    let (tx, mut rx) = mpsc::unbounded_channel();
    let runner = Runner::new(robot.clone(), tx);
    runner.start(0, plan()).unwrap();
    until(|| robot.polls.load(Ordering::SeqCst) > 0).await;
    robot.report(FaultKind::Recoverable);
    until(|| runner.blocked().is_some()).await;
    robot.goal_gate.add_permits(2);
    let outcome = ended(&mut rx).await;
    runner.stop().await;
    runner.drain().await;
    runner.shutdown().await;
    assert_eq!(
        robot.starts.load(Ordering::SeqCst),
        1,
        "the blocked plan sent another motion"
    );
    assert!(
        matches!(
            outcome,
            Some(Outcome::Aborted {
                fault: Some(FaultKind::Recoverable),
                ..
            })
        ),
        "{outcome:?}"
    );
}

#[tokio::test]
async fn a_fault_wakes_a_pending_goal_and_settles_it_without_waiting_for_another_poll() {
    let robot = Arc::new(FaultDriver::new(2));
    let (tx, mut rx) = mpsc::unbounded_channel();
    let runner = Runner::new(robot.clone(), tx);
    runner.start(0, plan()).unwrap();
    until(|| robot.polls.load(Ordering::SeqCst) > 0).await;
    robot.report(FaultKind::Recoverable);
    until(|| runner.blocked().is_some()).await;
    let outcome = ended(&mut rx).await;
    runner.stop().await;
    runner.drain().await;
    runner.shutdown().await;
    assert!(
        matches!(
            outcome,
            Some(Outcome::Aborted {
                fault: Some(FaultKind::Recoverable),
                ..
            })
        ),
        "{outcome:?}"
    );
    assert_eq!(robot.starts.load(Ordering::SeqCst), 1);
    assert_eq!(robot.cancels.load(Ordering::SeqCst), 1);
}

#[tokio::test]
async fn a_fatal_report_aborts_without_sending_a_cancel_or_another_motion() {
    let robot = Arc::new(FaultDriver::new(2));
    let (tx, mut rx) = mpsc::unbounded_channel();
    let runner = Runner::new(robot.clone(), tx);
    runner.start(0, plan()).unwrap();
    until(|| robot.polls.load(Ordering::SeqCst) > 0).await;
    robot.report(FaultKind::Fatal);
    until(|| runner.blocked().is_some()).await;
    robot.goal_gate.add_permits(2);
    let outcome = ended(&mut rx).await;
    let starts = robot.starts.load(Ordering::SeqCst);
    let cancels = robot.cancels.load(Ordering::SeqCst);
    assert!(runner.recover().await.is_err());
    runner.stop().await;
    runner.drain().await;
    runner.shutdown().await;
    assert!(
        matches!(
            outcome,
            Some(Outcome::Aborted {
                fault: Some(FaultKind::Fatal),
                ..
            })
        ),
        "{outcome:?}"
    );
    assert_eq!(starts, 1);
    assert_eq!(cancels, 0, "fatal loss must not send more driver commands");
}

#[tokio::test]
async fn recovery_cannot_clear_a_fault_while_a_start_still_owns_an_unknown_goal() {
    let robot = Arc::new(FaultDriver::new(0));
    let (tx, mut rx) = mpsc::unbounded_channel();
    let runner = Runner::new(robot.clone(), tx);
    let job = runner.start(0, plan()).unwrap();
    until(|| robot.starts.load(Ordering::SeqCst) == 1).await;
    robot.report(FaultKind::Recoverable);
    until(|| runner.blocked().is_some()).await;
    let early_recovery = runner.recover().await;
    let recoveries = robot.recoveries.load(Ordering::SeqCst);
    robot.start_gate.add_permits(2);
    robot.goal_gate.add_permits(2);
    let outcome = ended(&mut rx).await;
    runner.finish(job);
    let late_recovery = runner.recover().await;
    runner.stop().await;
    runner.drain().await;
    runner.shutdown().await;
    assert!(
        early_recovery.is_err(),
        "recovery cleared the lock before the start returned"
    );
    assert_eq!(recoveries, 0);
    assert!(
        matches!(
            outcome,
            Some(Outcome::Aborted {
                fault: Some(FaultKind::Recoverable),
                ..
            })
        ),
        "{outcome:?}"
    );
    assert!(late_recovery.is_ok(), "{late_recovery:?}");
    assert_eq!(robot.starts.load(Ordering::SeqCst), 1);
    assert_eq!(robot.cancels.load(Ordering::SeqCst), 1);
}

#[tokio::test]
async fn a_fault_interrupts_a_pending_observation_before_the_next_motion() {
    let robot = Arc::new(FaultDriver::new(2));
    let (tx, mut rx) = mpsc::unbounded_channel();
    let runner = Runner::new(robot.clone(), tx);
    let mut steps = vec![Step {
        phase: "snapshot",
        action: Action::Snap {
            camera: "head".into(),
        },
        contact_ok_mm: None,
        contact_err_key: None,
    }];
    steps.extend_from_slice(plan().steps());
    let job = runner
        .start(0, Plan::new("camera-moves", steps, json!({})).unwrap())
        .unwrap();
    until(|| robot.observes.load(Ordering::SeqCst) == 1).await;
    robot.report(FaultKind::Recoverable);
    until(|| runner.blocked().is_some()).await;
    let outcome = ended(&mut rx).await;
    if outcome.is_some() {
        runner.finish(job);
    }
    runner.stop().await;
    runner.drain().await;
    runner.shutdown().await;
    assert!(
        matches!(
            outcome,
            Some(Outcome::Aborted {
                fault: Some(FaultKind::Recoverable),
                ..
            })
        ),
        "{outcome:?}"
    );
    assert_eq!(robot.starts.load(Ordering::SeqCst), 0);
    assert_eq!(robot.cancels.load(Ordering::SeqCst), 0);
}

#[tokio::test]
async fn a_fault_with_an_unconfirmed_stop_cannot_be_recovered() {
    let robot = Arc::new(FaultDriver::new(2));
    robot.refuse_cancel.store(true, Ordering::SeqCst);
    let (tx, mut rx) = mpsc::unbounded_channel();
    let runner = Runner::new(robot.clone(), tx);
    let job = runner.start(0, plan()).unwrap();
    until(|| robot.polls.load(Ordering::SeqCst) > 0).await;
    robot.report(FaultKind::Recoverable);
    until(|| runner.blocked().is_some()).await;
    let outcome = ended(&mut rx).await;
    if outcome.is_some() {
        runner.finish(job);
    }
    let recovery = runner.recover().await;
    runner.stop().await;
    runner.drain().await;
    runner.shutdown().await;
    assert!(
        matches!(
            outcome,
            Some(Outcome::Aborted {
                fault: Some(FaultKind::Recoverable),
                ..
            })
        ),
        "{outcome:?}"
    );
    assert!(
        recovery.is_err(),
        "an unsettled goal must keep recovery locked"
    );
    assert_eq!(robot.recoveries.load(Ordering::SeqCst), 0);
    assert_eq!(robot.starts.load(Ordering::SeqCst), 1);
    assert_eq!(robot.cancels.load(Ordering::SeqCst), 1);
}

#[tokio::test]
async fn recovery_waits_for_a_detached_stop_tail_to_finish() {
    let robot = Arc::new(FaultDriver::new(2));
    robot.cancel_gate.acquire().await.unwrap().forget();
    let (tx, mut rx) = mpsc::unbounded_channel();
    let runner = Arc::new(Runner::new(robot.clone(), tx));
    runner.start(0, plan()).unwrap();
    until(|| robot.polls.load(Ordering::SeqCst) > 0).await;
    robot.report(FaultKind::Recoverable);
    until(|| runner.blocked().is_some()).await;
    let stopping = tokio::spawn({
        let runner = runner.clone();
        async move { runner.stop().await }
    });
    until(|| runner.busy().is_none()).await;
    let recovery = runner.recover().await;
    let recoveries = robot.recoveries.load(Ordering::SeqCst);
    robot.cancel_gate.add_permits(1);
    let stopped = stopping.await.unwrap();
    let outcome = ended(&mut rx).await;
    runner.drain().await;
    runner.shutdown().await;
    assert!(
        recovery.is_err(),
        "recovery cleared a lock while its stop tail still ran"
    );
    assert_eq!(recoveries, 0);
    assert!(stopped.unwrap().confirmed);
    assert!(
        matches!(outcome, Some(Outcome::Aborted { .. } | Outcome::Cancelled)),
        "{outcome:?}"
    );
    assert_eq!(robot.starts.load(Ordering::SeqCst), 1);
}

#[tokio::test]
async fn a_healthy_plan_still_finishes_both_commands() {
    let robot = Arc::new(FaultDriver::new(2));
    let (tx, mut rx) = mpsc::unbounded_channel();
    let runner = Runner::new(robot.clone(), tx);
    robot.goal_gate.add_permits(2);
    runner.start(0, plan()).unwrap();
    let outcome = ended(&mut rx).await;
    runner.stop().await;
    runner.drain().await;
    runner.shutdown().await;
    assert!(matches!(outcome, Some(Outcome::Done { .. })), "{outcome:?}");
    assert_eq!(robot.starts.load(Ordering::SeqCst), 2);
    assert_eq!(robot.cancels.load(Ordering::SeqCst), 0);
    assert!(runner.blocked().is_none());
}

#[tokio::test]
async fn an_explicit_stop_without_a_fault_is_still_cancelled_not_aborted() {
    let robot = Arc::new(FaultDriver::new(2));
    let (tx, mut rx) = mpsc::unbounded_channel();
    let runner = Runner::new(robot.clone(), tx);
    runner.start(0, plan()).unwrap();
    until(|| robot.polls.load(Ordering::SeqCst) > 0).await;
    let stopped = runner.stop().await.unwrap();
    let outcome = ended(&mut rx).await;
    runner.drain().await;
    runner.shutdown().await;
    assert!(stopped.confirmed);
    assert_eq!(outcome, Some(Outcome::Cancelled));
    assert_eq!(robot.starts.load(Ordering::SeqCst), 1);
    assert_eq!(robot.cancels.load(Ordering::SeqCst), 1);
    assert!(runner.blocked().is_none());
}

#[tokio::test]
async fn recovery_stays_blocked_when_drain_owns_the_unfinished_stop_tail() {
    let robot = Arc::new(FaultDriver::new(2));
    robot.cancel_gate.acquire().await.unwrap().forget();
    let (tx, _rx) = mpsc::unbounded_channel();
    let runner = Arc::new(Runner::new(robot.clone(), tx));
    runner.start(0, plan()).unwrap();
    until(|| robot.polls.load(Ordering::SeqCst) > 0).await;
    robot.report(FaultKind::Recoverable);
    until(|| robot.cancels.load(Ordering::SeqCst) == 1).await;
    let stopping = tokio::spawn({
        let runner = runner.clone();
        async move { runner.stop().await }
    });
    until(|| runner.busy().is_none()).await;
    let (draining_tx, draining_rx) = tokio::sync::oneshot::channel();
    let draining = tokio::spawn({
        let runner = runner.clone();
        async move {
            let drain = runner.drain();
            tokio::pin!(drain);
            tokio::select! {
                biased;
                () = &mut drain => panic!("pending cancellation drained early"),
                () = async {} => {}
            }
            let _ = draining_tx.send(());
            drain.await;
        }
    });
    draining_rx.await.unwrap();
    let recovery = runner.recover().await;
    let recoveries = robot.recoveries.load(Ordering::SeqCst);
    robot.cancel_gate.add_permits(1);
    stopping.await.unwrap();
    draining.await.unwrap();
    let settled_recovery = runner.recover().await;
    runner.shutdown().await;
    assert!(recovery.is_err(), "recovery bypassed a tail owned by drain");
    assert_eq!(recoveries, 0);
    assert!(settled_recovery.is_ok(), "{settled_recovery:?}");
}

#[tokio::test]
async fn a_fatal_escalation_during_settlement_is_preserved_in_the_outcome() {
    let robot = Arc::new(FaultDriver::new(2));
    robot.cancel_gate.acquire().await.unwrap().forget();
    let (tx, mut rx) = mpsc::unbounded_channel();
    let runner = Runner::new(robot.clone(), tx);
    runner.start(0, plan()).unwrap();
    until(|| robot.polls.load(Ordering::SeqCst) > 0).await;
    robot.report(FaultKind::Recoverable);
    until(|| robot.cancels.load(Ordering::SeqCst) == 1).await;
    robot.report(FaultKind::Fatal);
    until(|| runner.blocked().is_some_and(|why| why.contains("fatal"))).await;
    robot.cancel_gate.add_permits(1);
    let outcome = ended(&mut rx).await;
    runner.stop().await;
    runner.drain().await;
    runner.shutdown().await;
    assert!(
        matches!(
            outcome,
            Some(Outcome::Aborted {
                fault: Some(FaultKind::Fatal),
                ..
            })
        ),
        "{outcome:?}"
    );
    assert!(runner.recover().await.is_err());
    assert_eq!(robot.starts.load(Ordering::SeqCst), 1);
    assert_eq!(robot.cancels.load(Ordering::SeqCst), 1);
    assert_eq!(robot.recoveries.load(Ordering::SeqCst), 0);
}

#[tokio::test]
async fn a_latched_recoverable_fault_never_downgrades_a_fatal_start_error() {
    let robot = Arc::new(FaultDriver::new(0));
    robot.fatal_start.store(true, Ordering::SeqCst);
    let (tx, mut rx) = mpsc::unbounded_channel();
    let runner = Runner::new(robot.clone(), tx);
    runner.start(0, plan()).unwrap();
    until(|| robot.starts.load(Ordering::SeqCst) == 1).await;
    robot.report(FaultKind::Recoverable);
    until(|| runner.blocked().is_some()).await;
    robot.start_gate.add_permits(1);
    let outcome = ended(&mut rx).await;
    runner.stop().await;
    runner.drain().await;
    runner.shutdown().await;
    assert!(
        matches!(
            outcome,
            Some(Outcome::Aborted {
                fault: Some(FaultKind::Fatal),
                ..
            })
        ),
        "{outcome:?}"
    );
    assert!(runner.recover().await.is_err());
    assert_eq!(robot.starts.load(Ordering::SeqCst), 1);
    assert_eq!(robot.cancels.load(Ordering::SeqCst), 0);
    assert_eq!(robot.recoveries.load(Ordering::SeqCst), 0);
}

#[tokio::test]
async fn a_fault_during_ordinary_error_settlement_still_aborts_the_job() {
    let robot = Arc::new(FaultDriver::new(2));
    robot.fail_goal.store(true, Ordering::SeqCst);
    robot.cancel_gate.acquire().await.unwrap().forget();
    let (tx, mut rx) = mpsc::unbounded_channel();
    let runner = Runner::new(robot.clone(), tx);
    runner.start(0, plan()).unwrap();
    until(|| robot.polls.load(Ordering::SeqCst) > 0).await;
    robot.goal_gate.add_permits(1);
    until(|| robot.cancels.load(Ordering::SeqCst) == 1).await;
    robot.report(FaultKind::Fatal);
    until(|| runner.blocked().is_some_and(|why| why.contains("fatal"))).await;
    robot.cancel_gate.add_permits(1);
    let outcome = ended(&mut rx).await;
    runner.stop().await;
    runner.drain().await;
    runner.shutdown().await;
    assert!(
        matches!(
            outcome,
            Some(Outcome::Aborted {
                fault: Some(FaultKind::Fatal),
                ..
            })
        ),
        "{outcome:?}"
    );
    assert!(runner.recover().await.is_err());
    assert_eq!(robot.starts.load(Ordering::SeqCst), 1);
    assert_eq!(robot.cancels.load(Ordering::SeqCst), 1);
    assert_eq!(robot.recoveries.load(Ordering::SeqCst), 0);
}
