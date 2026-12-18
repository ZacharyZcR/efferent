//! Backend-independent driver conformance suite.
//!
//! Every [`Driver`] — built-in simulator, Isaac launcher, Unitree DDS,
//! external stdio driver or real hardware — must obey the same goal and hold
//! invariants documented in `docs/architecture.md`. Checks auto-tailor to the
//! driver's declared [`crate::driver::ProbeSpec`] and report every passed or
//! skipped check in [`ConformanceReport`].

use std::sync::Arc;
use std::time::Duration;

use serde_json::{Value, json};
use tokio::sync::mpsc;

use crate::driver::{Driver, ProbeCall};
use crate::runner::{Event, Outcome, Runner};
use crate::skill::{Action, Plan, Step};

/// Outcome of one conformance check.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CheckOutcome {
    Passed(&'static str),
    Skipped {
        check: &'static str,
        reason: &'static str,
    },
}

/// Summary returned by [`run_driver_suite`], recording every passed or skipped
/// check together with the capability-derived skip reason.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ConformanceReport {
    pub outcomes: Vec<CheckOutcome>,
}

impl ConformanceReport {
    pub fn passed(&self) -> Vec<&'static str> {
        self.outcomes
            .iter()
            .filter_map(|o| match o {
                CheckOutcome::Passed(name) => Some(*name),
                CheckOutcome::Skipped { .. } => None,
            })
            .collect()
    }

    pub fn skipped(&self) -> Vec<(&'static str, &'static str)> {
        self.outcomes
            .iter()
            .filter_map(|o| match o {
                CheckOutcome::Skipped { check, reason } => Some((*check, *reason)),
                CheckOutcome::Passed(_) => None,
            })
            .collect()
    }
}

fn probe_plan<D: Driver>(driver: &D) -> Plan {
    let probe = driver
        .capabilities()
        .probe
        .as_ref()
        .expect("driver must declare capabilities.probe for runner fault checks");
    let step = |phase: &'static str| Step {
        phase,
        action: Action::Command {
            command: probe.start.command.clone(),
            args: probe.start.args.clone(),
            description: format!("probe {}", probe.start.command),
        },
        contact_ok_mm: None,
        contact_err_key: None,
    };
    Plan::new("conformance", vec![step("step1"), step("step2")], json!({}))
        .expect("conformance probe plan is valid")
}

fn read_hold_pos(state: &Value, pointer: &str) -> Result<[f64; 3], String> {
    let val = state
        .pointer(pointer)
        .ok_or_else(|| format!("state missing probe.hold_pos pointer `{pointer}`"))?;
    serde_json::from_value(val.clone())
        .map_err(|e| format!("state at probe.hold_pos `{pointer}` is not [f64; 3]: {e}"))
}

fn dist_mm(a: [f64; 3], b: [f64; 3]) -> f64 {
    a.iter()
        .zip(b)
        .map(|(x, y)| (x - y).powi(2))
        .sum::<f64>()
        .sqrt()
        * 1000.0
}

/// `cancel_goal` must not return `Ok` before the goal is confirmed final and
/// holding. When `hold_pos` is declared (a JSON Pointer into `observe("state")`),
/// the cancelled actuator must stay still (< 2 mm drift) afterwards; a missing
/// pointer fails the check, while `None` records `Skipped("cancel_hold_drift")`.
pub async fn cancel_confirms_hold<D: Driver>(
    driver: Arc<D>,
    probe: &ProbeCall,
    hold_pos: Option<&str>,
    advance: impl Fn(Duration),
) -> CheckOutcome {
    let id = driver
        .start(&probe.command, probe.args.clone())
        .await
        .expect("start probe command");
    advance(Duration::from_millis(400));

    let status = driver.cancel_goal(&id).await.expect("cancel must confirm");
    assert_eq!(status, "canceled", "expected canceled status, got {status}");

    let after = driver
        .goal(&id, Duration::ZERO)
        .await
        .expect("goal state after cancel");
    assert!(
        after.is_final(),
        "cancel_goal returned before goal became final: {after:?}"
    );

    let Some(ptr) = hold_pos else {
        return CheckOutcome::Skipped {
            check: "cancel_hold_drift",
            reason: "driver declared no probe.hold_pos JSON pointer",
        };
    };

    let st0 = driver
        .observe("state", json!({}))
        .await
        .expect("observe state after cancel (probe.hold_pos declared)")
        .into_json()
        .expect("state observation must be JSON");
    let p0 = read_hold_pos(&st0, ptr).expect("read TCP pos at probe.hold_pos after cancel");
    advance(Duration::from_secs(1));
    let st1 = driver
        .observe("state", json!({}))
        .await
        .expect("observe state after hold window")
        .into_json()
        .expect("state observation must be JSON");
    let p1 = read_hold_pos(&st1, ptr).expect("read TCP pos at probe.hold_pos after hold window");
    let drift = dist_mm(p0, p1);
    assert!(
        drift < 2.0,
        "cancelled motion moved {drift:.2} mm after cancel_goal returned"
    );
    CheckOutcome::Passed("cancel_hold_drift")
}

/// Unknown or unreadable goal IDs must fail closed (`Err`), never report a
/// fabricated final status.
pub async fn unknown_goal_fails_closed<D: Driver>(driver: Arc<D>) {
    assert!(
        driver
            .goal("nonexistent-conformance-goal", Duration::ZERO)
            .await
            .is_err(),
        "goal() on unknown ID must fail closed"
    );
    assert!(
        driver
            .cancel_goal("nonexistent-conformance-goal")
            .await
            .is_err(),
        "cancel_goal() on unknown ID must fail closed"
    );
}

/// Commands not declared in `capabilities` must fail closed (`Err`).
pub async fn unsupported_command_fails_closed<D: Driver>(driver: Arc<D>) {
    assert!(
        driver
            .start("__efferent_unsupported_command__", json!({}))
            .await
            .is_err(),
        "undeclared command must fail closed"
    );
}

/// Conflicting motions must be refused while the conflicting resource is busy
/// or (when `brakes` is true) still inside its post-stop braking window.
pub async fn busy_or_braking_refuses_conflicts<D: Driver>(
    driver: Arc<D>,
    start: &ProbeCall,
    conflict: &ProbeCall,
    brakes: bool,
    advance: impl Fn(Duration),
) {
    // Conflict is refused while start is running.
    let start_id = driver
        .start(&start.command, start.args.clone())
        .await
        .expect("start primary probe");
    assert!(
        driver
            .start(&conflict.command, conflict.args.clone())
            .await
            .is_err(),
        "conflicting command must be refused while primary motion runs"
    );
    assert_eq!(driver.cancel_goal(&start_id).await.unwrap(), "canceled");

    // Primary motion is refused while conflict is running.
    let conflict_id = driver
        .start(&conflict.command, conflict.args.clone())
        .await
        .expect("start conflicting probe");
    assert!(
        driver
            .start(&start.command, start.args.clone())
            .await
            .is_err(),
        "primary command must be refused while conflicting motion runs"
    );

    advance(Duration::from_millis(300));
    assert_eq!(driver.cancel_goal(&conflict_id).await.unwrap(), "canceled");

    if brakes {
        assert!(
            driver
                .start(&start.command, start.args.clone())
                .await
                .is_err(),
            "primary command must be refused during brake window"
        );
        assert!(
            driver
                .start(&conflict.command, conflict.args.clone())
                .await
                .is_err(),
            "conflicting command must be refused during brake window"
        );
        advance(Duration::from_millis(600));
    }

    let ok_id = driver
        .start(&start.command, start.args.clone())
        .await
        .expect("primary command should succeed once conflict is idle");
    assert_eq!(driver.cancel_goal(&ok_id).await.unwrap(), "canceled");
}

/// Cancelling by goal ID must only cancel that goal and never disturb
/// another concurrently running goal.
pub async fn cancel_by_id_does_not_affect_other_goals<D: Driver>(
    driver: Arc<D>,
    start: &ProbeCall,
    independent: &ProbeCall,
    advance: impl Fn(Duration),
) {
    let first = driver
        .start(&start.command, start.args.clone())
        .await
        .expect("start primary probe");
    let second = driver
        .start(&independent.command, independent.args.clone())
        .await
        .expect("start independent probe");
    advance(Duration::from_millis(300));

    assert_eq!(driver.cancel_goal(&first).await.unwrap(), "canceled");
    assert_eq!(
        driver.goal(&first, Duration::ZERO).await.unwrap().status,
        "canceled"
    );
    assert_eq!(
        driver.goal(&second, Duration::ZERO).await.unwrap().status,
        "executing",
        "cancelling first goal must not disturb independent goal"
    );

    // Cancelling a nonexistent ID must also leave the active goal untouched.
    let _ = driver.cancel_goal("nonexistent-conformance-goal").await;
    assert_eq!(
        driver.goal(&second, Duration::ZERO).await.unwrap().status,
        "executing"
    );

    assert_eq!(driver.cancel_goal(&second).await.unwrap(), "canceled");
}

/// Run the full non-fault conformance suite against any `D: Driver`,
/// automatically skipping checks whose probe commands are not declared.
pub async fn run_driver_suite<D: Driver>(
    driver: Arc<D>,
    advance: impl Fn(Duration),
) -> ConformanceReport {
    let mut report = ConformanceReport::default();

    unknown_goal_fails_closed(driver.clone()).await;
    report
        .outcomes
        .push(CheckOutcome::Passed("unknown_goal_fails_closed"));

    unsupported_command_fails_closed(driver.clone()).await;
    report
        .outcomes
        .push(CheckOutcome::Passed("unsupported_command_fails_closed"));

    let Some(probe) = driver.capabilities().probe.clone() else {
        for check in [
            "cancel_confirms_hold",
            "cancel_hold_drift",
            "busy_or_braking_refuses_conflicts",
            "cancel_by_id_does_not_affect_other_goals",
        ] {
            report.outcomes.push(CheckOutcome::Skipped {
                check,
                reason: "driver declared no conformance probe",
            });
        }
        return report;
    };

    let drift_outcome = cancel_confirms_hold(
        driver.clone(),
        &probe.start,
        probe.hold_pos.as_deref(),
        &advance,
    )
    .await;
    report
        .outcomes
        .push(CheckOutcome::Passed("cancel_confirms_hold"));
    report.outcomes.push(drift_outcome);

    if let Some(conflict) = &probe.conflict {
        busy_or_braking_refuses_conflicts(
            driver.clone(),
            &probe.start,
            conflict,
            probe.brakes,
            &advance,
        )
        .await;
        report
            .outcomes
            .push(CheckOutcome::Passed("busy_or_braking_refuses_conflicts"));
    } else {
        report.outcomes.push(CheckOutcome::Skipped {
            check: "busy_or_braking_refuses_conflicts",
            reason: "driver declared no conflicting probe command",
        });
    }

    if let Some(independent) = &probe.independent {
        cancel_by_id_does_not_affect_other_goals(driver, &probe.start, independent, &advance).await;
        report.outcomes.push(CheckOutcome::Passed(
            "cancel_by_id_does_not_affect_other_goals",
        ));
    } else {
        report.outcomes.push(CheckOutcome::Skipped {
            check: "cancel_by_id_does_not_affect_other_goals",
            reason: "driver declared no independent concurrent probe command",
        });
    }

    report
}

/// Fault check A: when `cancel_goal` fails, `Runner::stop()` reports
/// `confirmed == false` and locks out all subsequent motions until recovery.
pub async fn unconfirmed_cancel_locks_out_runner<D: Driver>(
    driver: Arc<D>,
    inject_refuse_cancel: impl FnOnce(),
    clear_fault: impl FnOnce(),
    advance: impl Fn(Duration),
) {
    let plan = probe_plan(&*driver);
    let (tx, mut rx) = mpsc::unbounded_channel();
    let runner = Runner::new(driver, tx).cancel_timeout(Duration::from_millis(100));
    let job = runner
        .start(runner.epoch(), plan.clone())
        .expect("start job");
    wait_for_executing(&mut rx, job, &advance).await;

    inject_refuse_cancel();
    let stopped = runner.stop().await.expect("job should be stopped");
    assert!(
        !stopped.confirmed,
        "unconfirmed cancel must report confirmed=false"
    );
    assert!(
        runner.start(runner.epoch(), plan.clone()).is_err(),
        "runner must lock out new motions after an unconfirmed stop"
    );

    clear_fault();
    runner.confirm().await.expect("confirm after recovery");
    let job2 = runner
        .start(runner.epoch(), plan)
        .expect("runner should unlock after confirm");
    wait_for_executing(&mut rx, job2, &advance).await;
    assert!(runner.stop().await.expect("clean stop").confirmed);
}

/// Fault check B: when a running goal's status becomes unreadable/missing,
/// `Runner` fails closed (never reports `Outcome::Done`).
pub async fn missing_goal_status_fails_closed<D: Driver>(
    driver: Arc<D>,
    inject_missing: impl FnOnce(),
    advance: impl Fn(Duration),
) {
    let plan = probe_plan(&*driver);
    let (tx, mut rx) = mpsc::unbounded_channel();
    let runner = Runner::new(driver, tx).cancel_timeout(Duration::from_millis(100));
    let job = runner.start(runner.epoch(), plan).expect("start job");
    wait_for_executing(&mut rx, job, &advance).await;

    inject_missing();
    let outcome = wait_for_end(&mut rx, job, &advance).await;
    assert!(
        matches!(outcome, Outcome::Failed { .. } | Outcome::Aborted { .. }),
        "missing goal status must fail closed, got {outcome:?}"
    );
}

/// Fault check C: once the robot is lost, `Runner` aborts and sends zero
/// further commands (not even `cancel_goal`), and refuses new starts.
pub async fn robot_loss_stops_outgoing_commands<D: Driver>(
    driver: Arc<D>,
    inject_loss: impl FnOnce(),
    commands: impl Fn() -> Vec<String>,
    advance: impl Fn(Duration),
) {
    let plan = probe_plan(&*driver);
    let (tx, mut rx) = mpsc::unbounded_channel();
    let runner = Runner::new(driver, tx).cancel_timeout(Duration::from_millis(100));
    let job = runner
        .start(runner.epoch(), plan.clone())
        .expect("start job");
    wait_for_executing(&mut rx, job, &advance).await;

    inject_loss();
    let outcome = wait_for_end(&mut rx, job, &advance).await;
    assert!(
        matches!(outcome, Outcome::Aborted { .. }),
        "robot loss must abort job, got {outcome:?}"
    );
    assert!(
        runner.start(runner.epoch(), plan).is_err(),
        "runner must lock out new motions after robot loss"
    );
    let lost_cmds: Vec<String> = commands()
        .into_iter()
        .filter(|c| c.contains("while lost"))
        .collect();
    assert!(
        lost_cmds.is_empty(),
        "no commands may be sent after robot loss, saw: {lost_cmds:?}"
    );
}

async fn wait_for_executing(
    rx: &mut mpsc::UnboundedReceiver<Event>,
    job: u64,
    advance: &impl Fn(Duration),
) {
    for _ in 0..200 {
        while let Ok(ev) = rx.try_recv() {
            if matches!(
                ev,
                Event::Progress {
                    job: j,
                    status,
                    ..
                } if j == job && status == "executing"
            ) {
                return;
            }
        }
        advance(Duration::from_millis(50));
        tokio::time::sleep(Duration::from_millis(2)).await;
    }
    panic!("job {job} did not reach executing status");
}

async fn wait_for_end(
    rx: &mut mpsc::UnboundedReceiver<Event>,
    job: u64,
    advance: &impl Fn(Duration),
) -> Outcome {
    for _ in 0..300 {
        while let Ok(ev) = rx.try_recv() {
            if let Event::Ended { job: j, outcome } = ev
                && j == job
            {
                return outcome;
            }
        }
        advance(Duration::from_millis(50));
        tokio::time::sleep(Duration::from_millis(2)).await;
    }
    panic!("job {job} did not end");
}

#[cfg(test)]
mod tests {
    use std::sync::atomic::Ordering;

    use super::*;
    use crate::Error;
    use crate::driver::{Capabilities, CommandSpec, Observation, ProbeSpec};
    use crate::robot::GoalState;
    use crate::runner::tests::Fake;
    use crate::sim::{Clock, Faults, SimRobot, supermarket_objects};
    use crate::vision::Snapshot;

    /// Test helper: forwards every [`Driver`] call to `inner` while exposing custom `caps`.
    struct OverrideCaps<D> {
        inner: Arc<D>,
        caps: Capabilities,
    }

    impl<D: Driver> Driver for OverrideCaps<D> {
        fn capabilities(&self) -> &Capabilities {
            &self.caps
        }

        async fn start(&self, command: &str, args: Value) -> Result<String, Error> {
            if !self.caps.supports_command(command) {
                return Err(Error::new(format!("unsupported command: {command}")));
            }
            self.inner.start(command, args).await
        }

        async fn goal(&self, id: &str, wait: Duration) -> Result<GoalState, Error> {
            self.inner.goal(id, wait).await
        }

        async fn cancel_goal(&self, id: &str) -> Result<String, Error> {
            self.inner.cancel_goal(id).await
        }

        async fn observe(&self, what: &str, args: Value) -> Result<Observation, Error> {
            self.inner.observe(what, args).await
        }

        async fn alive(&self) -> Result<(), Error> {
            self.inner.alive().await
        }

        async fn recover(&self) -> Result<(), Error> {
            self.inner.recover().await
        }

        async fn locate(&self, object: &str, snaps: &[Snapshot]) -> Result<[f64; 3], Error> {
            self.inner.locate(object, snaps).await
        }
    }

    fn manual_sim() -> Arc<SimRobot> {
        Arc::new(SimRobot::with_clock(Clock::manual(), supermarket_objects()))
    }

    #[tokio::test]
    async fn sim_passes_driver_conformance_suite() {
        let sim = manual_sim();
        let s = sim.clone();
        let report = run_driver_suite(sim, move |dt| s.advance(dt)).await;
        assert_eq!(
            report.passed(),
            [
                "unknown_goal_fails_closed",
                "unsupported_command_fails_closed",
                "cancel_confirms_hold",
                "cancel_hold_drift",
                "busy_or_braking_refuses_conflicts",
                "cancel_by_id_does_not_affect_other_goals",
            ]
        );
        assert!(report.skipped().is_empty(), "{report:?}");
    }

    #[tokio::test]
    async fn single_arm_capabilities_auto_skip_conflict_and_independent_checks() {
        let sim = manual_sim();
        let s = sim.clone();
        let single_arm_caps = Capabilities {
            driver: "single-arm".into(),
            robot: "ur-like".into(),
            commands: vec![CommandSpec {
                name: "move_ee".into(),
                resumable: true,
                result_key: None,
            }],
            observations: vec!["state".into()],
            probe: Some(ProbeSpec {
                start: ProbeCall {
                    command: "move_ee".into(),
                    args: json!({
                        "arm": "left",
                        "pos": [0.40, 0.15, 0.78],
                        "quat_xyzw": [0.0, 0.5736, 0.0, 0.8192],
                    }),
                },
                conflict: None,
                independent: None,
                brakes: false,
                hold_pos: Some("/left/pos".into()),
            }),
        };
        let drv = Arc::new(OverrideCaps {
            inner: sim,
            caps: single_arm_caps,
        });
        let report = run_driver_suite(drv, move |dt| s.advance(dt)).await;
        assert_eq!(
            report.passed(),
            [
                "unknown_goal_fails_closed",
                "unsupported_command_fails_closed",
                "cancel_confirms_hold",
                "cancel_hold_drift",
            ]
        );
        let skipped: Vec<&str> = report.skipped().into_iter().map(|(c, _)| c).collect();
        assert_eq!(
            skipped,
            [
                "busy_or_braking_refuses_conflicts",
                "cancel_by_id_does_not_affect_other_goals",
            ]
        );
    }

    #[tokio::test]
    async fn missing_hold_pos_records_skipped_drift_check() {
        let sim = manual_sim();
        let s = sim.clone();
        let mut caps = sim.capabilities().clone();
        caps.probe.as_mut().unwrap().hold_pos = None;
        let drv = Arc::new(OverrideCaps { inner: sim, caps });
        let report = run_driver_suite(drv, move |dt| s.advance(dt)).await;
        assert!(
            report
                .skipped()
                .iter()
                .any(|(check, _)| *check == "cancel_hold_drift"),
            "missing hold_pos must record Skipped(cancel_hold_drift): {report:?}"
        );
        assert!(!report.passed().contains(&"cancel_hold_drift"));
    }

    #[tokio::test]
    #[should_panic(expected = "probe.hold_pos")]
    async fn declared_hold_pos_missing_from_state_fails_drift_check() {
        let sim = manual_sim();
        let s = sim.clone();
        let mut caps = sim.capabilities().clone();
        caps.probe.as_mut().unwrap().hold_pos = Some("/nonexistent/pos".into());
        let drv = Arc::new(OverrideCaps { inner: sim, caps });
        let _ = run_driver_suite(drv, move |dt| s.advance(dt)).await;
    }

    #[tokio::test]
    async fn sim_fault_unconfirmed_cancel_locks_out_runner() {
        let sim = manual_sim();
        let s1 = sim.clone();
        let s2 = sim.clone();
        let s3 = sim.clone();
        unconfirmed_cancel_locks_out_runner(
            sim,
            move || {
                s1.set_faults(Faults {
                    refuse_cancel: true,
                    ..Default::default()
                });
            },
            move || s2.set_faults(Faults::default()),
            move |dt| s3.advance(dt),
        )
        .await;
    }

    #[tokio::test]
    async fn sim_fault_missing_goal_status_fails_closed() {
        let sim = manual_sim();
        let s1 = sim.clone();
        let s2 = sim.clone();
        missing_goal_status_fails_closed(
            sim,
            move || {
                s1.set_faults(Faults {
                    missing_goal: true,
                    ..Default::default()
                });
            },
            move |dt| s2.advance(dt),
        )
        .await;
    }

    #[tokio::test]
    async fn sim_fault_robot_loss_stops_outgoing_commands() {
        let sim = manual_sim();
        let s1 = sim.clone();
        let s2 = sim.clone();
        let s3 = sim.clone();
        robot_loss_stops_outgoing_commands(
            sim,
            move || {
                s1.set_faults(Faults {
                    lost: true,
                    ..Default::default()
                });
            },
            move || s2.commands(),
            move |dt| s3.advance(dt),
        )
        .await;
    }

    #[tokio::test]
    async fn fake_passes_driver_conformance_suite() {
        let fake = Arc::new(Fake::default());
        let report = run_driver_suite(fake, |_| {}).await;
        // Fake::state() returns an empty object and Fake::capabilities() has hold_pos=None.
        assert_eq!(report.passed().len(), 5);
        assert_eq!(report.skipped().len(), 1);
        assert_eq!(report.skipped()[0].0, "cancel_hold_drift");
    }

    #[tokio::test]
    async fn fake_fault_unconfirmed_cancel_locks_out_runner() {
        let fake = Arc::new(Fake::default());
        let f1 = fake.clone();
        let f2 = fake.clone();
        unconfirmed_cancel_locks_out_runner(
            fake,
            move || f1.refuse_cancel.store(true, Ordering::SeqCst),
            move || f2.refuse_cancel.store(false, Ordering::SeqCst),
            |_| {},
        )
        .await;
    }

    #[tokio::test]
    async fn fake_fault_missing_goal_status_fails_closed() {
        let fake = Arc::new(Fake::default());
        let f1 = fake.clone();
        missing_goal_status_fails_closed(
            fake,
            move || f1.goal_errors.store(10, Ordering::SeqCst),
            |_| {},
        )
        .await;
    }

    #[tokio::test]
    async fn fake_fault_robot_loss_stops_outgoing_commands() {
        let fake = Arc::new(Fake::default());
        let f1 = fake.clone();
        let f2 = fake.clone();
        robot_loss_stops_outgoing_commands(
            fake,
            move || f1.lost.store(true, Ordering::SeqCst),
            move || f2.commands(),
            |_| {},
        )
        .await;
    }
}
