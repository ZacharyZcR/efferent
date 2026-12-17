//! Backend-independent driver conformance suite.
//!
//! Every [`Robot`] driver — built-in simulator, Isaac launcher, Unitree DDS,
//! or future external/hardware drivers — must obey the same goal and hold
//! invariants documented in `docs/architecture.md`. The async functions here
//! take any `R: Robot` so the exact same checks run across backends.

use std::sync::Arc;
use std::time::Duration;

use serde_json::json;
use tokio::sync::mpsc;

use crate::pack::g1d_supermarket::skills;
use crate::robot::{Arm, Robot};
use crate::runner::{Event, Outcome, Runner};
use crate::skill::{Action, Plan, Step};

const LEFT_TARGET: [f64; 3] = [0.40, 0.15, 0.78];
const LEFT_TARGET_2: [f64; 3] = [0.42, 0.15, 0.84];
const RIGHT_TARGET: [f64; 3] = [0.40, -0.15, 0.78];
const Q70: [f64; 4] = [0.0, 0.5736, 0.0, 0.8192];

fn two_step_arm_plan() -> Plan {
    Plan::in_workspace(
        "conformance",
        vec![
            Step {
                phase: "step1",
                action: Action::Move {
                    arm: Arm::Left,
                    pos: LEFT_TARGET,
                    quat_xyzw: Q70,
                },
                contact_ok_mm: None,
            },
            Step {
                phase: "step2",
                action: Action::Move {
                    arm: Arm::Left,
                    pos: LEFT_TARGET_2,
                    quat_xyzw: Q70,
                },
                contact_ok_mm: None,
            },
        ],
        json!({"arm": "left"}),
        skills::WORKSPACE,
    )
    .expect("conformance plan is inside workspace")
}

fn tcp_pos(state: &serde_json::Value, arm: Arm) -> Option<[f64; 3]> {
    serde_json::from_value(state[arm.name()]["pos"].clone()).ok()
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
/// holding. If `state()` exposes TCP coordinates, the cancelled arm must stay
/// still (< 2 mm drift) afterwards.
pub async fn cancel_confirms_hold<R: Robot>(robot: Arc<R>, advance: impl Fn(Duration)) {
    let id = robot
        .move_ee(Arm::Left, LEFT_TARGET, Q70)
        .await
        .expect("start arm move");
    advance(Duration::from_millis(400));

    let status = robot.cancel_goal(&id).await.expect("cancel must confirm");
    assert_eq!(status, "canceled", "expected canceled status, got {status}");

    let after = robot
        .goal(&id, Duration::ZERO)
        .await
        .expect("goal state after cancel");
    assert!(
        after.is_final(),
        "cancel_goal returned before goal became final: {after:?}"
    );

    if let Ok(st0) = robot.state().await
        && let Some(p0) = tcp_pos(&st0, Arm::Left)
    {
        advance(Duration::from_secs(1));
        let st1 = robot.state().await.expect("state after hold");
        let p1 = tcp_pos(&st1, Arm::Left).expect("left TCP pos after hold");
        let drift = dist_mm(p0, p1);
        assert!(
            drift < 2.0,
            "cancelled arm moved {drift:.2} mm after cancel_goal returned"
        );
    }
}

/// Unknown or unreadable goal IDs must fail closed (`Err`), never report a
/// fabricated final status.
pub async fn unknown_goal_fails_closed<R: Robot>(robot: Arc<R>) {
    assert!(
        robot
            .goal("nonexistent-conformance-goal", Duration::ZERO)
            .await
            .is_err(),
        "goal() on unknown ID must fail closed"
    );
    assert!(
        robot
            .cancel_goal("nonexistent-conformance-goal")
            .await
            .is_err(),
        "cancel_goal() on unknown ID must fail closed"
    );
}

/// Conflicting motions must be refused while the base is driving or braking
/// and while an arm is moving.
pub async fn busy_or_braking_refuses_conflicts<R: Robot>(
    robot: Arc<R>,
    check_brake_window: bool,
    advance: impl Fn(Duration),
) {
    // Base drive is refused while an arm is moving.
    let arm_id = robot
        .move_ee(Arm::Left, LEFT_TARGET, Q70)
        .await
        .expect("start arm move");
    assert!(
        robot.drive(-0.2, 0.0).await.is_err(),
        "drive must be refused while an arm is moving"
    );
    assert_eq!(robot.cancel_goal(&arm_id).await.unwrap(), "canceled");

    // Arm and gripper commands are refused while the base is driving.
    let drive_id = robot.drive(-0.2, 0.0).await.expect("start drive");
    assert!(
        robot.move_ee(Arm::Left, LEFT_TARGET, Q70).await.is_err(),
        "move_ee must be refused while base is driving"
    );
    assert!(
        robot.grip(Arm::Left, true).await.is_err(),
        "grip must be refused while base is driving"
    );

    advance(Duration::from_millis(300));
    assert_eq!(robot.cancel_goal(&drive_id).await.unwrap(), "canceled");

    if check_brake_window {
        // Braking window immediately after cancel still refuses conflicting starts.
        assert!(
            robot.move_ee(Arm::Left, LEFT_TARGET, Q70).await.is_err(),
            "move_ee must be refused during base brake window"
        );
        assert!(
            robot.grip(Arm::Left, true).await.is_err(),
            "grip must be refused during base brake window"
        );
        assert!(
            robot.drive(0.1, 0.0).await.is_err(),
            "new drive must be refused during base brake window"
        );
        advance(Duration::from_millis(600));
    }

    let ok_id = robot
        .move_ee(Arm::Left, LEFT_TARGET, Q70)
        .await
        .expect("arm move should succeed once base is idle");
    assert_eq!(robot.cancel_goal(&ok_id).await.unwrap(), "canceled");
}

/// Cancelling by goal ID must only cancel that goal and never disturb
/// another running goal.
pub async fn cancel_by_id_does_not_affect_other_goals<R: Robot>(
    robot: Arc<R>,
    advance: impl Fn(Duration),
) {
    let left = robot
        .move_ee(Arm::Left, LEFT_TARGET, Q70)
        .await
        .expect("start left arm move");
    let right = robot
        .move_ee(Arm::Right, RIGHT_TARGET, Q70)
        .await
        .expect("start right arm move");
    advance(Duration::from_millis(300));

    assert_eq!(robot.cancel_goal(&left).await.unwrap(), "canceled");
    assert_eq!(
        robot.goal(&left, Duration::ZERO).await.unwrap().status,
        "canceled"
    );
    assert_eq!(
        robot.goal(&right, Duration::ZERO).await.unwrap().status,
        "executing",
        "cancelling left arm goal must not disturb right arm goal"
    );

    // Cancelling a nonexistent ID must also leave the active goal untouched.
    let _ = robot.cancel_goal("nonexistent-conformance-goal").await;
    assert_eq!(
        robot.goal(&right, Duration::ZERO).await.unwrap().status,
        "executing"
    );

    assert_eq!(robot.cancel_goal(&right).await.unwrap(), "canceled");
}

/// Run the full non-fault conformance suite against any `R: Robot` (built-in
/// simulator, fake, Isaac launcher, DDS or external driver).
pub async fn run_driver_suite<R: Robot>(
    robot: Arc<R>,
    check_brake_window: bool,
    advance: impl Fn(Duration),
) {
    cancel_confirms_hold(robot.clone(), &advance).await;
    unknown_goal_fails_closed(robot.clone()).await;
    busy_or_braking_refuses_conflicts(robot.clone(), check_brake_window, &advance).await;
    cancel_by_id_does_not_affect_other_goals(robot, &advance).await;
}

/// Fault check A: when `cancel_goal` fails, `Runner::stop()` reports
/// `confirmed == false` and locks out all subsequent motions until recovery.
pub async fn unconfirmed_cancel_locks_out_runner<R: Robot>(
    robot: Arc<R>,
    inject_refuse_cancel: impl FnOnce(),
    clear_fault: impl FnOnce(),
    advance: impl Fn(Duration),
) {
    let (tx, mut rx) = mpsc::unbounded_channel();
    let runner = Runner::new(robot.clone(), tx).cancel_timeout(Duration::from_millis(100));
    let job = runner
        .start(runner.epoch(), two_step_arm_plan())
        .expect("start job");
    // Wait until step 1 is executing.
    wait_for_executing(&mut rx, job, &advance).await;

    inject_refuse_cancel();
    let stopped = runner.stop().await.expect("job should be stopped");
    assert!(
        !stopped.confirmed,
        "unconfirmed cancel must report confirmed=false"
    );
    assert!(
        runner.start(runner.epoch(), two_step_arm_plan()).is_err(),
        "runner must lock out new motions after an unconfirmed stop"
    );

    clear_fault();
    runner.confirm().await.expect("confirm after recovery");
    let job2 = runner
        .start(runner.epoch(), two_step_arm_plan())
        .expect("runner should unlock after confirm");
    wait_for_executing(&mut rx, job2, &advance).await;
    assert!(runner.stop().await.expect("clean stop").confirmed);
}

/// Fault check B: when a running goal's status becomes unreadable/missing,
/// `Runner` fails closed (never reports `Outcome::Done`).
pub async fn missing_goal_status_fails_closed<R: Robot>(
    robot: Arc<R>,
    inject_missing: impl FnOnce(),
    advance: impl Fn(Duration),
) {
    let (tx, mut rx) = mpsc::unbounded_channel();
    let runner = Runner::new(robot, tx).cancel_timeout(Duration::from_millis(100));
    let job = runner
        .start(runner.epoch(), two_step_arm_plan())
        .expect("start job");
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
pub async fn robot_loss_stops_outgoing_commands<R: Robot>(
    robot: Arc<R>,
    inject_loss: impl FnOnce(),
    commands: impl Fn() -> Vec<String>,
    advance: impl Fn(Duration),
) {
    let (tx, mut rx) = mpsc::unbounded_channel();
    let runner = Runner::new(robot, tx).cancel_timeout(Duration::from_millis(100));
    let job = runner
        .start(runner.epoch(), two_step_arm_plan())
        .expect("start job");
    wait_for_executing(&mut rx, job, &advance).await;

    inject_loss();
    let outcome = wait_for_end(&mut rx, job, &advance).await;
    assert!(
        matches!(outcome, Outcome::Aborted { .. }),
        "robot loss must abort job, got {outcome:?}"
    );
    assert!(
        runner.start(runner.epoch(), two_step_arm_plan()).is_err(),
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
    use crate::runner::tests::Fake;
    use crate::sim::{Clock, Faults, SimRobot, supermarket_objects};

    fn manual_sim() -> Arc<SimRobot> {
        Arc::new(SimRobot::with_clock(Clock::manual(), supermarket_objects()))
    }

    #[tokio::test]
    async fn sim_passes_driver_conformance_suite() {
        let sim = manual_sim();
        let s = sim.clone();
        run_driver_suite(sim, true, move |dt| s.advance(dt)).await;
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
        run_driver_suite(fake, false, |_| {}).await;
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
