//! Runs one plan at a time as a preemptible background job.
//!
//! Contracts:
//! - After every await the job checks for cancellation before it sends
//!   anything else. A cancelled job sends nothing more except the cancel of
//!   its own goal, so a cancelled target is never sent again.
//! - Stopping cancels the job's goal by id, never "all": a cancel for "all"
//!   could reach the robot before a `move_ee` still in flight.
//! - A new job sends its first command only after the previous job has fully
//!   exited, so a late command from the old job cannot preempt the new one.
//! - A job may only start in the current epoch: once a model turn has been
//!   abandoned, nothing it asked for can start.
//! - A stop the robot did not confirm (the cancel failed or timed out) blocks
//!   every new motion until `confirm` sees the goal ended or cancels it again.
//! - When a command fails and the robot does not answer `alive` either, the
//!   job is aborted: nothing more is sent, and motions stay blocked until the
//!   robot is back and its last goal is settled.
//! - When `alive` reports a fault ([`FaultKind`]) the job is aborted and
//!   motions are blocked without retrying anything. `confirm` never clears a
//!   fault. A recoverable fault is cleared only by `recover` (after a person
//!   approved it, and only if no stop is left unconfirmed); a fatal fault is
//!   never cleared in this session.
//! - A fault the robot reports on its own ([`Driver::fault`]) locks motions
//!   at once, even while idle, and interrupts the current plan. A running job
//!   reports it when it ends; otherwise `Event::Fault` does. Only serve needs
//!   repeated lock IDs.

use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use serde::Serialize;
use serde_json::{Value, json};
use tokio::sync::{Notify, mpsc, oneshot};
use tokio::task::{AbortHandle, JoinHandle};

use crate::Error;
use crate::driver::{Driver, FaultKind};
use crate::robot::GoalState;
use crate::skill::{Action, Plan, Step};

const POLL: Duration = Duration::from_millis(300);
/// How long a cancel may take before the stop counts as unconfirmed.
const CANCEL_TIMEOUT: Duration = Duration::from_secs(3);
/// How long the driver may take to clear a recoverable fault.
const RECOVER_TIMEOUT: Duration = Duration::from_secs(10);

#[derive(Debug)]
pub enum Event {
    /// The job is about to send its first command (the previous job has exited).
    Started {
        job: u64,
        kind: &'static str,
    },
    Progress {
        job: u64,
        phase: &'static str,
        status: String,
        pos_err_mm: Value,
    },
    Ended {
        job: u64,
        outcome: Outcome,
    },
    /// The robot reported a fault while no job was running; motions are
    /// locked already.
    Fault(Error),
}

#[derive(Debug, Clone, PartialEq, Serialize)]
#[serde(tag = "outcome", rename_all = "lowercase")]
pub enum Outcome {
    Done {
        result: Value,
    },
    Failed {
        error: String,
    },
    /// The robot or simulator stopped answering or reported a fault. Nothing
    /// more was sent and motions are refused: until `confirm` succeeds (no
    /// fault), until a person approves `recover` (recoverable) or for the rest
    /// of the session (fatal).
    Aborted {
        error: String,
        #[serde(skip_serializing_if = "Option::is_none")]
        fault: Option<FaultKind>,
    },
    Cancelled,
}

/// What `stop` reports: what was running, how far it got and how the robot
/// confirmed the hold.
#[derive(Debug, Clone, Serialize)]
pub struct Stopped {
    pub job: u64,
    pub kind: &'static str,
    pub info: Value,
    pub phase: &'static str,
    pub progress: Value,
    pub hold: String,
    /// The robot confirmed the goal ended. When false the arm may still be
    /// moving, and no new motion starts until `confirm` succeeds.
    pub confirmed: bool,
    /// Whether this interrupted job has remaining steps that `resume` can continue.
    pub resumable: bool,
}

#[derive(Default)]
struct Status {
    step: usize,
    phase: &'static str,
    phase_since: Option<Instant>,
    /// The goal this job owns right now. Whoever takes it out cancels it.
    goal: Option<String>,
    /// The job itself owns the next cancel: a `move_ee` is in flight (its
    /// goal id is not back yet), or the job saw the stop first and is
    /// cancelling its goal. `stop` then waits for the job to report.
    in_flight: bool,
    /// This job has not yet joined the previous job's cancellation tail.
    waiting_on_tail: bool,
    progress: Value,
    /// Last completed goal results keyed by `CommandSpec.result_key`, carried over if resumed.
    results: serde_json::Map<String, Value>,
    /// The plan the job runs now, once a locate step has made it again (`step` counts in it).
    plan: Option<Plan>,
    /// Set by the job when it cancelled its own goal after a stop: the
    /// report and whether the robot confirmed it.
    hold: Option<(String, bool)>,
    /// True once the job has finished running and is about to emit `Event::Ended`.
    ended: bool,
}

struct Job {
    id: u64,
    plan: Plan,
    cancel: Arc<AtomicBool>,
    cancel_notify: Arc<Notify>,
    status: Arc<Mutex<Status>>,
    handle: JoinHandle<()>,
}

/// An interrupted job that can be continued from `step` if no other motion or
/// unrelated speech invalidates it first.
#[derive(Clone)]
struct Paused {
    job: u64,
    plan: Plan,
    step: usize,
    results: serde_json::Map<String, Value>,
    /// True right after `stop()`: the person has not spoken again since the
    /// stop, so `resume` is refused until the next person utterance flips it
    /// to false; a further utterance without resuming clears `paused`.
    fresh: bool,
}

#[derive(Default)]
struct Inner {
    closed: bool,
    reflex_at: Option<Instant>,
    report_replacements: bool,
    epoch: u64,
    next_id: u64,
    current: Option<Job>,
    paused: Option<Paused>,
    /// The last job that was stopped or ended; the next job waits for it.
    tail: Option<JoinHandle<()>>,
    /// Completion must remain observable even while `drain` owns the join handle.
    tail_completion: Option<AbortHandle>,
}

/// Why no motion may start: a stop the robot did not confirm (so `goal` may
/// still be running), a lost robot, or a fault the robot reported.
#[derive(Debug)]
pub(crate) struct Blocked {
    pub id: u64,
    goal: Option<String>,
    pub why: String,
    pub fault: Option<FaultKind>,
}

// Each report gets a distinct identity, even when the same fault recurs.
type Block = Arc<Mutex<Option<Arc<Blocked>>>>;

/// Lock out motions. An unsettled goal is never forgotten, and a lock only
/// gets harder to clear: no fault < recoverable < fatal.
fn block(blocked: &Block, goal: Option<String>, fault: Option<FaultKind>, why: String) {
    let mut slot = blocked.lock().unwrap();
    let old = slot.as_ref();
    let goal = goal.or_else(|| old.and_then(|b| b.goal.clone()));
    let (fault, why) = match old {
        Some(b) if b.fault > fault => (b.fault, b.why.clone()),
        _ => (fault, why),
    };
    static NEXT: AtomicU64 = AtomicU64::new(1);
    let id = NEXT.fetch_add(1, Ordering::Relaxed);
    *slot = Some(Arc::new(Blocked {
        id,
        goal,
        why,
        fault,
    }));
}

/// Why motions are locked after `alive` failed with `e`.
fn lock_why(e: &Error) -> String {
    match e.fault() {
        None => format!("the robot was lost during a motion ({e})"),
        Some(FaultKind::Recoverable) => format!(
            "the robot reported a recoverable fault ({e}); only a person can clear it through recover"
        ),
        Some(FaultKind::Fatal) => {
            format!("the robot reported a fatal fault ({e}); nothing in this session can clear it")
        }
    }
}

/// The lock `recover` may clear: a recoverable fault and no unconfirmed stop.
fn recoverable(blocked: Option<Arc<Blocked>>) -> Result<Arc<Blocked>, Error> {
    let b = blocked.ok_or_else(|| Error::new("nothing to recover: motions are not locked"))?;
    let refuse = |why: &str| Err(Error::new(format!("{}; {why}", b.why)));
    match (b.fault, &b.goal) {
        (None, _) => refuse("recover does not clear this lock"),
        (Some(FaultKind::Fatal), _) => refuse("a fatal fault cannot be recovered"),
        (Some(FaultKind::Recoverable), Some(goal)) => refuse(&format!(
            "goal {goal} was never confirmed stopped, so recover cannot clear this lock"
        )),
        (Some(FaultKind::Recoverable), None) => Ok(b),
    }
}

fn ensure_recovery_idle(inner: &Inner) -> Result<(), Error> {
    let running = inner
        .current
        .as_ref()
        .is_some_and(|job| !job.status.lock().unwrap().ended);
    let stopping = inner
        .tail_completion
        .as_ref()
        .is_some_and(|tail| !tail.is_finished());
    if running || stopping {
        return Err(Error::new(
            "recovery must wait until the running job and its stop have finished",
        ));
    }
    Ok(())
}

/// Lock out motions as soon as the robot reports a fault, under the same
/// lock a job starts with. A running job reports its own fault. While idle,
/// notify on escalation and, for controllers using lock IDs, on replacement.
async fn watch_faults<D: Driver>(
    driver: Arc<D>,
    inner: Arc<Mutex<Inner>>,
    blocked: Block,
    events: mpsc::UnboundedSender<Event>,
) {
    loop {
        let e = driver.fault().await;
        let inner = inner.lock().unwrap();
        let known = blocked
            .lock()
            .unwrap()
            .as_ref()
            .is_some_and(|b| b.fault >= e.fault());
        block(&blocked, None, e.fault(), lock_why(&e));
        let idle = inner
            .current
            .as_ref()
            .is_none_or(|j| j.status.lock().unwrap().ended);
        // A controller addresses a particular lock ID. Even a repeat of
        // the same fault invalidates its snapshot and pending recovery.
        if idle && (!known || inner.report_replacements) {
            let _ = events.send(Event::Fault(e));
        } else if let Some(job) = &inner.current {
            job.cancel_notify.notify_one();
        }
    }
}

pub struct Runner<D> {
    driver: Arc<D>,
    events: mpsc::UnboundedSender<Event>,
    inner: Arc<Mutex<Inner>>,
    blocked: Block,
    cancel_timeout: Duration,
    /// Waits on [`Driver::fault`] until shutdown or drop.
    watcher: tokio::sync::Mutex<Option<JoinHandle<()>>>,
}

impl<D> Drop for Runner<D> {
    fn drop(&mut self) {
        if let Some(watcher) = self.watcher.get_mut() {
            watcher.abort();
        }
    }
}

impl<D: Driver> Runner<D> {
    /// Must be called within a Tokio runtime: it starts the fault watcher.
    pub fn new(driver: Arc<D>, events: mpsc::UnboundedSender<Event>) -> Self {
        let inner = Arc::<Mutex<Inner>>::default();
        let blocked = Block::default();
        let watcher = tokio::spawn(watch_faults(
            driver.clone(),
            inner.clone(),
            blocked.clone(),
            events.clone(),
        ));
        Self {
            driver,
            events,
            inner,
            blocked,
            cancel_timeout: CANCEL_TIMEOUT,
            watcher: tokio::sync::Mutex::new(Some(watcher)),
        }
    }

    /// Why motions are refused right now, if they are.
    pub fn blocked(&self) -> Option<String> {
        self.blocked.lock().unwrap().as_ref().map(|b| b.why.clone())
    }

    pub(crate) fn report_lock_replacements(&self) {
        self.lock().report_replacements = true;
    }

    pub(crate) fn lockout(&self) -> Option<Arc<Blocked>> {
        self.blocked.lock().unwrap().clone()
    }

    pub(crate) fn job(&self) -> Option<u64> {
        self.lock().current.as_ref().map(|j| j.id)
    }

    // The transport closes the start gate synchronously, even if Session is
    // still waiting for a cancellation report.
    pub(crate) fn close(&self) {
        let mut inner = self.lock();
        if !inner.closed {
            inner.closed = true;
            if let Some(job) = &inner.current {
                // Fence the next step even before Session polls stop().
                job.cancel.store(true, Ordering::SeqCst);
            }
            inner.epoch += 1;
        }
    }

    pub fn epoch(&self) -> u64 {
        self.lock().epoch
    }

    /// Nothing asked for in an earlier epoch can start any more.
    pub fn next_epoch(&self) -> u64 {
        let mut inner = self.lock();
        inner.epoch += 1;
        inner.epoch
    }

    /// The running job's kind, if any.
    pub fn busy(&self) -> Option<&'static str> {
        self.lock().current.as_ref().map(|j| j.plan.kind())
    }

    /// The running job's phase and how long it has been in it.
    pub fn phase(&self) -> Option<(&'static str, Duration)> {
        let inner = self.lock();
        let status = inner.current.as_ref()?.status.lock().unwrap();
        Some((status.phase, status.phase_since?.elapsed()))
    }

    /// One snapshot, so a late observation cannot be attributed to a new job.
    pub(crate) fn active_phase(&self) -> Option<(u64, &'static str, &'static str)> {
        let inner = self.lock();
        let job = inner.current.as_ref()?;
        let status = job.status.lock().unwrap();
        (!status.ended && status.phase_since.is_some()).then_some((
            job.id,
            job.plan.kind(),
            status.phase,
        ))
    }

    /// Even an idle reflex withdraws permission to resume a previous hold.
    pub(crate) fn require_speech(&self) {
        let mut inner = self.lock();
        inner.reflex_at = Some(Instant::now());
        if let Some(p) = &mut inner.paused {
            p.fresh = true;
        }
    }

    pub(crate) fn reflex_at(&self) -> Option<Instant> {
        self.lock().reflex_at
    }

    /// Discard any saved interrupted plan so a later `resume` is refused.
    pub fn clear_paused(&self) {
        self.lock().paused = None;
    }

    /// Record a person utterance while idle. The first utterance after a pause
    /// (e.g. "go on") keeps the paused task resumable for that turn; any further
    /// utterance without resuming invalidates it.
    pub fn note_speech(&self) {
        let mut inner = self.lock();
        inner.reflex_at = None;
        if let Some(p) = &mut inner.paused {
            if p.fresh {
                p.fresh = false;
            } else {
                inner.paused = None;
            }
        }
    }

    /// Build and re-validate a plan for the remaining steps of the just-stopped
    /// job. Refused while `paused.fresh` is still true (the person has not
    /// spoken again since the stop). Returns the interrupted job's id alongside
    /// the validated plan so `start_resume` can verify nothing invalidated it
    /// while awaiting approval.
    pub fn resume_plan(&self) -> Result<(u64, Plan), Error> {
        let paused = self
            .lock()
            .paused
            .clone()
            .ok_or_else(|| Error::new("no interrupted task to resume"))?;
        if paused.fresh {
            return Err(Error::new(
                "rejected: resume only after the person asks for it",
            ));
        }
        let plan = paused.plan.rest(paused.step, paused.job)?;
        Ok((paused.job, plan))
    }

    pub fn start(&self, epoch: u64, plan: Plan) -> Result<u64, Error> {
        self.start_inner(epoch, None, plan)
    }

    /// Start a validated resume plan, succeeding only if `paused_job` is still
    /// the active paused job and the person has spoken since the stop.
    pub fn start_resume(&self, epoch: u64, paused_job: u64, plan: Plan) -> Result<u64, Error> {
        self.start_inner(epoch, Some(paused_job), plan)
    }

    fn start_inner(
        &self,
        epoch: u64,
        expect_paused: Option<u64>,
        plan: Plan,
    ) -> Result<u64, Error> {
        let mut inner = self.lock();
        if inner.closed || inner.reflex_at.is_some() || epoch != inner.epoch {
            return Err(Error::new(
                "not started: a newer event superseded this request",
            ));
        }
        if let Some(why) = self.blocked() {
            return Err(Error::new(format!(
                "rejected: {why}; no motion starts until the runtime confirms the robot is safe"
            )));
        }
        if let Some(job) = &inner.current {
            return Err(Error::new(format!(
                "rejected: a {} is still running; call hold first",
                job.plan.kind()
            )));
        }
        check_plan_commands(self.driver.capabilities(), &plan)?;
        let initial_results = if let Some(expected) = expect_paused {
            let Some(paused) = inner.paused.as_ref().filter(|p| p.job == expected) else {
                return Err(Error::new(
                    "rejected: the interrupted task is no longer resumable",
                ));
            };
            if paused.fresh {
                return Err(Error::new(
                    "rejected: resume only after the person asks for it",
                ));
            }
            paused.results.clone()
        } else {
            serde_json::Map::new()
        };
        // Any new motion (including consuming the resume itself) invalidates the paused plan.
        inner.paused = None;
        inner.next_id += 1;
        let id = inner.next_id;
        let cancel = Arc::new(AtomicBool::new(false));
        let cancel_notify = Arc::new(Notify::new());
        let tail = inner.tail.take();
        let status = Arc::new(Mutex::new(Status {
            waiting_on_tail: tail.is_some(),
            results: initial_results.clone(),
            ..Status::default()
        }));
        let saved_plan = plan.clone();
        let work = Work {
            id,
            driver: self.driver.clone(),
            events: self.events.clone(),
            cancel: cancel.clone(),
            cancel_notify: cancel_notify.clone(),
            status: status.clone(),
            blocked: self.blocked.clone(),
            cancel_timeout: self.cancel_timeout,
            initial_results,
        };
        let handle = tokio::spawn(async move {
            if let Some(tail) = tail {
                let _ = tail.await;
            }
            work.status.lock().unwrap().waiting_on_tail = false;
            let outcome = if work.cancelled() {
                Outcome::Cancelled
            } else if let Some(why) = work.blocked.lock().unwrap().as_ref().map(|b| b.why.clone()) {
                Outcome::Failed {
                    error: format!(
                        "rejected: {why}; no motion starts until the runtime confirms the robot is safe"
                    ),
                }
            } else {
                let _ = work.events.send(Event::Started {
                    job: id,
                    kind: plan.kind(),
                });
                work.run(&plan).await
            };
            work.status.lock().unwrap().ended = true;
            let _ = work.events.send(Event::Ended { job: id, outcome });
        });
        inner.current = Some(Job {
            id,
            plan: saved_plan,
            cancel,
            cancel_notify,
            status,
            handle,
        });
        Ok(id)
    }

    /// Called for `Event::Ended`. True if `job` was the current job; false
    /// for the late end of a job that was already stopped.
    pub fn finish(&self, job: u64) -> bool {
        let mut inner = self.lock();
        if inner.current.as_ref().is_none_or(|j| j.id != job) {
            return false;
        }
        let ended = inner.current.take().unwrap();
        inner.tail_completion = Some(ended.handle.abort_handle());
        inner.tail = Some(ended.handle);
        true
    }

    /// Stop the running job and confirm that the robot holds.
    ///
    /// Cancel-safe: the cancel runs in its own task, which is also the tail
    /// the next job waits for. Dropping this future (an aborted model turn)
    /// only drops the wait for the report; a goal taken out here is always
    /// cancelled.
    pub async fn stop(&self) -> Option<Stopped> {
        let (stopped, report) = {
            let mut inner = self.lock();
            let (goal, in_flight, waiting_on_tail, step, phase, progress, results, replanned) = {
                let job = inner.current.as_ref()?;
                let mut s = job.status.lock().unwrap();
                if s.ended && !(inner.closed && s.hold.is_some()) {
                    return None;
                }
                job.cancel.store(true, Ordering::SeqCst);
                job.cancel_notify.notify_one();
                (
                    s.goal.take(),
                    s.in_flight,
                    s.waiting_on_tail,
                    s.step,
                    s.phase,
                    s.progress.clone(),
                    s.results.clone(),
                    s.plan.take(),
                )
            };
            let Job {
                id,
                plan,
                status,
                handle,
                ..
            } = inner.current.take()?;
            let plan = replanned.unwrap_or(plan);
            let kind = plan.kind();
            let info = plan.info().clone();
            let caps = self.driver.capabilities();
            let resumable = step < plan.steps().len()
                && plan.steps()[step..].iter().all(|s| {
                    s.command_name()
                        .is_none_or(|cmd| caps.command(cmd).is_some_and(|c| c.resumable))
                });
            inner.paused = resumable.then_some(Paused {
                job: id,
                plan,
                step,
                results,
                fresh: true,
            });
            let (tx, report) = oneshot::channel();
            let driver = self.driver.clone();
            let (blocked, limit) = (self.blocked.clone(), self.cancel_timeout);
            let tail = tokio::spawn(async move {
                match goal {
                    Some(goal) => {
                        let _ = tx.send(cancel_confirmed(&*driver, &goal, limit, &blocked).await);
                        let _ = handle.await;
                    }
                    None if !in_flight && !waiting_on_tail => {
                        let _ = tx.send((
                            "no arm goal was active; the arms hold their last goal".into(),
                            true,
                        ));
                        let _ = handle.await;
                    }
                    None => {
                        // Join this job and any cancellation tail it is waiting on.
                        let _ = handle.await;
                        let hold = status.lock().unwrap().hold.take();
                        let _ =
                            tx.send(hold.unwrap_or_else(
                                || match blocked.lock().unwrap().as_ref() {
                                    Some(lock) => (lock.why.clone(), false),
                                    None => ("the job exited".into(), true),
                                },
                            ));
                    }
                }
            });
            inner.tail_completion = Some(tail.abort_handle());
            inner.tail = Some(tail);
            let stopped = Stopped {
                job: id,
                kind,
                info,
                phase,
                progress,
                hold: String::new(),
                confirmed: true,
                resumable,
            };
            (stopped, report)
        };
        let (hold, confirmed) = report
            .await
            .unwrap_or_else(|_| ("the stop task ended without a report".into(), false));
        Some(Stopped {
            hold,
            confirmed,
            ..stopped
        })
    }

    /// Give up on a cancel the robot has not answered after `timeout`.
    pub fn cancel_timeout(mut self, timeout: Duration) -> Self {
        self.cancel_timeout = timeout;
        self
    }

    /// After an unconfirmed stop or a lost robot: check that the goal has
    /// ended, or cancel it again. Motions may start again only when this
    /// succeeds. Never clears a fault.
    pub async fn confirm(&self) -> Result<(), Error> {
        let Some(blocked) = self.blocked.lock().unwrap().clone() else {
            return Ok(());
        };
        if blocked.fault.is_some() {
            return Err(Error::new(blocked.why.clone()));
        }
        let limit = self.cancel_timeout;
        let refuse = |e: Error| Error::new(format!("{}; still not confirmed: {e}", blocked.why));
        if let Err(e) = within(limit, self.driver.alive()).await {
            self.note_fault(&e);
            return Err(refuse(e));
        }
        if let Some(goal) = &blocked.goal {
            let ended = within(limit, self.driver.goal(goal, Duration::ZERO))
                .await
                .is_ok_and(|g| g.is_final());
            if !ended {
                within(limit, self.driver.cancel_goal(goal))
                    .await
                    .map_err(refuse)?;
            }
        }
        self.unblock(&blocked)
    }

    /// The recoverable fault that `recover` may clear, or why it may not.
    pub fn recoverable(&self) -> Result<String, Error> {
        self.recovery_target().map(|(_, why)| why)
    }

    pub(crate) fn recovery_target(&self) -> Result<(u64, String), Error> {
        let inner = self.lock();
        ensure_recovery_idle(&inner)?;
        recoverable(self.lockout()).map(|b| (b.id, b.why.clone()))
    }

    /// Clear a recoverable fault. Call it only after a person approved the
    /// recovery, and only after the current job and its stop have finished:
    /// the driver clears the fault, then the robot must answer `alive`.
    /// On any failure motions stay locked; nothing is retried.
    pub async fn recover(&self) -> Result<(), Error> {
        let blocked = recoverable(self.lockout())?;
        self.recover_if(self.epoch(), blocked.id).await
    }

    pub(crate) async fn recover_if(&self, epoch: u64, id: u64) -> Result<(), Error> {
        let blocked = {
            let inner = self.lock();
            let blocked = recoverable(self.lockout())?;
            ensure_recovery_idle(&inner)?;
            if inner.closed || epoch != inner.epoch || blocked.id != id {
                return Err(Error::new("recovery superseded"));
            }
            blocked
        };
        let refuse = |e: Error| Error::new(format!("{}; not recovered: {e}", blocked.why));
        if let Err(e) = within(RECOVER_TIMEOUT, self.driver.recover()).await {
            self.note_fault(&e);
            return Err(refuse(e));
        }
        if let Err(e) = within(self.cancel_timeout, self.driver.alive()).await {
            self.note_fault(&e);
            return Err(refuse(e));
        }
        let inner = self.lock();
        if inner.closed || epoch != inner.epoch {
            return Err(Error::new("recovery superseded"));
        }
        self.unblock(&blocked)
    }

    /// Record a fault seen while checking the robot, so it locks like one.
    fn note_fault(&self, e: &Error) {
        if let Some(fault) = e.fault() {
            block(&self.blocked, None, Some(fault), lock_why(e));
        }
    }

    /// A successful driver check applies only to the lock it started with.
    fn unblock(&self, seen: &Arc<Blocked>) -> Result<(), Error> {
        let mut current = self.blocked.lock().unwrap();
        if let Some(latest) = current.as_ref()
            && !Arc::ptr_eq(latest, seen)
        {
            return Err(Error::new(latest.why.clone()));
        }
        *current = None;
        Ok(())
    }

    /// Wait until the last stopped or ended job has exited.
    pub async fn drain(&self) {
        let tail = self.lock().tail.take();
        if let Some(tail) = tail {
            let _ = tail.await;
        }
    }

    /// After the final stop and drain, join the fault watcher so it releases
    /// the driver before the caller takes ownership. Do not start new jobs.
    pub async fn shutdown(&self) {
        // Keep the handle until the join completes, even if this caller is cancelled.
        let mut watcher = self.watcher.lock().await;
        if let Some(handle) = watcher.as_mut() {
            handle.abort();
            let _ = handle.await;
            *watcher = None;
        }
    }

    fn lock(&self) -> std::sync::MutexGuard<'_, Inner> {
        self.inner.lock().unwrap()
    }
}

/// The job side.
struct Work<D> {
    id: u64,
    driver: Arc<D>,
    events: mpsc::UnboundedSender<Event>,
    cancel: Arc<AtomicBool>,
    cancel_notify: Arc<Notify>,
    status: Arc<Mutex<Status>>,
    blocked: Block,
    cancel_timeout: Duration,
    initial_results: serde_json::Map<String, Value>,
}

impl<D: Driver> Work<D> {
    fn cancelled(&self) -> bool {
        self.cancel.load(Ordering::SeqCst)
    }

    fn fault_error(&self) -> Option<Error> {
        self.blocked
            .lock()
            .unwrap()
            .as_ref()
            .and_then(|b| b.fault.map(|fault| Error::with_fault(fault, b.why.clone())))
    }

    async fn interrupted(&self) -> Outcome {
        match self.fault_error() {
            Some(e) => self.failed(e).await,
            None => Outcome::Cancelled,
        }
    }

    async fn run(&self, plan: &Plan) -> Outcome {
        let mut results = self.initial_results.clone();
        let mut plan = plan.clone();
        let mut snaps = Vec::new();
        let mut next = 0;
        while let Some(step) = plan.steps().get(next).cloned() {
            let idx = next;
            next += 1;
            if self.cancelled() {
                return Outcome::Cancelled;
            }
            if let Some(e) = self.fault_error() {
                return self.failed(e).await;
            }
            {
                let mut s = self.status.lock().unwrap();
                s.step = idx;
                s.phase = step.phase;
                s.phase_since = Some(Instant::now());
            }
            let _ = self.events.send(Event::Progress {
                job: self.id,
                phase: step.phase,
                status: "started".into(),
                pos_err_mm: Value::Null,
            });
            match &step.action {
                Action::Snap { camera } => {
                    let fut = async {
                        self.driver
                            .observe("snap", json!({ "camera": camera }))
                            .await?
                            .into_snapshot()
                    };
                    match self.unless_stopped(fut).await {
                        None => return self.interrupted().await,
                        Some(Ok(s)) => snaps.push(s),
                        Some(Err(e)) => return self.failed(e).await,
                    }
                }
                Action::Locate { object } => {
                    let Some(found) = self
                        .unless_stopped(self.driver.locate(object, &snaps))
                        .await
                    else {
                        return self.interrupted().await;
                    };
                    snaps.clear();
                    // the rest of the plan is made from what was seen, then checked as a whole
                    match found
                        .and_then(|centre| plan.resume(centre))
                        .and_then(|rest| {
                            check_plan_commands(self.driver.capabilities(), &rest)?;
                            Ok(rest)
                        }) {
                        Ok(rest) => {
                            plan = rest;
                            next = 0;
                            let mut s = self.status.lock().unwrap();
                            s.plan = Some(plan.clone());
                            s.step = 0;
                        }
                        Err(e) => {
                            return Outcome::Failed {
                                error: e.to_string(),
                            };
                        }
                    }
                }
                _ => match self.run_goal(&step).await {
                    Ok(result) => {
                        if let Some(key) = step
                            .command_name()
                            .and_then(|cmd| self.driver.capabilities().command(cmd))
                            .and_then(|spec| spec.result_key.as_deref())
                        {
                            results.insert(key.to_string(), result.clone());
                            self.status
                                .lock()
                                .unwrap()
                                .results
                                .insert(key.to_string(), result);
                        }
                    }
                    Err(_) if self.cancelled() => return Outcome::Cancelled,
                    Err(e) => return self.failed(e).await,
                },
            }
            if matches!(step.action, Action::Snap { .. } | Action::Locate { .. }) {
                let _ = self.events.send(Event::Progress {
                    job: self.id,
                    phase: step.phase,
                    status: "succeeded".into(),
                    pos_err_mm: Value::Null,
                });
            }
        }
        if self.cancelled() {
            return Outcome::Cancelled;
        }
        if let Some(e) = self.fault_error() {
            return self.failed(e).await;
        }
        let mut out = serde_json::Map::new();
        out.insert("plan".into(), plan.info().clone());
        for (k, v) in results {
            out.insert(k, v);
        }
        Outcome::Done {
            result: Value::Object(out),
        }
    }

    /// `work`, unless this job is stopped first: then None at once, and `work` is dropped (a picture or a
    /// detection nobody waits for; the detector skips its late answer). Nothing moves meanwhile, so there is no
    /// goal to cancel and the next job can start right away.
    async fn unless_stopped<T>(&self, work: impl Future<Output = T>) -> Option<T> {
        tokio::select! {
            biased;
            () = self.cancel_notify.notified() => None,
            done = work => Some(done),
        }
    }

    async fn run_goal(&self, step: &Step) -> Result<Value, Error> {
        if let Some(e) = self.fault_error() {
            return Err(e);
        }
        let phase = step.phase;
        {
            let mut status = self.status.lock().unwrap();
            if self.cancelled() {
                return Err(Error::new("cancelled"));
            }
            status.in_flight = true;
        }
        let sent = match step.command_call() {
            Some((cmd, args)) => self.driver.start(cmd, args).await,
            None => Err(Error::new(format!("{phase}: not a goal"))),
        };
        let goal = {
            let mut s = self.status.lock().unwrap();
            let goal = match sent {
                Ok(goal) => goal,
                Err(e) => {
                    s.in_flight = false;
                    return Err(e);
                }
            };
            if self.cancelled() {
                Some(goal) // in_flight stays set: this job cancels it
            } else {
                s.in_flight = false;
                s.goal = Some(goal);
                None
            }
        };
        if let Some(goal) = goal {
            // Stopped while the start command was in flight: cancel exactly this goal.
            self.cancel_own(&goal).await;
            return Err(Error::new("cancelled"));
        }
        loop {
            if let Some(e) = self.fault_error() {
                return Err(e);
            }
            let id = self.status.lock().unwrap().goal.clone();
            let Some(id) = id else {
                return Err(Error::new("cancelled")); // stop() took the goal and cancelled it
            };
            let g = tokio::select! {
                biased;
                () = self.cancel_notify.notified() => Err(
                    self.fault_error().unwrap_or_else(|| Error::new("cancelled"))
                ),
                g = self.driver.goal(&id, POLL) => g,
            };
            if self.cancelled() {
                let mine = {
                    let mut s = self.status.lock().unwrap();
                    s.in_flight = s.goal.is_some();
                    s.goal.take()
                };
                if let Some(id) = mine {
                    self.cancel_own(&id).await;
                }
                return Err(Error::new("cancelled"));
            }
            let g = g?;
            self.status.lock().unwrap().progress =
                json!({"phase": phase, "status": g.status, "pos_err_mm": g.pos_err_mm});
            let _ = self.events.send(Event::Progress {
                job: self.id,
                phase,
                status: g.status.clone(),
                pos_err_mm: g.pos_err_mm.clone(),
            });
            if g.is_final() {
                self.status.lock().unwrap().goal = None;
                return match g.status.as_str() {
                    "succeeded" => Ok(g.result),
                    _ if stopped_on_contact(step, &g) => Ok(
                        json!({"contact": true, "pos_err_mm": g.pos_err_mm, "message": g.message}),
                    ),
                    other => Err(Error::new(format!("{phase}: {other} {}", g.message))),
                };
            }
        }
    }

    /// A command failed. If the robot still answers, cancel the goal that may
    /// still run (an unconfirmed cancel blocks motions). If it is gone too,
    /// abort: send nothing more (not even a cancel) and block motions,
    /// keeping the goal so that `confirm` can settle it later. A fault
    /// reported by `alive` aborts and blocks the same way, except that a
    /// recoverable fault (the controller holds the robot and still answers)
    /// first settles the goal, so a stop it did not confirm keeps its lock.
    async fn failed(&self, e: Error) -> Outcome {
        let strongest = |error: Error| {
            self.fault_error()
                .filter(|latched| latched.fault() >= error.fault())
                .unwrap_or(error)
        };
        let reported = strongest(e.clone());
        let lost = if reported.fault().is_some() {
            Some(reported)
        } else {
            match within(self.cancel_timeout, self.driver.alive()).await {
                Ok(()) => self.fault_error(),
                Err(error) => Some(strongest(error)),
            }
        };
        let should_settle = lost
            .as_ref()
            .is_none_or(|error| error.fault() == Some(FaultKind::Recoverable));
        let error = if should_settle {
            self.settle(e).await
        } else {
            e.to_string()
        };
        // Settlement can await a cancel while a fault arrives or escalates.
        let lost = lost.map(strongest).or_else(|| self.fault_error());
        let Some(lost) = lost else {
            return Outcome::Failed { error };
        };
        let fault = lost.fault();
        let goal = self.status.lock().unwrap().goal.take();
        block(&self.blocked, goal, fault, lock_why(&lost));
        Outcome::Aborted {
            error: format!("{error}; {lost}"),
            fault,
        }
    }

    /// Cancel the goal a failed step left behind, if any. Returns the error
    /// for the model, with the cancel's report when it was not confirmed.
    async fn settle(&self, e: Error) -> String {
        let goal = {
            let mut s = self.status.lock().unwrap();
            let goal = s.goal.take();
            s.in_flight |= goal.is_some(); // a stop now waits for this cancel
            goal
        };
        let Some(goal) = goal else {
            return e.to_string();
        };
        self.cancel_own(&goal).await;
        match self.status.lock().unwrap().hold.clone() {
            Some((hold, false)) => format!("{e}; {hold}"),
            _ => format!("{e}; goal {goal} cancelled"),
        }
    }

    async fn cancel_own(&self, goal: &str) {
        let hold = cancel_confirmed(&*self.driver, goal, self.cancel_timeout, &self.blocked).await;
        self.status.lock().unwrap().hold = Some(hold);
    }
}

fn check_plan_commands(caps: &crate::driver::Capabilities, plan: &Plan) -> Result<(), Error> {
    for step in plan.steps() {
        if let Some(cmd) = step.command_name()
            && !caps.supports_command(cmd)
        {
            return Err(Error::new(format!(
                "rejected: driver `{}` does not support command `{cmd}`",
                caps.driver
            )));
        }
    }
    Ok(())
}

/// A motion marked `contact_ok_mm` that the backend aborted because it stopped moving (the launcher: "stalled";
/// the DDS driver: "did not settle") no farther from its target than that.
fn stopped_on_contact(step: &Step, g: &GoalState) -> bool {
    let Some(limit) = step.contact_ok_mm else {
        return false;
    };
    if step.command_name().is_none() {
        return false;
    }
    let stalled = g.message.contains("stalled") || g.message.contains("did not settle");
    let err = step
        .contact_error_key()
        .and_then(|key| g.pos_err_mm[key].as_f64())
        .or_else(|| g.pos_err_mm.as_f64());
    g.status == "aborted" && stalled && err.is_some_and(|mm| mm <= limit)
}

/// Cancel `goal`. Returns the report and whether the robot confirmed it; an
/// unconfirmed cancel blocks new motions.
async fn cancel_confirmed<D: Driver>(
    driver: &D,
    goal: &str,
    limit: Duration,
    blocked: &Block,
) -> (String, bool) {
    match within(limit, driver.cancel_goal(goal)).await {
        Ok(status) => (format!("goal {goal} {status}; the arms hold"), true),
        Err(e) => {
            let why = format!("the stop of goal {goal} was not confirmed ({e})");
            block(blocked, Some(goal.into()), None, why.clone());
            (format!("{why}; the arm may still be moving"), false)
        }
    }
}

/// A robot call that gives up after `limit`.
async fn within<T>(
    limit: Duration,
    call: impl Future<Output = Result<T, Error>>,
) -> Result<T, Error> {
    tokio::time::timeout(limit, call).await.unwrap_or_else(|_| {
        Err(Error::new(format!(
            "no answer within {} ms",
            limit.as_millis()
        )))
    })
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::driver::{Capabilities, CommandSpec, Observation, parse_field};
    use crate::pack::g1d_supermarket::skills as skill;
    use crate::robot::{Arm, Camera, GoalState, SceneObject, g1d_capabilities};
    use tokio::sync::Semaphore;

    fn fake_default_caps() -> Capabilities {
        let mut caps = g1d_capabilities("fake", vec!["state".into(), "find".into()], false);
        if let Some(p) = caps.probe.as_mut() {
            // Fake::state() returns an empty object; declare no hold_pos so conformance skips drift cleanly.
            p.hold_pos = None;
        }
        caps
    }

    /// A robot that records every command. Goals run until cancelled;
    /// `gate` (when closed) holds `move_ee` and `grip` in flight.
    pub struct Fake {
        pub caps: Capabilities,
        pub log: Mutex<Vec<String>>,
        pub gate: Option<Semaphore>,
        /// When set, holds `cancel_goal` in flight.
        pub cancel_gate: Option<Semaphore>,
        pub goals: Arc<Mutex<Vec<(String, String, Value)>>>,
        pub objects: Vec<SceneObject>,
        /// How long `find` takes.
        pub find_delay: Duration,
        /// When set, holds `find` in flight; a `find` dropped while held
        /// notes "find <query> dropped".
        pub find_gate: Option<Semaphore>,
        /// `cancel_goal` fails while set.
        pub refuse_cancel: AtomicBool,
        /// The robot is gone: every call fails, `alive` too. Commands tried
        /// meanwhile are logged as "<call> while lost".
        pub lost: AtomicBool,
        /// The next this many `goal` polls fail; the goal keeps running.
        pub goal_errors: std::sync::atomic::AtomicUsize,
        /// How long a grip motion runs before completing on its own.
        pub grip_delay: Duration,
        /// The next this many `move_ee` goals succeed immediately instead of staying `executing`.
        pub auto_succeed_moves: std::sync::atomic::AtomicUsize,
        /// Message and pos_err_mm every goal reports.
        pub report: Mutex<(String, Value)>,
        /// What `locate` finds; `None`: an error.
        pub located: Mutex<Option<[f64; 3]>>,
        /// How long `locate` takes (a slow detector).
        pub locate_delay: Duration,
        /// When set, holds `alive` in flight and sets `alive_called`.
        pub alive_gate: Option<Semaphore>,
        pub alive_called: AtomicBool,
        /// A fault `alive` reports while set; `recover` clears a recoverable one.
        pub fault: Mutex<Option<FaultKind>>,
        /// Lets `fault()` report `fault` once per [`Fake::report`].
        pub reported: Notify,
        /// Faults `fault()` has reported.
        pub faults_seen: std::sync::atomic::AtomicUsize,
    }

    impl Default for Fake {
        fn default() -> Self {
            Self {
                caps: fake_default_caps(),
                log: Default::default(),
                gate: None,
                cancel_gate: None,
                goals: Default::default(),
                objects: Vec::new(),
                find_delay: Duration::ZERO,
                find_gate: None,
                refuse_cancel: AtomicBool::new(false),
                lost: AtomicBool::new(false),
                goal_errors: std::sync::atomic::AtomicUsize::new(0),
                grip_delay: Duration::ZERO,
                auto_succeed_moves: std::sync::atomic::AtomicUsize::new(0),
                report: Default::default(),
                located: Default::default(),
                locate_delay: Duration::ZERO,
                alive_gate: None,
                alive_called: AtomicBool::new(false),
                fault: Mutex::new(None),
                reported: Notify::new(),
                faults_seen: std::sync::atomic::AtomicUsize::new(0),
            }
        }
    }

    /// Notes its line on the fake's timeline when dropped, unless cleared.
    struct Noted<'a>(&'a Fake, Option<String>);

    impl Drop for Noted<'_> {
        fn drop(&mut self) {
            if let Some(line) = self.1.take() {
                self.0.record(line);
            }
        }
    }

    impl Fake {
        pub fn gated() -> Self {
            Self {
                gate: Some(Semaphore::new(0)),
                ..Self::default()
            }
        }

        fn record(&self, line: String) {
            self.log.lock().unwrap().push(line);
        }

        /// The robot reports `fault` on its own, as a heartbeat would see it.
        pub fn report(&self, fault: FaultKind) {
            *self.fault.lock().unwrap() = Some(fault);
            self.reported.notify_one();
        }

        pub fn commands(&self) -> Vec<String> {
            self.log.lock().unwrap().clone()
        }

        pub fn goal_status(&self, id: &str) -> String {
            self.goals
                .lock()
                .unwrap()
                .iter()
                .find(|g| g.0 == id)
                .unwrap()
                .1
                .clone()
        }

        pub fn set_goal_status(&self, id: &str, status: &str) {
            for g in self.goals.lock().unwrap().iter_mut().filter(|g| g.0 == id) {
                g.1 = status.into();
            }
        }

        fn reachable(&self, command: Option<&str>) -> Result<(), Error> {
            if !self.lost.load(Ordering::SeqCst) {
                return Ok(());
            }
            if let Some(command) = command {
                self.record(format!("{command} while lost"));
            }
            Err(Error::new("robot: could not connect"))
        }

        fn arm_or_grip_executing(&self) -> bool {
            self.goals
                .lock()
                .unwrap()
                .iter()
                .any(|(id, st, _)| !id.starts_with('d') && st == "executing")
        }

        fn drive_executing(&self) -> bool {
            self.goals
                .lock()
                .unwrap()
                .iter()
                .any(|(id, st, _)| id.starts_with('d') && st == "executing")
        }

        async fn pass(&self) {
            if let Some(gate) = &self.gate {
                gate.acquire().await.unwrap().forget();
            }
        }
    }

    impl Fake {
        async fn move_ee(&self, arm: Arm, pos: [f64; 3], _q: [f64; 4]) -> Result<String, Error> {
            self.reachable(Some("move_ee"))?;
            if self.drive_executing() {
                return Err(Error::new("move_ee: base is driving"));
            }
            let id = {
                let mut goals = self.goals.lock().unwrap();
                let n = goals
                    .iter()
                    .filter(|g| g.0.starts_with('g') && !g.0.starts_with("grip"))
                    .count()
                    + 1;
                let id = format!("g{n}");
                let left = self.auto_succeed_moves.load(Ordering::SeqCst);
                if left > 0 {
                    self.auto_succeed_moves.store(left - 1, Ordering::SeqCst);
                }
                let status = if left > 0 { "succeeded" } else { "executing" };
                goals.push((id.clone(), status.into(), Value::Null));
                id
            };
            self.record(format!("move_ee {id} {} {pos:?}", arm.name()));
            self.pass().await;
            self.record(format!("move_ee {id} returned"));
            Ok(id)
        }

        async fn goal(&self, id: &str, _wait: Duration) -> Result<GoalState, Error> {
            tokio::time::sleep(Duration::from_millis(5)).await;
            self.reachable(None)?;
            let errors = self.goal_errors.load(Ordering::SeqCst);
            if errors > 0 {
                self.goal_errors.store(errors - 1, Ordering::SeqCst);
                return Err(Error::new("get_goal: launcher answered 500 without JSON"));
            }
            let (status, result) = self
                .goals
                .lock()
                .unwrap()
                .iter()
                .find(|g| g.0 == id)
                .map(|g| (g.1.clone(), g.2.clone()))
                .ok_or_else(|| Error::new(format!("unknown goal {id}")))?;
            let (message, pos_err_mm) = self.report.lock().unwrap().clone();
            Ok(GoalState {
                status,
                message,
                pos_err_mm,
                result,
            })
        }

        async fn cancel_goal(&self, id: &str) -> Result<String, Error> {
            self.reachable(Some("cancel_goal"))?;
            if let Some(gate) = &self.cancel_gate {
                gate.acquire().await.unwrap().forget();
            }
            if self.refuse_cancel.load(Ordering::SeqCst) {
                self.record(format!("cancel_goal {id} refused"));
                return Err(Error::new("cancel_goal: refused"));
            }
            self.record(format!("cancel_goal {id}"));
            let mut goals = self.goals.lock().unwrap();
            let Some(g) = goals.iter_mut().find(|g| g.0 == id) else {
                return Err(Error::new(format!("unknown goal {id}")));
            };
            g.1 = "canceled".into();
            Ok("canceled".into())
        }

        async fn grip(&self, arm: Arm, close: bool) -> Result<String, Error> {
            self.reachable(Some("grip"))?;
            if self.drive_executing() {
                return Err(Error::new("grip: base is driving"));
            }
            let id = {
                let mut goals = self.goals.lock().unwrap();
                let n = goals.iter().filter(|g| g.0.starts_with("grip")).count() + 1;
                let id = format!("grip{n}");
                let status = if self.grip_delay.is_zero() {
                    "succeeded"
                } else {
                    "executing"
                };
                goals.push((id.clone(), status.into(), json!({"holding": close})));
                id
            };
            self.record(format!(
                "grip {} {}",
                arm.name(),
                if close { "close" } else { "open" }
            ));
            self.pass().await;
            self.record("grip returned".into());
            if !self.grip_delay.is_zero() {
                let goals = self.goals.clone();
                let id_bg = id.clone();
                let delay = self.grip_delay;
                tokio::spawn(async move {
                    tokio::time::sleep(delay).await;
                    for g in goals.lock().unwrap().iter_mut().filter(|g| g.0 == id_bg) {
                        if g.1 == "executing" {
                            g.1 = "succeeded".into();
                        }
                    }
                });
            }
            Ok(id)
        }

        async fn find(&self, query: &str) -> Result<Vec<SceneObject>, Error> {
            self.record(format!("find {query}"));
            tokio::time::sleep(self.find_delay).await;
            if let Some(gate) = &self.find_gate {
                let mut dropped = Noted(self, Some(format!("find {query} dropped")));
                gate.acquire().await.unwrap().forget();
                dropped.1 = None;
                self.record(format!("find {query} returned"));
            }
            Ok(self
                .objects
                .iter()
                .filter(|o| o.name.contains(query))
                .cloned()
                .collect())
        }

        async fn drive(&self, forward_m: f64, turn_rad: f64) -> Result<String, Error> {
            self.reachable(Some("drive"))?;
            if self.arm_or_grip_executing() {
                return Err(Error::new("drive: arm or gripper is moving"));
            }
            let id = {
                let mut goals = self.goals.lock().unwrap();
                let id = format!(
                    "d{}",
                    goals.iter().filter(|g| g.0.starts_with('d')).count() + 1
                );
                goals.push((id.clone(), "executing".into(), json!({"moved_m": 0.0})));
                id
            };
            self.record(format!("drive {id} {forward_m} {turn_rad}"));
            Ok(id)
        }

        async fn state(&self) -> Result<Value, Error> {
            Ok(json!({}))
        }

        async fn image(&self, _camera: Camera) -> Result<Vec<u8>, Error> {
            Ok(vec![])
        }

        async fn alive(&self) -> Result<(), Error> {
            self.alive_called.store(true, Ordering::SeqCst);
            if let Some(gate) = &self.alive_gate {
                gate.acquire().await.unwrap().forget();
            }
            self.reachable(None)?;
            match *self.fault.lock().unwrap() {
                Some(fault) => Err(Error::with_fault(fault, "fake: robot stopped")),
                None => Ok(()),
            }
        }

        async fn snap(&self, camera: Camera) -> Result<crate::vision::Snapshot, Error> {
            self.record(format!("snap {}", camera.name()));
            Ok(crate::vision::Snapshot {
                jpeg: vec![],
                views: vec![],
            })
        }

        async fn locate(
            &self,
            object: &str,
            snaps: &[crate::vision::Snapshot],
        ) -> Result<[f64; 3], Error> {
            self.record(format!("locate {object} in {} pictures", snaps.len()));
            tokio::time::sleep(self.locate_delay).await;
            self.located
                .lock()
                .unwrap()
                .ok_or_else(|| Error::new("not visible"))
        }
    }

    impl Driver for Fake {
        fn capabilities(&self) -> &Capabilities {
            &self.caps
        }

        async fn start(&self, command: &str, args: Value) -> Result<String, Error> {
            if !self.caps.supports_command(command) {
                return Err(Error::new(format!("unsupported command: {command}")));
            }
            match command {
                "move_ee" => {
                    let arm: Arm = parse_field(&args, command, "arm")?;
                    let pos: [f64; 3] = parse_field(&args, command, "pos")?;
                    let quat: [f64; 4] = parse_field(&args, command, "quat_xyzw")?;
                    self.move_ee(arm, pos, quat).await
                }
                "grip" => {
                    let arm: Arm = parse_field(&args, command, "arm")?;
                    let close: bool = parse_field(&args, command, "close")?;
                    self.grip(arm, close).await
                }
                "drive" => {
                    let forward_m: f64 = parse_field(&args, command, "forward_m")?;
                    let turn_rad: f64 = parse_field(&args, command, "turn_rad")?;
                    self.drive(forward_m, turn_rad).await
                }
                other => Err(Error::new(format!("unsupported command: {other}"))),
            }
        }

        async fn goal(&self, id: &str, wait: Duration) -> Result<GoalState, Error> {
            self.goal(id, wait).await
        }

        async fn cancel_goal(&self, id: &str) -> Result<String, Error> {
            self.cancel_goal(id).await
        }

        async fn observe(&self, what: &str, args: Value) -> Result<Observation, Error> {
            match what {
                "state" => Ok(Observation::Json(self.state().await?)),
                "find" => {
                    let query: String = parse_field(&args, "find", "query")?;
                    let objs = self.find(&query).await?;
                    Ok(Observation::Json(serde_json::to_value(objs).map_err(
                        |e| Error::new(format!("find: serialize objects: {e}")),
                    )?))
                }
                "image" => {
                    let camera: Camera = parse_field(&args, "image", "camera")?;
                    Ok(Observation::Bytes(self.image(camera).await?))
                }
                "snap" => {
                    let camera: Camera = parse_field(&args, "snap", "camera")?;
                    Ok(Observation::Snapshot(self.snap(camera).await?))
                }
                other => Err(Error::new(format!("unsupported observation: {other}"))),
            }
        }

        async fn alive(&self) -> Result<(), Error> {
            self.alive().await
        }

        async fn fault(&self) -> Error {
            self.reported.notified().await;
            self.faults_seen.fetch_add(1, Ordering::SeqCst);
            let fault = self.fault.lock().unwrap().unwrap_or(FaultKind::Fatal);
            Error::with_fault(fault, "fake: robot stopped")
        }

        async fn recover(&self) -> Result<(), Error> {
            self.record("recover".into());
            let mut fault = self.fault.lock().unwrap();
            match *fault {
                Some(FaultKind::Fatal) => Err(Error::with_fault(FaultKind::Fatal, "fake: fatal")),
                _ => {
                    *fault = None;
                    Ok(())
                }
            }
        }

        async fn locate(
            &self,
            object: &str,
            snaps: &[crate::vision::Snapshot],
        ) -> Result<[f64; 3], Error> {
            self.locate(object, snaps).await
        }
    }

    fn apple() -> Plan {
        skill::pick_plan("apple", "apple_b01_00", [0.4258, 0.1474, 0.6696]).unwrap()
    }

    fn tangerine() -> Plan {
        skill::pick_plan("tangerine", "tangerine_b01_00", [0.4288, -0.1316, 0.6694]).unwrap()
    }

    fn setup(fake: Fake) -> (Arc<Fake>, Runner<Fake>, mpsc::UnboundedReceiver<Event>) {
        let robot = Arc::new(fake);
        let (tx, rx) = mpsc::unbounded_channel();
        (robot.clone(), Runner::new(robot, tx), rx)
    }

    async fn until(mut cond: impl FnMut() -> bool) {
        for _ in 0..400 {
            if cond() {
                return;
            }
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        panic!("condition not reached");
    }

    async fn ended(rx: &mut mpsc::UnboundedReceiver<Event>, job: u64) -> Outcome {
        loop {
            if let Event::Ended { job: j, outcome } = rx.recv().await.unwrap()
                && j == job
            {
                return outcome;
            }
        }
    }

    #[tokio::test]
    async fn stop_cancels_the_goal_by_id_and_the_target_is_never_sent_again() {
        let (robot, runner, mut rx) = setup(Fake::default());
        let job = runner.start(0, apple()).unwrap();
        until(|| runner.phase().is_some_and(|p| p.0 == "pregrasp") && robot.commands().len() >= 4)
            .await;
        let stopped = runner.stop().await.unwrap();
        assert_eq!(stopped.phase, "pregrasp");
        assert!(stopped.hold.contains("g1 canceled"), "{}", stopped.hold);
        assert_eq!(ended(&mut rx, job).await, Outcome::Cancelled);
        tokio::time::sleep(Duration::from_millis(30)).await;
        let log = robot.commands();
        let cancel = log.iter().position(|l| l == "cancel_goal g1").unwrap();
        assert_eq!(cancel, log.len() - 1, "nothing after the cancel: {log:?}");
        assert_eq!(
            log.iter()
                .filter(|l| l.starts_with("move_ee g") && !l.ends_with("returned"))
                .count(),
            1
        );
        assert!(!runner.finish(job), "a stopped job's end is stale");
    }

    #[tokio::test]
    async fn stop_brakes_a_drive_and_sends_nothing_after() {
        let (robot, runner, mut rx) = setup(Fake::default());
        let job = runner.start(0, skill::drive(-0.2, 0.0).unwrap()).unwrap();
        until(|| robot.commands().iter().any(|l| l.starts_with("drive d1"))).await;
        let stopped = runner.stop().await.unwrap();
        assert_eq!(stopped.phase, "drive");
        assert!(stopped.hold.contains("d1 canceled"), "{}", stopped.hold);
        assert_eq!(ended(&mut rx, job).await, Outcome::Cancelled);
        tokio::time::sleep(Duration::from_millis(30)).await;
        assert_eq!(robot.commands(), ["drive d1 -0.2 0", "cancel_goal d1"]);
        assert!(!stopped.resumable, "a stopped drive is never resumed");
        let e = runner.resume_plan().unwrap_err();
        assert!(e.to_string().contains("no interrupted task"), "{e}");
    }

    #[tokio::test]
    async fn a_finished_drive_reports_where_the_base_went() {
        let (robot, runner, mut rx) = setup(Fake::default());
        let job = runner.start(0, skill::drive(0.0, 0.5).unwrap()).unwrap();
        until(|| robot.commands().iter().any(|l| l.starts_with("drive d1"))).await;
        robot.set_goal_status("d1", "succeeded");
        let Outcome::Done { result } = ended(&mut rx, job).await else {
            panic!("drive did not finish");
        };
        assert_eq!(result["base"]["moved_m"], 0.0);
        assert_eq!(result["plan"]["turn_rad"], 0.5);
    }

    #[tokio::test]
    async fn stop_while_move_is_in_flight_cancels_that_goal_when_it_returns() {
        let (robot, runner, mut rx) = setup(Fake::gated());
        robot.gate.as_ref().unwrap().add_permits(1); // let the open grip through
        let job = runner.start(0, apple()).unwrap();
        until(|| {
            robot
                .commands()
                .iter()
                .any(|l| l.starts_with("move_ee g1 "))
        })
        .await;
        let stop = runner.stop();
        let release = async {
            tokio::time::sleep(Duration::from_millis(20)).await;
            robot.gate.as_ref().unwrap().add_permits(1);
        };
        let (stopped, ()) = tokio::join!(stop, release);
        assert!(stopped.unwrap().hold.contains("g1 canceled"));
        assert_eq!(ended(&mut rx, job).await, Outcome::Cancelled);
        let log = robot.commands();
        assert_eq!(log.last().unwrap(), "cancel_goal g1", "{log:?}");
        assert!(!log.iter().any(|l| l.contains("cancel_goal all")));
    }

    #[tokio::test]
    async fn a_new_job_waits_until_the_stopped_one_has_exited() {
        let (robot, runner, mut rx) = setup(Fake::gated());
        let runner = Arc::new(runner);
        let old = runner.start(0, apple()).unwrap();
        until(|| robot.commands() == ["grip left open"]).await; // old job blocked with grip in flight
        let stopping = tokio::spawn({
            let runner = runner.clone();
            async move { runner.stop().await }
        });
        until(|| runner.busy().is_none()).await;
        let new = runner.start(0, tangerine()).unwrap();
        tokio::time::sleep(Duration::from_millis(30)).await;
        assert_eq!(
            robot.commands(),
            ["grip left open"],
            "new job must not send while the old one is in flight"
        );
        robot.gate.as_ref().unwrap().add_permits(10);
        let stopped = stopping.await.unwrap().unwrap();
        assert!(stopped.hold.contains("grip1 canceled"), "{}", stopped.hold);
        assert_eq!(ended(&mut rx, old).await, Outcome::Cancelled);
        until(|| {
            robot
                .commands()
                .iter()
                .any(|l| l.starts_with("move_ee g1 right"))
        })
        .await;
        let log = robot.commands();
        assert_eq!(
            &log[..4],
            [
                "grip left open",
                "grip returned",
                "cancel_goal grip1",
                "grip right open"
            ]
        );
        assert!(
            !log.iter().any(|l| l.contains(" left [")),
            "the old target is never sent: {log:?}"
        );
        runner.stop().await;
        let _ = new;
    }

    #[tokio::test]
    async fn a_goal_taken_by_stop_is_cancelled_even_if_the_caller_is_dropped() {
        // The model's `hold` runs stop() inside a turn; the person speaks and
        // the turn is aborted while cancel_goal is in flight.
        let fake = Fake {
            cancel_gate: Some(Semaphore::new(0)),
            ..Fake::default()
        };
        let (robot, runner, mut rx) = setup(fake);
        let runner = Arc::new(runner);
        let job = runner.start(0, apple()).unwrap();
        until(|| runner.phase().is_some_and(|p| p.0 == "pregrasp") && robot.commands().len() >= 4)
            .await;
        let stopping = tokio::spawn({
            let runner = runner.clone();
            async move { runner.stop().await }
        });
        until(|| runner.busy().is_none()).await; // stop() has taken the job and its goal
        tokio::time::sleep(Duration::from_millis(10)).await;
        stopping.abort();
        robot.cancel_gate.as_ref().unwrap().add_permits(10);
        assert_eq!(ended(&mut rx, job).await, Outcome::Cancelled);
        runner.drain().await;
        let log = robot.commands();
        assert_eq!(log.last().unwrap(), "cancel_goal g1", "{log:?}");
        assert_eq!(robot.goal_status("g1"), "canceled");
    }

    #[tokio::test]
    async fn requests_from_an_abandoned_epoch_never_start() {
        let (robot, runner, _rx) = setup(Fake::default());
        let epoch = runner.epoch();
        runner.next_epoch();
        assert!(runner.start(epoch, apple()).is_err());
        tokio::time::sleep(Duration::from_millis(20)).await;
        assert!(robot.commands().is_empty());
    }

    #[tokio::test]
    async fn only_one_job_at_a_time() {
        let (_robot, runner, _rx) = setup(Fake::default());
        runner.start(0, apple()).unwrap();
        assert!(
            runner
                .start(0, tangerine())
                .unwrap_err()
                .to_string()
                .contains("still running")
        );
        runner.stop().await;
    }

    fn at_pregrasp(robot: &Fake, runner: &Runner<Fake>) -> bool {
        runner.phase().is_some_and(|p| p.0 == "pregrasp") && robot.commands().len() >= 4
    }

    #[tokio::test]
    async fn a_refused_cancel_is_unconfirmed_and_blocks_motion_until_a_cancel_succeeds() {
        let fake = Fake {
            refuse_cancel: AtomicBool::new(true),
            ..Fake::default()
        };
        let (robot, runner, mut rx) = setup(fake);
        let job = runner.start(0, apple()).unwrap();
        until(|| at_pregrasp(&robot, &runner)).await;
        let stopped = runner.stop().await.unwrap();
        assert!(!stopped.confirmed);
        assert!(stopped.hold.contains("not confirmed"), "{}", stopped.hold);
        assert!(!stopped.hold.contains("the arms hold"), "{}", stopped.hold);
        assert_eq!(ended(&mut rx, job).await, Outcome::Cancelled);
        let refused = runner.start(0, tangerine()).unwrap_err().to_string();
        assert!(refused.contains("not confirmed"), "{refused}");
        assert!(runner.confirm().await.is_err(), "the robot still refuses");
        assert!(runner.start(0, tangerine()).is_err());
        robot.refuse_cancel.store(false, Ordering::SeqCst);
        runner.confirm().await.unwrap();
        assert_eq!(robot.goal_status("g1"), "canceled");
        runner.start(0, tangerine()).unwrap();
        runner.stop().await;
    }

    #[tokio::test]
    async fn a_cancel_that_times_out_is_unconfirmed_until_the_goal_is_seen_ended() {
        let fake = Fake {
            cancel_gate: Some(Semaphore::new(0)),
            ..Fake::default()
        };
        let (robot, runner, mut rx) = setup(fake);
        let runner = runner.cancel_timeout(Duration::from_millis(40));
        let job = runner.start(0, apple()).unwrap();
        until(|| at_pregrasp(&robot, &runner)).await;
        let asked = Instant::now();
        let stopped = runner.stop().await.unwrap();
        assert!(
            asked.elapsed() < Duration::from_secs(1),
            "the stop gives up"
        );
        assert!(!stopped.confirmed);
        assert!(stopped.hold.contains("not confirmed"), "{}", stopped.hold);
        assert_eq!(ended(&mut rx, job).await, Outcome::Cancelled);
        assert!(runner.start(0, tangerine()).is_err());
        assert!(
            runner.confirm().await.is_err(),
            "goal still executing, cancel hangs"
        );
        // The late goal ends on its own; the runner sees it and lets go.
        robot.set_goal_status("g1", "succeeded");
        runner.confirm().await.unwrap();
        runner.start(0, tangerine()).unwrap();
        robot.cancel_gate.as_ref().unwrap().add_permits(10);
        runner.stop().await;
    }

    #[tokio::test]
    async fn a_refused_cancel_of_a_goal_that_came_back_late_is_unconfirmed() {
        let fake = Fake {
            refuse_cancel: AtomicBool::new(true),
            ..Fake::gated()
        };
        let (robot, runner, mut rx) = setup(fake);
        robot.gate.as_ref().unwrap().add_permits(1); // let the open grip through
        let job = runner.start(0, apple()).unwrap();
        until(|| {
            robot
                .commands()
                .iter()
                .any(|l| l.starts_with("move_ee g1 "))
        })
        .await;
        let stop = runner.stop();
        let release = async {
            tokio::time::sleep(Duration::from_millis(20)).await;
            robot.gate.as_ref().unwrap().add_permits(1);
        };
        let (stopped, ()) = tokio::join!(stop, release);
        let stopped = stopped.unwrap();
        assert!(!stopped.confirmed, "{}", stopped.hold);
        assert_eq!(ended(&mut rx, job).await, Outcome::Cancelled);
        assert!(runner.start(0, tangerine()).is_err());
    }

    #[tokio::test]
    async fn a_lost_robot_aborts_the_job_sends_nothing_more_and_blocks_until_it_is_back() {
        let (robot, runner, mut rx) = setup(Fake::default());
        let job = runner.start(0, apple()).unwrap();
        until(|| at_pregrasp(&robot, &runner)).await;
        robot.lost.store(true, Ordering::SeqCst);
        let outcome = ended(&mut rx, job).await;
        assert!(matches!(outcome, Outcome::Aborted { .. }), "{outcome:?}");
        tokio::time::sleep(Duration::from_millis(30)).await;
        assert!(
            !robot.commands().iter().any(|l| l.ends_with("while lost")),
            "nothing sent after the loss: {:?}",
            robot.commands()
        );
        assert!(runner.finish(job));
        let refused = runner.start(0, tangerine()).unwrap_err().to_string();
        assert!(refused.contains("lost"), "{refused}");
        assert!(runner.confirm().await.is_err(), "still gone");
        robot.lost.store(false, Ordering::SeqCst);
        runner.confirm().await.unwrap();
        assert_eq!(
            robot.goal_status("g1"),
            "canceled",
            "the goal left running was cancelled once the robot was back"
        );
        runner.start(0, tangerine()).unwrap();
        runner.stop().await;
    }

    #[tokio::test]
    async fn a_failed_poll_cancels_the_goal_that_may_still_run() {
        let (robot, runner, mut rx) = setup(Fake::default());
        let job = runner.start(0, apple()).unwrap();
        until(|| at_pregrasp(&robot, &runner)).await;
        robot.goal_errors.store(1, Ordering::SeqCst);
        let outcome = ended(&mut rx, job).await;
        assert!(matches!(outcome, Outcome::Failed { .. }), "{outcome:?}");
        assert_eq!(robot.commands().last().unwrap(), "cancel_goal g1");
        assert_eq!(robot.goal_status("g1"), "canceled");
        assert!(runner.finish(job));
        runner.start(0, tangerine()).unwrap();
        runner.stop().await;
    }

    #[tokio::test]
    async fn a_failed_poll_whose_cancel_is_refused_blocks_motion_until_confirmed() {
        let (robot, runner, mut rx) = setup(Fake::default());
        let job = runner.start(0, apple()).unwrap();
        until(|| at_pregrasp(&robot, &runner)).await;
        robot.refuse_cancel.store(true, Ordering::SeqCst);
        robot.goal_errors.store(1, Ordering::SeqCst);
        let outcome = ended(&mut rx, job).await;
        let Outcome::Failed { error } = &outcome else {
            panic!("{outcome:?}");
        };
        assert!(error.contains("not confirmed"), "{error}");
        assert!(runner.finish(job));
        let refused = runner.start(0, tangerine()).unwrap_err().to_string();
        assert!(refused.contains("not confirmed"), "{refused}");
        robot.refuse_cancel.store(false, Ordering::SeqCst);
        runner.confirm().await.unwrap();
        assert_eq!(robot.goal_status("g1"), "canceled");
        runner.start(0, tangerine()).unwrap();
        runner.stop().await;
    }

    #[tokio::test]
    async fn a_plan_that_fails_validation_sends_nothing() {
        // The fruit is reported below the counter: the plan is rejected as a
        // whole and only the read-only lookup reached the robot.
        let fake = Fake {
            objects: vec![SceneObject {
                name: "apple_b01_00".into(),
                pos_base: [0.4258, 0.1474, 0.20],
            }],
            ..Fake::default()
        };
        let (robot, _runner, _rx) = setup(fake);
        assert!(skill::pick(&*robot, "apple").await.is_err());
        assert_eq!(robot.commands(), ["find apple"]);
    }

    #[tokio::test]
    async fn stop_during_grip_cancels_immediately_and_next_job_does_not_wait() {
        let fake = Fake {
            grip_delay: Duration::from_secs(2),
            ..Fake::default()
        };
        let (robot, runner, mut rx) = setup(fake);
        let old = runner
            .start(0, skill::gripper(Arm::Right, true).unwrap())
            .unwrap();
        until(|| robot.commands().iter().any(|l| l.starts_with("grip "))).await;
        let t0 = Instant::now();
        let stopped = runner.stop().await.unwrap();
        assert!(stopped.confirmed);
        assert!(
            t0.elapsed() < Duration::from_millis(500),
            "stop waited {:?}",
            t0.elapsed()
        );
        assert_eq!(ended(&mut rx, old).await, Outcome::Cancelled);
        assert!(
            t0.elapsed() < Duration::from_millis(500),
            "old grip job did not exit promptly: {:?}",
            t0.elapsed()
        );
        assert!(
            robot
                .commands()
                .iter()
                .any(|l| l.starts_with("cancel_goal ")),
            "grip was never cancelled: {:?}",
            robot.commands()
        );
        let new = runner.start(0, skill::home(Arm::Left).unwrap()).unwrap();
        until(|| {
            robot
                .commands()
                .iter()
                .any(|l| l.contains("move_ee g1 left"))
        })
        .await;
        assert!(
            t0.elapsed() < Duration::from_millis(500),
            "new job waited for the old grip: {:?}",
            t0.elapsed()
        );
        assert!(
            !robot.commands().iter().any(|l| l == "grip left open"),
            "home must not open the gripper: {:?}",
            robot.commands()
        );
        runner.stop().await;
        let _ = new;
    }

    #[tokio::test]
    async fn a_refused_grip_cancel_is_unconfirmed_and_blocks_motion_until_confirmed() {
        let fake = Fake {
            grip_delay: Duration::from_secs(2),
            refuse_cancel: AtomicBool::new(true),
            ..Fake::default()
        };
        let (robot, runner, mut rx) = setup(fake);
        let job = runner
            .start(0, skill::gripper(Arm::Right, true).unwrap())
            .unwrap();
        until(|| robot.commands().iter().any(|l| l == "grip returned")).await;
        let stopped = runner.stop().await.unwrap();
        assert!(!stopped.confirmed);
        assert!(stopped.hold.contains("not confirmed"), "{}", stopped.hold);
        assert_eq!(ended(&mut rx, job).await, Outcome::Cancelled);
        assert!(runner.start(0, skill::home(Arm::Left).unwrap()).is_err());
        assert!(runner.confirm().await.is_err());
        robot.refuse_cancel.store(false, Ordering::SeqCst);
        runner.confirm().await.unwrap();
        assert_eq!(robot.goal_status("grip1"), "canceled");
        runner.start(0, skill::home(Arm::Left).unwrap()).unwrap();
        runner.stop().await;
    }

    #[tokio::test]
    async fn stop_then_resume_continues_from_interrupted_step() {
        let fake = Fake {
            auto_succeed_moves: std::sync::atomic::AtomicUsize::new(3),
            ..Fake::default()
        };
        let (robot, runner, mut rx) = setup(fake);
        let job1 = runner.start(0, apple()).unwrap();
        // Wait until pick reaches `lift` (4th move_ee: g4).
        until(|| {
            runner.phase().is_some_and(|p| p.0 == "lift")
                && robot.commands().iter().any(|l| l == "move_ee g4 returned")
        })
        .await;
        let stopped = runner.stop().await.unwrap();
        assert!(stopped.confirmed && stopped.resumable);
        assert_eq!(stopped.phase, "lift");
        assert_eq!(ended(&mut rx, job1).await, Outcome::Cancelled);

        // Immediately after stop (before the person speaks again), resume is refused.
        let err = runner.resume_plan().unwrap_err().to_string();
        assert!(err.contains("resume only after the person asks"), "{err}");

        // Once the person speaks again, resume builds a re-validated plan for `lift`.
        runner.note_speech();
        let (paused_job, plan) = runner.resume_plan().unwrap();
        assert_eq!(paused_job, job1);
        assert_eq!(plan.steps().len(), 1);
        assert_eq!(plan.steps()[0].phase, "lift");
        assert_eq!(plan.info()["resumed_from"], job1);
        assert_eq!(plan.info()["from_phase"], "lift");

        robot.auto_succeed_moves.store(1, Ordering::SeqCst);
        let job2 = runner.start_resume(0, paused_job, plan).unwrap();
        let outcome = ended(&mut rx, job2).await;
        let Outcome::Done { result } = outcome else {
            panic!("expected done, got {outcome:?}");
        };
        assert_eq!(
            result["gripper"],
            json!({"holding": true}),
            "resumed lift should carry forward the prior close gripper reading: {result}"
        );
        assert!(runner.finish(job2));
        // Consumed once: cannot resume again without another stop.
        assert!(runner.resume_plan().is_err());

        // The resumed run issued a fresh goal (g5) for lift and never re-opened the gripper.
        let cmds = robot.commands();
        let cancel_at = cmds.iter().position(|l| l == "cancel_goal g4").unwrap();
        let after = &cmds[cancel_at + 1..];
        assert!(
            after.iter().any(|l| l.starts_with("move_ee g5 left ")),
            "{after:?}"
        );
        assert!(
            !after.iter().any(|l| l.starts_with("grip ")),
            "must not touch gripper on lift resume: {after:?}"
        );
    }

    #[tokio::test]
    async fn resume_is_invalidated_by_new_action_or_clear_paused() {
        let (robot, runner, mut rx) = setup(Fake::default());
        let job1 = runner.start(0, apple()).unwrap();
        until(|| at_pregrasp(&robot, &runner)).await;
        let stopped = runner.stop().await.unwrap();
        assert!(stopped.resumable);
        assert_eq!(ended(&mut rx, job1).await, Outcome::Cancelled);

        // Snapshot after the person speaks again, before another action runs.
        runner.note_speech();
        let (paused_job, stale_plan) = runner.resume_plan().unwrap();
        // Starting any other action invalidates the saved paused job.
        let job2 = runner.start(0, skill::home(Arm::Right).unwrap()).unwrap();
        runner.stop().await;
        let _ = ended(&mut rx, job2).await;
        // Stale resume targeting job1 is rejected even though job2 is now paused.
        assert!(runner.start_resume(0, paused_job, stale_plan).is_err());

        // Clearing paused also rejects resume.
        runner.clear_paused();
        assert!(runner.resume_plan().is_err());
    }

    /// A grasp descent (marked contact_ok_mm 15) and a close.
    fn descent(contact_ok_mm: Option<f64>) -> Plan {
        let grasp = skill::Step {
            phase: "grasp",
            action: Action::Command {
                command: "move_ee".into(),
                args: json!({
                    "arm": Arm::Left,
                    "pos": [0.43, 0.13, 0.706],
                    "quat_xyzw": [0.0, 0.5736, 0.0, 0.8192],
                }),
                description: "move left arm".into(),
            },
            contact_ok_mm,
            contact_err_key: Some("left".into()),
        };
        let close = skill::Step {
            phase: "close",
            action: Action::Command {
                command: "grip".into(),
                args: json!({
                    "arm": Arm::Left,
                    "close": true,
                }),
                description: "close left gripper".into(),
            },
            contact_ok_mm: None,
            contact_err_key: None,
        };
        Plan::new("pick", vec![grasp, close], json!({})).unwrap()
    }

    async fn stall(contact_ok_mm: Option<f64>, short_mm: f64) -> (Outcome, Vec<String>) {
        let fake = Fake::default();
        *fake.report.lock().unwrap() = (
            format!("stalled: no progress for 2.5 s at left {short_mm} mm / 1.0 deg"),
            json!({"left": short_mm}),
        );
        let (robot, runner, mut rx) = setup(fake);
        let job = runner
            .start(runner.epoch(), descent(contact_ok_mm))
            .unwrap();
        until(|| robot.commands().iter().any(|c| c.starts_with("move_ee g1"))).await;
        robot.set_goal_status("g1", "aborted");
        let outcome = ended(&mut rx, job).await;
        (outcome, robot.commands())
    }

    #[tokio::test]
    async fn a_marked_descent_that_stops_on_contact_close_enough_counts_as_reached() {
        let (outcome, commands) = stall(Some(15.0), 10.0).await;
        assert!(matches!(outcome, Outcome::Done { .. }), "{outcome:?}");
        assert!(
            commands.iter().any(|c| c == "grip left close"),
            "{commands:?}"
        );
    }

    #[tokio::test]
    async fn a_marked_descent_that_stops_too_far_short_fails() {
        let (outcome, commands) = stall(Some(15.0), 17.1).await;
        assert!(matches!(outcome, Outcome::Failed { .. }), "{outcome:?}");
        assert!(
            !commands.iter().any(|c| c.starts_with("grip")),
            "{commands:?}"
        );
    }

    #[tokio::test]
    async fn an_unmarked_motion_that_stops_on_contact_fails() {
        let (outcome, commands) = stall(None, 2.0).await;
        assert!(matches!(outcome, Outcome::Failed { .. }), "{outcome:?}");
        assert!(
            !commands.iter().any(|c| c.starts_with("grip")),
            "{commands:?}"
        );
    }

    const HEAD: [f64; 3] = [0.43, 0.13, 0.706];

    async fn locate_then(head: [f64; 3], found: Option<[f64; 3]>) -> (Outcome, Vec<String>) {
        let fake = Fake {
            auto_succeed_moves: std::sync::atomic::AtomicUsize::new(10),
            ..Fake::default()
        };
        *fake.located.lock().unwrap() = found;
        let (robot, runner, mut rx) = setup(fake);
        let plan = skill::wrist_views("apple", head).unwrap();
        let job = runner.start(runner.epoch(), plan).unwrap();
        let outcome = ended(&mut rx, job).await;
        (outcome, robot.commands())
    }

    #[tokio::test]
    async fn a_stop_while_the_detector_works_ends_the_job_at_once() {
        let fake = Fake {
            auto_succeed_moves: std::sync::atomic::AtomicUsize::new(10),
            locate_delay: Duration::from_secs(30),
            ..Fake::default()
        };
        *fake.located.lock().unwrap() = Some(HEAD);
        let (robot, runner, mut rx) = setup(fake);
        let job = runner
            .start(runner.epoch(), skill::wrist_views("apple", HEAD).unwrap())
            .unwrap();
        until(|| robot.commands().iter().any(|c| c.starts_with("locate"))).await;
        let t0 = Instant::now();
        let stopped = runner.stop().await.unwrap();
        assert_eq!(stopped.phase, "locate");
        let next = runner.start(runner.epoch(), apple()).unwrap();
        assert_eq!(ended(&mut rx, job).await, Outcome::Cancelled);
        loop {
            if let Event::Started { job: j, .. } = rx.recv().await.unwrap()
                && j == next
            {
                break;
            }
        }
        // the detector would take 30 s
        assert!(
            t0.elapsed() < Duration::from_millis(200),
            "{:?}",
            t0.elapsed()
        );
    }

    fn moves_after_locate(commands: &[String]) -> Vec<String> {
        let at = commands
            .iter()
            .position(|c| c.starts_with("locate"))
            .unwrap();
        commands[at..]
            .iter()
            .filter(|c| c.starts_with("move_ee g") && !c.ends_with("returned"))
            .cloned()
            .collect()
    }

    #[tokio::test]
    async fn the_rest_of_a_plan_is_made_from_what_the_wrist_camera_saw() {
        let (outcome, commands) = locate_then(HEAD, Some([0.432, 0.128, 0.704])).await;
        assert!(matches!(outcome, Outcome::Done { .. }), "{outcome:?}");
        assert!(
            commands.iter().any(|c| c == "locate apple in 2 pictures"),
            "{commands:?}"
        );
        let moves = moves_after_locate(&commands);
        assert_eq!(moves.len(), 3, "approach, grasp, lift: {moves:?}");
        // the grasp aims 10 mm above the estimate
        assert!(moves[1].contains("[0.432, 0.128, 0.714]"), "{moves:?}");
    }

    #[tokio::test]
    async fn a_remade_plan_that_fails_its_checks_sends_nothing() {
        // 35 mm from the head's estimate; 28 mm from it but the grasp (10 mm above) below the workspace (z >= 0.62)
        for (head, found) in [
            (HEAD, [0.43, 0.165, 0.706]),
            ([0.43, 0.13, 0.635], [0.43, 0.13, 0.607]),
        ] {
            let (outcome, commands) = locate_then(head, Some(found)).await;
            let Outcome::Failed { error } = &outcome else {
                panic!("{outcome:?}");
            };
            assert!(
                error.contains("not trusted") || error.contains("outside"),
                "{error}"
            );
            assert!(moves_after_locate(&commands).is_empty(), "{commands:?}");
        }
        let (outcome, commands) = locate_then(HEAD, None).await;
        assert!(matches!(outcome, Outcome::Failed { .. }), "{outcome:?}");
        assert!(moves_after_locate(&commands).is_empty(), "{commands:?}");
    }

    #[tokio::test]
    async fn failed_alive_preserves_unconfirmed_goal_in_blocked() {
        let fake = Fake {
            alive_gate: Some(Semaphore::new(0)),
            refuse_cancel: AtomicBool::new(true),
            goal_errors: std::sync::atomic::AtomicUsize::new(1),
            ..Fake::default()
        };
        let (robot, runner, mut rx) = setup(fake);
        let plan = skill::reach(Arm::Left, [0.4, 0.15, 0.85], [0.0, 0.0, 0.0, 1.0]).unwrap();
        let job = runner.start(runner.epoch(), plan).unwrap();
        // Wait until goal("g1") failed and the job entered failed() -> alive().
        until(|| robot.alive_called.load(Ordering::SeqCst)).await;
        assert_eq!(robot.goal_status("g1"), "executing");

        // stop() takes "g1" and fails to cancel it -> blocked stores goal = Some("g1").
        let stopped = runner.stop().await.unwrap();
        assert!(!stopped.confirmed);
        assert!(runner.blocked().is_some());

        // Now alive() fails too (robot lost), finishing the old job.
        robot.lost.store(true, Ordering::SeqCst);
        robot.alive_gate.as_ref().unwrap().add_permits(1);
        let _ = ended(&mut rx, job).await;
        runner.drain().await;

        // Robot comes back online while "g1" is still executing: confirm() must still cancel "g1".
        robot.lost.store(false, Ordering::SeqCst);
        robot.refuse_cancel.store(false, Ordering::SeqCst);
        robot.alive_gate.as_ref().unwrap().add_permits(1);
        runner.confirm().await.unwrap();
        assert_eq!(
            robot.goal_status("g1"),
            "canceled",
            "confirm() must not lose the unconfirmed goal when failed() also calls block()"
        );
    }

    async fn stop_queued_job_after_pending_cancel(confirmed: bool) {
        let (robot, runner, mut rx) = setup(Fake {
            cancel_gate: Some(Semaphore::new(0)),
            refuse_cancel: AtomicBool::new(!confirmed),
            ..Fake::default()
        });
        let plan = || skill::reach(Arm::Left, [0.4, 0.15, 0.85], [0.0, 0.0, 0.0, 1.0]).unwrap();
        let first_job = runner.start(runner.epoch(), plan()).unwrap();
        until(|| robot.commands().iter().any(|c| c == "move_ee g1 returned")).await;

        let mut first_stop = Box::pin(runner.stop());
        let first_poll =
            std::future::poll_fn(|cx| std::task::Poll::Ready(first_stop.as_mut().poll(cx))).await;
        assert!(first_poll.is_pending());
        let queued_job = runner.start(runner.epoch(), plan()).unwrap();
        let mut queued_stop = Box::pin(runner.stop());
        let queued_poll =
            std::future::poll_fn(|cx| std::task::Poll::Ready(queued_stop.as_mut().poll(cx))).await;
        assert!(queued_poll.is_pending());
        tokio::task::yield_now().await;
        let early =
            std::future::poll_fn(|cx| std::task::Poll::Ready(queued_stop.as_mut().poll(cx))).await;
        let was_pending = early.is_pending();
        assert_eq!(robot.goal_status("g1"), "executing");
        robot.cancel_gate.as_ref().unwrap().add_permits(1);
        let first = first_stop.await.unwrap();
        let queued = match early {
            std::task::Poll::Ready(report) => report.unwrap(),
            std::task::Poll::Pending => queued_stop.await.unwrap(),
        };
        runner.drain().await;
        assert_eq!(ended(&mut rx, first_job).await, Outcome::Cancelled);
        assert_eq!(ended(&mut rx, queued_job).await, Outcome::Cancelled);
        assert!(
            was_pending,
            "a queued stop must wait for the previous cancellation report"
        );
        assert_eq!(first.confirmed, confirmed);
        assert_eq!(queued.confirmed, confirmed, "{}", queued.hold);
        assert_eq!(runner.blocked().is_none(), confirmed);
        assert_eq!(
            robot
                .commands()
                .iter()
                .filter(|c| c.starts_with("move_ee ") && c.ends_with("returned"))
                .count(),
            1
        );
        runner.shutdown().await;
    }

    #[tokio::test]
    async fn queued_stop_waits_for_the_previous_confirmed_cancel() {
        stop_queued_job_after_pending_cancel(true).await;
    }

    #[tokio::test]
    async fn queued_stop_preserves_the_previous_unconfirmed_cancel() {
        stop_queued_job_after_pending_cancel(false).await;
    }

    #[tokio::test]
    async fn queued_job_does_not_start_if_previous_job_blocks_before_exiting() {
        let fake = Fake {
            alive_gate: Some(Semaphore::new(0)),
            lost: AtomicBool::new(true),
            ..Fake::default()
        };
        let (robot, runner, mut rx) = setup(fake);
        let plan = || skill::reach(Arm::Left, [0.4, 0.15, 0.85], [0.0, 0.0, 0.0, 1.0]).unwrap();
        let job1 = runner.start(runner.epoch(), plan()).unwrap();
        until(|| robot.alive_called.load(Ordering::SeqCst)).await;

        // stop() returns confirmed=true before job1's alive() finishes; blocked is still None.
        let stopped = runner.stop().await.unwrap();
        assert!(stopped.confirmed);
        assert!(runner.blocked().is_none());

        // A new job starts and waits on tail.await.
        let job2 = runner.start(runner.epoch(), plan()).unwrap();

        // Now job1's alive() fails and sets blocked, then exits.
        robot.alive_gate.as_ref().unwrap().add_permits(1);
        let _ = ended(&mut rx, job1).await;
        let outcome2 = ended(&mut rx, job2).await;

        assert!(runner.blocked().is_some());
        assert!(
            matches!(outcome2, Outcome::Failed { ref error } if error.contains("no motion starts")),
            "expected queued job to fail once blocked, got {outcome2:?}"
        );
        let move_attempts = robot
            .commands()
            .iter()
            .filter(|c| c.starts_with("move_ee"))
            .count();
        assert_eq!(
            move_attempts,
            1,
            "queued job must not send a command after previous job blocked: {:?}",
            robot.commands()
        );
    }

    #[tokio::test]
    async fn locate_replan_resets_step_atomically_with_new_plan() {
        for _ in 0..50 {
            let fake = Fake {
                auto_succeed_moves: std::sync::atomic::AtomicUsize::new(10),
                ..Fake::default()
            };
            *fake.located.lock().unwrap() = Some([0.432, 0.128, 0.704]);
            let (robot, runner, mut rx) = setup(fake);
            let job = runner
                .start(runner.epoch(), skill::wrist_views("apple", HEAD).unwrap())
                .unwrap();
            let status = runner.lock().current.as_ref().unwrap().status.clone();
            let done = Arc::new(AtomicBool::new(false));
            let saw_stale_step = Arc::new(AtomicBool::new(false));
            let watcher = {
                let status = status.clone();
                let done = done.clone();
                let saw = saw_stale_step.clone();
                std::thread::spawn(move || {
                    while !done.load(Ordering::Relaxed) {
                        let s = status.lock().unwrap();
                        if let Some(ref p) = s.plan {
                            if s.step >= p.steps().len() {
                                saw.store(true, Ordering::SeqCst);
                            }
                            break;
                        }
                    }
                })
            };
            let _ = ended(&mut rx, job).await;
            done.store(true, Ordering::Relaxed);
            watcher.join().unwrap();
            assert!(
                !saw_stale_step.load(Ordering::SeqCst),
                "s.plan was updated to the replanned grasp stage while s.step still held the old locate index"
            );
            let _ = robot;
        }
    }

    #[tokio::test]
    async fn stop_after_job_ended_before_finish_does_not_swallow_outcome_or_mark_resumable() {
        let fake = Fake {
            auto_succeed_moves: std::sync::atomic::AtomicUsize::new(1),
            ..Fake::default()
        };
        let (_robot, runner, mut rx) = setup(fake);
        let plan = skill::reach(Arm::Left, [0.4, 0.15, 0.85], [0.0, 0.0, 0.0, 1.0]).unwrap();
        let job = runner.start(runner.epoch(), plan).unwrap();

        // Wait until Event::Ended is already queued, before Session calls finish(job).
        let outcome = ended(&mut rx, job).await;
        assert!(matches!(outcome, Outcome::Done { .. }), "{outcome:?}");

        // Speech arrives before finish(job) runs: stop() must not pretend the completed job was
        // interrupted, must not make it resumable, and must leave finish(job) able to deliver it.
        assert!(
            runner.stop().await.is_none(),
            "stop() must return None for a job that has already ended"
        );
        assert!(
            runner.finish(job),
            "finish(job) must still succeed so the session does not drop the Outcome as stale"
        );
        assert!(
            runner.resume_plan().is_err(),
            "a completed job must not be saved as resumable"
        );
    }

    #[tokio::test]
    async fn undeclared_command_is_rejected_before_starting() {
        let single_arm = Capabilities {
            driver: "single-arm".into(),
            robot: "ur-like".into(),
            commands: vec![CommandSpec {
                name: "move_ee".into(),
                resumable: true,
                result_key: None,
            }],
            observations: vec!["state".into()],
            probe: None,
            one_hand_contact_at_a_time: false,
        };
        let (robot, runner, _rx) = setup(Fake {
            caps: single_arm,
            ..Fake::default()
        });

        // Drive is not declared on this single-arm driver: must fail closed before sending anything.
        let err = runner
            .start(runner.epoch(), skill::drive(-0.2, 0.0).unwrap())
            .unwrap_err();
        assert!(
            err.to_string().contains("does not support command `drive`"),
            "{err}"
        );
        assert!(
            robot.commands().is_empty(),
            "no command may be sent for an unsupported plan: {:?}",
            robot.commands()
        );
    }

    #[tokio::test]
    async fn resumable_follows_capabilities_command_spec() {
        // Mark `move_ee` non-resumable via Capabilities (no hardcoded Action::Drive check).
        let caps = Capabilities {
            driver: "non-resumable-arm".into(),
            robot: "test".into(),
            commands: vec![CommandSpec {
                name: "move_ee".into(),
                resumable: false,
                result_key: None,
            }],
            observations: vec!["state".into()],
            probe: None,
            one_hand_contact_at_a_time: false,
        };
        let (robot, runner, mut rx) = setup(Fake {
            caps,
            ..Fake::default()
        });

        let plan = Plan::new(
            "custom",
            vec![Step {
                phase: "move1",
                action: Action::Command {
                    command: "move_ee".into(),
                    args: json!({
                        "arm": "left",
                        "pos": [0.40, 0.15, 0.78],
                        "quat_xyzw": [0.0, 0.5736, 0.0, 0.8192],
                    }),
                    description: "move left arm".into(),
                },
                contact_ok_mm: None,
                contact_err_key: None,
            }],
            json!({}),
        )
        .unwrap();
        let job = runner.start(runner.epoch(), plan).unwrap();
        until(|| robot.commands().iter().any(|l| l.starts_with("move_ee g1"))).await;
        let stopped = runner.stop().await.unwrap();
        assert!(
            !stopped.resumable,
            "a command declared resumable=false must not be marked resumable"
        );
        assert_eq!(ended(&mut rx, job).await, Outcome::Cancelled);
        assert!(runner.resume_plan().is_err());
    }

    #[tokio::test]
    async fn stale_recovery_cannot_clear_a_repeated_protective_stop() {
        let (robot, runner, _rx) = setup(Fake {
            alive_gate: Some(Semaphore::new(0)),
            ..Fake::default()
        });
        let fault = Error::with_fault(FaultKind::Recoverable, "protective stop");
        runner.note_fault(&fault);

        // The driver cleared the first stop. Another identical stop arrives
        // before the health check for that recovery returns.
        let (result, ()) = tokio::join!(biased; runner.recover(), async {
            assert!(robot.alive_called.load(Ordering::SeqCst));
            runner.note_fault(&fault);
            robot.alive_gate.as_ref().unwrap().add_permits(1);
        });
        assert!(runner.start(runner.epoch(), apple()).is_err());
        assert!(result.is_err());
        assert!(runner.recoverable().is_ok());
        assert_eq!(robot.commands(), ["recover"]);
    }

    #[tokio::test]
    async fn stale_confirmation_reports_a_new_fatal_fault() {
        let (robot, runner, _rx) = setup(Fake {
            alive_gate: Some(Semaphore::new(0)),
            ..Fake::default()
        });
        block(&runner.blocked, None, None, "lost robot".into());
        let (result, ()) = tokio::join!(biased; runner.confirm(), async {
            assert!(robot.alive_called.load(Ordering::SeqCst));
            runner.note_fault(&Error::with_fault(FaultKind::Fatal, "emergency stop"));
            robot.alive_gate.as_ref().unwrap().add_permits(1);
        });
        assert!(result.is_err());
        assert!(runner.confirm().await.is_err());
        assert!(runner.recoverable().is_err());
        assert!(runner.start(runner.epoch(), apple()).is_err());
        assert!(robot.commands().is_empty());
    }

    #[test]
    fn a_lock_only_gets_harder_to_clear_and_keeps_its_goal() {
        let slot = Block::default();
        block(&slot, None, Some(FaultKind::Fatal), "estop".into());
        block(&slot, Some("g1".into()), None, "stop of g1".into());
        block(
            &slot,
            None,
            Some(FaultKind::Recoverable),
            "protective".into(),
        );
        let b = slot.lock().unwrap().clone().unwrap();
        assert_eq!(b.fault, Some(FaultKind::Fatal));
        assert_eq!(b.why, "estop");
        assert_eq!(b.goal.as_deref(), Some("g1"));
        assert!(recoverable(Some(b)).is_err());

        let slot = Block::default();
        block(&slot, Some("g2".into()), None, "stop of g2".into());
        block(
            &slot,
            None,
            Some(FaultKind::Recoverable),
            "protective".into(),
        );
        let err = recoverable(slot.lock().unwrap().clone()).unwrap_err();
        assert!(
            err.to_string().contains("goal g2 was never confirmed"),
            "{err}"
        );
        assert!(recoverable(None).is_err());
    }

    /// The next fault event, skipping job progress.
    async fn next_fault(rx: &mut mpsc::UnboundedReceiver<Event>) -> Error {
        loop {
            match tokio::time::timeout(Duration::from_secs(2), rx.recv()).await {
                Ok(Some(Event::Fault(e))) => return e,
                Ok(Some(_)) => {}
                other => panic!("no fault event: {other:?}"),
            }
        }
    }

    fn no_fault_event(rx: &mut mpsc::UnboundedReceiver<Event>) {
        while let Ok(e) = rx.try_recv() {
            assert!(!matches!(e, Event::Fault(_)), "{e:?}");
        }
    }

    #[tokio::test]
    async fn a_fault_while_idle_locks_motions_at_once_and_is_reported() {
        let (robot, runner, mut rx) = setup(Fake::default());
        robot.report(FaultKind::Recoverable);
        let e = next_fault(&mut rx).await;
        assert_eq!(e.fault(), Some(FaultKind::Recoverable), "{e}");
        let why = runner.blocked().expect("motions are locked");
        assert!(why.contains("recoverable fault"), "{why}");
        let refused = runner.start(runner.epoch(), apple()).unwrap_err();
        assert!(refused.to_string().contains("rejected"), "{refused}");
        assert!(
            runner.confirm().await.is_err(),
            "confirm never clears a fault"
        );

        runner.recover().await.unwrap();
        assert!(runner.blocked().is_none());
        runner.start(runner.epoch(), apple()).unwrap();
        assert!(runner.stop().await.unwrap().confirmed);
    }

    #[tokio::test]
    async fn an_idle_fault_is_reported_once_until_it_gets_worse() {
        let (robot, runner, mut rx) = setup(Fake::default());
        robot.report(FaultKind::Recoverable);
        next_fault(&mut rx).await;
        robot.report(FaultKind::Recoverable);
        // The watcher handles a fault in the same poll that sees it.
        until(|| robot.faults_seen.load(Ordering::SeqCst) == 2).await;
        no_fault_event(&mut rx);

        robot.report(FaultKind::Fatal);
        let e = next_fault(&mut rx).await;
        assert_eq!(e.fault(), Some(FaultKind::Fatal), "{e}");
        let refused = runner.recover().await.unwrap_err();
        assert!(refused.to_string().contains("fatal"), "{refused}");
        assert!(runner.blocked().is_some());
    }

    #[tokio::test]
    async fn a_fault_during_a_job_aborts_it_and_locks_motions() {
        let (robot, runner, mut rx) = setup(Fake::default());
        let job = runner.start(runner.epoch(), apple()).unwrap();
        until(|| robot.commands().iter().any(|l| l == "move_ee g1 returned")).await;
        robot.report(FaultKind::Recoverable);
        until(|| runner.blocked().is_some()).await;
        let refused = runner
            .start_resume(runner.epoch(), job, apple())
            .unwrap_err();
        assert!(refused.to_string().contains("rejected"), "{refused}");
        let outcome = ended(&mut rx, job).await;
        assert!(
            matches!(
                outcome,
                Outcome::Aborted {
                    fault: Some(FaultKind::Recoverable),
                    ..
                }
            ),
            "{outcome:?}"
        );
        assert_eq!(robot.commands().last().unwrap(), "cancel_goal g1");
        assert!(
            runner.stop().await.is_none(),
            "the fault already ended the job"
        );
        no_fault_event(&mut rx);
    }

    #[tokio::test(flavor = "current_thread")]
    async fn shutdown_joins_the_watcher_before_returning() {
        let (robot, runner, _rx) = setup(Fake::default());
        let runner = Arc::new(runner);
        tokio::join!(runner.shutdown(), runner.shutdown());
        assert_eq!(Arc::strong_count(&robot), 2, "only the caller and runner");
        drop(runner);
        assert_eq!(Arc::strong_count(&robot), 1);
    }

    #[tokio::test]
    async fn dropping_the_runner_stops_its_fault_watcher() {
        let (robot, runner, _rx) = setup(Fake::default());
        assert_eq!(Arc::strong_count(&robot), 3, "the runner and its watcher");
        drop(runner);
        until(|| Arc::strong_count(&robot) == 1).await;
    }
}
