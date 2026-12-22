//! The serve input adapter for Session. The single active turn owns the
//! model task (or maintenance check), its approval and any job it starts.
use super::*;
use crate::approval::Proposal;
use crate::serve::{Command, Inbox, Message, Wire, nonce};
use futures_util::future::BoxFuture;
use tokio::time::Instant as Deadline;

struct Pending {
    proposal: Proposal,
    id: Option<String>,
    decision: BoxFuture<'static, bool>,
}

pub(super) struct Control {
    inbox: Inbox,
    proposals: mpsc::Receiver<Proposal>,
    pending: Option<Pending>,
    hardware: bool,
    turn: Option<u64>,
    last: u64,
    checking: Option<u64>,
    stopping: Option<BoxFuture<'static, Option<Stopped>>>,
    reflex: Option<(String, Instant)>,
    replacement: Option<String>,
    previous: Value,
}

impl Control {
    pub(super) fn wire(&self) -> &Wire {
        &self.inbox.wire
    }
    pub(super) fn opened(&self) -> bool {
        !self.previous.is_null()
    }
    pub(super) fn watching(&self) -> bool {
        self.opened() && self.stopping.is_none()
    }
    pub(super) fn can_wake(&self) -> bool {
        !self.wire().lost() && self.turn.is_some() && self.stopping.is_none()
    }
    fn begin(&mut self) {
        self.last += 1;
        self.turn = Some(self.last);
    }
    fn check(&self, current: u64, epoch: u64, turn: Option<u64>) -> Result<(), &'static str> {
        if current != epoch {
            return Err("stale_epoch");
        }
        if self.turn != turn {
            return Err("stale_turn");
        }
        Ok(())
    }
}

pub(super) enum Input {
    Command(Message),
    Request(Proposal),
    Answer(bool),
    Stopped(Option<Stopped>),
}

pub(super) async fn next(control: &mut Option<Control>) -> Option<Input> {
    let c = control.as_mut()?;
    // Process open before even a pipelined interrupt(0).
    if !c.opened() {
        return c.inbox.commands.recv().await.map(Input::Command);
    }
    tokio::select! {
        biased;
        Some(cmd) = c.inbox.interrupts.recv() => Some(Input::Command(cmd)),
        stopped = async { c.stopping.as_mut().unwrap().await }, if c.stopping.is_some() => Some(Input::Stopped(stopped)),
        allow = async { (&mut c.pending.as_mut().unwrap().decision).await }, if c.pending.is_some() => Some(Input::Answer(allow)),
        Some(request) = c.proposals.recv() => Some(Input::Request(request)),
        Some(cmd) = c.inbox.commands.recv() => Some(Input::Command(cmd)),
    }
}

impl<D: Driver, M: Model, P: Pack> Session<D, M, P> {
    pub(crate) async fn serve(
        self,
        events: mpsc::UnboundedReceiver<Event>,
        inbox: Inbox,
        proposals: mpsc::Receiver<Proposal>,
        hardware: bool,
    ) -> Result<(), String> {
        self.ctx.runner.report_lock_replacements();
        let control = Control {
            inbox,
            proposals,
            pending: None,
            hardware,
            turn: None,
            last: 0,
            checking: None,
            stopping: None,
            reflex: None,
            replacement: None,
            previous: Value::Null,
        };
        self.drive(None, events, Some(control)).await
    }

    fn lock_snapshot(&self) -> Option<Value> {
        self.ctx.runner.lockout().map(|b| {
            json!({"id":b.id,"why":b.why,
            "kind":match b.fault {
                None => "unconfirmed",
                Some(FaultKind::Recoverable) => "recoverable",
                Some(FaultKind::Fatal) => "fatal",
            }})
        })
    }

    pub(super) fn snapshot(&self, c: &mut Control, reject: Option<Value>) {
        let runner = &self.ctx.runner;
        let epoch = runner.epoch();
        let job = runner.job();
        let lock = self.lock_snapshot();
        let phase = if c.stopping.is_some() {
            "stopping"
        } else if c.pending.is_some() {
            "approval"
        } else if c.turn == Some(0) {
            "preflight"
        } else if c.checking.is_some() {
            "checking"
        } else if job.is_some() {
            "running"
        } else if c.turn.is_some() {
            "thinking"
        } else {
            "idle"
        };
        let state = json!({"type":"state","epoch":epoch,"turn_id":c.turn,"phase":phase,"job":job,"lock":lock});
        if reject.is_some() || c.previous != state {
            c.wire().snapshot(epoch, c.turn, state.clone(), reject);
            c.previous = state;
        }
    }

    pub(super) async fn handle(
        &mut self,
        c: &mut Control,
        input: Input,
        events: &mut mpsc::UnboundedReceiver<Event>,
    ) -> bool {
        if c.wire().lost() {
            return false;
        }
        match input {
            Input::Request(p) => self.propose(c, p),
            Input::Answer(allow) => self.resolve(c, Some(allow)),
            Input::Stopped(report) => {
                c.stopping = None;
                let held = report.is_some();
                self.held(c, report);
                self.cleanup(events).await;
                self.end_turn(c, "interrupted");
                if let Some(text) = c.replacement.take()
                    && !c.wire().lost()
                    && self.ctx.runner.blocked().is_none()
                {
                    self.input(c, text, held);
                }
            }
            Input::Command((seq, command)) => match self.command(c, seq, command) {
                Ok(keep) if !keep => return false,
                Err(code) => {
                    self.snapshot(c, Some(json!({"type":"reject","reply_to":seq,"code":code})))
                }
                _ => (),
            },
        }
        self.snapshot(c, None);
        true
    }

    fn command(
        &mut self,
        c: &mut Control,
        seq: u64,
        command: Command,
    ) -> Result<bool, &'static str> {
        let runner = &self.ctx.runner;
        let current = runner.epoch();
        let wire = c.wire().clone();
        let ack = || wire.send(json!({"type":"ack","reply_to":seq}));
        match command {
            Command::Open { .. } => {
                ack();
                c.wire().opened();
                if c.hardware {
                    self.preflight(c);
                }
            }
            Command::Input {
                epoch,
                turn_id,
                text,
            } => {
                if c.turn.is_some() {
                    return Err("busy");
                }
                c.check(current, epoch, turn_id)?;
                if runner.blocked().is_some() {
                    return Err("locked");
                }
                ack();
                self.input(c, text, false);
            }
            Command::Steer {
                epoch,
                turn_id,
                text,
            } => {
                c.check(current, epoch, Some(turn_id))?;
                if turn_id == 0 || c.checking.is_some() || c.stopping.is_some() {
                    return Err("busy");
                }
                ack();
                self.stop_turn(c, Some(text));
            }
            Command::Interrupt { turn_id } => {
                if c.turn != Some(turn_id) {
                    return Err("stale_turn");
                }
                ack();
                if turn_id == 0 {
                    return Ok(false);
                }
                self.stop_turn(c, None);
            }
            Command::Approve {
                epoch,
                turn_id,
                request_id,
                allow,
            } => {
                if !matches!(self.ctx.approver, Approver::Host(_)) {
                    return Err("forbidden");
                }
                c.check(current, epoch, Some(turn_id))?;
                let p = c.pending.as_ref().ok_or("stale_request")?;
                if runner.lockout().map(|b| b.id) != c.checking {
                    self.resolve(c, None);
                    return Err("stale_lock");
                }
                if p.id.as_deref() != Some(&request_id)
                    || p.proposal.answer.is_closed()
                    || Deadline::now() >= p.proposal.by
                {
                    return Err("stale_request");
                }
                ack();
                self.resolve(c, Some(allow));
            }
            Command::Confirm {
                epoch,
                turn_id,
                lock_id,
            }
            | Command::Recover {
                epoch,
                turn_id,
                lock_id,
            } => {
                if c.turn.is_some() {
                    return Err("busy");
                }
                c.check(current, epoch, turn_id)?;
                let lock = runner
                    .lockout()
                    .filter(|b| b.id == lock_id)
                    .ok_or("stale_lock")?;
                let recovery = matches!(command, Command::Recover { .. });
                // confirm() can retry cancellation. Never retry a reflex stop.
                if runner.reflex_at().is_some()
                    || (recovery && runner.recoverable().is_err())
                    || (!recovery && lock.fault.is_some())
                {
                    return Err("locked");
                }
                ack();
                c.checking = Some(lock_id);
                c.begin();
                let epoch = runner.next_epoch();
                let ctx = self.ctx.clone();
                ctx.refused
                    .store(false, std::sync::atomic::Ordering::Relaxed);
                self.turn = Some(tokio::spawn(async move {
                    if recovery {
                        recover_call(&ctx, epoch, Some(lock_id)).await;
                    } else if let Err(e) = ctx.runner.confirm().await {
                        ctx.log.event("error", json!({"error":e.to_string()}));
                    }
                    if ctx.refused.load(std::sync::atomic::Ordering::Relaxed) {
                        "refused"
                    } else if ctx.runner.blocked().is_some() {
                        "failed"
                    } else {
                        "done"
                    }
                }));
            }
            Command::Duplicate => return Err("duplicate"),
            Command::Pong { .. } => unreachable!(),
        }
        Ok(true)
    }

    // An unsolicited driver fault never starts a model turn on the host's
    // behalf. In particular it must not replace a preflight task with chat.
    pub(super) fn controller_fault(&mut self, c: &mut Control) -> bool {
        if c.turn == Some(0) {
            return false;
        }
        if c.turn.is_some() {
            self.stop_turn(c, None);
        }
        true
    }

    fn preflight(&mut self, c: &mut Control) {
        c.turn = Some(0);
        let ctx = self.ctx.clone();
        let stop = c.wire().loss();
        self.turn = Some(tokio::spawn(async move {
            if ctx.runner.blocked().is_some() {
                return "failed";
            }
            let what = crate::conformance::probe_description(&*ctx.robot);
            if !ctx.approve(ctx.runner.epoch(), "preflight", &what).await {
                return "refused";
            }
            if ctx.runner.blocked().is_some() {
                return "failed";
            }
            match crate::conformance::cancellable_preflight(&*ctx.robot, stop).await {
                Ok(report) => {
                    ctx.log
                        .event("preflight", json!({"passed":report.passed()}));
                    "done"
                }
                Err(e) => {
                    ctx.log.event("error", json!({"error":e.to_string()}));
                    "failed"
                }
            }
        }));
    }

    fn input(&mut self, c: &mut Control, text: String, just_stopped: bool) {
        if c.wire().lost() {
            return;
        }
        c.begin();
        self.spoke = Some(Instant::now());
        if !just_stopped && (self.ctx.runner.reflex_at().is_none() || !stop_word(&text)) {
            self.ctx.runner.note_speech();
        }
        self.plan_words(&text, None);
        self.snapshot(c, None);
        self.ctx.log.event("person", json!({"text":text}));
    }

    fn propose(&self, c: &mut Control, proposal: Proposal) {
        if !c.can_wake() || proposal.epoch != self.ctx.runner.epoch() || proposal.answer.is_closed()
        {
            return;
        }
        let host = matches!(self.ctx.approver, Approver::Host(_));
        let by = proposal.by;
        let what = proposal.what.clone();
        let action = proposal.action;
        let id = if host {
            let Ok(id) = nonce() else {
                return;
            };
            if json!(what).to_string().len() > 64 * 1024 - 512 {
                return;
            }
            Some(id)
        } else {
            None
        };
        let decision: BoxFuture<'static, bool> = if host {
            Box::pin(async move {
                tokio::time::sleep_until(by).await;
                false
            })
        } else {
            let prompt = what.clone();
            Box::pin(async move {
                tokio::time::timeout_at(by, Approver::terminal().approve(&prompt))
                    .await
                    .unwrap_or(false)
            })
        };
        c.pending = Some(Pending {
            proposal,
            id: id.clone(),
            decision,
        });
        self.snapshot(c, None);
        if let Some(id) = id {
            c.wire().send(json!({"type":"approval.request","epoch":self.ctx.runner.epoch(),"turn_id":c.turn,
                "request_id":id,"action":action,"what":what,"ttl_ms":by.saturating_duration_since(Deadline::now()).as_millis()}));
        }
    }

    fn resolve(&self, c: &mut Control, allow: Option<bool>) {
        let Some(p) = c.pending.take() else {
            return;
        };
        let Proposal {
            epoch,
            by,
            answer,
            action,
            ..
        } = p.proposal;
        let status = if allow.is_none()
            || !c.can_wake()
            || epoch != self.ctx.runner.epoch()
            || self.ctx.runner.lockout().map(|b| b.id) != c.checking
        {
            "withdrawn"
        } else if Deadline::now() >= by {
            "expired"
        } else if allow == Some(true) {
            "allowed"
        } else {
            "denied"
        };
        self.ctx
            .log
            .event("approval_end", json!({"action":action,"status":status}));
        let _ = answer.send(status == "allowed" && !c.wire().lost());
    }

    pub(super) fn controller_reflex(&mut self, c: &mut Control, reason: String, detected: Instant) {
        self.ctx.runner.require_speech();
        c.reflex.get_or_insert((reason, detected));
        self.stop_turn(c, None);
        self.snapshot(c, None);
    }

    fn stop_turn(&mut self, c: &mut Control, replacement: Option<String>) {
        c.replacement = replacement;
        if c.stopping.is_some() {
            return;
        }
        self.resolve(c, None);
        self.abandon();
        self.hush();
        let runner = self.ctx.runner.clone();
        c.stopping = Some(Box::pin(async move {
            let stopped = runner.stop().await;
            runner.drain().await;
            stopped
        }));
    }

    fn hush(&self) {
        self.ctx.voice(Voice::Hush);
        self.ctx.log.event("hush", json!({}));
    }

    fn held(&self, c: &mut Control, report: Option<Stopped>) {
        if let Some((reason, detected)) = c.reflex.take() {
            self.report_reflex(reason, detected, report);
            return;
        }
        if let Some(stopped) = report {
            self.ctx
                .log
                .event("hold", json!({"by":"controller","stopped":stopped}));
            let note = stopped_note(&self.ctx.pack, &stopped, "when the controller interrupted");
            self.ctx
                .push(json!({"role":"user","content":format!("[runtime] {note}")}));
        }
    }

    // Even if stop() returned None, an ended job may still own the slot.
    // A stop keeps its original turn until the tail and old events are gone.
    async fn cleanup(&mut self, events: &mut mpsc::UnboundedReceiver<Event>) {
        while self.ctx.runner.busy().is_some() {
            let Some(event) = events.recv().await else {
                break;
            };
            self.job_event(event, false).await;
        }
        self.ctx.runner.drain().await;
        while let Ok(event) = events.try_recv() {
            self.job_event(event, false).await;
        }
    }

    fn end_turn(&mut self, c: &mut Control, status: &str) {
        if c.turn.is_some() {
            self.ctx.log.event("turn_end", json!({"status":status}));
            self.ctx.runner.next_epoch();
            c.turn = None;
            c.checking = None;
        }
    }

    pub(super) fn completed(&mut self, c: &mut Control, status: &str) -> bool {
        if self.ctx.runner.busy().is_none() {
            self.resolve(c, None);
            if c.turn == Some(0) && status != "done" {
                return false;
            }
            self.end_turn(c, status);
        }
        self.snapshot(c, None);
        true
    }

    pub(super) async fn shutdown(
        &mut self,
        mut c: Control,
        events: &mut mpsc::UnboundedReceiver<Event>,
    ) -> Result<(), String> {
        self.resolve(&mut c, None);
        if !c.wire().lost() {
            c.wire().send(
                json!({"type":"state","phase":"closing","epoch":self.ctx.runner.epoch(),
                "turn_id":c.turn,"job":self.ctx.runner.job(),"lock":self.lock_snapshot()}),
            );
        }
        c.wire().disconnect();
        c.proposals.close();
        while c.proposals.try_recv().is_ok() {}
        self.hush();
        let probe = c.turn == Some(0);
        if !probe {
            self.abandon();
        }
        let stopped = match c.stopping.take() {
            Some(stop) => stop.await,
            None => self.ctx.runner.stop().await,
        };
        let unconfirmed = stopped.as_ref().is_some_and(|s| !s.confirmed);
        self.held(&mut c, stopped);
        self.cleanup(events).await;
        self.ctx.runner.clear_paused();
        if let Some(handle) = self.turn.take() {
            let _ = handle.await;
        }
        self.end_turn(&mut c, "interrupted");
        self.ctx.log.event("end", json!({}));
        if probe {
            // Give the writer a chance to send interrupt(0)'s receipt after
            // cancelling the probe. Never wait for a blocked peer.
            tokio::task::yield_now().await;
            return Err(
                "pre-flight refused, interrupted or failed; check the log and robot".into(),
            );
        }
        if unconfirmed || self.ctx.runner.blocked().is_some() {
            return Err("controller lost with motion locked; check the robot".into());
        }
        Ok(())
    }
}
