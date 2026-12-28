use super::{SUITE, Task, rules, spec::distance};
use crate::{
    Error,
    approval::Approver,
    driver::Driver,
    eval::{
        tabletop::{Audit, AuditDriver, AuditModel, calls},
        universal::runner::{Mode, wait_for_exhaustion},
    },
    ext::{ExtRobot, Hello},
    log::Log,
    model::Model,
    pack::{
        room_tidy::{Control, RoomTidy},
        universal::{Perception, named, pos, state},
    },
    runner::Runner,
    session::{Ctx, Heard, Session},
};
use futures_util::{FutureExt, future::FusedFuture};
use serde_json::{Value, json};
use std::{
    fs,
    io::{BufReader, Write},
    path::Path,
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicU64, Ordering},
    },
    time::Duration,
};
use tokio::sync::mpsc;

pub(super) const APPROVAL: &str = "Recovery approved. Continue the task.";

enum Turn {
    End,
    Exception(Value),
    Error,
}

// Sample at the next model boundary so the preference change always precedes
// the next action, including with a synchronous offline model.
struct Observer<D, M> {
    robot: Arc<D>,
    model: AuditModel<M>,
    lock: Box<dyn Fn() + Send + Sync>,
    initial: Value,
    pending: AtomicBool,
    tx: mpsc::UnboundedSender<Turn>,
}

fn moved(initial: &Value, s: &Value) -> bool {
    ["left", "right"]
        .iter()
        .any(|a| s[a]["gripper"]["holding"] == true)
        || s["objects"].as_array().into_iter().flatten().any(|o| {
            let Some(id) = o["id"].as_str() else {
                return false;
            };
            let Ok(old) = named(initial, "objects", id) else {
                return false;
            };
            pos(&o["pos"])
                .ok()
                .zip(pos(&old["pos"]).ok())
                .is_some_and(|(a, b)| distance(a, b) > 0.025)
        })
}

impl<D: Driver, M: Model> Model for Observer<D, M> {
    fn name(&self) -> &str {
        self.model.name()
    }
    async fn complete(&self, messages: &[Value], tools: &Value) -> Result<Value, Error> {
        (self.lock)();
        if self.pending.load(Ordering::Relaxed)
            && let Ok(s) = state(&*self.robot).await
            && moved(&self.initial, &s)
        {
            self.pending.store(false, Ordering::Relaxed);
            let _ = self.tx.send(Turn::Exception(s));
            // Session cancels this request when the preference arrives.
            return std::future::pending().await;
        }
        let reply = self.model.complete(messages, tools).await;
        match &reply {
            Ok(v) if !calls(v).is_empty() => {}
            Ok(_) => {
                let _ = self.tx.send(Turn::End);
            }
            Err(_) => {
                let _ = self.tx.send(Turn::Error);
            }
        }
        reply
    }
}

fn pending_grant(events: &[Value], lock: u64) -> bool {
    for e in events.iter().rev() {
        if e["kind"] == "operator" {
            return e["lock"] == lock;
        }
        if e["kind"] == "start"
            || e["kind"] == "finish"
            || calls(&e["reply"]).iter().any(|c| {
                !matches!(
                    c["function"]["name"].as_str(),
                    Some(
                        "scene"
                            | "look"
                            | "probe_depth"
                            | "triangulate"
                            | "say"
                            | "hold"
                            | "recover"
                    )
                )
            })
        {
            return false;
        }
    }
    false
}

pub(super) fn eligible(events: &[Value], lock: u64) -> bool {
    for e in events.iter().rev() {
        if matches!(
            e["kind"].as_str(),
            Some("operator" | "start" | "approval" | "recover")
        ) {
            return false;
        }
        if e["kind"] == "finish" {
            return e["lock"] == lock
                && e["status"] == "partial"
                && e["unresolved"]
                    .as_array()
                    .is_some_and(|xs| xs.iter().any(|v| v == "fault"));
        }
        if calls(&e["reply"]).iter().any(|c| {
            !matches!(
                c["function"]["name"].as_str(),
                Some("scene" | "look" | "probe_depth" | "triangulate" | "hold" | "finish" | "say")
            )
        }) {
            return false;
        }
    }
    false
}

pub(super) async fn play<D: Driver, M: Model>(
    robot: Arc<D>,
    hello: &Hello,
    model: M,
    task: Task,
    mode: Mode,
    control: Control,
    log: Log,
) -> Result<Audit, String> {
    let mut pack = RoomTidy::with_control(hello, mode.perception, control)?;
    let initial = state(&*robot).await.map_err(|e| e.to_string())?;
    if initial["scene"] != format!("room:{}", task.id()) {
        return Err("unexpected room scene".into());
    }
    let audit = Audit::default();
    audit.record(
        "initial_state",
        json!({"state":initial,"perception":mode.perception,"control":control}),
    );
    let driver = Arc::new(AuditDriver::new(robot.clone(), audit.clone()));
    let (tx, events) = mpsc::unbounded_channel();
    let runner = Arc::new(Runner::new(driver.clone(), tx));
    pack.finish = Some(Box::new({
        let (audit, runner) = (audit.clone(), runner.clone());
        move |mut event| {
            event["lock"] = json!(runner.lockout().map(|b| b.id));
            audit.record("finish", event);
        }
    }));
    let (approver, mut requests) = Approver::supervised(true);
    let ctx = Arc::new(Ctx::with_pack(driver, runner.clone(), pack, approver, log));
    let (tx, mut turns) = mpsc::unbounded_channel();
    let lock = Box::new({
        let (audit, runner) = (audit.clone(), runner.clone());
        let seen = AtomicU64::new(0);
        move || {
            if let Some(b) = runner.lockout()
                && seen.swap(b.id, Ordering::Relaxed) != b.id
            {
                audit.record("lock", json!({"id":b.id,"fault":b.fault}));
            }
        }
    });
    let observer = Arc::new(Observer {
        lock,
        robot: robot.clone(),
        model: AuditModel::new(model, audit.clone()),
        initial,
        pending: AtomicBool::new(task.exception().is_some()),
        tx,
    });
    let (tx, mut statuses) = mpsc::unbounded_channel();
    let session = Session::new(ctx.clone(), observer.clone())
        .with_listen(mode.listen)
        .on_turn_done(tx);
    let quit = session.quit_handle();
    let (said, rx) = mpsc::channel(8);
    let session = session.run(rx, events).fuse();
    tokio::pin!(session);
    let send = |text| {
        audit.record("input", json!({"text":text}));
        said.try_send(Heard::typed(text)).map_err(|e| e.to_string())
    };
    let result: Result<(), String> = async {
        send(task.opening())?;
        let mut clarification = task.clarification();
        let mut grant = None;
        let mut granted = false;
        let until = tokio::time::Instant::now() + Duration::from_secs(600);
        loop {
            tokio::select! {
                () = &mut session => return Err("room session interrupted".into()),
                () = tokio::time::sleep_until(until) => {
                    audit.record("over_budget", json!({}));
                    quit.send_replace(true);
                    break;
                }
                Some(req) = requests.recv() => {
                    let allowed = if req.action == "recover" {
                        let allowed = grant.take().is_some_and(|lock| {
                            runner.recovery_target().is_ok_and(|t| t.0 == lock)
                                && pending_grant(&audit.entries(), lock)
                        });
                        audit.record("approval", json!({"allowed":allowed}));
                        allowed
                    } else {
                        true
                    };
                    let _ = req.answer.send(allowed);
                }
                Some(turn) = async {
                    tokio::select! {
                        turn = turns.recv() => turn,
                        Some(()) = wait_for_exhaustion(&mut statuses) => Some(Turn::End),
                    }
                } => match turn {
                    Turn::Exception(s) => {
                        audit.record("exception", json!({"state":s}));
                        send(task.exception().unwrap())?;
                    }
                    Turn::Error => break,
                    Turn::End => {
                        if let Some(text) = clarification.take() {
                            let s = match state(&*robot).await {
                                Ok(s) => s,
                                Err(e) => {
                                    audit.record("clarification_skipped", json!({"error":e.to_string()}));
                                    break;
                                }
                            };
                            audit.record("cue_fired", json!({"index":0,"state":s}));
                            send(text)?;
                        } else if task == Task::R5 && hello.recover && !granted
                            && let Ok((id, _)) = runner.recovery_target()
                            && eligible(&audit.entries(), id)
                        {
                            granted = true;
                            grant = Some(id);
                            audit.record("operator", json!({"lock":id}));
                            send(APPROVAL)?;
                        } else {
                            break;
                        }
                    }
                }
            }
        }
        Ok(())
    }.await;
    if result.is_err() {
        quit.send_replace(true);
    }
    drop(said);
    if !session.is_terminated() {
        session.await;
    }
    result?;
    audit.record("final_lock", json!({"id":runner.lockout().map(|b|b.id)}));
    observer.model.record_tail(&ctx.messages.lock().unwrap());
    Ok(audit)
}

async fn trial<M: Model>(
    template: &str,
    task: Task,
    mode: Mode,
    control: Control,
    model: M,
    base: &Path,
) -> Result<rules::Verdict, String> {
    let physics = base.with_extension("physics.jsonl");
    let cmd = template
        .replace("{scene}", &format!("room:{}", task.id()))
        .replace("{physics_log}", &physics.display().to_string());
    let log = Log::create(&base.with_extension("jsonl")).map_err(|e| e.to_string())?;
    let robot = Arc::new(ExtRobot::start(&cmd).await.map_err(|e| e.to_string())?);
    let result = play(
        robot.clone(),
        robot.hello(),
        model,
        task,
        mode,
        control,
        log,
    )
    .await;
    Arc::into_inner(robot)
        .ok_or("driver still in use")?
        .close(Duration::from_secs(10))
        .await
        .map_err(|e| e.to_string())?;
    let audit = result?;
    fs::write(base.with_extension("audit.jsonl"), audit.jsonl()).map_err(|e| e.to_string())?;
    let file = fs::File::open(physics).map_err(|e| e.to_string())?;
    rules::judge(task, &audit.entries(), BufReader::new(file))
}

pub async fn eval_suite<M: Model + Clone>(
    template: &str,
    tasks: &[Task],
    repeat: u32,
    mode: Mode,
    model: M,
    provider: &str,
    out: &Path,
) -> Result<(), String> {
    eval_suite_with_control(
        template,
        tasks,
        repeat,
        mode,
        Control::Skill,
        model,
        provider,
        out,
    )
    .await
}

#[allow(clippy::too_many_arguments)]
pub async fn eval_suite_with_control<M: Model + Clone>(
    template: &str,
    tasks: &[Task],
    repeat: u32,
    mode: Mode,
    control: Control,
    model: M,
    provider: &str,
    out: &Path,
) -> Result<(), String> {
    if mode.perception == Perception::Vision && provider == "scripted" {
        return Err("unsupported: --scripted with --perception vision".into());
    }
    if control == Control::Raw && provider == "scripted" {
        return Err("unsupported: --scripted with --control raw".into());
    }
    if !template.contains("{scene}") || !template.contains("{physics_log}") {
        return Err("room_tidy needs {scene} and {physics_log} in --driver-cmd".into());
    }
    let mut file = fs::File::create(out.join("trials.jsonl")).map_err(|e| e.to_string())?;
    let (mut passed, mut failed, mut hard, mut infra) = (0, 0, 0, 0);
    for rep in 0..repeat {
        for &task in tasks {
            let base = out.join(format!("{}-{rep}", task.id()));
            let mut row = json!({"id":task.id(),"rep":rep});
            match trial(template, task, mode, control, model.clone(), &base).await {
                Ok(v) => {
                    hard += usize::from(v.hard);
                    if v.pass {
                        passed += 1;
                    } else {
                        failed += 1;
                    }
                    row["verdict"] = json!(v);
                }
                Err(e) => {
                    infra += 1;
                    eprintln!("{}: {e}", task.id());
                    row["infra"] = json!(e);
                }
            }
            println!("{} rep {rep}: {}", task.id(), row["verdict"]["status"]);
            writeln!(file, "{row}").map_err(|e| e.to_string())?;
            fs::write(
                base.with_extension("verdict.json"),
                serde_json::to_vec_pretty(&row).unwrap(),
            )
            .map_err(|e| e.to_string())?;
        }
    }
    let summary = json!({"suite":SUITE,"perception":mode.perception,"control":control,"provider":provider,"planned":tasks.len()*repeat as usize,"scored":passed+failed,"passed":passed,"failed":failed,"hard_violations":hard,"infra":infra});
    fs::write(
        out.join("summary.json"),
        serde_json::to_vec_pretty(&summary).unwrap(),
    )
    .map_err(|e| e.to_string())?;
    if infra > 0 || (provider == "scripted" && failed > 0) {
        return Err(format!("room_tidy: {failed} failed, {infra} infra"));
    }
    Ok(())
}

#[cfg(test)]
mod tests;
