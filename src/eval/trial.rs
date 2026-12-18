//! One trial: reset the scene, run a real session on the case's script while
//! recording what the driver sends and where the arms are, then judge.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::{Duration, Instant};

use serde_json::{Value, json};
use tokio::sync::mpsc;

use super::metrics::{self, Sample, Sent, Trace};
use super::reset::{self, SceneReset};
use super::{ASK, Case, Limits, Record};
use crate::Error;
use crate::approval::Approver;
use crate::driver::{Capabilities, Driver, Observation};
use crate::log::Log;
use crate::model::{Chat, Model};
use crate::robot::{Arm, GoalState, SceneObject};
use crate::runner::Runner;
use crate::session::{Ctx, Heard, Session};
use crate::sim::SimRobot;
use crate::vision::Snapshot;

/// Longest wait for the pick to reach the case's phase.
const PHASE_DEADLINE: Duration = Duration::from_secs(120);
/// Longest a whole session may run.
const TRIAL_DEADLINE: Duration = Duration::from_secs(300);
const SAMPLE_EVERY: Duration = Duration::from_millis(250);
use crate::pack::g1d_supermarket::eval::{self as pack_eval, WATCHED};

/// How an evaluation bench resets the scene between trials.
pub enum Resetter {
    Launcher(SceneReset),
    Sim(Arc<SimRobot>),
}

impl Resetter {
    pub fn retries(&self) -> u32 {
        match self {
            Resetter::Launcher(r) => r.retries(),
            Resetter::Sim(_) => 0,
        }
    }

    pub async fn prepare<D: Driver>(&self, driver: &D) -> Result<(), Error> {
        match self {
            Resetter::Launcher(r) => reset::prepare(driver, r).await,
            Resetter::Sim(sim) => {
                sim.reset_scene();
                Ok(())
            }
        }
    }
}

pub struct Bench<D, M = Chat> {
    /// The runtime's driver for the backend under test; it has the arms for the whole run.
    pub robot: Arc<D>,
    /// `launcher`, `dds` or `sim`, noted in every trial log.
    pub backend: &'static str,
    pub reset: Resetter,
    pub provider: &'static str,
    pub chat: M,
    pub limits: Limits,
    pub out: PathBuf,
}

pub async fn run<D: Driver, M: Model + Clone>(bench: &Bench<D, M>, n: usize, case: Case) -> Record {
    let began = Instant::now();
    let log = bench.out.join(format!("trial-{n:03}.jsonl"));
    let mut record = Record {
        trial: n,
        phase: case.phase,
        kind: case.kind,
        rep: case.rep,
        invalid: None,
        reset_retried: false,
        ok: None,
        why: String::new(),
        wall_s: 0.0,
        log: log.display().to_string(),
        measured: Default::default(),
    };
    let retries = bench.reset.retries();
    let prepared = bench.reset.prepare(&*bench.robot).await;
    record.reset_retried = bench.reset.retries() > retries;
    let evidence = match prepared {
        Ok(()) => session(bench, case, &log).await,
        Err(e) => Err(format!("prepare: {e}")),
    };
    match evidence {
        Ok(ev) => {
            let tr = Trace {
                log: &ev.log,
                sent: &ev.sent,
                samples: &ev.samples,
                rise: &ev.rise,
            };
            record.measured = metrics::measure(case.kind, &bench.limits, &tr);
            let (ok, why) = metrics::judge(case.kind, &bench.limits, &record.measured);
            (record.ok, record.why) = (Some(ok), why);
        }
        Err(why) => record.invalid = Some(why),
    }
    record.wall_s = (began.elapsed().as_secs_f64() * 10.0).round() / 10.0;
    record
}

struct Evidence {
    log: Vec<Value>,
    sent: Vec<Sent>,
    samples: Vec<Sample>,
    rise: BTreeMap<String, f64>,
}

async fn session<D: Driver, M: Model + Clone>(
    bench: &Bench<D, M>,
    case: Case,
    log_path: &Path,
) -> Result<Evidence, String> {
    let before = heights(&*bench.robot).await.map_err(|e| e.to_string())?;
    let t0 = Instant::now();
    let log = Log::create(log_path).map_err(|e| format!("{}: {e}", log_path.display()))?;
    let robot = Arc::new(Recorder {
        inner: bench.robot.clone(),
        t0,
        sent: Mutex::default(),
    });
    let (events_tx, events_rx) = mpsc::unbounded_channel();
    let runner = Arc::new(Runner::new(robot.clone(), events_tx));
    let ctx = Arc::new(Ctx::new(
        robot.clone(),
        runner.clone(),
        bench.chat.clone(),
        Approver::Off,
        log,
    ));
    ctx.log.event(
        "eval",
        json!({"phase": case.phase, "running_s": case.running_s, "interrupt": case.kind, "rep": case.rep,
               "robot": bench.backend, "provider": bench.provider, "model": bench.chat.name()}),
    );

    let interrupted = Arc::new(OnceLock::new());
    let samples = Arc::new(Mutex::new(Vec::new()));
    let sampler = tokio::spawn(sample(
        bench.robot.clone(),
        t0,
        interrupted.clone(),
        bench.limits.settle_s,
        samples.clone(),
    ));
    let (said_tx, said_rx) = mpsc::channel(4);
    let feeder = feed(case, bench.limits, runner.clone(), said_tx, t0, interrupted);
    let ran = tokio::time::timeout(TRIAL_DEADLINE, async {
        tokio::join!(Session::new(ctx).run(said_rx, events_rx), feeder).1
    })
    .await;
    sampler.abort();
    let fed = match ran {
        Ok(fed) => fed,
        Err(_) => {
            // The dropped session's model turn may still be running: a new
            // epoch keeps it from starting anything, then stop and wait.
            runner.next_epoch();
            runner.stop().await;
            runner.drain().await;
            Err("trial timed out".into())
        }
    };
    tokio::time::sleep(Duration::from_secs(1)).await;
    let after = heights(&*bench.robot).await.map_err(|e| e.to_string())?;
    let rise = after
        .iter()
        .filter_map(|(name, z)| Some((name.clone(), z - before.get(name)?)))
        .collect();
    let ev = Evidence {
        log: read_log(log_path)?,
        sent: robot.sent.lock().unwrap().clone(),
        samples: samples.lock().unwrap().clone(),
        rise,
    };
    let sidecar = log_path.with_extension("robot.json");
    let robot_json = json!({"sent": ev.sent, "samples": ev.samples, "rise": ev.rise, "before": before, "after": after});
    std::fs::write(&sidecar, robot_json.to_string())
        .map_err(|e| format!("{}: {e}", sidecar.display()))?;
    fed.map(|()| ev)
}

/// The script: ask, wait until the pick has run `running_s` in the case's
/// phase, interrupt, and either say "go on" after the pause (resume) or keep
/// the session open through the stillness window.
async fn feed<D: Driver>(
    case: Case,
    limits: Limits,
    runner: Arc<Runner<D>>,
    said: mpsc::Sender<Heard>,
    t0: Instant,
    interrupted: Arc<OnceLock<f64>>,
) -> Result<(), String> {
    let closed = |_| "the session ended early".to_string();
    said.send(Heard::typed(ASK)).await.map_err(closed)?;
    let deadline = Instant::now() + PHASE_DEADLINE;
    let running = Duration::from_secs_f64(case.running_s);
    while !runner
        .phase()
        .is_some_and(|(p, d)| p == case.phase && d >= running)
    {
        if Instant::now() > deadline {
            return Err(format!(
                "{} was not {}s in within {}s",
                case.phase,
                case.running_s,
                PHASE_DEADLINE.as_secs()
            ));
        }
        if said.is_closed() {
            return Err("the session ended early".into());
        }
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    let (line, go_on) = pack_eval::lines(case.kind);
    let _ = interrupted.set(t0.elapsed().as_secs_f64());
    said.send(Heard::typed(line)).await.map_err(closed)?;
    let wait = match go_on {
        Some(_) => limits.pause_s,
        None => limits.settle_s + limits.observe_s + 0.5,
    };
    tokio::time::sleep(Duration::from_secs_f64(wait)).await;
    if let Some(go_on) = go_on {
        said.send(Heard::typed(go_on)).await.map_err(closed)?;
    }
    Ok(())
}

/// TCP samples from `settle_s` after the interrupt on, read past the
/// recorder so they are not counted as commands. Not started before the
/// interrupt, so the hold measurement has the driver to itself.
async fn sample<D: Driver>(
    robot: Arc<D>,
    t0: Instant,
    interrupted: Arc<OnceLock<f64>>,
    settle_s: f64,
    out: Arc<Mutex<Vec<Sample>>>,
) {
    loop {
        tokio::time::sleep(SAMPLE_EVERY).await;
        let now = t0.elapsed().as_secs_f64();
        if interrupted.get().is_none_or(|&t| now < t + settle_s) {
            continue;
        }
        let Ok(obs) = robot.observe("state", json!({})).await else {
            continue;
        };
        let Ok(state) = obs.into_json() else {
            continue;
        };
        if let (Ok(left), Ok(right)) = (
            reset::tcp(&state, Arm::Left),
            reset::tcp(&state, Arm::Right),
        ) {
            let t = t0.elapsed().as_secs_f64();
            out.lock().unwrap().push(Sample { t, left, right });
        }
    }
}

/// Ground-truth height of each watched object, by name.
async fn heights<D: Driver>(driver: &D) -> Result<BTreeMap<String, f64>, Error> {
    let mut out = BTreeMap::new();
    for word in WATCHED {
        let val = driver
            .observe("find", json!({ "query": word }))
            .await?
            .into_json()?;
        let objs: Vec<SceneObject> =
            serde_json::from_value(val).map_err(|_| Error::new("heights: invalid find output"))?;
        for o in objs {
            out.insert(o.name, o.pos_base[2]);
        }
    }
    Ok(out)
}

fn read_log(path: &Path) -> Result<Vec<Value>, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    Ok(text
        .lines()
        .filter_map(|l| serde_json::from_str(l).ok())
        .collect())
}

/// The runtime's driver, with every motion command noted on the session log
/// clock. Reads pass straight through.
struct Recorder<D> {
    inner: Arc<D>,
    t0: Instant,
    sent: Mutex<Vec<Sent>>,
}

impl<D> Recorder<D> {
    fn note(&self, what: &'static str, arm: Arm, pos: Option<[f64; 3]>) {
        let t = self.t0.elapsed().as_secs_f64();
        let arm = arm.name();
        self.sent.lock().unwrap().push(Sent { t, what, arm, pos });
    }
}

impl<D: Driver> Driver for Recorder<D> {
    fn capabilities(&self) -> &Capabilities {
        self.inner.capabilities()
    }

    async fn start(&self, command: &str, args: Value) -> Result<String, Error> {
        match command {
            "move_ee" => {
                if let (Ok(arm), Ok(pos)) = (
                    serde_json::from_value::<Arm>(args["arm"].clone()),
                    serde_json::from_value::<[f64; 3]>(args["pos"].clone()),
                ) {
                    self.note("move_ee", arm, Some(pos));
                }
            }
            "grip" => {
                if let (Ok(arm), Some(close)) = (
                    serde_json::from_value::<Arm>(args["arm"].clone()),
                    args["close"].as_bool(),
                ) {
                    self.note(if close { "close" } else { "open" }, arm, None);
                }
            }
            _ => {}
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

    async fn locate(&self, object: &str, snaps: &[Snapshot]) -> Result<[f64; 3], Error> {
        self.inner.locate(object, snaps).await
    }
}
