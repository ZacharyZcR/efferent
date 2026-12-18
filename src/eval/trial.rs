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
use crate::driver::{Driver, LegacyRobotAdapter};
use crate::log::Log;
use crate::model::{Chat, Model};
use crate::robot::{Arm, Camera, GoalState, Robot, SceneObject};
use crate::runner::Runner;
use crate::session::{Ctx, Heard, Session};
use crate::sim::SimRobot;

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

    pub async fn prepare<R: Robot>(&self, robot: &R) -> Result<(), Error> {
        match self {
            Resetter::Launcher(r) => reset::prepare(robot, r).await,
            Resetter::Sim(sim) => {
                sim.reset_scene();
                Ok(())
            }
        }
    }
}

pub struct Bench<R, M = Chat> {
    /// The runtime's driver for the backend under test; it has the arms for the whole run.
    pub robot: Arc<R>,
    /// `launcher`, `dds` or `sim`, noted in every trial log.
    pub backend: &'static str,
    pub reset: Resetter,
    pub provider: &'static str,
    pub chat: M,
    pub limits: Limits,
    pub out: PathBuf,
}

pub async fn run<R: Robot, M: Model + Clone>(bench: &Bench<R, M>, n: usize, case: Case) -> Record {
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

async fn session<R: Robot, M: Model + Clone>(
    bench: &Bench<R, M>,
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
    let driver = Arc::new(LegacyRobotAdapter::g1d(robot.clone(), bench.backend, true));
    let runner = Arc::new(Runner::new(driver, events_tx));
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
async fn sample<R: Robot>(
    robot: Arc<R>,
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
        let Ok(state) = robot.state().await else {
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
async fn heights<R: Robot>(robot: &R) -> Result<BTreeMap<String, f64>, Error> {
    let mut out = BTreeMap::new();
    for word in WATCHED {
        for o in robot.find(word).await? {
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

/// The runtime's robot, with every motion command noted on the session log
/// clock. Reads pass straight through.
struct Recorder<R> {
    inner: Arc<R>,
    t0: Instant,
    sent: Mutex<Vec<Sent>>,
}

impl<R> Recorder<R> {
    fn note(&self, what: &'static str, arm: Arm, pos: Option<[f64; 3]>) {
        let t = self.t0.elapsed().as_secs_f64();
        let arm = arm.name();
        self.sent.lock().unwrap().push(Sent { t, what, arm, pos });
    }
}

impl<R: Robot> Robot for Recorder<R> {
    async fn move_ee(&self, arm: Arm, pos: [f64; 3], quat_xyzw: [f64; 4]) -> Result<String, Error> {
        self.note("move_ee", arm, Some(pos));
        self.inner.move_ee(arm, pos, quat_xyzw).await
    }

    async fn goal(&self, id: &str, wait: Duration) -> Result<GoalState, Error> {
        self.inner.goal(id, wait).await
    }

    async fn cancel_goal(&self, id: &str) -> Result<String, Error> {
        self.inner.cancel_goal(id).await
    }

    async fn grip(&self, arm: Arm, close: bool) -> Result<String, Error> {
        self.note(if close { "close" } else { "open" }, arm, None);
        self.inner.grip(arm, close).await
    }

    async fn drive(&self, forward_m: f64, turn_rad: f64) -> Result<String, Error> {
        self.inner.drive(forward_m, turn_rad).await
    }

    async fn find(&self, query: &str) -> Result<Vec<SceneObject>, Error> {
        self.inner.find(query).await
    }

    async fn state(&self) -> Result<Value, Error> {
        self.inner.state().await
    }

    async fn image(&self, camera: Camera) -> Result<Vec<u8>, Error> {
        self.inner.image(camera).await
    }

    async fn alive(&self) -> Result<(), Error> {
        self.inner.alive().await
    }
}
