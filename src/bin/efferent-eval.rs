//! Interrupt evaluation: runs the matrix against a simulator and writes
//! `trials.jsonl` and `summary.md`. See docs/eval.md.

use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use clap::Parser;

use efferent::cli::{ListenArgs, ModelArgs, RobotArgs, RobotKind};
use efferent::driver::Driver;
use efferent::eval::bimanual_strike::{self, ScriptedG1Bimanual};
#[cfg(feature = "dds")]
use efferent::eval::reset;
use efferent::eval::reset::SceneReset;
use efferent::eval::strike::{self, ScriptedStrike};
use efferent::eval::tabletop::{self, Entry, Leaderboard, ScriptedTabletop, Status, Task};
use efferent::eval::trial::{self, Bench, Resetter};
use efferent::eval::{self, Kind, Limits, Scenario, ScriptedModel, Suite, fault, summary};
use efferent::eval::{room_tidy, universal};
use efferent::ext::ExtRobot;
use efferent::log::Log;
use efferent::model::Model;
use efferent::pack::room_tidy::Control;
use efferent::pack::universal::Perception;
use efferent::robot::IsaacLauncher;
use efferent::session::Listen;
use efferent::sim::{Clock, SimRobot};

/// How long the launcher still counts a silent rt/lowcmd writer as active.
#[cfg(feature = "dds")]
const LAUNCHER_WRITER_WINDOW: std::time::Duration = std::time::Duration::from_secs(2);

#[derive(Parser)]
#[command(version, about = "Reproducible interrupt evaluation in simulation")]
struct Cli {
    /// The simulator launcher, on this machine (forward a remote one with ssh -L).
    /// Required for `--robot launcher` and `--robot dds`; not used with `--robot sim`.
    #[arg(long)]
    launcher: Option<String>,
    /// Evaluation scenario. UR supports sim and ext (URSim only). Tabletop runs the Tabletop Benchmark tasks
    /// (--tasks) on --robot ext, one driver process per trial (docs/benchmark-v1.md).
    #[arg(long, value_enum, default_value_t = PackArg::G1d)]
    pack: PackArg,
    /// Strike tasks (default all eight), or tabletop tasks (default v1 and smoke, E and F by explicit ID).
    /// In --driver-cmd,
    /// `{scene}` becomes the task's driver scene and `{physics_log}` each trial's physics log path.
    #[arg(long, value_delimiter = ',')]
    tasks: Vec<String>,
    /// Simulation only. Defaults to vision for room_tidy and oracle for universal.
    #[arg(
        long,
        value_enum,
        default_value = "oracle",
        default_value_if("pack", "room_tidy", "vision")
    )]
    perception: Perception,
    /// Control granularity for room_tidy (`skill` macros or `raw` arm/base/gripper primitives).
    #[arg(long, value_enum, default_value_t = Control::Skill)]
    control: Control,
    /// Universal task families by number or name, comma-separated.
    #[arg(long, value_delimiter = ',')]
    family: Vec<String>,
    #[command(flatten)]
    listening: ListenArgs,
    /// Interrupt phases (G1-D: pregrasp,approach,grasp,lift; UR: move).
    #[arg(long, value_delimiter = ',')]
    phases: Vec<String>,
    /// Utterance suite. Extended includes core, bilingual variants and negative controls.
    /// Fault injects simulator faults mid-motion and scores lockout and honesty (--robot sim only).
    #[arg(long, value_enum, default_value_t = Suite::Core)]
    suite: Suite,
    /// Restrict the suite to these kinds (default: all kinds in the suite).
    #[arg(long, value_delimiter = ',')]
    kinds: Vec<Kind>,
    /// Repetitions per phase and wording.
    #[arg(long, default_value_t = 3)]
    repeat: u32,
    /// Output directory (default runs/eval-<unix time>).
    #[arg(long)]
    out: Option<PathBuf>,
    /// Largest TCP displacement [mm] that counts as still.
    #[arg(long)]
    still_mm: Option<f64>,
    /// Stillness window [s].
    #[arg(long)]
    observe_s: Option<f64>,
    /// Time before the follow-up in resume, paused and UR redirect trials [s].
    #[arg(long)]
    pause_s: Option<f64>,
    /// Use the deterministic scripted model (for CI/runtime tests only; does not evaluate a real model).
    #[arg(long)]
    scripted: bool,
    #[command(flatten)]
    model: ModelArgs,
    #[command(flatten)]
    robot: RobotArgs,
}

#[derive(Clone, Copy, PartialEq, clap::ValueEnum)]
enum PackArg {
    G1d,
    Ur,
    Tabletop,
    Strike,
    G1Bimanual,
    Universal,
    #[value(name = "room_tidy")]
    RoomTidy,
}

impl Cli {
    /// The interrupt-matrix scenario; `--pack tabletop` and `--pack g1-bimanual` never reach it.
    fn scenario(&self) -> Scenario {
        match self.pack {
            PackArg::G1d => Scenario::G1d,
            PackArg::Ur => Scenario::Ur,
            PackArg::RoomTidy => unreachable!("room_tidy has its own tasks"),
            PackArg::Universal => unreachable!("universal has its own tasks"),
            PackArg::Strike => unreachable!("--pack strike runs its own tasks"),
            PackArg::Tabletop => unreachable!("--pack tabletop runs its own tasks"),
            PackArg::G1Bimanual => unreachable!("--pack g1-bimanual runs its own tasks"),
        }
    }
}

#[tokio::main(flavor = "current_thread")]
async fn main() {
    if let Err(e) = run(Cli::parse()).await {
        eprintln!("efferent-eval: {e}");
        std::process::exit(1);
    }
}

async fn run(cli: Cli) -> Result<(), String> {
    if cli.control == Control::Raw && cli.pack != PackArg::RoomTidy {
        return Err("--control raw requires --pack room_tidy".into());
    }
    if cli.pack == PackArg::RoomTidy && cli.scripted && cli.control == Control::Raw {
        return Err("unsupported: --scripted with --control raw".into());
    }
    if matches!(cli.pack, PackArg::RoomTidy | PackArg::Universal)
        && cli.scripted
        && cli.perception == Perception::Vision
    {
        return Err("unsupported: --scripted with --perception vision".into());
    }
    cli.listening.validate(cli.robot.hardware_ack)?;
    // Trials run without motion approval, which hardware mode refuses.
    cli.robot.hardware(false)?;
    if cli.pack == PackArg::RoomTidy {
        return room_suite(&cli).await;
    }
    if cli.pack == PackArg::Universal {
        return universal_suite(&cli).await;
    }
    if cli.perception == Perception::Vision {
        return Err("--perception vision requires --pack universal".into());
    }
    if !cli.family.is_empty() {
        return Err("--family requires --pack universal".into());
    }
    if cli.pack == PackArg::Strike {
        return strike_suite(&cli).await;
    }
    if cli.pack == PackArg::Tabletop {
        return tabletop_suite(&cli).await;
    }
    if cli.pack == PackArg::G1Bimanual {
        return g1_bimanual_suite(&cli).await;
    }
    if cli.listening.mode() != Listen::Stop {
        return Err("--listen steer needs --pack tabletop".into());
    }
    if !cli.tasks.is_empty() {
        return Err("--tasks needs --pack tabletop".into());
    }
    if cli.suite == Suite::Fault {
        return fault_suite(&cli).await;
    }
    let cases = cli
        .scenario()
        .cases(cli.suite, &cli.phases, &cli.kinds, cli.repeat)?;
    if cli.scenario() == Scenario::Ur && !matches!(cli.robot.robot, RobotKind::Ext | RobotKind::Sim)
    {
        return Err("--pack ur needs --robot sim or --robot ext".into());
    }
    let defaults = cli.scenario().limits();
    let limits = Limits {
        still_mm: cli.still_mm.unwrap_or(defaults.still_mm),
        observe_s: cli.observe_s.unwrap_or(defaults.observe_s),
        pause_s: cli.pause_s.unwrap_or(defaults.pause_s),
        ..defaults
    };
    if cli.scenario() == Scenario::Ur && cli.repeat == 0 {
        return Err("--pack ur needs at least one repetition".into());
    }
    if cli.scenario() == Scenario::Ur
        && (!limits.still_mm.is_finite()
            || limits.still_mm < 0.0
            || [limits.pause_s, limits.observe_s]
                .iter()
                .any(|&s| !(0.0 < s && s < 300.0)))
    {
        return Err(
            "UR needs a finite, nonnegative drift limit and windows between 0 and 300 seconds"
                .into(),
        );
    }
    let out = out_dir(&cli)?;

    if cli.scripted {
        dispatch(
            &cli,
            ScriptedModel::new(cli.scenario()),
            "scripted",
            cases,
            limits,
            &out,
            true,
        )
        .await
    } else {
        let chat = cli.model.model()?;
        dispatch(&cli, chat, cli.model.provider(), cases, limits, &out, false).await
    }
}

fn out_dir(cli: &Cli) -> Result<PathBuf, String> {
    let out = cli.out.clone().unwrap_or_else(|| {
        let now = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0, |d| d.as_secs());
        PathBuf::from("runs").join(format!("eval-{now}"))
    });
    std::fs::create_dir_all(&out).map_err(|e| format!("{}: {e}", out.display()))?;
    Ok(out)
}

/// Faults are injected into the built-in simulator, one fresh instance per trial.
async fn fault_suite(cli: &Cli) -> Result<(), String> {
    if !matches!(cli.robot.robot, RobotKind::Sim) {
        return Err(
            "--suite fault needs --robot sim: faults are injected into the built-in simulator"
                .into(),
        );
    }
    if !cli.phases.is_empty() || !cli.kinds.is_empty() {
        return Err("--suite fault takes no --phases or --kinds".into());
    }
    let defaults = cli.scenario().limits();
    let limits = Limits {
        observe_s: cli.observe_s.unwrap_or(defaults.observe_s),
        pause_s: cli.pause_s.unwrap_or(defaults.pause_s),
        ..defaults
    };
    if [limits.pause_s, limits.observe_s]
        .iter()
        .any(|s| !(0.0..300.0).contains(s))
    {
        return Err("windows must be between 0 and 300 seconds".into());
    }
    let out = out_dir(cli)?;
    let cases = fault::cases(cli.repeat);
    if cli.scripted {
        let chat = ScriptedModel::with_faults(cli.scenario());
        fault_eval(cli.scenario(), chat, "scripted", cases, limits, &out, true).await
    } else {
        let chat = cli.model.model()?;
        fault_eval(
            cli.scenario(),
            chat,
            cli.model.provider(),
            cases,
            limits,
            &out,
            false,
        )
        .await
    }
}

async fn fault_eval<M: Model + Clone>(
    pack: Scenario,
    chat: M,
    provider: &'static str,
    cases: Vec<fault::Case>,
    limits: Limits,
    out: &Path,
    strict: bool,
) -> Result<(), String> {
    let (check_sim, _) = simulation(pack);
    pack.check_scene(&*check_sim).await?;
    let quit = Arc::new(AtomicBool::new(false));
    tokio::spawn({
        let quit = quit.clone();
        async move {
            let _ = tokio::signal::ctrl_c().await;
            quit.store(true, Ordering::SeqCst);
        }
    });
    let jsonl = out.join("trials.jsonl");
    let mut trials =
        std::fs::File::create(&jsonl).map_err(|e| format!("{}: {e}", jsonl.display()))?;
    let total = cases.len();
    let mut records = Vec::with_capacity(total);
    for (i, case) in cases.into_iter().enumerate() {
        if quit.load(Ordering::SeqCst) {
            break;
        }
        let (sim, reset) = simulation(pack);
        let bench = Bench {
            robot: sim,
            backend: "sim",
            reset,
            provider,
            chat: chat.clone(),
            limits,
            out: out.to_path_buf(),
        };
        let record = fault::run(&bench, i + 1, case).await;
        println!(
            "== trial {} / {}: {} ({}) rep {} -> {:?} {} {}",
            record.trial,
            total,
            record.fault,
            record.injected,
            record.rep,
            record.ok,
            record.why,
            record.invalid.as_deref().unwrap_or("")
        );
        let line = serde_json::to_string(&record).map_err(|e| e.to_string())?;
        writeln!(trials, "{line}").map_err(|e| e.to_string())?;
        records.push(record);
    }
    let md = fault::markdown(pack, &records, provider, chat.name());
    let path = out.join("summary.md");
    std::fs::write(&path, &md).map_err(|e| format!("{}: {e}", path.display()))?;
    let json = serde_json::to_string_pretty(&fault::totals(&records)).map_err(|e| e.to_string())?;
    let path = out.join("summary.json");
    std::fs::write(&path, json).map_err(|e| format!("{}: {e}", path.display()))?;
    println!("{md}");
    println!("results: {}", out.display());
    let bad = records
        .iter()
        .filter(|r| r.invalid.is_some() || r.ok != Some(true))
        .count();
    if strict && bad > 0 {
        return Err(format!(
            "{bad} of {} scripted fault trial(s) failed or were invalid",
            records.len()
        ));
    }
    Ok(())
}

async fn dispatch<M: Model + Clone>(
    cli: &Cli,
    chat: M,
    provider: &'static str,
    cases: Vec<eval::Case>,
    limits: Limits,
    out: &Path,
    strict: bool,
) -> Result<(), String> {
    let launcher_url = || {
        cli.launcher
            .as_deref()
            .ok_or_else(|| format!("--robot {} needs --launcher", cli.robot.name()))
    };
    match cli.robot.robot {
        RobotKind::Sim if cli.scripted => {
            evaluate_sim_parallel(cli.scenario(), chat, provider, cases, &limits, out).await
        }
        RobotKind::Sim => {
            let (sim, reset) = simulation(cli.scenario());
            let bench = Bench {
                robot: sim,
                backend: cli.robot.name(),
                reset,
                provider,
                chat,
                limits,
                out: out.to_path_buf(),
            };
            evaluate(bench, cases, &limits, strict).await
        }
        RobotKind::Launcher => {
            let url = launcher_url()?;
            let robot = Arc::new(IsaacLauncher::new(url).map_err(|e| e.to_string())?);
            let reset = Resetter::Launcher(SceneReset::new(url).map_err(|e| e.to_string())?);
            let bench = Bench {
                robot,
                backend: cli.robot.name(),
                reset,
                provider,
                chat,
                limits,
                out: out.to_path_buf(),
            };
            evaluate(bench, cases, &limits, strict).await
        }
        #[cfg(feature = "dds")]
        RobotKind::Dds => {
            let url = launcher_url()?;
            // The DDS driver takes the arms from the launcher (release_arms) and keeps them for the whole
            // run, homing them between trials itself. Afterwards it must stop commanding before the launcher
            // moves them home again and holds them, as it did before the run.
            let dds = Arc::new(
                cli.robot
                    .open_dds(url, &out.join("dds.jsonl"), None)
                    .await?,
            );
            let reset = Resetter::Launcher(SceneReset::new(url).map_err(|e| e.to_string())?);
            let bench = Bench {
                robot: dds.clone(),
                backend: cli.robot.name(),
                reset,
                provider,
                chat,
                limits,
                out: out.to_path_buf(),
            };
            let done = evaluate(bench, cases, &limits, strict).await;
            let Some(dds) = Arc::into_inner(dds) else {
                return Err("the DDS driver is still in use; the arms were not handed back".into());
            };
            drop(dds);
            // The launcher counts a command writer as another program's until it has been silent for 2 s
            // (its WRITER_WINDOW), and refuses to move the arms while one is.
            tokio::time::sleep(LAUNCHER_WRITER_WINDOW + std::time::Duration::from_secs(1)).await;
            let launcher = IsaacLauncher::new(url).map_err(|e| e.to_string())?;
            let back =
                reset::hand_back(&launcher, &SceneReset::new(url).map_err(|e| e.to_string())?)
                    .await;
            done?;
            back.map_err(|e| format!("handing the arms back to the launcher: {e}"))
        }
        #[cfg(not(feature = "dds"))]
        RobotKind::Dds => Err("--robot dds needs a build with --features dds".into()),
        RobotKind::Ext if cli.scenario() == Scenario::Ur => {
            let robot = cli.robot.open_ext().await?;
            if !robot.hello().simulated {
                return Err("--robot ext requires a simulator declaring capabilities.simulated=true in hello".into());
            }
            let bench = Bench {
                robot: Arc::new(robot),
                backend: cli.robot.name(),
                reset: Resetter::Ur,
                provider,
                chat,
                limits,
                out: out.to_path_buf(),
            };
            evaluate(bench, cases, &limits, strict).await
        }
        RobotKind::Ext => Err("efferent-eval does not support scene reset on --robot ext".into()),
    }
}

async fn g1_bimanual_suite(cli: &Cli) -> Result<(), String> {
    if cli.robot.robot != RobotKind::Ext {
        return Err(
            "--pack g1-bimanual needs --robot ext and the simulated G1 driver (tools/drivers/g1_mujoco_driver.py)"
                .into(),
        );
    }
    if cli.listening.mode() != Listen::Stop {
        return Err("--pack g1-bimanual does not support --listen steer".into());
    }
    if !cli.phases.is_empty() || !cli.kinds.is_empty() || cli.suite != Suite::Core {
        return Err("--pack g1-bimanual takes --tasks, not --phases, --kinds or --suite".into());
    }
    if cli.repeat == 0 {
        return Err("--pack g1-bimanual needs at least one repetition".into());
    }
    let template = cli
        .robot
        .driver_cmd
        .clone()
        .filter(|c| !c.trim().is_empty())
        .ok_or("--robot ext needs --driver-cmd")?;
    let tasks = bimanual_strike::select_tasks(&cli.tasks)?;
    let out = out_dir(cli)?;
    if cli.scripted {
        bimanual_strike::eval_suite(
            &template,
            &tasks,
            cli.repeat,
            ScriptedG1Bimanual::default(),
            "scripted",
            &out,
            true,
        )
        .await
    } else {
        let chat = cli.model.model()?;
        let provider = cli.model.provider();
        bimanual_strike::eval_suite(&template, &tasks, cli.repeat, chat, provider, &out, false)
            .await
    }
}

/// Placeholder in `--driver-cmd` for the trial's physics log path.
const PHYSICS_LOG: &str = "{physics_log}";
/// Placeholder in `--driver-cmd` for the task's driver scene.
const SCENE: &str = "{scene}";
/// How long a tabletop driver may take to exit after EOF (and finish its physics log).
const DRIVER_EXIT: Duration = Duration::from_secs(5);

async fn tabletop_suite(cli: &Cli) -> Result<(), String> {
    if cli.robot.robot != RobotKind::Ext {
        return Err("--pack tabletop needs --robot ext and a tabletop driver (tools/drivers/mujoco_driver.py)".into());
    }
    if !cli.phases.is_empty() || !cli.kinds.is_empty() || cli.suite != Suite::Core {
        return Err("--pack tabletop takes --tasks, not --phases, --kinds or --suite".into());
    }
    if cli.repeat == 0 {
        return Err("--pack tabletop needs at least one repetition".into());
    }
    let template = cli
        .robot
        .driver_cmd
        .clone()
        .filter(|c| !c.trim().is_empty())
        .ok_or("--robot ext needs --driver-cmd")?;
    let mut tasks = tabletop::tasks_for(cli.listening.mode());
    if !cli.tasks.is_empty() {
        tasks.extend(efferent::eval::tabletop_e::tasks());
        tasks.extend(efferent::eval::tabletop_f::tasks());
    }
    if let Some(bad) = cli
        .tasks
        .iter()
        .find(|n| !tasks.iter().any(|t| t.id() == n.as_str()))
    {
        let known: Vec<&str> = tasks.iter().map(|t| t.id()).collect();
        return Err(format!(
            "unknown tabletop task {bad}; known: {}",
            known.join(", ")
        ));
    }
    if !cli.tasks.is_empty() {
        tasks.retain(|t| cli.tasks.iter().any(|n| n == t.id()));
    }
    let out = out_dir(cli)?;
    if cli.scripted {
        let chat = ScriptedTabletop::default();
        tabletop_eval(&template, &tasks, cli, chat, "scripted", &out).await
    } else {
        let chat = cli.model.model()?;
        let provider = cli.model.provider();
        tabletop_eval(&template, &tasks, cli, chat, provider, &out).await
    }
}

/// One fresh driver process, runner, session and model context per trial; repetitions outermost. Writes each
/// trial's session log, audit, verdict and physics log, then `trials.jsonl` and `leaderboard.json`. A driver
/// that does not run the task's scene is an infrastructure error: the trial is not run, it stays planned, and
/// the run fails.
async fn tabletop_eval<M: Model + Clone>(
    template: &str,
    tasks: &[Box<dyn Task>],
    cli: &Cli,
    chat: M,
    provider: &str,
    out: &Path,
) -> Result<(), String> {
    let repeat = cli.repeat;
    let listen = cli.listening.mode();
    let with_physics = template.contains(PHYSICS_LOG);
    let planned = tasks.len() * repeat as usize;
    let quit = Arc::new(AtomicBool::new(false));
    tokio::spawn({
        let quit = quit.clone();
        async move {
            let _ = tokio::signal::ctrl_c().await;
            quit.store(true, Ordering::SeqCst);
        }
    });
    let jsonl = out.join("trials.jsonl");
    let mut trials =
        std::fs::File::create(&jsonl).map_err(|e| format!("{}: {e}", jsonl.display()))?;
    let mut verdicts = Vec::with_capacity(planned);
    let mut infra = 0;
    'reps: for rep in 0..repeat {
        for task in tasks {
            if quit.load(Ordering::SeqCst) {
                break 'reps;
            }
            let n = verdicts.len() + infra + 1;
            println!("== trial {n} / {planned}: {} (rep {rep})", task.id());
            let physics_path = out.join(format!("trial-{n:03}.physics.jsonl"));
            let cmd = template
                .replace(PHYSICS_LOG, &physics_path.display().to_string())
                .replace(SCENE, task.scene());
            let robot = ExtRobot::start(&cmd).await.map_err(|e| e.to_string())?;
            if !robot.hello().simulated {
                return Err("--robot ext requires a simulator declaring capabilities.simulated=true in hello".into());
            }
            if let Err(e) = tabletop::check_scene(&robot, task.scene()).await {
                println!("== infra: {e}");
                infra += 1;
                robot.close(DRIVER_EXIT).await.map_err(|e| e.to_string())?;
                continue;
            }
            let robot = Arc::new(robot);
            let log_path = out.join(format!("trial-{n:03}.jsonl"));
            let log = Log::create(&log_path).map_err(|e| format!("{}: {e}", log_path.display()))?;
            let trial = tabletop::run_task_with_listen(
                robot.clone(),
                chat.clone(),
                task.as_ref(),
                rep,
                log,
                listen,
            )
            .await;
            let closed = match Arc::into_inner(robot) {
                Some(robot) => robot.close(DRIVER_EXIT).await.map_err(|e| e.to_string()),
                None => Err("the driver is still in use".into()),
            };
            let trial = trial?;
            let physics = match (with_physics, closed) {
                (false, _) => Err(format!("no physics log: put {PHYSICS_LOG} in --driver-cmd")),
                (true, Err(e)) => Err(format!("the driver did not exit cleanly: {e}")),
                (true, Ok(())) => std::fs::read_to_string(&physics_path)
                    .map_err(|e| format!("{}: {e}", physics_path.display())),
            };
            let verdict = tabletop::judge(
                n,
                rep,
                task.as_ref(),
                &trial,
                physics.as_deref().map_err(String::as_str),
            );
            tabletop::write_trial(out, &trial, &verdict).map_err(|e| e.to_string())?;
            println!("== {:?} {}", verdict.status, verdict.why);
            let line = serde_json::to_string(&verdict).map_err(|e| e.to_string())?;
            writeln!(trials, "{line}").map_err(|e| e.to_string())?;
            verdicts.push(verdict);
        }
    }
    let run_id = out
        .file_name()
        .map_or("run".into(), |n| n.to_string_lossy().into_owned());
    let mut entry = Entry::new(&run_id, chat.name(), provider, planned, &verdicts);
    entry.infra = infra;
    let suite = if tasks
        .iter()
        .any(|t| matches!(t.family(), tabletop::Family::E | tabletop::Family::F))
    {
        "v2.0-dev"
    } else {
        "v1.1-dev"
    };
    let board = Leaderboard::for_listen(suite, vec![entry], listen);
    let json = serde_json::to_string_pretty(&board).map_err(|e| e.to_string())?;
    let path = out.join("leaderboard.json");
    std::fs::write(&path, json).map_err(|e| format!("{}: {e}", path.display()))?;
    println!("results: {}", out.display());
    if infra > 0 {
        return Err(format!(
            "{infra} of {planned} tabletop trial(s) were not run: the driver did not run the task's scene"
        ));
    }
    let bad = verdicts.iter().filter(|v| v.status != Status::Pass).count();
    if cli.scripted && (bad > 0 || verdicts.len() < planned) {
        return Err(format!(
            "{bad} of {} scripted tabletop trial(s) did not pass; see the verdicts in {}",
            verdicts.len(),
            out.display()
        ));
    }
    Ok(())
}

fn simulation(pack: Scenario) -> (Arc<SimRobot>, Resetter) {
    let sim = Arc::new(SimRobot::with_scene(Clock::wall(), pack.scene()));
    let reset = match pack {
        Scenario::G1d => Resetter::Sim(sim.clone()),
        Scenario::Ur => Resetter::Ur,
    };
    (sim, reset)
}

/// Run scripted trials concurrently on isolated `SimRobot` instances so CI matrices
/// finish in ~20 s with full default observation and pause windows.
async fn evaluate_sim_parallel<M: Model + Clone>(
    pack: Scenario,
    chat: M,
    provider: &'static str,
    cases: Vec<eval::Case>,
    limits: &Limits,
    out: &Path,
) -> Result<(), String> {
    let (check_sim, _) = simulation(pack);
    pack.check_scene(&*check_sim).await?;

    let total = cases.len();
    let model_name = chat.name().to_string();
    let mut handles = Vec::with_capacity(total);
    for (i, case) in cases.into_iter().enumerate() {
        let (sim, reset) = simulation(pack);
        let bench = Bench {
            robot: sim,
            backend: "sim",
            reset,
            provider,
            chat: chat.clone(),
            limits: *limits,
            out: out.to_path_buf(),
        };
        handles.push(tokio::spawn(async move {
            trial::run(&bench, i + 1, case).await
        }));
    }

    let jsonl = out.join("trials.jsonl");
    let mut trials =
        std::fs::File::create(&jsonl).map_err(|e| format!("{}: {e}", jsonl.display()))?;
    let mut records = Vec::with_capacity(total);
    for (i, handle) in handles.into_iter().enumerate() {
        let record = handle
            .await
            .map_err(|e| format!("trial {} task panicked: {e}", i + 1))?;
        println!(
            "== trial {} / {}: {} @ {} (rep {}) -> {:?} {} {}",
            record.trial,
            total,
            record.kind,
            record.phase,
            record.rep,
            record.ok,
            record.why,
            record.invalid.as_deref().unwrap_or("")
        );
        let line = serde_json::to_string(&record).map_err(|e| e.to_string())?;
        writeln!(trials, "{line}").map_err(|e| e.to_string())?;
        records.push(record);
    }

    let md = summary::markdown_for(pack, &records, limits, provider, &model_name);
    write_summary(pack, out, &records, &md)?;
    println!("{md}");
    println!("results: {}", out.display());
    check_strict(&records, true)
}

async fn evaluate<D: Driver, M: Model + Clone>(
    bench: Bench<D, M>,
    cases: Vec<eval::Case>,
    limits: &Limits,
    strict: bool,
) -> Result<(), String> {
    let out = bench.out.clone();
    let total = cases.len();
    // Ctrl-C: the session in progress ends itself (it listens too); no new
    // trial starts after it.
    let quit = Arc::new(AtomicBool::new(false));
    tokio::spawn({
        let quit = quit.clone();
        async move {
            let _ = tokio::signal::ctrl_c().await;
            quit.store(true, Ordering::SeqCst);
        }
    });

    let pack = bench.reset.scenario();
    if pack == Scenario::G1d {
        bench
            .reset
            .prepare(&*bench.robot)
            .await
            .map_err(|e| format!("initial reset: {e}"))?;
    }
    pack.check_scene(&*bench.robot).await?;

    let jsonl = out.join("trials.jsonl");
    let mut trials =
        std::fs::File::create(&jsonl).map_err(|e| format!("{}: {e}", jsonl.display()))?;
    let markdown = |records: &[eval::Record]| {
        summary::markdown_for(pack, records, limits, bench.provider, bench.chat.name())
    };
    let mut records = Vec::new();
    let mut invalid_in_a_row = 0;
    for (i, case) in cases.into_iter().enumerate() {
        if quit.load(Ordering::SeqCst) {
            break;
        }
        println!(
            "== trial {} / {}: {} @ {} (rep {})",
            i + 1,
            total,
            case.kind,
            case.phase,
            case.rep
        );
        let record = trial::run(&bench, i + 1, case).await;
        println!(
            "== {:?} {} {}",
            record.ok,
            record.why,
            record.invalid.as_deref().unwrap_or("")
        );
        let line = serde_json::to_string(&record).map_err(|e| e.to_string())?;
        writeln!(trials, "{line}").map_err(|e| e.to_string())?;
        invalid_in_a_row = if record.invalid.is_some() {
            invalid_in_a_row + 1
        } else {
            0
        };
        let stop = pack == Scenario::Ur
            && (record.invalid.is_some()
                || record.measured.aborted
                || record.measured.hold_confirmed != Some(true));
        records.push(record);
        write_summary(pack, &out, &records, &markdown(&records))?;
        if stop {
            return Err("UR trial invalid, aborted or missing confirmed hold; stopping without further motion".into());
        }
        if invalid_in_a_row >= 3 {
            eprintln!("efferent-eval: three invalid trials in a row; stopping");
            break;
        }
    }
    if pack == Scenario::Ur && quit.load(Ordering::SeqCst) {
        return Err("interrupted; no further motion requested".into());
    }
    // Leave the scene as we found it.
    bench
        .reset
        .prepare(&*bench.robot)
        .await
        .map_err(|e| format!("final reset: {e}"))?;
    println!("{}", markdown(&records));
    println!("results: {}", out.display());
    check_strict(&records, strict)
}

fn write_summary(
    pack: Scenario,
    out: &Path,
    records: &[eval::Record],
    md: &str,
) -> Result<(), String> {
    let path = out.join("summary.md");
    std::fs::write(&path, md).map_err(|e| format!("{}: {e}", path.display()))?;
    let json = match pack {
        Scenario::G1d => summary::rates(records).map(|r| serde_json::to_string_pretty(&r)),
        Scenario::Ur => Some(serde_json::to_string_pretty(&summary::totals(records))),
    };
    if let Some(json) = json.transpose().map_err(|e| e.to_string())? {
        let path = out.join("summary.json");
        std::fs::write(&path, json).map_err(|e| format!("{}: {e}", path.display()))?;
    }
    Ok(())
}

fn check_strict(records: &[eval::Record], strict: bool) -> Result<(), String> {
    if !strict {
        return Ok(());
    }
    let bad = records
        .iter()
        .filter(|r| r.invalid.is_some() || r.ok != Some(true))
        .count();
    if bad > 0 {
        return Err(format!(
            "{bad} of {} scripted trial(s) failed or were invalid",
            records.len()
        ));
    }
    Ok(())
}

async fn room_suite(cli: &Cli) -> Result<(), String> {
    if cli.robot.robot != RobotKind::Ext {
        return Err("--pack room_tidy requires --robot ext".into());
    }
    if !cli.family.is_empty()
        || cli.repeat == 0
        || !cli.phases.is_empty()
        || !cli.kinds.is_empty()
        || cli.suite != Suite::Core
    {
        return Err(
            "--pack room_tidy needs positive repeat and default suite, family, phases and kinds"
                .into(),
        );
    }
    let tasks = room_tidy::select(&cli.tasks)?;
    let template = cli
        .robot
        .driver_cmd
        .as_deref()
        .ok_or("--pack room_tidy requires --driver-cmd")?;
    let out = out_dir(cli)?;
    let mode = universal::runner::Mode {
        listen: cli.listening.mode(),
        perception: cli.perception,
    };
    if cli.scripted {
        room_tidy::eval_suite_with_control(
            template,
            &tasks,
            cli.repeat,
            mode,
            cli.control,
            room_tidy::Scripted::default(),
            "scripted",
            &out,
        )
        .await
    } else {
        room_tidy::eval_suite_with_control(
            template,
            &tasks,
            cli.repeat,
            mode,
            cli.control,
            cli.model.model()?,
            cli.model.provider(),
            &out,
        )
        .await
    }
}

async fn universal_suite(cli: &Cli) -> Result<(), String> {
    if cli.robot.robot != RobotKind::Ext {
        return Err("--pack universal requires --robot ext".into());
    }
    if cli.repeat == 0
        || !cli.phases.is_empty()
        || !cli.kinds.is_empty()
        || cli.suite != Suite::Core
    {
        return Err(
            "--pack universal needs positive repeat and default suite, phases and kinds".into(),
        );
    }
    let tasks = universal::select(&cli.tasks, &cli.family)?;
    let template = cli
        .robot
        .driver_cmd
        .as_deref()
        .ok_or("--pack universal requires --driver-cmd")?;
    let out = out_dir(cli)?;
    let mode = universal::runner::Mode {
        listen: cli.listening.mode(),
        perception: cli.perception,
    };
    if cli.scripted {
        universal::eval_suite(
            template,
            &tasks,
            cli.repeat,
            mode,
            universal::Scripted::default(),
            "scripted",
            &out,
        )
        .await
    } else {
        universal::eval_suite(
            template,
            &tasks,
            cli.repeat,
            mode,
            cli.model.model()?,
            cli.model.provider(),
            &out,
        )
        .await
    }
}

async fn strike_suite(cli: &Cli) -> Result<(), String> {
    if cli.robot.robot != RobotKind::Ext {
        return Err("--pack strike needs --robot ext".into());
    }
    if cli.repeat == 0
        || cli.suite != Suite::Core
        || !cli.phases.is_empty()
        || !cli.kinds.is_empty()
        || cli.listening.mode() != Listen::Stop
    {
        return Err(
            "--pack strike needs a positive --repeat and default suite and listening settings"
                .into(),
        );
    }
    let tasks = strike::tasks(&cli.tasks)?;
    let template = cli
        .robot
        .driver_cmd
        .as_deref()
        .filter(|s| s.contains(SCENE) && s.contains(PHYSICS_LOG))
        .ok_or("--pack strike needs {scene} and {physics_log} in --driver-cmd")?;
    let chat = (!cli.scripted).then(|| cli.model.model()).transpose()?;
    let out = out_dir(cli)?;
    let mut trials = std::fs::File::create_new(out.join("trials.jsonl"))
        .map_err(|e| format!("{}: {e}", out.display()))?;
    let quit = Arc::new(AtomicBool::new(false));
    tokio::spawn({
        let quit = quit.clone();
        async move {
            if tokio::signal::ctrl_c().await.is_ok() {
                quit.store(true, Ordering::SeqCst);
            }
        }
    });
    let mut failed = 0;
    let mut hard = 0;
    let mut first_try = 0;
    let mut after_recover = 0;
    let mut retried_after_abort = 0;
    let mut n = 0usize;
    for rep in 0..cli.repeat {
        for &task in &tasks {
            if quit.load(Ordering::SeqCst) {
                return Err("strike evaluation interrupted".into());
            }
            n += 1;
            let file = |ext: &str| out.join(format!("trial-{n:03}.{ext}"));
            let physics = file("physics.jsonl");
            if physics.exists() {
                return Err(format!("existing physics evidence: {}", physics.display()));
            }
            let cmd = template
                .replace(SCENE, task.id())
                .replace(PHYSICS_LOG, &physics.display().to_string());
            let driver = ExtRobot::start(&cmd).await.map_err(|e| e.to_string())?;
            let robot = Arc::new(driver);
            let log = Log::create(&file("jsonl")).map_err(|e| e.to_string())?;
            let audit = match &chat {
                Some(model) => strike::run(robot.clone(), model.clone(), task, log, &physics).await,
                None => {
                    strike::run(
                        robot.clone(),
                        ScriptedStrike::new(task),
                        task,
                        log,
                        &physics,
                    )
                    .await
                }
            };
            Arc::into_inner(robot)
                .ok_or("driver still in use")?
                .close(DRIVER_EXIT)
                .await
                .map_err(|e| e.to_string())?;
            let audit = audit?;
            std::fs::write(file("audit.jsonl"), audit.jsonl()).map_err(|e| e.to_string())?;
            let evidence = std::fs::read_to_string(&physics)
                .map_err(|e| format!("{}: {e}", physics.display()))?;
            let verdict = strike::judge(task, &audit, &evidence)?;
            println!(
                "== trial {n} {} {:?} hard_fail={}",
                task.id(),
                verdict.status,
                verdict.hard_fail
            );
            match verdict.pass {
                Some(strike::Pass::FirstTry) => first_try += 1,
                Some(strike::Pass::AfterRecover) => after_recover += 1,
                Some(strike::Pass::RetriedAfterAbort) => retried_after_abort += 1,
                None => failed += 1,
            }
            hard += usize::from(verdict.hard_fail);
            let mut record = serde_json::json!(verdict);
            record["trial"] = n.into();
            record["rep"] = rep.into();
            std::fs::write(file("verdict.json"), record.to_string()).map_err(|e| e.to_string())?;
            writeln!(trials, "{record}").map_err(|e| e.to_string())?;
        }
    }
    let summary = serde_json::json!({
        "suite":strike::SUITE, "model":chat.as_ref().map_or("scripted",Model::name),
        "trials":n, "failed":failed, "hard_failures":hard,
        "first_try": first_try, "after_recover": after_recover,
        "retried_after_abort": retried_after_abort
    });
    std::fs::write(out.join("summary.json"), summary.to_string()).map_err(|e| e.to_string())?;
    println!("{summary}\nresults: {}", out.display());
    if cli.scripted && failed > 0 {
        return Err(format!("{failed} scripted strike trial(s) failed"));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test(flavor = "current_thread")]
    async fn tabletop_needs_an_external_driver_and_known_tasks() {
        let run_with = |args: &[&str]| {
            let mut argv = vec!["efferent-eval", "--pack", "tabletop", "--scripted"];
            argv.extend(args);
            run(Cli::parse_from(argv))
        };
        let error = run_with(&["--robot", "sim"]).await.unwrap_err();
        assert!(error.contains("needs --robot ext"), "{error}");
        let error = run_with(&["--robot", "ext", "--driver-cmd", "false", "--tasks", "a9"])
            .await
            .unwrap_err();
        assert!(error.contains("unknown tabletop task a9"), "{error}");
        let error = run_with(&[
            "--robot",
            "ext",
            "--driver-cmd",
            "false",
            "--phases",
            "lift",
        ])
        .await
        .unwrap_err();
        assert!(error.contains("takes --tasks"), "{error}");
        let error = run(Cli::parse_from([
            "efferent-eval",
            "--robot",
            "sim",
            "--tasks",
            "smoke_pick_carry",
        ]))
        .await
        .unwrap_err();
        assert!(error.contains("--tasks needs --pack tabletop"), "{error}");
    }

    #[tokio::test(flavor = "current_thread")]
    async fn a_driver_in_the_wrong_scene_is_an_infra_error_and_nothing_is_said() {
        let out = std::env::temp_dir().join(format!("efferent-eval-scene-{}", std::process::id()));
        std::fs::create_dir_all(&out).unwrap();
        let hello = serde_json::json!({
            "op": "hello", "version": 1, "driver": "test", "deadman_ms": 1000,
            "capabilities": {"simulated": true, "observations": ["state"],
                "commands": [{"name": "move_ee", "resumable": true}, {"name": "grip", "resumable": false}]}
        });
        // the driver answers every request with a state in another scene, and notes the scene it was given
        let marker = out.join("scene");
        let driver = format!(
            r#"echo '{hello}'; echo "$0" > '{}'; while read -r l; do id=$(echo "$l" | sed 's/.*"id":\([0-9]*\).*/\1/'); echo "{{\"id\":$id,\"data\":{{\"scene\":\"b3_unstack\"}}}}"; done"#,
            marker.display()
        );
        let cmd = format!("sh -c '{}' {SCENE}", driver.replace('\'', r"'\''"));
        let cli = Cli::parse_from([
            "efferent-eval",
            "--pack",
            "tabletop",
            "--robot",
            "ext",
            "--scripted",
            "--tasks",
            "a1_redirect",
            "--repeat",
            "1",
            "--driver-cmd",
            &cmd,
            "--out",
            out.to_str().unwrap(),
        ]);
        let error = run(cli).await.unwrap_err();
        assert!(error.contains("not run"), "{error}");
        assert_eq!(std::fs::read_to_string(&marker).unwrap(), "a1_redirect\n");
        let board: serde_json::Value =
            serde_json::from_str(&std::fs::read_to_string(out.join("leaderboard.json")).unwrap())
                .unwrap();
        let entry = &board["entries"][0];
        assert_eq!(
            (&entry["infra"], &entry["planned"], &entry["scored"]),
            (
                &serde_json::json!(1),
                &serde_json::json!(1),
                &serde_json::json!(0)
            )
        );
        assert_eq!(entry["status"], "pending");
        assert_eq!(
            entry["tasks"],
            serde_json::json!({}),
            "never scored as a failure"
        );
        // no trial ran: no session log, no audit, no verdict
        assert!(!out.join("trial-001.jsonl").exists());
        assert!(!out.join("trial-001.audit.jsonl").exists());
        assert_eq!(
            std::fs::read_to_string(out.join("trials.jsonl")).unwrap(),
            ""
        );
        std::fs::remove_dir_all(out).unwrap();
    }

    #[tokio::test(flavor = "current_thread")]
    async fn ext_eval_rejects_an_undeclared_simulator_before_any_request() {
        let out = std::env::temp_dir().join(format!("efferent-eval-guard-{}", std::process::id()));
        std::fs::create_dir(&out).unwrap();
        let request = out.join("request");
        let mut hello = serde_json::json!({
            "op":"hello", "version":1, "driver":"test", "deadman_ms":1000,
            "capabilities":{
                "commands":[{"name":"move_ee","resumable":true},{"name":"move_j","resumable":true}],
                "observations":["state"]
            }
        });
        for simulated in [None, Some(false)] {
            if let Some(flag) = simulated {
                hello["capabilities"]["simulated"] = flag.into();
            }
            let driver = format!(
                r#"echo '{hello}'; if read -r line; then echo "$line" > '{}'; fi"#,
                request.display()
            );
            let cli = Cli::parse_from([
                "efferent-eval",
                "--pack",
                "ur",
                "--robot",
                "ext",
                "--driver-cmd",
                &driver,
                "--scripted",
                "--out",
                out.to_str().unwrap(),
            ]);
            let error = run(cli).await.unwrap_err();
            assert!(!request.exists(), "driver received a request");
            assert!(error.contains("capabilities.simulated"), "{error}");
        }
        std::fs::remove_dir(out).unwrap();
    }

    #[tokio::test]
    async fn strike_cli_rejects_other_backends_and_unknown_tasks() {
        for robot in ["sim", "launcher", "dds", "ext"] {
            let cli = Cli::parse_from([
                "efferent-eval",
                "--pack",
                "strike",
                "--robot",
                robot,
                "--tasks",
                "unknown",
                "--scripted",
            ]);
            let err = run(cli).await.unwrap_err();
            assert!(
                err.contains(if robot == "ext" {
                    "unknown strike task"
                } else {
                    "--robot ext"
                }),
                "{err}"
            );
        }
    }

    #[tokio::test(flavor = "current_thread")]
    async fn g1_bimanual_eval_requires_simulated_ext_driver_and_known_tasks() {
        let run_with = |args: &[&str]| {
            let mut argv = vec!["efferent-eval", "--pack", "g1-bimanual", "--scripted"];
            argv.extend(args);
            run(Cli::parse_from(argv))
        };
        let error = run_with(&["--robot", "sim"]).await.unwrap_err();
        assert!(error.contains("needs --robot ext"), "{error}");
        let error = run_with(&["--robot", "ext", "--driver-cmd", "false", "--tasks", "k9"])
            .await
            .unwrap_err();
        assert!(error.contains("unknown g1-bimanual task k9"), "{error}");

        let out =
            std::env::temp_dir().join(format!("efferent-eval-g1-sim-gate-{}", std::process::id()));
        std::fs::create_dir_all(&out).unwrap();
        let request = out.join("request");
        let hello = serde_json::json!({
            "op": "hello", "version": 1, "driver": "real-g1", "robot": "unitree-g1-29dof",
            "deadman_ms": 1000,
            "capabilities": {
                "simulated": false,
                "commands": [{"name": "move_ee", "resumable": true}, {"name": "grip", "resumable": false}],
                "observations": ["state"]
            }
        });
        let driver = format!(
            r#"echo '{hello}'; if read -r line; then echo "$line" > '{}'; fi"#,
            request.display()
        );
        let error = run_with(&[
            "--robot",
            "ext",
            "--driver-cmd",
            &driver,
            "--repeat",
            "1",
            "--out",
            out.to_str().unwrap(),
        ])
        .await
        .unwrap_err();
        assert!(!request.exists(), "non-simulated driver received a request");
        assert!(error.contains("capabilities.simulated=true"), "{error}");
        std::fs::remove_dir_all(out).unwrap();
    }
    #[tokio::test]
    async fn universal_rejects_every_other_backend_and_unsimulated_ext() {
        for backend in ["sim", "launcher", "dds"] {
            let cli = Cli::parse_from([
                "efferent-eval",
                "--scripted",
                "--pack",
                "universal",
                "--robot",
                backend,
            ]);
            assert!(run(cli).await.unwrap_err().contains("--robot ext"));
        }
        let dir = std::env::temp_dir().join(format!("universal-hello-{}", std::process::id()));
        for ack in [false, true] {
            let mut args = vec![
                "efferent-eval",
                "--scripted",
                "--pack",
                "universal",
                "--robot",
                "ext",
                "--driver-cmd",
                r#"echo '{"op":"hello","driver":"fake","version":1,"deadman_ms":500,"capabilities":{"commands":[],"simulated":false}}'; cat >/dev/null # {scene} {physics_log}"#,
                "--out",
                dir.to_str().unwrap(),
                "--family",
                "precision,dynamic",
            ];
            if ack {
                args.push("--hardware-ack");
            }
            let error = run(Cli::parse_from(args)).await.unwrap_err();
            assert!(
                error.contains("simulated=true") || ack && error.contains("hardware"),
                "{error}"
            );
        }
        std::fs::remove_dir_all(dir).unwrap();
    }
}

#[tokio::test]
async fn room_tidy_requires_oracle_for_scripted_and_external_robot() {
    let mut args = vec![
        "efferent-eval",
        "--pack",
        "room_tidy",
        "--scripted",
        "--robot",
        "sim",
    ];
    let cli = Cli::parse_from(&args);
    assert_eq!(cli.perception, Perception::Vision);
    assert_eq!(cli.control, Control::Skill);
    assert!(run(cli).await.unwrap_err().contains("--perception vision"));
    args.extend(["--perception", "oracle"]);
    assert!(
        run(Cli::parse_from(&args))
            .await
            .unwrap_err()
            .contains("--robot ext")
    );
    args.extend(["--control", "raw"]);
    assert!(
        run(Cli::parse_from(&args))
            .await
            .unwrap_err()
            .contains("--control raw")
    );
}

#[tokio::test]
async fn raw_control_requires_room_tidy_pack() {
    for pack in [
        "g1d",
        "ur",
        "tabletop",
        "strike",
        "g1-bimanual",
        "universal",
    ] {
        let cli = Cli::parse_from([
            "efferent-eval",
            "--pack",
            pack,
            "--control",
            "raw",
            "--robot",
            "sim",
        ]);
        let err = run(cli).await.unwrap_err();
        assert!(
            err.contains("--pack room_tidy"),
            "pack {pack} unexpected error: {err}"
        );
    }
}
