//! Interrupt evaluation: runs the matrix against a simulator and writes
//! `trials.jsonl` and `summary.md`. See docs/eval.md.

use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{SystemTime, UNIX_EPOCH};

use clap::Parser;

use efferent::cli::{ModelArgs, RobotArgs, RobotKind};
use efferent::driver::Driver;
#[cfg(feature = "dds")]
use efferent::eval::reset;
use efferent::eval::reset::SceneReset;
use efferent::eval::trial::{self, Bench, Resetter};
use efferent::eval::{self, Kind, Limits, ScriptedModel, Suite, summary};
use efferent::model::Model;
use efferent::pack::g1d_supermarket::eval as pack_eval;
use efferent::robot::IsaacLauncher;
use efferent::sim::SimRobot;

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
    /// Pick phases to interrupt in.
    #[arg(
        long,
        value_delimiter = ',',
        default_value = "pregrasp,approach,grasp,lift"
    )]
    phases: Vec<String>,
    /// Utterance suite. Extended includes core, bilingual variants and negative controls.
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
    #[arg(long, default_value_t = Limits::default().still_mm)]
    still_mm: f64,
    /// Stillness window [s].
    #[arg(long, default_value_t = Limits::default().observe_s)]
    observe_s: f64,
    /// Time before the follow-up in resume and paused trials [s].
    #[arg(long, default_value_t = Limits::default().pause_s)]
    pause_s: f64,
    /// Use the deterministic scripted model (for CI/runtime tests only; does not evaluate a real model).
    #[arg(long)]
    scripted: bool,
    #[command(flatten)]
    model: ModelArgs,
    #[command(flatten)]
    robot: RobotArgs,
}

#[tokio::main(flavor = "current_thread")]
async fn main() {
    if let Err(e) = run(Cli::parse()).await {
        eprintln!("efferent-eval: {e}");
        std::process::exit(1);
    }
}

async fn run(cli: Cli) -> Result<(), String> {
    // Trials run without motion approval, which hardware mode refuses.
    cli.robot.hardware(false)?;
    let phases = cli
        .phases
        .iter()
        .map(|p| eval::phase(p))
        .collect::<Result<Vec<_>, _>>()?;
    let limits = Limits {
        still_mm: cli.still_mm,
        observe_s: cli.observe_s,
        pause_s: cli.pause_s,
        ..Limits::default()
    };
    let allowed = cli.suite.kinds();
    let kinds = if cli.kinds.is_empty() {
        &allowed
    } else {
        &cli.kinds
    };
    if let Some(kind) = kinds.iter().find(|k| !allowed.contains(k)) {
        return Err(format!("{kind} is not in the {:?} suite", cli.suite));
    }
    let cases = cli.suite.matrix(&phases, kinds, cli.repeat);
    let out = cli.out.clone().unwrap_or_else(|| {
        let now = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0, |d| d.as_secs());
        PathBuf::from("runs").join(format!("eval-{now}"))
    });
    std::fs::create_dir_all(&out).map_err(|e| format!("{}: {e}", out.display()))?;

    if cli.scripted {
        dispatch(
            &cli,
            ScriptedModel::default(),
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
            evaluate_sim_parallel(chat, provider, cases, &limits, out, strict).await
        }
        RobotKind::Sim => {
            let sim = Arc::new(SimRobot::supermarket());
            let bench = Bench {
                robot: sim.clone(),
                backend: cli.robot.name(),
                reset: Resetter::Sim(sim),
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
        RobotKind::Ext => Err("efferent-eval does not support scene reset on --robot ext".into()),
    }
}

/// Run scripted trials concurrently on isolated `SimRobot` instances so CI matrices
/// finish in ~20 s with full default observation and pause windows.
async fn evaluate_sim_parallel<M: Model + Clone>(
    chat: M,
    provider: &'static str,
    cases: Vec<eval::Case>,
    limits: &Limits,
    out: &Path,
    strict: bool,
) -> Result<(), String> {
    let check_sim = SimRobot::supermarket();
    pack_eval::check_scene(&check_sim)
        .await
        .map_err(|e| format!("scene check: {e}"))?;

    let total = cases.len();
    let model_name = chat.name().to_string();
    let mut handles = Vec::with_capacity(total);
    for (i, case) in cases.into_iter().enumerate() {
        let sim = Arc::new(SimRobot::supermarket());
        let bench = Bench {
            robot: sim.clone(),
            backend: "sim",
            reset: Resetter::Sim(sim),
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

    let md = summary::markdown(&records, limits, provider, &model_name);
    write_summary(out, &records, &md)?;
    println!("{md}");
    println!("results: {}", out.display());
    check_strict(&records, strict)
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

    // The scene must be the demo's: robot at the produce counter, both
    // fruits plannable. Fail before the first trial, not in every trial.
    bench
        .reset
        .prepare(&*bench.robot)
        .await
        .map_err(|e| format!("initial reset: {e}"))?;
    pack_eval::check_scene(&*bench.robot)
        .await
        .map_err(|e| format!("scene check: {e} (is the robot at the produce counter?)"))?;

    let jsonl = out.join("trials.jsonl");
    let mut trials =
        std::fs::File::create(&jsonl).map_err(|e| format!("{}: {e}", jsonl.display()))?;
    let markdown = |records: &[eval::Record]| {
        summary::markdown(records, limits, bench.provider, bench.chat.name())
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
        records.push(record);
        write_summary(&out, &records, &markdown(&records))?;
        if invalid_in_a_row >= 3 {
            eprintln!("efferent-eval: three invalid trials in a row; stopping");
            break;
        }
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

fn write_summary(out: &Path, records: &[eval::Record], md: &str) -> Result<(), String> {
    let path = out.join("summary.md");
    std::fs::write(&path, md).map_err(|e| format!("{}: {e}", path.display()))?;
    if let Some(rates) = summary::rates(records) {
        let path = out.join("summary.json");
        let json = serde_json::to_string_pretty(&rates).map_err(|e| e.to_string())?;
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
