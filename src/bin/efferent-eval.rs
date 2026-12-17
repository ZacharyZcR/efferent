//! Interrupt evaluation: runs the matrix against a simulator and writes
//! `trials.jsonl` and `summary.md`. See docs/eval.md.

use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{SystemTime, UNIX_EPOCH};

use clap::Parser;

use efferent::cli::{ModelArgs, RobotArgs, RobotKind};
use efferent::eval::reset::{self, SceneReset};
use efferent::eval::trial::{self, Bench};
use efferent::eval::{self, Kind, Limits, summary};
use efferent::model::{Chat, Model};
use efferent::pack::g1d_supermarket::eval as pack_eval;
use efferent::robot::{IsaacLauncher, Robot};

/// How long the launcher still counts a silent rt/lowcmd writer as active.
#[cfg(feature = "dds")]
const LAUNCHER_WRITER_WINDOW: std::time::Duration = std::time::Duration::from_secs(2);

#[derive(Parser)]
#[command(version, about = "Reproducible interrupt evaluation in simulation")]
struct Cli {
    /// The simulator launcher, on this machine (forward a remote one with ssh -L).
    #[arg(long)]
    launcher: String,
    /// Pick phases to interrupt in.
    #[arg(
        long,
        value_delimiter = ',',
        default_value = "pregrasp,approach,grasp,lift"
    )]
    phases: Vec<String>,
    /// Interrupt kinds.
    #[arg(
        long,
        value_delimiter = ',',
        default_value = "stop,cancel,redirect,resume"
    )]
    kinds: Vec<Kind>,
    /// Trials per cell.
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
    /// Pause between "wait" and "go on" in resume trials [s].
    #[arg(long, default_value_t = Limits::default().pause_s)]
    pause_s: f64,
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
    let cases = eval::matrix(&phases, &cli.kinds, cli.repeat);
    let chat = cli.model.chat()?;
    let out = cli.out.clone().unwrap_or_else(|| {
        let now = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0, |d| d.as_secs());
        PathBuf::from("runs").join(format!("eval-{now}"))
    });
    std::fs::create_dir_all(&out).map_err(|e| format!("{}: {e}", out.display()))?;
    let launcher = || IsaacLauncher::new(&cli.launcher).map_err(|e| e.to_string());
    match cli.robot.robot {
        RobotKind::Launcher => {
            evaluate(
                bench(&cli, chat, Arc::new(launcher()?), limits, &out)?,
                cases,
                &limits,
            )
            .await
        }
        #[cfg(feature = "dds")]
        RobotKind::Dds => {
            // The DDS driver takes the arms from the launcher (release_arms) and keeps them for the whole
            // run, homing them between trials itself. Afterwards it must stop commanding before the launcher
            // moves them home again and holds them, as it did before the run.
            let dds = Arc::new(
                cli.robot
                    .open_dds(&cli.launcher, &out.join("dds.jsonl"))
                    .await?,
            );
            let done = evaluate(
                bench(&cli, chat, dds.clone(), limits, &out)?,
                cases,
                &limits,
            )
            .await;
            let Some(dds) = Arc::into_inner(dds) else {
                return Err("the DDS driver is still in use; the arms were not handed back".into());
            };
            drop(dds);
            // The launcher counts a command writer as another program's until it has been silent for 2 s
            // (its WRITER_WINDOW), and refuses to move the arms while one is.
            tokio::time::sleep(LAUNCHER_WRITER_WINDOW + std::time::Duration::from_secs(1)).await;
            let back = reset::hand_back(
                &launcher()?,
                &SceneReset::new(&cli.launcher).map_err(|e| e.to_string())?,
            )
            .await;
            done?;
            back.map_err(|e| format!("handing the arms back to the launcher: {e}"))
        }
        #[cfg(not(feature = "dds"))]
        RobotKind::Dds => Err("--robot dds needs a build with --features dds".into()),
        RobotKind::Sim => Err("efferent-eval with --robot sim is not wired yet".into()),
    }
}

fn bench<R>(
    cli: &Cli,
    chat: Chat,
    robot: Arc<R>,
    limits: Limits,
    out: &Path,
) -> Result<Bench<R>, String> {
    Ok(Bench {
        robot,
        backend: cli.robot.name(),
        reset: SceneReset::new(&cli.launcher).map_err(|e| e.to_string())?,
        provider: cli.model.provider(),
        chat,
        limits,
        out: out.to_path_buf(),
    })
}

async fn evaluate<R: Robot>(
    bench: Bench<R>,
    cases: Vec<eval::Case>,
    limits: &Limits,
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
    reset::prepare(&*bench.robot, &bench.reset)
        .await
        .map_err(|e| format!("initial reset: {e}"))?;
    pack_eval::check_scene(&*bench.robot)
        .await
        .map_err(|e| format!("scene check: {e} (is the robot at the produce counter?)"))?;

    let jsonl = out.join("trials.jsonl");
    let mut trials =
        std::fs::File::create(&jsonl).map_err(|e| format!("{}: {e}", jsonl.display()))?;
    let path = out.join("summary.md");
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
        std::fs::write(&path, markdown(&records))
            .map_err(|e| format!("{}: {e}", path.display()))?;
        if invalid_in_a_row >= 3 {
            eprintln!("efferent-eval: three invalid trials in a row; stopping");
            break;
        }
    }
    // Leave the scene as we found it.
    reset::prepare(&*bench.robot, &bench.reset)
        .await
        .map_err(|e| format!("final reset: {e}"))?;
    println!("{}", markdown(&records));
    println!("results: {}", out.display());
    Ok(())
}
