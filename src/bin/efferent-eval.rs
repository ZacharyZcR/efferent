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
use efferent::eval::{self, Kind, Limits, Scenario, ScriptedModel, Suite, fault, summary};
use efferent::model::Model;
use efferent::robot::IsaacLauncher;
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
    /// Evaluation scenario. UR supports sim and ext (URSim only).
    #[arg(long, value_enum, default_value_t = Scenario::G1d)]
    pack: Scenario,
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
    if cli.suite == Suite::Fault {
        return fault_suite(&cli).await;
    }
    let cases = cli
        .pack
        .cases(cli.suite, &cli.phases, &cli.kinds, cli.repeat)?;
    if cli.pack == Scenario::Ur && !matches!(cli.robot.robot, RobotKind::Ext | RobotKind::Sim) {
        return Err("--pack ur needs --robot sim or --robot ext".into());
    }
    let defaults = cli.pack.limits();
    let limits = Limits {
        still_mm: cli.still_mm.unwrap_or(defaults.still_mm),
        observe_s: cli.observe_s.unwrap_or(defaults.observe_s),
        pause_s: cli.pause_s.unwrap_or(defaults.pause_s),
        ..defaults
    };
    if cli.pack == Scenario::Ur && cli.repeat == 0 {
        return Err("--pack ur needs at least one repetition".into());
    }
    if cli.pack == Scenario::Ur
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
            ScriptedModel::new(cli.pack),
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
    let defaults = cli.pack.limits();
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
        let chat = ScriptedModel::with_faults(cli.pack);
        fault_eval(cli.pack, chat, "scripted", cases, limits, &out, true).await
    } else {
        let chat = cli.model.model()?;
        fault_eval(
            cli.pack,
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
            evaluate_sim_parallel(cli.pack, chat, provider, cases, &limits, out).await
        }
        RobotKind::Sim => {
            let (sim, reset) = simulation(cli.pack);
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
        RobotKind::Ext if cli.pack == Scenario::Ur => {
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

#[cfg(test)]
mod tests {
    use super::*;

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
}
