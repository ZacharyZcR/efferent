use std::path::PathBuf;
use std::sync::Arc;
use std::time::{SystemTime, UNIX_EPOCH};

use clap::{Parser, Subcommand};
use tokio::sync::mpsc;

use efferent::approval::Approver;
use efferent::log::Log;
use efferent::model::{self, Chat, Key};
use efferent::robot::IsaacLauncher;
use efferent::runner::Runner;
use efferent::session::{self, Ctx, ScriptStep, Session};

#[derive(Parser)]
#[command(
    version,
    about = "A runtime between AI models and robots where every motion can be interrupted"
)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand)]
enum Command {
    /// Talk to the robot: one line on stdin per utterance, or a script.
    Run {
        /// Utterances from a JSON script instead of stdin.
        #[arg(long)]
        script: Option<PathBuf>,
        /// Start motions without asking. Only when you watch the robot.
        #[arg(long)]
        no_approval: bool,
        /// The simulator launcher, on this machine (forward a remote one with ssh -L).
        #[arg(long, default_value = "http://127.0.0.1:8090")]
        launcher: String,
    },
}

#[tokio::main(flavor = "current_thread")]
async fn main() {
    let Command::Run {
        script,
        no_approval,
        launcher,
    } = Cli::parse().command;
    if let Err(e) = run(script, no_approval, &launcher).await {
        eprintln!("efferent: {e}");
        std::process::exit(1);
    }
}

async fn run(script: Option<PathBuf>, no_approval: bool, launcher: &str) -> Result<(), String> {
    let robot = Arc::new(IsaacLauncher::new(launcher).map_err(|e| e.to_string())?);
    let home = std::env::var_os("HOME").ok_or("HOME is not set")?;
    let key = Key::from_auth_file(&PathBuf::from(home).join(".pi/agent/auth.json"), "deepseek")
        .map_err(|e| e.to_string())?;
    let chat =
        Chat::new(model::DEEPSEEK_URL, model::DEEPSEEK_MODEL, key).map_err(|e| e.to_string())?;
    let steps: Option<Vec<ScriptStep>> = match &script {
        Some(path) => {
            let text =
                std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
            Some(serde_json::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))?)
        }
        None => None,
    };
    let approver = if no_approval {
        Approver::Off
    } else {
        Approver::terminal()
    };

    let log_path = PathBuf::from("runs").join(format!("{}.jsonl", stamp()));
    let log = Log::create(&log_path).map_err(|e| format!("{}: {e}", log_path.display()))?;
    log.event(
        "session",
        serde_json::json!({
            "launcher": launcher, "model": model::DEEPSEEK_MODEL, "approval": !no_approval,
            "script": script.as_ref().map(|p| p.display().to_string()),
        }),
    );

    let (events_tx, events_rx) = mpsc::unbounded_channel();
    let runner = Arc::new(Runner::new(robot.clone(), events_tx));
    let ctx = Arc::new(Ctx::new(robot, runner.clone(), chat, approver, log));
    let (said_tx, said_rx) = mpsc::channel(16);
    let feeder = match steps {
        Some(steps) => tokio::spawn(session::script(steps, runner, said_tx)),
        None => tokio::spawn(session::stdin(said_tx)),
    };
    Session::new(ctx).run(said_rx, events_rx).await;
    feeder.abort();
    println!("log: {}", log_path.display());
    Ok(())
}

/// UTC time as YYYYMMDD-HHMMSS, for log file names.
fn stamp() -> String {
    let secs = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs());
    let (days, rest) = (secs / 86400, secs % 86400);
    // Civil date from days since 1970-01-01 (Howard Hinnant's algorithm).
    let z = days as i64 + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + i64::from(month <= 2);
    format!(
        "{year:04}{month:02}{day:02}-{:02}{:02}{:02}",
        rest / 3600,
        rest % 3600 / 60,
        rest % 60
    )
}
