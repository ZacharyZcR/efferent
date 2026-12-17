use std::path::PathBuf;
use std::sync::Arc;
use std::time::{SystemTime, UNIX_EPOCH};

use clap::{Args, Parser, Subcommand, ValueEnum};
use tokio::sync::mpsc;

use efferent::approval::Approver;
use efferent::log::Log;
use efferent::model::{Chat, Endpoint, Key, Model};
use efferent::robot::{IsaacLauncher, Robot};
use efferent::runner::Runner;
use efferent::session::{self, Ctx, Heard, ScriptStep, Session};

#[cfg(feature = "speech")]
mod speech_cli;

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
        #[command(flatten)]
        robot: RobotArgs,
        #[command(flatten)]
        model: Box<ModelArgs>,
        #[cfg(feature = "speech")]
        #[command(flatten)]
        speech: speech_cli::Args,
    },
    /// Only the ear: print what it hears, with timings. No robot, no model.
    #[cfg(feature = "speech")]
    Listen {
        #[command(flatten)]
        speech: speech_cli::Args,
    },
}

#[derive(Args)]
struct RobotArgs {
    /// `launcher`: arms through the launcher's move_ee. `dds`: arms over Unitree DDS (rt/lowcmd), objects
    /// still read from the launcher (needs a build with --features dds).
    #[arg(long, value_enum, default_value_t = RobotKind::Launcher)]
    robot: RobotKind,
    /// Where `look` gets its frames with `--robot dds`: `launcher`, or `teleimager:<host>` for Unitree's image
    /// server (ZMQ, config port 60000), as on the real robot.
    #[arg(long, default_value = "launcher", value_parser = camera_source)]
    camera: CameraSource,
    /// DDS domain (the simulator: 1).
    #[arg(long, default_value_t = 1)]
    dds_domain: u32,
    /// Network interface of the DDS traffic (the simulator: lo).
    #[arg(long, default_value = "lo")]
    dds_iface: String,
    /// The robot's URDF (G1-D with Dex1), for the DDS driver's kinematics.
    #[arg(long)]
    urdf: Option<PathBuf>,
}

#[derive(Clone)]
enum CameraSource {
    Launcher,
    Teleimager(String),
}

fn camera_source(s: &str) -> Result<CameraSource, String> {
    match s.split_once(':') {
        None if s == "launcher" => Ok(CameraSource::Launcher),
        Some(("teleimager", host)) if !host.is_empty() => Ok(CameraSource::Teleimager(host.into())),
        _ => Err("expected `launcher` or `teleimager:<host>`".into()),
    }
}

#[derive(Clone, Copy, PartialEq, ValueEnum)]
enum RobotKind {
    Launcher,
    Dds,
}

#[derive(Args)]
struct ModelArgs {
    /// `deepseek`, or `openai` for any OpenAI-compatible chat API (needs --base-url and --model).
    #[arg(long, value_enum, default_value_t = Provider::Deepseek)]
    provider: Provider,
    /// Base URL of the API; `/chat/completions` is appended.
    #[arg(long)]
    base_url: Option<String>,
    /// Model name sent to the API.
    #[arg(long)]
    model: Option<String>,
    /// Where the key comes from: `auth:<entry>` (~/.pi/agent/auth.json), `env:<VAR>` or `none`.
    /// Default: `auth:deepseek` for deepseek, `none` for openai.
    #[arg(long)]
    key: Option<String>,
    /// Extra request header, `Name: value`. Repeatable.
    #[arg(long = "header")]
    headers: Vec<String>,
    /// JSON object merged into every request body, e.g. '{"reasoning_effort":"low"}'.
    #[arg(long)]
    extra: Option<String>,
}

#[derive(Clone, Copy, ValueEnum)]
enum Provider {
    Deepseek,
    Openai,
}

#[tokio::main(flavor = "current_thread")]
async fn main() {
    let (script, no_approval, launcher, robot, model, speech) = match Cli::parse().command {
        Command::Run {
            script,
            no_approval,
            launcher,
            robot,
            model,
            #[cfg(feature = "speech")]
            speech,
        } => (
            script,
            no_approval,
            launcher,
            robot,
            model,
            #[cfg(feature = "speech")]
            speech,
            #[cfg(not(feature = "speech"))]
            (),
        ),
        #[cfg(feature = "speech")]
        Command::Listen { speech } => {
            if let Err(e) = speech_cli::listen(speech, &stamp()).await {
                eprintln!("efferent: {e}");
                std::process::exit(1);
            }
            return;
        }
    };
    let chat = match endpoint(*model).and_then(|e| Chat::new(e).map_err(|e| e.to_string())) {
        Ok(chat) => chat,
        Err(e) => {
            eprintln!("efferent: {e}");
            std::process::exit(2);
        }
    };
    if let Err(e) = run(script, no_approval, &launcher, robot, chat, speech).await {
        eprintln!("efferent: {e}");
        std::process::exit(1);
    }
}

fn endpoint(args: ModelArgs) -> Result<Endpoint, String> {
    let default_key = match args.provider {
        Provider::Deepseek => "auth:deepseek",
        Provider::Openai => "none",
    };
    let key = key(args.key.as_deref().unwrap_or(default_key))?;
    let mut endpoint = match args.provider {
        Provider::Deepseek => Endpoint::deepseek(key.ok_or("deepseek needs a key")?),
        Provider::Openai => Endpoint::openai("", "", key),
    };
    if let Some(base_url) = args.base_url {
        endpoint.base_url = base_url;
    }
    if let Some(model) = args.model {
        endpoint.model = model;
    }
    if endpoint.base_url.is_empty() || endpoint.model.is_empty() {
        return Err("--provider openai needs --base-url and --model".into());
    }
    for header in args.headers {
        let (name, value) = header
            .split_once(':')
            .ok_or("--header needs the form 'Name: value'")?;
        endpoint
            .headers
            .push((name.trim().into(), value.trim().into()));
    }
    if let Some(extra) = args.extra {
        let extra: serde_json::Value =
            serde_json::from_str(&extra).map_err(|e| format!("--extra: {e}"))?;
        let serde_json::Value::Object(extra) = extra else {
            return Err("--extra must be a JSON object".into());
        };
        endpoint.extra.extend(extra);
    }
    Ok(endpoint)
}

/// `auth:<entry>`, `env:<VAR>` or `none`. The key itself is never printed.
fn key(source: &str) -> Result<Option<Key>, String> {
    let key = match source.split_once(':') {
        Some(("auth", entry)) => {
            let home = std::env::var_os("HOME").ok_or("HOME is not set")?;
            Key::from_auth_file(&PathBuf::from(home).join(".pi/agent/auth.json"), entry)
        }
        Some(("env", var)) => Key::from_env(var),
        None if source == "none" => return Ok(None),
        _ => return Err("--key must be auth:<entry>, env:<VAR> or none".into()),
    };
    key.map(Some).map_err(|e| e.to_string())
}

async fn run(
    script: Option<PathBuf>,
    no_approval: bool,
    launcher: &str,
    robot: RobotArgs,
    chat: Chat,
    speech: Speech,
) -> Result<(), String> {
    let teleimager = match &robot.camera {
        CameraSource::Teleimager(_) if robot.robot != RobotKind::Dds => {
            return Err("--camera teleimager:<host> needs --robot dds".into());
        }
        CameraSource::Teleimager(host) => Some(host.clone()),
        CameraSource::Launcher => None,
    };
    let steps: Option<Vec<ScriptStep>> = match &script {
        Some(path) => {
            let text =
                std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
            let steps: Vec<ScriptStep> =
                serde_json::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))?;
            session::check_script(&steps).map_err(|e| format!("{}: {e}", path.display()))?;
            if cfg!(not(feature = "speech")) && steps.iter().any(|s| s.wav.is_some()) {
                return Err("wav steps need a build with --features speech".into());
            }
            Some(steps)
        }
        None => None,
    };
    let approver = if no_approval {
        Approver::Off
    } else {
        Approver::terminal()
    };

    let stamp = stamp();
    let log_path = PathBuf::from("runs").join(format!("{stamp}.jsonl"));
    let log = Log::create(&log_path).map_err(|e| format!("{}: {e}", log_path.display()))?;
    log.event(
        "session",
        serde_json::json!({
            "launcher": launcher, "model": chat.name(), "approval": !no_approval,
            "script": script.as_ref().map(|p| p.display().to_string()),
            "robot": if robot.robot == RobotKind::Dds { "dds" } else { "launcher" },
            "camera": teleimager.as_ref().map_or("launcher".into(), |h| format!("teleimager:{h}")),
            "unix_ms": SystemTime::now().duration_since(UNIX_EPOCH).map_or(0, |d| d.as_millis()),
        }),
    );
    let done = match robot.robot {
        RobotKind::Launcher => {
            let r = IsaacLauncher::new(launcher).map_err(|e| e.to_string())?;
            drive(Arc::new(r), chat, approver, log, steps, speech, &stamp).await
        }
        #[cfg(feature = "dds")]
        RobotKind::Dds => {
            let urdf = robot.urdf.ok_or("--robot dds needs --urdf")?;
            let trace_path = PathBuf::from("runs").join(format!("{stamp}-dds.jsonl"));
            let trace =
                Log::create(&trace_path).map_err(|e| format!("{}: {e}", trace_path.display()))?;
            let r = efferent::dds::open_simulator(
                launcher,
                teleimager.as_deref(),
                robot.dds_domain,
                &robot.dds_iface,
                &urdf,
                Arc::new(trace),
            )
            .await
            .map_err(|e| e.to_string())?;
            println!("dds trace: {}", trace_path.display());
            drive(Arc::new(r), chat, approver, log, steps, speech, &stamp).await
        }
        #[cfg(not(feature = "dds"))]
        RobotKind::Dds => Err("--robot dds needs a build with --features dds".into()),
    };
    println!("log: {}", log_path.display());
    done
}

async fn drive<R: Robot>(
    robot: Arc<R>,
    chat: Chat,
    approver: Approver,
    log: Log,
    steps: Option<Vec<ScriptStep>>,
    #[cfg_attr(not(feature = "speech"), allow(unused_variables))] speech: Speech,
    #[cfg_attr(not(feature = "speech"), allow(unused_variables))] stamp: &str,
) -> Result<(), String> {
    let (events_tx, events_rx) = mpsc::unbounded_channel();
    let runner = Arc::new(Runner::new(robot.clone(), events_tx));
    let ctx = Ctx::new(robot, runner.clone(), chat, approver, log);
    let (said_tx, said_rx) = mpsc::channel::<Heard>(16);
    #[cfg(feature = "speech")]
    let (ctx, play, has_ear) = speech_cli::wire(&speech, ctx, stamp, steps.as_deref(), &said_tx)?;
    #[cfg(not(feature = "speech"))]
    let (play, has_ear) = (None, false);
    let ctx = Arc::new(ctx);
    let feeder = match steps {
        Some(steps) => Some(tokio::spawn(session::script(steps, runner, said_tx, play))),
        None if !has_ear => Some(tokio::spawn(session::stdin(said_tx))),
        None => {
            drop(said_tx); // the ear is the only input
            None
        }
    };
    Session::new(ctx).run(said_rx, events_rx).await;
    if let Some(feeder) = feeder {
        feeder.abort();
    }
    Ok(())
}

#[cfg(feature = "speech")]
type Speech = speech_cli::Args;
#[cfg(not(feature = "speech"))]
type Speech = ();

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
