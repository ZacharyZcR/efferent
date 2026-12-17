use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use clap::{Args, Parser, Subcommand, ValueEnum};

use efferent::cli::{self, RobotArgs, RobotKind};
use tokio::sync::mpsc;

use efferent::approval::Approver;
use efferent::log::Log;
use efferent::model::{Chat, Endpoint, Model};
use efferent::robot::{IsaacLauncher, Robot};
use efferent::runner::Runner;
use efferent::seeing::Seeing;
use efferent::session::{self, Ctx, Heard, ScriptStep, Session};
use efferent::vision::{self, ProcessDetector};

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
        robot: Box<RobotArgs>,
        #[command(flatten)]
        vision: VisionArgs,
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
struct VisionArgs {
    /// Where objects are found: `truth` (the simulator's object positions) or `vision` (the cameras and an object
    /// detector, --detector-cmd; see docs/vision.md).
    #[arg(long, value_enum, default_value_t = Objects::Truth)]
    objects: Objects,
    /// The object detector for --objects vision: a command that speaks JSON lines on stdin / stdout, e.g.
    /// "python3 tools/detector/owlv2.py".
    #[arg(long)]
    detector_cmd: Option<String>,
    /// `<object>=<image.jpg>`: find this object by an example picture instead of its name. Repeatable.
    #[arg(long = "example")]
    examples: Vec<String>,
}

#[derive(Clone, Copy, PartialEq, ValueEnum)]
enum Objects {
    Truth,
    Vision,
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
    let (script, no_approval, launcher, robot, see, model, speech) = match Cli::parse().command {
        Command::Run {
            script,
            no_approval,
            launcher,
            robot,
            vision,
            model,
            #[cfg(feature = "speech")]
            speech,
        } => (
            script,
            no_approval,
            launcher,
            robot,
            vision,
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
    if let Err(e) = run(script, no_approval, &launcher, *robot, see, chat, speech).await {
        eprintln!("efferent: {e}");
        std::process::exit(1);
    }
}

fn endpoint(args: ModelArgs) -> Result<Endpoint, String> {
    let default_key = match args.provider {
        Provider::Deepseek => "auth:deepseek",
        Provider::Openai => "none",
    };
    let key = cli::key(args.key.as_deref().unwrap_or(default_key))?;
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

async fn run(
    script: Option<PathBuf>,
    no_approval: bool,
    launcher: &str,
    robot: RobotArgs,
    see: VisionArgs,
    chat: Chat,
    speech: Speech,
) -> Result<(), String> {
    let teleimager = robot.teleimager()?;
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
            "robot": robot.name(),
            "camera": teleimager.as_ref().map_or("launcher".into(), |h| format!("teleimager:{h}")),
            "objects": if see.objects == Objects::Vision { "vision" } else { "truth" },
            "unix_ms": SystemTime::now().duration_since(UNIX_EPOCH).map_or(0, |d| d.as_millis()),
        }),
    );
    let mut vision = match see.objects {
        Objects::Truth => None,
        Objects::Vision => {
            let cmd = see
                .detector_cmd
                .as_deref()
                .ok_or("--objects vision needs --detector-cmd")?;
            let examples = vision::examples(&see.examples).map_err(|e| e.to_string())?;
            println!("starting the object detector ...");
            let detector =
                ProcessDetector::start(cmd, Duration::from_secs(300), Duration::from_secs(30))
                    .await
                    .map_err(|e| e.to_string())?;
            Some((detector, examples))
        }
    };
    // the same driver, with or without vision for `find` and `locate`
    macro_rules! go {
        ($r:expr) => {
            match vision.take() {
                Some((d, ex)) => {
                    drive(
                        Arc::new(Seeing::new($r, d, ex)),
                        chat,
                        approver,
                        log,
                        steps,
                        speech,
                        &stamp,
                    )
                    .await
                }
                None => drive(Arc::new($r), chat, approver, log, steps, speech, &stamp).await,
            }
        };
    }
    let done = match robot.robot {
        RobotKind::Launcher => {
            let r = IsaacLauncher::new(launcher).map_err(|e| e.to_string())?;
            go!(r)
        }
        #[cfg(feature = "dds")]
        RobotKind::Dds => {
            let trace_path = PathBuf::from("runs").join(format!("{stamp}-dds.jsonl"));
            let r = robot.open_dds(launcher, &trace_path).await?;
            println!("dds trace: {}", trace_path.display());
            go!(r)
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
