use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use clap::{Args, Parser, Subcommand, ValueEnum};

use efferent::cli::{ModelArgs, Realtime, RobotArgs, RobotKind};
use tokio::sync::mpsc;

use efferent::approval::Approver;
use efferent::conformance;
use efferent::driver::Driver;
use efferent::log::Log;
use efferent::model::{Api, Endpoint, Model};
use efferent::pack::Pack;
use efferent::pack::g1d_supermarket::G1dSupermarket;
use efferent::pack::tabletop::Tabletop;
use efferent::pack::ur_arm::UrArm;
use efferent::realtime;
use efferent::robot::IsaacLauncher;
use efferent::runner::Runner;
use efferent::seeing::Seeing;
use efferent::session::{self, Ctx, Heard, ScriptStep, Session};
use efferent::sim::{Clock, SimRobot, SimScene};
use efferent::vision::{self, ProcessDetector};

mod conformance_cli;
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
        /// Robot and task pack: `g1d` (Unitree G1-D supermarket), `ur` (single UR e-Series arm, with
        /// --robot sim or --robot ext and tools/drivers/ur_rtde_driver.py) or `tabletop` (a tabletop gantry with
        /// one gripper, with --robot ext and tools/drivers/mujoco_driver.py; see docs/benchmark-v1.md).
        #[arg(long, value_enum, default_value_t = PackKind::G1d)]
        pack: PackKind,
        /// JSON scene for --robot sim. Defaults to the selected pack's built-in scene.
        #[arg(long, value_name = "PATH")]
        sim_scene: Option<PathBuf>,
        #[command(flatten)]
        robot: Box<RobotArgs>,
        #[command(flatten)]
        vision: VisionArgs,
        #[command(flatten)]
        model: Box<ModelArgs>,
        #[command(flatten)]
        audio: AudioArgs,
        #[cfg(feature = "speech")]
        #[command(flatten)]
        speech: speech_cli::Args,
    },
    /// Test a stdio JSONL driver. Runs its probe motions and trips its deadman.
    Conformance {
        /// Driver command to launch via sh -c.
        #[arg(long)]
        driver_cmd: String,
        /// Print one JSON report on stdout.
        #[arg(long)]
        json: bool,
    },
    /// Only the ear: print what it hears, with timings. No robot, no model.
    #[cfg(feature = "speech")]
    Listen {
        #[command(flatten)]
        speech: speech_cli::Args,
    },
    /// Replay recordings into the ear while the simulated robot picks: speech onset to hold latency, false
    /// barge-ins from noise and from the robot's own voice. See docs/speech-bench.md.
    #[cfg(feature = "speech")]
    SpeechBench {
        #[command(flatten)]
        bench: speech_cli::BenchArgs,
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

/// Audio of a realtime speech model (--provider openai-realtime or gemini-live).
#[derive(Args)]
struct AudioArgs {
    /// The microphone for a realtime provider: a shell command writing 24 kHz mono s16le PCM to stdout,
    /// e.g. "arecord -q -f S16_LE -r 24000 -c 1 -t raw".
    #[arg(long)]
    mic_cmd: Option<String>,
    /// Play the voice of a realtime provider: a shell command reading 24 kHz mono s16le PCM on stdin,
    /// e.g. "aplay -q -f S16_LE -r 24000 -c 1 -t raw". Without it the voice is not played.
    #[arg(long)]
    speaker_cmd: Option<String>,
}

/// The model side of a run: a chat model, or a realtime speech model with its audio.
enum Brain {
    Chat(Api),
    Realtime {
        api: Realtime,
        endpoint: Endpoint,
        mic: String,
        speaker: Option<String>,
    },
}

impl Brain {
    fn new(model: &ModelArgs, audio: AudioArgs, script: bool) -> Result<Brain, String> {
        let Some((api, endpoint)) = model.realtime()? else {
            if audio.mic_cmd.is_some() || audio.speaker_cmd.is_some() {
                return Err(
                    "--mic-cmd and --speaker-cmd need --provider openai-realtime or gemini-live"
                        .into(),
                );
            }
            return model.model().map(Brain::Chat);
        };
        let provider = model.provider();
        if script {
            return Err(format!(
                "--provider {provider} hears --mic-cmd, not a --script"
            ));
        }
        let mic = audio
            .mic_cmd
            .ok_or(format!("--provider {provider} needs --mic-cmd"))?;
        Ok(Brain::Realtime {
            api,
            endpoint,
            mic,
            speaker: audio.speaker_cmd,
        })
    }

    fn name(&self) -> &str {
        match self {
            Brain::Chat(chat) => chat.name(),
            Brain::Realtime { endpoint, .. } => &endpoint.model,
        }
    }
}

#[derive(Clone, Copy, PartialEq, ValueEnum)]
enum PackKind {
    G1d,
    Ur,
    Tabletop,
}

#[derive(Clone, Copy, PartialEq, ValueEnum)]
enum Objects {
    Truth,
    Vision,
}

#[tokio::main(flavor = "current_thread")]
async fn main() {
    let (script, no_approval, launcher, pack, sim_scene, robot, see, model, audio, speech) =
        match Cli::parse().command {
            Command::Run {
                script,
                no_approval,
                launcher,
                pack,
                sim_scene,
                robot,
                vision,
                model,
                audio,
                #[cfg(feature = "speech")]
                speech,
            } => (
                script,
                no_approval,
                launcher,
                pack,
                sim_scene,
                robot,
                vision,
                model,
                audio,
                #[cfg(feature = "speech")]
                speech,
                #[cfg(not(feature = "speech"))]
                (),
            ),
            Command::Conformance { driver_cmd, json } => {
                if !conformance_cli::run(&driver_cmd, json).await {
                    std::process::exit(1);
                }
                return;
            }
            #[cfg(feature = "speech")]
            Command::Listen { speech } => {
                if let Err(e) = speech_cli::listen(speech, &stamp()).await {
                    eprintln!("efferent: {e}");
                    std::process::exit(1);
                }
                return;
            }
            #[cfg(feature = "speech")]
            Command::SpeechBench { bench } => {
                if let Err(e) = speech_cli::bench(bench, &stamp()).await {
                    eprintln!("efferent: {e}");
                    std::process::exit(1);
                }
                return;
            }
        };
    let brain = match Brain::new(&model, audio, script.is_some()) {
        Ok(brain) => brain,
        Err(e) => {
            eprintln!("efferent: {e}");
            std::process::exit(2);
        }
    };
    if let Err(e) = run(
        script,
        no_approval,
        &launcher,
        pack,
        sim_scene,
        *robot,
        see,
        brain,
        speech,
    )
    .await
    {
        eprintln!("efferent: {e}");
        std::process::exit(1);
    }
}

#[allow(clippy::too_many_arguments)]
async fn run(
    script: Option<PathBuf>,
    no_approval: bool,
    launcher: &str,
    pack: PackKind,
    sim_scene: Option<PathBuf>,
    robot: RobotArgs,
    see: VisionArgs,
    brain: Brain,
    speech: Speech,
) -> Result<(), String> {
    if sim_scene.is_some() && robot.robot != RobotKind::Sim {
        return Err("--sim-scene needs --robot sim".into());
    }
    if pack == PackKind::Tabletop && robot.robot != RobotKind::Ext {
        return Err("--pack tabletop needs --robot ext and a tabletop driver".into());
    }
    let teleimager = robot.teleimager()?;
    if matches!(robot.robot, RobotKind::Sim | RobotKind::Ext) && see.objects == Objects::Vision {
        return Err(format!(
            "--robot {} has no cameras; use --objects truth",
            robot.name()
        ));
    }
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
    let hardware = robot.hardware(!no_approval)?;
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
            "launcher": launcher, "model": brain.name(), "approval": !no_approval,
            "hardware": hardware.is_some(),
            "script": script.as_ref().map(|p| p.display().to_string()),
            "robot": robot.name(),
            "pack": match pack { PackKind::G1d => "g1d", PackKind::Ur => "ur", PackKind::Tabletop => "tabletop" },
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
                        hardware.is_some(),
                        pack,
                        brain,
                        approver,
                        log,
                        steps,
                        speech,
                        &stamp,
                    )
                    .await
                }
                None => {
                    drive(
                        Arc::new($r),
                        hardware.is_some(),
                        pack,
                        brain,
                        approver,
                        log,
                        steps,
                        speech,
                        &stamp,
                    )
                    .await
                }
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
            let r = robot
                .open_dds(launcher, &trace_path, hardware.as_ref())
                .await?;
            println!("dds trace: {}", trace_path.display());
            go!(r)
        }
        #[cfg(not(feature = "dds"))]
        RobotKind::Dds => Err("--robot dds needs a build with --features dds".into()),
        RobotKind::Sim => {
            let scene = match sim_scene {
                Some(path) => SimScene::load(path).map_err(|e| e.to_string())?,
                None if pack == PackKind::Ur => SimScene::ur5e(),
                None => SimScene::supermarket(),
            };
            go!(SimRobot::with_scene(Clock::wall(), scene))
        }
        RobotKind::Ext => {
            let r = robot.open_ext().await?;
            if hardware.is_some() {
                let check = r
                    .check_heartbeat()
                    .await
                    .map_err(|e| format!("pre-flight deadman_heartbeat failed: {e}"))?;
                println!("pre-flight: {check:?}");
            }
            go!(r)
        }
    };
    println!("log: {}", log_path.display());
    done
}

#[allow(clippy::too_many_arguments)]
async fn drive<D: Driver>(
    robot: Arc<D>,
    preflight: bool,
    pack: PackKind,
    brain: Brain,
    approver: Approver,
    log: Log,
    steps: Option<Vec<ScriptStep>>,
    speech: Speech,
    stamp: &str,
) -> Result<(), String> {
    match pack {
        PackKind::G1d => {
            drive_pack(
                robot,
                preflight,
                G1dSupermarket,
                brain,
                approver,
                log,
                steps,
                speech,
                stamp,
            )
            .await
        }
        PackKind::Ur => {
            let pack = UrArm::for_driver(robot.capabilities());
            drive_pack(
                robot, preflight, pack, brain, approver, log, steps, speech, stamp,
            )
            .await
        }
        PackKind::Tabletop => {
            let pack = Tabletop::for_driver(robot.capabilities());
            drive_pack(
                robot, preflight, pack, brain, approver, log, steps, speech, stamp,
            )
            .await
        }
    }
}

#[allow(clippy::too_many_arguments)]
async fn drive_pack<D: Driver, P: Pack>(
    robot: Arc<D>,
    preflight: bool,
    pack: P,
    brain: Brain,
    approver: Approver,
    log: Log,
    steps: Option<Vec<ScriptStep>>,
    #[cfg_attr(not(feature = "speech"), allow(unused_variables))] speech: Speech,
    #[cfg_attr(not(feature = "speech"), allow(unused_variables))] stamp: &str,
) -> Result<(), String> {
    pack.check_driver(robot.capabilities())
        .map_err(|e| e.to_string())?;
    if preflight {
        run_preflight(&robot, &approver, &log).await?;
    }
    let (events_tx, events_rx) = mpsc::unbounded_channel();
    let runner = Arc::new(Runner::new(robot.clone(), events_tx));
    let chat = match brain {
        Brain::Chat(chat) => chat,
        Brain::Realtime {
            api,
            endpoint,
            mic,
            speaker,
        } => {
            let mic = realtime::mic(&mic).map_err(|e| e.to_string())?;
            let speaker = match speaker {
                Some(cmd) => realtime::speaker(&cmd),
                None => mpsc::unbounded_channel().0,
            };
            let ctx = Arc::new(Ctx::with_pack(robot, runner, pack, approver, log));
            let e = &endpoint;
            return match api {
                Realtime::OpenAi => {
                    let wire = realtime::OpenAiWire::new(e);
                    realtime::start(ctx, wire, e, mic, speaker, events_rx).await
                }
                Realtime::GeminiLive => {
                    let wire = realtime::GeminiWire::new(e);
                    realtime::start(ctx, wire, e, mic, speaker, events_rx).await
                }
            }
            .map_err(|e| e.to_string());
        }
    };
    let ctx = Ctx::with_pack(robot, runner.clone(), pack, approver, log);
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
    Session::new(ctx, Arc::new(chat))
        .run(said_rx, events_rx)
        .await;
    if let Some(feeder) = feeder {
        feeder.abort();
    }
    Ok(())
}

/// Hardware mode: no model turn before every pre-flight check passed. Its probe motion is approved on the
/// terminal like any other motion.
async fn run_preflight<D: Driver>(
    robot: &Arc<D>,
    approver: &Approver,
    log: &Log,
) -> Result<(), String> {
    let probe = robot
        .capabilities()
        .probe
        .as_ref()
        .map_or("none declared".into(), |p| {
            format!("{} {}", p.start.command, p.start.args)
        });
    let what = format!("pre-flight: start the probe ({probe}), cancel it after 0.4 s, hold 1 s\n");
    if !approver.approve(&what).await {
        return Err("pre-flight refused on the terminal: the session does not start".into());
    }
    let report = conformance::run_preflight_wall(robot.clone())
        .await
        .map_err(|e| e.to_string())?;
    println!("pre-flight: passed {:?}", report.passed());
    log.event("preflight", serde_json::json!({"passed": report.passed()}));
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
