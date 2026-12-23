use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use clap::{Args, Parser, Subcommand, ValueEnum};

use efferent::cli::{ListenArgs, ModelArgs, Realtime, RobotArgs, RobotKind};
use tokio::sync::mpsc;

use efferent::approval::Approver;
use efferent::conformance;
use efferent::driver::Driver;
use efferent::log::Log;
use efferent::model::{Api, Endpoint, Model};
use efferent::pack::Pack;
use efferent::pack::g1_bimanual::G1Bimanual;
use efferent::pack::g1d_drawer::G1dDrawer;
use efferent::pack::g1d_supermarket::G1dSupermarket;
use efferent::pack::room_tidy::{Control, RoomTidy};
use efferent::pack::strike::Strike;
use efferent::pack::tabletop::Tabletop;
use efferent::pack::universal::{Perception, Universal};
use efferent::pack::ur_arm::UrArm;
use efferent::realtime;
use efferent::robot::IsaacLauncher;
use efferent::runner::Runner;
use efferent::seeing::Seeing;
use efferent::serve::Options;
use efferent::session::{self, Ctx, Heard, Listen, ScriptStep, Session};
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
        #[command(flatten)]
        common: Common,
        #[command(flatten)]
        audio: Box<AudioArgs>,
        #[cfg(feature = "speech")]
        #[command(flatten)]
        speech: speech_cli::Args,
    },
    /// Serve one duplex harness over stdio NDJSON or authenticated loopback WebSocket.
    Serve {
        #[command(flatten)]
        common: Common,
        #[command(flatten)]
        options: Options,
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
struct Common {
    /// The simulator launcher, on this machine (forward a remote one with ssh -L).
    #[arg(long, default_value = "http://127.0.0.1:8090")]
    launcher: String,
    /// Robot and task pack: `g1d` (Unitree G1-D supermarket), `g1d-drawer` (Unitree G1-D
    /// articulated drawer manipulation), `g1-bimanual` (Unitree G1 two-arm pick, handover and drawer, with
    /// --robot ext and the simulated tools/drivers/g1_mujoco_driver.py, see docs/g1-bimanual.md), `ur`
    /// (single UR e-Series arm, with --robot sim or --robot ext and tools/drivers/ur_rtde_driver.py),
    /// `universal` (--robot ext, simulation only, see docs/universal-bench.md),
    /// `room_tidy` (--robot ext, simulation only, see docs/room-tidy-bench.md),
    /// `strike` (--robot ext, simulation only, see docs/strike-bench.md), or
    /// `tabletop` (with --robot ext and tools/drivers/mujoco_driver.py for the gantry or
    /// tools/drivers/franka_mujoco_driver.py for the 7-axis Franka arm, see docs/benchmark-v1.md).
    #[arg(long, value_enum, default_value_t = PackKind::G1d)]
    pack: PackKind,
    /// Simulation only. Defaults to vision for room_tidy and oracle for universal.
    #[arg(
        long,
        value_enum,
        default_value = "oracle",
        default_value_if("pack", "room_tidy", "vision")
    )]
    perception: Perception,
    /// Room Tidy control: skill macros (default) or raw arm/base/gripper primitives.
    #[arg(long, value_enum, default_value_t = Control::Skill)]
    control: Control,
    /// JSON scene for --robot sim. Defaults to the selected pack's built-in scene.
    #[arg(long, value_name = "PATH")]
    sim_scene: Option<PathBuf>,
    #[command(flatten)]
    robot: Box<RobotArgs>,
    #[command(flatten)]
    vision: VisionArgs,
    #[command(flatten)]
    model: Box<ModelArgs>,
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

/// Listening mode and realtime audio endpoints.
#[derive(Args)]
struct AudioArgs {
    #[command(flatten)]
    listening: ListenArgs,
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
    Chat(Api, Listen),
    Serve {
        options: Options,
        chat: Api,
        robot: &'static str,
        pack: &'static str,
    },
    Realtime {
        api: Realtime,
        endpoint: Endpoint,
        listen: Listen,
        mic: String,
        speaker: Option<String>,
    },
}

impl Brain {
    fn new(common: &Common, audio: AudioArgs, script: bool) -> Result<Brain, String> {
        audio.listening.validate(common.robot.hardware_ack)?;
        let model = &common.model;
        let listen = audio.listening.mode();
        let Some((api, endpoint)) = model.realtime()? else {
            if audio.mic_cmd.is_some() || audio.speaker_cmd.is_some() {
                return Err(
                    "--mic-cmd and --speaker-cmd need --provider openai-realtime or gemini-live"
                        .into(),
                );
            }
            return model.model().map(|chat| Brain::Chat(chat, listen));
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
            listen,
            mic,
            speaker: audio.speaker_cmd,
        })
    }

    /// Steer mode, which needs a simulated robot.
    fn steers(&self) -> bool {
        matches!(
            self,
            Brain::Chat(_, Listen::Steer { .. })
                | Brain::Realtime {
                    listen: Listen::Steer { .. },
                    ..
                }
        )
    }

    fn name(&self) -> &str {
        match self {
            Brain::Chat(chat, _) | Brain::Serve { chat, .. } => chat.name(),
            Brain::Realtime { endpoint, .. } => &endpoint.model,
        }
    }
}

#[derive(Clone, Copy, PartialEq, ValueEnum)]
enum PackKind {
    G1d,
    G1dDrawer,
    G1Bimanual,
    Ur,
    Tabletop,
    Strike,
    Universal,
    #[value(name = "room_tidy")]
    RoomTidy,
}

impl PackKind {
    fn name(self) -> &'static str {
        match self {
            Self::G1d => "g1d",
            Self::G1dDrawer => "g1d-drawer",
            Self::G1Bimanual => "g1-bimanual",
            Self::Ur => "ur",
            Self::Tabletop => "tabletop",
            Self::Strike => "strike",
            Self::RoomTidy => "room_tidy",
            Self::Universal => "universal",
        }
    }
}

#[derive(Clone, Copy, PartialEq, ValueEnum)]
enum Objects {
    Truth,
    Vision,
}

#[tokio::main(flavor = "current_thread")]
async fn main() {
    let (script, no_approval, common, brain, speech) = match Cli::parse().command {
        Command::Run {
            script,
            no_approval,
            common,
            audio,
            #[cfg(feature = "speech")]
            speech,
        } => {
            let brain = Brain::new(&common, *audio, script.is_some());
            (
                script,
                no_approval,
                common,
                brain,
                #[cfg(feature = "speech")]
                Some(speech),
                #[cfg(not(feature = "speech"))]
                (),
            )
        }
        Command::Serve { common, options } => {
            let brain = options
                .validate(common.robot.hardware_ack)
                .and_then(|()| common.model.model())
                .map(|chat| Brain::Serve {
                    options,
                    chat,
                    robot: common.robot.name(),
                    pack: common.pack.name(),
                });
            (None, false, common, brain, Speech::default())
        }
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
    let Common {
        launcher,
        pack,
        perception,
        control,
        sim_scene,
        robot,
        vision: see,
        ..
    } = common;
    let brain = match brain {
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
        perception,
        control,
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

fn check_pack_robot(pack: PackKind, robot: RobotKind) -> Result<(), String> {
    if pack == PackKind::RoomTidy && robot != RobotKind::Ext {
        return Err("--pack room_tidy requires --robot ext".into());
    }
    if pack == PackKind::Universal && robot != RobotKind::Ext {
        return Err("--pack universal requires --robot ext".into());
    }
    if pack == PackKind::Strike && robot != RobotKind::Ext {
        return Err("--pack strike runs only on --robot ext with a simulated driver".into());
    }
    if pack == PackKind::Tabletop && robot != RobotKind::Ext {
        return Err("--pack tabletop needs --robot ext and a tabletop driver".into());
    }
    if pack == PackKind::G1dDrawer && robot != RobotKind::Sim {
        return Err(
            "--pack g1d-drawer runs only on --robot sim; no other backend exposes the drawer yet"
                .into(),
        );
    }
    if pack == PackKind::G1Bimanual && robot != RobotKind::Ext {
        return Err(
            "--pack g1-bimanual runs only on --robot ext with a simulated driver such as tools/drivers/g1_mujoco_driver.py"
                .into(),
        );
    }
    Ok(())
}

/// What the external driver's own `hello` declared, checked against the pack: `g1-bimanual` was validated only
/// in simulation, so it refuses a driver that does not declare `capabilities.simulated=true`.
fn check_pack_driver(pack: PackKind, simulated: bool) -> Result<(), String> {
    if pack == PackKind::RoomTidy {
        return RoomTidy::require_simulator(simulated);
    }
    if pack == PackKind::Universal {
        return Universal::require_simulator(simulated);
    }
    if pack == PackKind::Strike {
        return Strike::require_simulator(simulated);
    }
    if pack == PackKind::G1Bimanual && !simulated {
        return Err("--pack g1-bimanual is validated only in simulation: the external driver did not declare capabilities.simulated=true".into());
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
async fn run(
    script: Option<PathBuf>,
    no_approval: bool,
    launcher: &str,
    pack: PackKind,
    perception: Perception,
    control: Control,
    sim_scene: Option<PathBuf>,
    robot: RobotArgs,
    see: VisionArgs,
    brain: Brain,
    speech: Speech,
) -> Result<(), String> {
    if sim_scene.is_some() && robot.robot != RobotKind::Sim {
        return Err("--sim-scene needs --robot sim".into());
    }
    if control == Control::Raw && pack != PackKind::RoomTidy {
        return Err("--control raw requires --pack room_tidy".into());
    }
    check_pack_robot(pack, robot.robot)?;
    if perception == Perception::Vision && !matches!(pack, PackKind::Universal | PackKind::RoomTidy)
    {
        return Err("--perception vision requires --pack universal or room_tidy".into());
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

    let serving = matches!(brain, Brain::Serve { .. });
    let stamp = stamp();
    let log_path = PathBuf::from("runs").join(format!("{stamp}.jsonl"));
    let mut writers = Vec::new();
    let mut create_log = |path: &std::path::Path| -> Result<Log, String> {
        if !serving {
            return Log::create(path).map_err(|e| format!("{}: {e}", path.display()));
        }
        let (log, writer) = Log::streaming(path).map_err(|e| e.to_string())?;
        writers.push(writer);
        Ok(log)
    };
    let log = create_log(&log_path)?;
    let mut session_info = serde_json::json!({
        "launcher": launcher, "model": brain.name(), "approval": !no_approval,
        "hardware": hardware.is_some(),
        "script": script.as_ref().map(|p| p.display().to_string()),
        "robot": robot.name(),
        "pack": pack.name(),
        "camera": teleimager.as_ref().map_or("launcher".into(), |h| format!("teleimager:{h}")),
        "objects": if see.objects == Objects::Vision { "vision" } else { "truth" },
        "unix_ms": SystemTime::now().duration_since(UNIX_EPOCH).map_or(0, |d| d.as_millis()),
    });
    if pack == PackKind::RoomTidy {
        session_info["control"] = serde_json::json!(control);
    }
    log.event("session", session_info);
    let mut vision = match see.objects {
        Objects::Truth => None,
        Objects::Vision => {
            let cmd = see
                .detector_cmd
                .as_deref()
                .ok_or("--objects vision needs --detector-cmd")?;
            let examples = vision::examples(&see.examples).map_err(|e| e.to_string())?;
            eprintln!("starting the object detector ...");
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
                .open_dds_logged(launcher, create_log(&trace_path)?, hardware.as_ref())
                .await?;
            eprintln!("dds trace: {}", trace_path.display());
            go!(r)
        }
        #[cfg(not(feature = "dds"))]
        RobotKind::Dds => Err("--robot dds needs a build with --features dds".into()),
        RobotKind::Sim => {
            let scene = match sim_scene {
                Some(path) => SimScene::load(path).map_err(|e| e.to_string())?,
                None if pack == PackKind::G1dDrawer => SimScene::g1d_drawer(),
                None if pack == PackKind::Ur => SimScene::ur5e(),
                None => SimScene::supermarket(),
            };
            go!(SimRobot::with_scene(Clock::wall(), scene))
        }
        RobotKind::Ext => {
            let r = robot.open_ext().await?;
            check_pack_driver(pack, r.hello().simulated)?;
            let room = (pack == PackKind::RoomTidy)
                .then(|| RoomTidy::with_control(r.hello(), perception, control))
                .transpose()?;
            let universal = (pack == PackKind::Universal)
                .then(|| Universal::with_perception(r.hello(), true, perception))
                .transpose()?;
            if brain.steers() && !r.hello().simulated {
                return Err("--listen steer requires an external driver declaring capabilities.simulated=true".into());
            }
            if serving && !r.hello().simulated && hardware.is_none() {
                return Err("external driver did not declare simulated=true; serve requires --hardware-ack and --approval tty".into());
            }
            if hardware.is_some() {
                let check = r
                    .check_heartbeat()
                    .await
                    .map_err(|e| format!("pre-flight deadman_heartbeat failed: {e}"))?;
                eprintln!("pre-flight: {check:?}");
            }
            if let Some(skills) = room {
                drive_pack(
                    Arc::new(r),
                    hardware.is_some(),
                    skills,
                    brain,
                    approver,
                    log,
                    steps,
                    speech,
                    &stamp,
                )
                .await
            } else if let Some(skills) = universal {
                drive_pack(
                    Arc::new(r),
                    hardware.is_some(),
                    skills,
                    brain,
                    approver,
                    log,
                    steps,
                    speech,
                    &stamp,
                )
                .await
            } else {
                go!(r)
            }
        }
    };
    for writer in writers {
        let _ = tokio::task::spawn_blocking(move || writer.join()).await;
    }
    eprintln!("log: {}", log_path.display());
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
        PackKind::G1dDrawer => {
            drive_pack(
                robot, preflight, G1dDrawer, brain, approver, log, steps, speech, stamp,
            )
            .await
        }
        PackKind::G1Bimanual => {
            drive_pack(
                robot, preflight, G1Bimanual, brain, approver, log, steps, speech, stamp,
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
        PackKind::RoomTidy | PackKind::Universal => unreachable!("handled with external hello"),
        PackKind::Strike => {
            let pack = Strike::for_driver(robot.capabilities());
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
    if preflight && !matches!(brain, Brain::Serve { .. }) {
        run_preflight(&robot, &approver, &log).await?;
    }
    let (events_tx, events_rx) = mpsc::unbounded_channel();
    let runner = Arc::new(Runner::new(robot.clone(), events_tx));
    let (chat, listen) = match brain {
        Brain::Chat(chat, listen) => (chat, listen),
        Brain::Serve {
            options,
            chat,
            robot: name,
            pack: kind,
        } => {
            let ctx = Ctx::with_pack(robot, runner, pack, approver, log);
            return options
                .run(ctx, Arc::new(chat), events_rx, name, kind, preflight)
                .await;
        }
        Brain::Realtime {
            api,
            endpoint,
            listen,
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
                    realtime::start(ctx, wire, e, listen, mic, speaker, events_rx).await
                }
                Realtime::GeminiLive => {
                    let wire = realtime::GeminiWire::new(e);
                    realtime::start(ctx, wire, e, listen, mic, speaker, events_rx).await
                }
            }
            .map_err(|e| e.to_string());
        }
    };
    let ctx = Ctx::with_pack(robot, runner.clone(), pack, approver, log);
    let (said_tx, said_rx) = mpsc::channel::<Heard>(16);
    #[cfg(feature = "speech")]
    let (ctx, play, has_ear) = speech_cli::wire(
        speech.as_ref().expect("run speech arguments"),
        ctx,
        stamp,
        steps.as_deref(),
        &said_tx,
    )?;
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
        .with_listen(listen)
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
    let what = conformance::probe_description(&**robot);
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
type Speech = Option<speech_cli::Args>;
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

#[cfg(test)]
fn brain(args: &[&str]) -> Result<Brain, String> {
    let args = ["efferent", "run"].iter().chain(args);
    let Command::Run { common, audio, .. } = Cli::parse_from(args).command else {
        unreachable!()
    };
    Brain::new(&common, *audio, false)
}

#[test]
fn hardware_rejects_steer_before_model_or_driver_setup() {
    let steer = ["--hardware-ack", "--listen", "steer", "--mic-cmd", "true"];
    for provider in [
        &[][..],
        &["--provider", "openai-realtime"],
        &["--provider", "gemini-live"],
    ] {
        let args = [&steer[..], provider].concat();
        assert_eq!(
            brain(&args).err().as_deref(),
            Some("--listen steer is simulator-only; hardware requires --listen stop"),
            "{provider:?}"
        );
    }
}

#[test]
fn realtime_steer_is_opt_in_on_a_simulator() {
    let realtime = |extra: &[&str]| {
        let args = [
            "--provider",
            "gemini-live",
            "--key",
            "none",
            "--mic-cmd",
            "true",
        ];
        match brain(&[&args[..], extra].concat()) {
            Ok(Brain::Realtime { listen, .. }) => listen,
            _ => panic!("not a realtime brain"),
        }
    };
    assert_eq!(realtime(&[]), Listen::Stop);
    assert!(
        !brain(&[
            "--provider",
            "openai-realtime",
            "--key",
            "none",
            "--mic-cmd",
            "true"
        ])
        .unwrap()
        .steers()
    );
    let args = [
        "--provider",
        "openai-realtime",
        "--key",
        "none",
        "--mic-cmd",
        "true",
        "--listen",
        "steer",
    ];
    assert!(
        brain(&args).unwrap().steers(),
        "an external driver must declare simulated=true"
    );
    let steer = realtime(&["--listen", "steer", "--steer-due-ms", "800"]);
    assert_eq!(
        steer,
        Listen::Steer {
            due: Duration::from_millis(800)
        }
    );
}

#[test]
fn cli_g1d_drawer_accepts_only_sim_and_rejects_other_backends() {
    for (robot_args, ok) in [
        (&["--robot", "sim"][..], true),
        (&["--robot", "launcher"][..], false),
        (&["--robot", "dds"][..], false),
        (&["--robot", "ext", "--driver-cmd", "true"][..], false),
    ] {
        let mut args = vec!["efferent", "run", "--pack", "g1d-drawer"];
        args.extend_from_slice(robot_args);
        let cli = Cli::parse_from(args);
        let Command::Run { common, .. } = cli.command else {
            unreachable!()
        };
        assert!(common.pack == PackKind::G1dDrawer);
        assert_eq!(common.pack.name(), "g1d-drawer");
        let res = check_pack_robot(common.pack, common.robot.robot);
        assert_eq!(res.is_ok(), ok, "{robot_args:?}: {res:?}");
        if !ok {
            assert!(
                res.unwrap_err()
                    .contains("--pack g1d-drawer runs only on --robot sim"),
                "{robot_args:?}"
            );
        }
    }
    let serve = Cli::parse_from([
        "efferent",
        "serve",
        "--pack",
        "g1d-drawer",
        "--robot",
        "launcher",
    ]);
    let Command::Serve { common, .. } = serve.command else {
        unreachable!()
    };
    assert!(check_pack_robot(common.pack, common.robot.robot).is_err());
}

#[test]
fn cli_g1_bimanual_accepts_only_ext_on_run_and_serve() {
    for command in ["run", "serve"] {
        for (robot_args, ok) in [
            (&["--robot", "ext", "--driver-cmd", "true"][..], true),
            (&["--robot", "sim"][..], false),
            (&["--robot", "launcher"][..], false),
            (&["--robot", "dds"][..], false),
        ] {
            let mut args = vec!["efferent", command, "--pack", "g1-bimanual"];
            args.extend_from_slice(robot_args);
            let common = match Cli::parse_from(args).command {
                Command::Run { common, .. } | Command::Serve { common, .. } => common,
                _ => unreachable!(),
            };
            assert!(common.pack == PackKind::G1Bimanual);
            assert_eq!(common.pack.name(), "g1-bimanual");
            let res = check_pack_robot(common.pack, common.robot.robot);
            assert_eq!(res.is_ok(), ok, "{command} {robot_args:?}: {res:?}");
            if let Err(e) = res {
                assert!(
                    e.contains("--pack g1-bimanual runs only on --robot ext"),
                    "{e}"
                );
            }
        }
    }
}

#[test]
fn g1_bimanual_needs_a_driver_that_declares_simulated() {
    let e = check_pack_driver(PackKind::G1Bimanual, false).unwrap_err();
    assert!(e.contains("capabilities.simulated=true"), "{e}");
    assert!(check_pack_driver(PackKind::G1Bimanual, true).is_ok());
    // other packs keep their own rules for external drivers
    for pack in [
        PackKind::Tabletop,
        PackKind::Ur,
        PackKind::G1d,
        PackKind::G1dDrawer,
    ] {
        assert!(check_pack_driver(pack, false).is_ok());
    }
}

#[test]
fn strike_requires_simulated_ext_on_run_and_serve_even_with_hardware_ack() {
    for command in ["run", "serve"] {
        for robot in ["sim", "launcher", "dds", "ext"] {
            let mut args = vec!["efferent", command, "--pack", "strike", "--robot", robot];
            if robot == "ext" {
                args.extend(["--driver-cmd", "true", "--hardware-ack"]);
            }
            let common = match Cli::parse_from(args).command {
                Command::Run { common, .. } | Command::Serve { common, .. } => common,
                _ => unreachable!(),
            };
            assert_eq!(common.pack.name(), "strike");
            assert_eq!(
                check_pack_robot(common.pack, common.robot.robot).is_ok(),
                robot == "ext"
            );
            assert!(
                check_pack_driver(common.pack, false)
                    .unwrap_err()
                    .contains("simulated=true")
            );
            assert!(check_pack_driver(common.pack, true).is_ok());
        }
    }
}

#[test]
fn universal_requires_simulated_ext_on_run_and_serve_even_with_hardware_ack() {
    for command in ["run", "serve"] {
        for robot in ["sim", "launcher", "dds", "ext"] {
            let mut args = vec!["efferent", command, "--pack", "universal", "--robot", robot];
            if robot == "ext" {
                args.extend(["--driver-cmd", "true", "--hardware-ack"]);
            }
            let common = match Cli::parse_from(args).command {
                Command::Run { common, .. } | Command::Serve { common, .. } => common,
                _ => unreachable!(),
            };
            assert_eq!(common.pack.name(), "universal");
            assert_eq!(
                check_pack_robot(common.pack, common.robot.robot).is_ok(),
                robot == "ext"
            );
            assert!(
                check_pack_driver(common.pack, false)
                    .unwrap_err()
                    .contains("simulated=true")
            );
            assert!(check_pack_driver(common.pack, true).is_ok());
        }
    }
}

#[test]
fn room_tidy_defaults_to_vision_and_requires_simulated_ext() {
    for command in ["run", "serve"] {
        for robot in ["ext", "sim", "dds", "launcher"] {
            let mut args = vec!["efferent", command, "--pack", "room_tidy", "--robot", robot];
            if robot == "ext" {
                args.extend(["--driver-cmd", "true", "--hardware-ack"]);
            }
            let common = match Cli::parse_from(args).command {
                Command::Run { common, .. } | Command::Serve { common, .. } => common,
                _ => unreachable!(),
            };
            assert_eq!(common.pack.name(), "room_tidy");
            assert_eq!(common.perception, Perception::Vision);
            assert_eq!(
                check_pack_robot(common.pack, common.robot.robot).is_ok(),
                robot == "ext"
            );
            assert!(check_pack_driver(common.pack, false).is_err());
        }
    }
}

#[test]
fn run_and_serve_select_room_control_without_changing_the_default() {
    for command in ["run", "serve"] {
        for control in [None, Some("skill"), Some("raw")] {
            let mut args = vec![
                "efferent",
                command,
                "--pack",
                "room_tidy",
                "--robot",
                "ext",
                "--driver-cmd",
                "true",
            ];
            if let Some(mode) = control {
                args.extend(["--control", mode]);
            }
            let common = match Cli::try_parse_from(args).unwrap().command {
                Command::Run { common, .. } | Command::Serve { common, .. } => common,
                _ => unreachable!(),
            };
            assert_eq!(
                common.control,
                if control == Some("raw") {
                    Control::Raw
                } else {
                    Control::Skill
                }
            );
            assert_eq!(common.perception, Perception::Vision);
        }
    }
}
