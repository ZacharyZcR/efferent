//! Command-line options shared by `efferent` and `efferent-eval`: robot backend and chat model.

use std::path::PathBuf;
#[cfg(feature = "dds")]
use std::sync::Arc;

use clap::{Args, ValueEnum};

use crate::dds::driver::HardwareGuardrails;
use crate::model::{Api, Chat, Endpoint, Key, Messages};
use crate::session::Listen;

#[derive(Clone, Copy, ValueEnum)]
enum ListenMode {
    Stop,
    Steer,
}

#[derive(Args)]
pub struct ListenArgs {
    /// Stop on every utterance (default). Simulator-only steer keeps moving during speech
    /// without stop words. Hardware requires --listen stop.
    #[arg(long, value_enum, default_value_t = ListenMode::Stop)]
    listen: ListenMode,
    /// Maximum time to answer while moving in steer mode (100 to 10000 ms).
    #[arg(long, value_name = "ms", default_value_t = 1500, value_parser = clap::value_parser!(u64).range(100..=10000))]
    steer_due_ms: u64,
}

impl ListenArgs {
    pub fn validate(&self, hardware: bool) -> Result<(), String> {
        if hardware && matches!(self.listen, ListenMode::Steer) {
            return Err("--listen steer is simulator-only; hardware requires --listen stop".into());
        }
        Ok(())
    }

    pub fn mode(&self) -> Listen {
        match self.listen {
            ListenMode::Stop => Listen::Stop,
            ListenMode::Steer => Listen::Steer {
                due: std::time::Duration::from_millis(self.steer_due_ms),
            },
        }
    }
}

#[derive(Args)]
pub struct RobotArgs {
    /// `launcher`: arms through the launcher's move_ee. `dds`: arms over Unitree DDS (rt/lowcmd), objects
    /// still read from the launcher (needs a build with --features dds). `sim`: built-in deterministic
    /// in-process simulator (no GPU or launcher needed). `ext`: external driver process speaking stdio
    /// JSONL v1 (needs --driver-cmd; see docs/driver-protocol.md).
    #[arg(long, value_enum, default_value_t = RobotKind::Launcher)]
    pub robot: RobotKind,
    /// External driver command for `--robot ext` (launched via `sh -c`), speaking stdio JSONL v1.
    #[arg(long)]
    pub driver_cmd: Option<String>,
    /// Where `look` gets its frames with `--robot dds`: `launcher`, or `teleimager:<host>` for Unitree's image
    /// server (ZMQ, config port 60000), as on the real robot.
    #[arg(long, default_value = "launcher", value_parser = camera_source)]
    pub camera: CameraSource,
    /// DDS domain (the simulator: 1).
    #[arg(long, default_value_t = 1)]
    pub dds_domain: u32,
    /// Network interface of the DDS traffic (the simulator: lo).
    #[arg(long, default_value = "lo")]
    pub dds_iface: String,
    /// The robot's URDF (G1-D with Dex1), for the DDS driver's kinematics.
    #[arg(long)]
    pub urdf: Option<PathBuf>,
    /// The camera calibration file (uniclib) for `--robot dds` with teleimager frames: each frame's geometry is
    /// then computed from it and the joints on rt/lowstate instead of asked from the launcher.
    #[arg(long, requires = "urdf")]
    pub camera_calib: Option<PathBuf>,
    /// Take the wrist cameras' hand-eye result from this calibration file (made on another robot with the same
    /// gripper), carried over by that robot's URDF (`--wrist-calib-urdf`), as the simulator does for the G1-D.
    #[arg(long, requires_all = ["camera_calib", "wrist_calib_urdf"])]
    pub wrist_calib: Option<PathBuf>,
    #[arg(long, requires = "wrist_calib")]
    pub wrist_calib_urdf: Option<PathBuf>,
    /// Hardware mode: lifts the DDS simulator lock (domain 1 on lo) under speed, acceleration and workspace
    /// limits, runs the pre-flight checks before the first model turn, and refuses --no-approval
    /// (docs/dds.md#hardware-mode). Nothing has run on a real robot yet.
    #[arg(long)]
    pub hardware_ack: bool,
    /// JSON file with the hardware-mode limits of `--robot dds`, each at most the built-in ceiling; default: the
    /// conservative limits.
    #[arg(long, requires = "hardware_ack")]
    pub hardware_limits: Option<PathBuf>,
}

#[derive(Clone)]
pub enum CameraSource {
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
pub enum RobotKind {
    Launcher,
    Dds,
    Sim,
    Ext,
}

impl RobotArgs {
    /// The teleimager host, if frames come from it; only with `--robot dds`.
    pub fn teleimager(&self) -> Result<Option<String>, String> {
        match &self.camera {
            CameraSource::Teleimager(_) if self.robot != RobotKind::Dds => {
                Err("--camera teleimager:<host> needs --robot dds".into())
            }
            CameraSource::Teleimager(host) => Ok(Some(host.clone())),
            CameraSource::Launcher => Ok(None),
        }
    }

    pub fn name(&self) -> &'static str {
        match self.robot {
            RobotKind::Launcher => "launcher",
            RobotKind::Dds => "dds",
            RobotKind::Sim => "sim",
            RobotKind::Ext => "ext",
        }
    }

    /// Hardware mode's limits: `None` without --hardware-ack, else those of --hardware-limits or the
    /// conservative ones, checked against the ceiling. Hardware mode needs motion approval on the terminal.
    pub fn hardware(&self, approval: bool) -> Result<Option<HardwareGuardrails>, String> {
        if !self.hardware_ack {
            return Ok(None);
        }
        if !approval {
            return Err(
                "--hardware-ack needs motion approval on the terminal: no --no-approval".into(),
            );
        }
        let limits = match &self.hardware_limits {
            None => HardwareGuardrails::CONSERVATIVE,
            Some(_) if self.robot != RobotKind::Dds => {
                return Err(
                    "--hardware-limits applies to --robot dds; other drivers keep their own limits"
                        .into(),
                );
            }
            Some(path) => {
                let text = std::fs::read_to_string(path)
                    .map_err(|e| format!("{}: {e}", path.display()))?;
                serde_json::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))?
            }
        };
        limits.check().map_err(|e| e.to_string())?;
        Ok(Some(limits))
    }

    /// Launch the external stdio JSONL driver configured by `--driver-cmd`.
    pub async fn open_ext(&self) -> Result<crate::ext::ExtRobot, String> {
        let cmd = self
            .driver_cmd
            .as_deref()
            .filter(|s| !s.trim().is_empty())
            .ok_or("--robot ext needs --driver-cmd")?;
        crate::ext::ExtRobot::start(cmd)
            .await
            .map_err(|e| e.to_string())
    }

    /// The DDS driver, its trace written to `trace`: on the simulator, or under `hardware`'s limits. The launcher
    /// releases the arms.
    #[cfg(feature = "dds")]
    pub async fn open_dds(
        &self,
        launcher: &str,
        trace: &std::path::Path,
        hardware: Option<&HardwareGuardrails>,
    ) -> Result<crate::dds::driver::DdsRobot, String> {
        let log =
            crate::log::Log::create(trace).map_err(|e| format!("{}: {e}", trace.display()))?;
        self.open_dds_logged(launcher, log, hardware).await
    }

    /// Let serve supply a nonblocking trace that never prints to stdout.
    #[cfg(feature = "dds")]
    pub async fn open_dds_logged(
        &self,
        launcher: &str,
        log: crate::log::Log,
        hardware: Option<&HardwareGuardrails>,
    ) -> Result<crate::dds::driver::DdsRobot, String> {
        let urdf = self.urdf.as_ref().ok_or("--robot dds needs --urdf")?;
        let teleimager = self.teleimager()?;
        if self.camera_calib.is_some() && teleimager.is_none() {
            return Err("--camera-calib needs --camera teleimager:<host>".into());
        }
        let calib = crate::dds::CameraCalib {
            file: self.camera_calib.as_deref(),
            wrist: self
                .wrist_calib
                .as_deref()
                .zip(self.wrist_calib_urdf.as_deref()),
        };
        crate::dds::open(
            launcher,
            teleimager.as_deref(),
            calib,
            self.dds_domain,
            &self.dds_iface,
            hardware,
            urdf,
            Arc::new(log),
        )
        .await
        .map_err(|e| e.to_string())
    }
}

/// `auth:<entry>` (in ~/.pi/agent/auth.json), `env:<VAR>` or `none`. The key itself is never printed.
pub fn key(source: &str) -> Result<Option<Key>, String> {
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

#[derive(Args)]
pub struct ModelArgs {
    /// `deepseek`, `openai` for any OpenAI-compatible chat API (needs --base-url and --model),
    /// `anthropic` for the Anthropic Messages API (default base URL https://api.anthropic.com, model
    /// claude-opus-5-5), `openai-realtime` for the OpenAI Realtime speech API (default URL
    /// wss://api.openai.com/v1/realtime, model gpt-realtime), or `gemini-live` for the Gemini Live speech API
    /// (default URL wss://generativelanguage.googleapis.com/ws/...BidiGenerateContent, model gemini-live-1).
    /// The realtime providers are for `efferent run` only, with --mic-cmd.
    #[arg(long, value_enum, default_value_t = Provider::Deepseek)]
    provider: Provider,
    /// Base URL of the API; `/chat/completions` (`/v1/messages` for anthropic) is appended. For
    /// openai-realtime, the WebSocket URL (`?model=` is appended); for gemini-live, the WebSocket URL.
    #[arg(long)]
    base_url: Option<String>,
    /// Model name sent to the API.
    #[arg(long)]
    model: Option<String>,
    /// Where the key comes from: `auth:<entry>` (~/.pi/agent/auth.json), `env:<VAR>` or `none`.
    /// Default: `auth:deepseek` for deepseek, `none` for openai, `env:ANTHROPIC_API_KEY` for anthropic,
    /// `env:OPENAI_API_KEY` for openai-realtime, `env:GEMINI_API_KEY` for gemini-live.
    #[arg(long)]
    key: Option<String>,
    /// Extra request header, `Name: value`. Repeatable.
    #[arg(long = "header")]
    headers: Vec<String>,
    /// JSON object merged into every request body, e.g. '{"reasoning_effort":"low"}' (for
    /// openai-realtime, into the session; for gemini-live, into the setup).
    #[arg(long)]
    extra: Option<String>,
}

#[derive(Clone, Copy, ValueEnum)]
enum Provider {
    Deepseek,
    Openai,
    Anthropic,
    OpenaiRealtime,
    GeminiLive,
}

/// Which realtime speech API.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Realtime {
    OpenAi,
    GeminiLive,
}

impl ModelArgs {
    pub fn provider(&self) -> &'static str {
        match self.provider {
            Provider::Deepseek => "deepseek",
            Provider::Openai => "openai",
            Provider::Anthropic => "anthropic",
            Provider::OpenaiRealtime => "openai-realtime",
            Provider::GeminiLive => "gemini-live",
        }
    }

    /// The realtime speech API and its endpoint, if the provider is one.
    pub fn realtime(&self) -> Result<Option<(Realtime, Endpoint)>, String> {
        let api = match self.provider {
            Provider::OpenaiRealtime => Realtime::OpenAi,
            Provider::GeminiLive => Realtime::GeminiLive,
            _ => return Ok(None),
        };
        self.endpoint().map(|e| Some((api, e)))
    }

    pub fn model(&self) -> Result<Api, String> {
        let endpoint = self.endpoint()?;
        match self.provider {
            Provider::Anthropic => Messages::new(endpoint).map(Api::Messages),
            Provider::Deepseek | Provider::Openai => Chat::new(endpoint).map(Api::Chat),
            Provider::OpenaiRealtime | Provider::GeminiLive => {
                return Err(format!(
                    "--provider {} is a realtime speech model, not a chat model",
                    self.provider()
                ));
            }
        }
        .map_err(|e| e.to_string())
    }

    fn endpoint(&self) -> Result<Endpoint, String> {
        let default_key = match self.provider {
            Provider::Deepseek => "auth:deepseek",
            Provider::Openai => "none",
            Provider::Anthropic => "env:ANTHROPIC_API_KEY",
            Provider::OpenaiRealtime => "env:OPENAI_API_KEY",
            Provider::GeminiLive => "env:GEMINI_API_KEY",
        };
        let key = key(self.key.as_deref().unwrap_or(default_key))?;
        let mut endpoint = match self.provider {
            Provider::Deepseek => Endpoint::deepseek(key.ok_or("deepseek needs a key")?),
            Provider::Openai => Endpoint::openai("", "", key),
            Provider::Anthropic => Endpoint::anthropic(key),
            Provider::OpenaiRealtime => {
                use crate::realtime::openai::{MODEL, URL};
                Endpoint::openai(URL, MODEL, key)
            }
            Provider::GeminiLive => {
                use crate::realtime::gemini::{MODEL, URL};
                Endpoint::openai(URL, MODEL, key)
            }
        };
        if let Some(base_url) = &self.base_url {
            endpoint.base_url.clone_from(base_url);
        }
        if let Some(model) = &self.model {
            endpoint.model.clone_from(model);
        }
        if endpoint.base_url.is_empty() || endpoint.model.is_empty() {
            return Err("--provider openai needs --base-url and --model".into());
        }
        for header in &self.headers {
            let (name, value) = header
                .split_once(':')
                .ok_or("--header needs the form 'Name: value'")?;
            endpoint
                .headers
                .push((name.trim().into(), value.trim().into()));
        }
        if let Some(extra) = &self.extra {
            let extra: serde_json::Value =
                serde_json::from_str(extra).map_err(|e| format!("--extra: {e}"))?;
            let serde_json::Value::Object(extra) = extra else {
                return Err("--extra must be a JSON object".into());
            };
            endpoint.extra.extend(extra);
        }
        Ok(endpoint)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use clap::Parser;

    #[derive(Parser)]
    struct Cli {
        #[command(flatten)]
        model: ModelArgs,
        #[command(flatten)]
        listening: ListenArgs,
    }

    #[test]
    fn steer_is_opt_in_and_bounded() {
        let mode = |args: &[&str]| Cli::try_parse_from(args).map(|c| c.listening.mode());
        assert_eq!(mode(&["run"]).unwrap(), Listen::Stop);
        assert_eq!(
            mode(&["run", "--listen", "steer"]).unwrap(),
            Listen::Steer {
                due: std::time::Duration::from_millis(1500)
            }
        );
        for ms in ["99", "10001"] {
            assert!(mode(&["run", "--steer-due-ms", ms]).is_err());
        }
        for ms in ["100", "10000"] {
            assert!(mode(&["run", "--steer-due-ms", ms]).is_ok());
        }
    }

    #[test]
    fn openai_defaults_to_no_key_and_accepts_request_options() {
        let args = Cli::parse_from([
            "eval",
            "--provider",
            "openai",
            "--base-url",
            "http://localhost:8000/v1",
            "--model",
            "test-model",
            "--header",
            "X-One: a",
            "--header",
            "X-Two: b:c",
            "--extra",
            r#"{"temperature":0.3}"#,
        ])
        .model;
        assert_eq!(args.provider(), "openai");
        let endpoint = args.endpoint().unwrap();
        assert!(endpoint.key.is_none());
        assert_eq!(endpoint.base_url, "http://localhost:8000/v1");
        assert_eq!(endpoint.model, "test-model");
        assert_eq!(
            endpoint.headers,
            [("X-One".into(), "a".into()), ("X-Two".into(), "b:c".into())]
        );
        assert_eq!(endpoint.extra["temperature"], 0.3);
    }

    #[test]
    fn anthropic_has_defaults_and_rejects_reserved_extra() {
        let args = Cli::parse_from(["eval", "--provider", "anthropic", "--key", "none"]).model;
        assert_eq!(args.provider(), "anthropic");
        let endpoint = args.endpoint().unwrap();
        assert_eq!(endpoint.base_url, "https://api.anthropic.com");
        assert_eq!(endpoint.model, "claude-opus-5-5");
        assert!(matches!(args.model(), Ok(Api::Messages(_))));
        for field in ["model", "messages", "tools", "stream", "system"] {
            let extra = format!(r#"{{"{field}":1}}"#);
            let args = Cli::parse_from([
                "eval",
                "--provider",
                "anthropic",
                "--key",
                "none",
                "--extra",
                &extra,
            ])
            .model;
            let err = args.model().err().unwrap();
            assert!(err.contains(field), "{err}");
        }
        let plain = Cli::parse_from([
            "eval",
            "--provider",
            "anthropic",
            "--key",
            "none",
            "--header",
            "X-Api-Key: secret",
            "--base-url",
            "http://10.1.1.5:8080",
        ])
        .model;
        assert!(
            plain.model().is_err(),
            "a key header over plain remote http"
        );
    }

    #[derive(Parser)]
    struct RobotCli {
        #[command(flatten)]
        robot: RobotArgs,
    }

    fn robot(args: &[&str]) -> RobotArgs {
        RobotCli::parse_from(std::iter::once("run").chain(args.iter().copied())).robot
    }

    fn limits_file(tag: &str, json: &str) -> PathBuf {
        let path = std::env::temp_dir().join(format!(
            "efferent-hw-limits-{tag}-{}.json",
            std::process::id()
        ));
        std::fs::write(&path, json).unwrap();
        path
    }

    #[test]
    fn hardware_mode_is_explicit_and_refuses_no_approval() {
        for kind in ["dds", "sim", "ext", "launcher"] {
            assert_eq!(robot(&["--robot", kind]).hardware(false), Ok(None));
            assert_eq!(robot(&["--robot", kind]).hardware(true), Ok(None));
            let ack = robot(&["--robot", kind, "--hardware-ack"]);
            let e = ack.hardware(false).unwrap_err();
            assert!(e.contains("--no-approval"), "{e}");
            assert_eq!(
                ack.hardware(true),
                Ok(Some(HardwareGuardrails::CONSERVATIVE))
            );
        }
        assert!(
            RobotCli::try_parse_from(["run", "--hardware-limits", "x.json"]).is_err(),
            "--hardware-limits needs --hardware-ack"
        );
    }

    #[test]
    fn hardware_limits_above_the_ceiling_are_refused() {
        let ok = limits_file(
            "ok",
            r#"{"max_speed":0.2,"max_accel":0.4,"lin_speed":0.04,"lin_accel":0.1,"ang_speed":0.2,
                "workspace":[[0.3,0.6],[-0.3,0.3],[0.7,1.0]]}"#,
        );
        let fast = limits_file(
            "fast",
            r#"{"max_speed":0.2,"max_accel":0.4,"lin_speed":0.25,"lin_accel":0.1,"ang_speed":0.2,
                "workspace":[[0.3,0.6],[-0.3,0.3],[0.7,1.0]]}"#,
        );
        let wide = limits_file(
            "wide",
            r#"{"max_speed":0.2,"max_accel":0.4,"lin_speed":0.04,"lin_accel":0.1,"ang_speed":0.2,
                "workspace":[[0.0,0.6],[-0.3,0.3],[0.7,1.0]]}"#,
        );
        let unknown = limits_file(
            "unknown",
            r#"{"max_speed":0.2,"max_accel":0.4,"lin_speed":0.04,"lin_accel":0.1,"ang_speed":0.2,
                "workspace":[[0.3,0.6],[-0.3,0.3],[0.7,1.0]],"follow":9}"#,
        );
        let partial = limits_file("partial", r#"{"max_speed":0.2}"#);
        let with = |path: &PathBuf, kind: &str| {
            let path = path.to_str().unwrap();
            robot(&["--robot", kind, "--hardware-ack", "--hardware-limits", path]).hardware(true)
        };
        let limits = with(&ok, "dds").unwrap().unwrap();
        assert_eq!((limits.max_speed, limits.lin_speed), (0.2, 0.04));
        for (path, why) in [
            (&fast, "lin_speed"),
            (&wide, "workspace"),
            (&unknown, "unknown field"),
            (&partial, "missing field"),
        ] {
            let e = with(path, "dds").unwrap_err();
            assert!(e.contains(why), "{e}");
        }
        let e = with(&ok, "ext").unwrap_err();
        assert!(e.contains("applies to --robot dds"), "{e}");
        for path in [ok, fast, wide, unknown, partial] {
            let _ = std::fs::remove_file(path);
        }
    }

    #[test]
    fn openai_realtime_has_defaults_and_is_not_a_chat_model() {
        let args = Cli::parse_from(["run", "--provider", "openai-realtime", "--key", "none"]).model;
        assert_eq!(args.provider(), "openai-realtime");
        let (api, endpoint) = args.realtime().unwrap().unwrap();
        assert_eq!(api, Realtime::OpenAi);
        assert_eq!(endpoint.base_url, "wss://api.openai.com/v1/realtime");
        assert_eq!(endpoint.model, "gpt-realtime");
        assert!(args.model().is_err());
        let chat = Cli::parse_from(["run", "--key", "none"]).model;
        assert!(chat.realtime().unwrap().is_none());
    }

    #[test]
    fn gemini_live_has_defaults_and_is_not_a_chat_model() {
        let args = Cli::parse_from(["run", "--provider", "gemini-live", "--key", "none"]).model;
        assert_eq!(args.provider(), "gemini-live");
        let (api, endpoint) = args.realtime().unwrap().unwrap();
        assert_eq!(api, Realtime::GeminiLive);
        assert!(
            endpoint
                .base_url
                .starts_with("wss://generativelanguage.googleapis.com/ws/")
        );
        assert_eq!(endpoint.model, "gemini-live-1");
        assert!(endpoint.key.is_none());
        let err = args.model().err().unwrap();
        assert!(err.contains("gemini-live"), "{err}");
        let custom = Cli::parse_from([
            "run",
            "--provider",
            "gemini-live",
            "--key",
            "none",
            "--base-url",
            "ws://127.0.0.1:9/live",
            "--model",
            "gemini-4-live",
        ])
        .model;
        let (_, endpoint) = custom.realtime().unwrap().unwrap();
        assert_eq!(endpoint.base_url, "ws://127.0.0.1:9/live");
        assert_eq!(endpoint.model, "gemini-4-live");
    }

    #[test]
    fn deepseek_is_the_default_and_needs_a_key() {
        let args = Cli::parse_from(["eval", "--key", "none"]).model;
        assert_eq!(args.provider(), "deepseek");
        assert_eq!(args.endpoint().unwrap_err(), "deepseek needs a key");
    }
}
