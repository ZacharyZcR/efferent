//! Command-line options shared by `efferent` and `efferent-eval`: which robot backend to drive, and where the
//! model key comes from.

use std::path::PathBuf;
#[cfg(feature = "dds")]
use std::sync::Arc;

use clap::{Args, ValueEnum};

use crate::model::Key;

#[derive(Args)]
pub struct RobotArgs {
    /// `launcher`: arms through the launcher's move_ee. `dds`: arms over Unitree DDS (rt/lowcmd), objects
    /// still read from the launcher (needs a build with --features dds).
    #[arg(long, value_enum, default_value_t = RobotKind::Launcher)]
    pub robot: RobotKind,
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
        }
    }

    /// The DDS driver on the simulator, its trace written to `trace`. The launcher releases the arms.
    #[cfg(feature = "dds")]
    pub async fn open_dds(
        &self,
        launcher: &str,
        trace: &std::path::Path,
    ) -> Result<crate::dds::driver::DdsRobot, String> {
        let urdf = self.urdf.as_ref().ok_or("--robot dds needs --urdf")?;
        let log =
            crate::log::Log::create(trace).map_err(|e| format!("{}: {e}", trace.display()))?;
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
        crate::dds::open_simulator(
            launcher,
            teleimager.as_deref(),
            calib,
            self.dds_domain,
            &self.dds_iface,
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
