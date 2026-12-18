//! The Unitree DDS robot driver: arm motion over rt/lowcmd / rt/lowstate, the same messages as the real robot.

#[cfg(feature = "dds")]
pub mod cyclone;
pub mod driver;
pub mod g1d;
pub mod msg;
pub mod rig;

#[cfg(feature = "dds")]
pub use connect::{CameraCalib, open};

#[cfg(feature = "dds")]
mod connect {
    use std::path::Path;
    use std::sync::Arc;

    use super::cyclone::CycloneBus;
    use super::driver::{DdsRobot, HardwareGuardrails, configure};
    use super::g1d::Body;
    use crate::Error;
    use crate::log::Log;
    use crate::robot::{IsaacLauncher, TCP_OFFSET};
    use crate::teleimager::Teleimager;
    use crate::vision::Calibration;

    use super::rig::{BorrowedWrists, Rig};

    /// Where the camera geometry comes from: `file` (the calibration file; `None`: from the launcher), and
    /// optionally the wrist hand-eye borrowed from another robot's file and URDF.
    pub struct CameraCalib<'a> {
        pub file: Option<&'a Path>,
        pub wrist: Option<(&'a Path, &'a Path)>,
    }

    fn read(path: &Path) -> Result<String, Error> {
        std::fs::read_to_string(path).map_err(|e| Error::new(format!("{}: {e}", path.display())))
    }

    fn rig(body: &Body, calib: &CameraCalib) -> Result<Option<Rig>, Error> {
        let Some(file) = calib.file else {
            return Ok(None);
        };
        let own = Calibration::parse(&read(file)?)?;
        let borrowed = match calib.wrist {
            Some((file, urdf)) => Some((
                Calibration::parse(&read(file)?)?,
                crate::kin::Kinematics::from_urdf(&read(urdf)?)?,
            )),
            None => None,
        };
        let borrowed = borrowed
            .as_ref()
            .map(|(calibration, urdf)| BorrowedWrists { calibration, urdf });
        Rig::new(body, &own, borrowed).map(Some)
    }

    /// The DDS driver: the launcher (at `launcher`) releases the arms and stays the source of objects, and of
    /// camera frames unless `teleimager` names the image server's host; the arms are then driven over DDS. Only
    /// the simulator (domain 1 on lo), unless `hardware` gives hardware mode's limits.
    #[allow(clippy::too_many_arguments)]
    pub async fn open(
        launcher: &str,
        teleimager: Option<&str>,
        calib: CameraCalib<'_>,
        domain: u32,
        iface: &str,
        hardware: Option<&HardwareGuardrails>,
        urdf: &Path,
        trace: Arc<Log>,
    ) -> Result<DdsRobot, Error> {
        let config = configure(domain, iface, hardware)?;
        let body = Body::g1d(&read(urdf)?, TCP_OFFSET)?;
        let rig = rig(&body, &calib)?;
        let camera = match teleimager {
            Some(host) => Some(Teleimager::connect(host).await?),
            None => None,
        };
        let perception = IsaacLauncher::perception(launcher)?;
        perception.release().await?;
        let bus = CycloneBus::new(domain, iface)?;
        DdsRobot::start(Box::new(bus), body, config, Some(perception), Some(trace))
            .map(|robot| robot.with_camera(camera).with_rig(rig))
    }
}
