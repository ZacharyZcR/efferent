//! The Unitree DDS robot driver: arm motion over rt/lowcmd / rt/lowstate, the same messages as the real robot.

#[cfg(feature = "dds")]
pub mod cyclone;
pub mod driver;
pub mod g1d;
pub mod msg;

#[cfg(feature = "dds")]
pub use open::open_simulator;

#[cfg(feature = "dds")]
mod open {
    use std::path::Path;
    use std::sync::Arc;

    use super::cyclone::CycloneBus;
    use super::driver::{Config, DdsRobot, check_simulator};
    use super::g1d::Body;
    use crate::Error;
    use crate::log::Log;
    use crate::robot::{IsaacLauncher, TCP_OFFSET};
    use crate::teleimager::Teleimager;

    /// The DDS driver on the simulator: the launcher (at `launcher`) releases the arms and stays the source of
    /// objects, and of camera frames unless `teleimager` names the image server's host; the arms are then
    /// driven over DDS.
    pub async fn open_simulator(
        launcher: &str,
        teleimager: Option<&str>,
        domain: u32,
        iface: &str,
        urdf: &Path,
        trace: Arc<Log>,
    ) -> Result<DdsRobot, Error> {
        check_simulator(domain, iface)?;
        let text = std::fs::read_to_string(urdf)
            .map_err(|e| Error::new(format!("{}: {e}", urdf.display())))?;
        let body = Body::g1d(&text, TCP_OFFSET)?;
        let camera = match teleimager {
            Some(host) => Some(Teleimager::connect(host).await?),
            None => None,
        };
        let perception = IsaacLauncher::perception(launcher)?;
        perception.release().await?;
        let bus = CycloneBus::new(domain, iface)?;
        DdsRobot::start(
            Box::new(bus),
            body,
            Config::default(),
            Some(perception),
            Some(trace),
        )
        .map(|robot| robot.with_camera(camera))
    }
}
