//! Scene files select a supported arm layout. Capabilities follow the layout and peripherals.
use std::path::Path;

use serde::Deserialize;

use super::{SimObject, supermarket_objects, ur};
use crate::Error;
use crate::driver::Capabilities;
use crate::kin::Pose;
use crate::pack::g1d_supermarket::skills::WORKSPACE;
use crate::pack::ur_arm::skills::check_joints;
use crate::robot::g1d_capabilities;

pub(super) const REST_QUAT: [f64; 4] = [0.0, 0.031, 0.0, 0.9995];

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ArmPose {
    pos: [f64; 3],
    quat_xyzw: [f64; 4],
}

#[derive(Deserialize)]
#[serde(default, deny_unknown_fields)]
pub(super) struct G1d {
    arms: [ArmPose; 2],
    pub linear_mps: f64,
    pub angular_rad_s: f64,
    pub grip_duration_s: f64,
    pub grippers: bool,
    pub base: bool,
    /// Declare `Capabilities::one_hand_contact_at_a_time`, as the Isaac Sim backends do.
    pub one_hand_contact_at_a_time: bool,
    pub objects: Vec<SimObject>,
}

impl Default for G1d {
    fn default() -> Self {
        Self::with_objects(supermarket_objects())
    }
}

impl G1d {
    pub(super) fn with_objects(objects: Vec<SimObject>) -> Self {
        Self {
            arms: [0.15, -0.15].map(|y| ArmPose {
                pos: [0.42, y, 0.87],
                quat_xyzw: REST_QUAT,
            }),
            linear_mps: 0.035,
            angular_rad_s: 0.40,
            grip_duration_s: 1.5,
            grippers: true,
            base: true,
            one_hand_contact_at_a_time: false,
            objects,
        }
    }

    fn validate(&self) -> Result<(), Error> {
        for arm in &self.arms {
            let norm = arm.quat_xyzw.iter().map(|x| x * x).sum::<f64>().sqrt();
            let inside = arm
                .pos
                .iter()
                .zip(WORKSPACE)
                .all(|(v, (lo, hi))| (lo..=hi).contains(v));
            if !inside || (norm - 1.0).abs() >= 0.02 {
                return Err(Error::new("invalid G1-D initial pose"));
            }
        }
        let mut names = std::collections::HashSet::new();
        for o in &self.objects {
            if o.name.trim().is_empty() || !names.insert(&o.name) {
                return Err(Error::new("object names must be nonempty and unique"));
            }
            if o.half_height_m <= 0.0
                || !o
                    .pos_base
                    .iter()
                    .chain(&o.centre())
                    .all(|v| (v * 1e4).is_finite())
            {
                return Err(Error::new("invalid object geometry"));
            }
        }
        Ok(())
    }

    pub(super) fn initial_arms(&self) -> [Pose; 2] {
        self.arms
            .each_ref()
            .map(|a| Pose::from_xyzw(a.pos, a.quat_xyzw))
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Object {
    name: String,
    pos_base: [f64; 3],
    half_height_m: f64,
}

impl From<Object> for SimObject {
    fn from(o: Object) -> Self {
        Self::new(o.name, o.pos_base, o.half_height_m)
    }
}

#[derive(Deserialize)]
#[serde(default, deny_unknown_fields)]
pub(super) struct Ur {
    pub initial_q: [f64; 6],
    pub linear_mps: f64,
    pub angular_rad_s: f64,
    pub joint_rad_s: f64,
}

impl Default for Ur {
    fn default() -> Self {
        Self {
            initial_q: ur::home(),
            linear_mps: 0.1,
            angular_rad_s: 0.5,
            joint_rad_s: 0.3,
        }
    }
}

#[derive(Deserialize)]
#[serde(tag = "profile", rename_all = "lowercase")]
pub(super) enum Profile {
    G1d(G1d),
    Ur(Ur),
}

/// Validated scene for the built-in simulator. Omitted fields inherit the selected preset.
#[derive(Deserialize)]
#[serde(try_from = "Profile")]
pub struct SimScene(pub(super) Profile);

impl TryFrom<Profile> for SimScene {
    type Error = Error;

    fn try_from(profile: Profile) -> Result<Self, Error> {
        let rates = match &profile {
            Profile::G1d(g) => {
                g.validate()?;
                [g.linear_mps, g.angular_rad_s, g.grip_duration_s]
            }
            Profile::Ur(u) => {
                check_joints(u.initial_q).map_err(Error::new)?;
                [u.linear_mps, u.angular_rad_s, u.joint_rad_s]
            }
        };
        if !rates.iter().all(|v| *v > 0.0 && v.is_normal()) {
            return Err(Error::new(
                "speeds and durations must be finite and positive",
            ));
        }
        Ok(Self(profile))
    }
}

impl SimScene {
    pub fn supermarket() -> Self {
        Self(Profile::G1d(G1d::default()))
    }

    pub fn ur5e() -> Self {
        Self(Profile::Ur(Ur::default()))
    }

    pub fn load(path: impl AsRef<Path>) -> Result<Self, Error> {
        let path = path.as_ref();
        let file = std::fs::File::open(path)
            .map_err(|e| Error::new(format!("{}: {e}", path.display())))?;
        serde_json::from_reader(std::io::BufReader::new(file))
            .map_err(|e| Error::new(format!("{}: {e}", path.display())))
    }

    pub(super) fn capabilities(&self) -> Capabilities {
        let Profile::G1d(g) = &self.0 else {
            return ur::capabilities();
        };
        let mut caps = g1d_capabilities("sim", vec!["state".into(), "find".into()], g.base);
        caps.one_hand_contact_at_a_time = g.one_hand_contact_at_a_time;
        if !g.grippers {
            caps.commands.retain(|c| c.name != "grip");
        }
        if !g.base {
            caps.commands.retain(|c| c.name != "drive");
            if let Some(probe) = &mut caps.probe {
                probe.conflict = None;
            }
        }
        caps
    }
}
