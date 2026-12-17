//! The G1-D's kinematic model: the URDF of its body, the joints the driver reads (lift, waist) and moves (arms),
//! and the Dex1 TCP. Frames as the launcher's move_ee uses them: the robot base is the URDF root (AGV_link), the
//! TCP is the grasp centre in the Dex1 base link, `DEX1_TCP_X + tcp_offset` along its approach axis x.

use crate::Error;
use crate::kin::{self, Kinematics, Pose, Unreachable};
use crate::robot::Arm;

const ARM_JOINTS: [&str; 7] = [
    "shoulder_pitch",
    "shoulder_roll",
    "shoulder_yaw",
    "elbow",
    "wrist_roll",
    "wrist_pitch",
    "wrist_yaw",
];
/// Grasp centre in the Dex1 base link (arm_reach/robots/g1d.yaml of unitree_sim_isaaclab).
pub const DEX1_TCP_X: f64 = 0.105;
const LIFT_JOINTS: [&str; 2] = ["LZ_mt_Joint", "LZ_it_Joint"];
const WAIST_PITCH_JOINT: &str = "Yaw_Joint";
const WAIST_YAW_JOINT: &str = "torso_Joint";

/// Joints the driver reads but does not move.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Posture {
    /// Lift column height [m]; both stages extend equally.
    pub lift: f64,
    pub waist_pitch: f64,
    pub waist_yaw: f64,
}

pub fn side(arm: Arm) -> usize {
    match arm {
        Arm::Left => 0,
        Arm::Right => 1,
    }
}

pub struct Body {
    kin: Kinematics,
    arms: [kin::Arm; 2],
    lift: [usize; 2],
    waist_pitch: usize,
    waist_yaw: usize,
}

impl Body {
    pub fn g1d(urdf: &str, tcp_offset: f64) -> Result<Self, Error> {
        let kin = Kinematics::from_urdf(urdf)?;
        let tcp = Pose {
            p: [DEX1_TCP_X + tcp_offset, 0.0, 0.0],
            ..Pose::IDENTITY
        };
        let arm = |s: &str| {
            let joints = ARM_JOINTS.map(|j| format!("{s}_{j}_joint"));
            kin.arm(
                joints.each_ref().map(String::as_str),
                &format!("{s}_dex1_base_link"),
                tcp,
            )
        };
        Ok(Body {
            arms: [arm("left")?, arm("right")?],
            lift: [kin.joint(LIFT_JOINTS[0])?, kin.joint(LIFT_JOINTS[1])?],
            waist_pitch: kin.joint(WAIST_PITCH_JOINT)?,
            waist_yaw: kin.joint(WAIST_YAW_JOINT)?,
            kin,
        })
    }

    /// All joint values: the posture and both arms (left, right).
    pub fn q(&self, posture: &Posture, arms: &[[f64; 7]; 2]) -> Vec<f64> {
        let mut q = vec![0.0; self.kin.joint_count()];
        for &j in &self.lift {
            q[j] = posture.lift / 2.0;
        }
        q[self.waist_pitch] = posture.waist_pitch;
        q[self.waist_yaw] = posture.waist_yaw;
        for (arm, values) in self.arms.iter().zip(arms) {
            for (&j, &v) in arm.joints.iter().zip(values) {
                q[j] = v;
            }
        }
        q
    }

    pub fn set_arm(&self, q: &mut [f64], arm: Arm, values: &[f64; 7]) {
        for (&j, &v) in self.arms[side(arm)].joints.iter().zip(values) {
            q[j] = v;
        }
    }

    pub fn ik_near(
        &self,
        arm: Arm,
        q: &[f64],
        target: &Pose,
        margin: f64,
    ) -> Result<[f64; 7], Unreachable> {
        self.kin.ik_near(&self.arms[side(arm)], q, target, margin)
    }

    pub fn tcp(&self, q: &[f64], arm: Arm) -> Pose {
        self.kin.tcp(&self.arms[side(arm)], &self.kin.forward(q))
    }

    pub fn ik(
        &self,
        arm: Arm,
        q: &[f64],
        target: &Pose,
        margin: f64,
    ) -> Result<[f64; 7], Unreachable> {
        self.kin.ik(&self.arms[side(arm)], q, target, margin)
    }

    /// Index of a link of the URDF.
    pub fn link(&self, name: &str) -> Result<usize, Error> {
        self.kin.link(name)
    }

    /// Poses (base frame) of the links `links` at the joint values `q`.
    pub fn link_poses(&self, q: &[f64], links: &[usize]) -> Vec<Pose> {
        let frames = self.kin.forward(q);
        links.iter().map(|&l| frames.links[l]).collect()
    }

    /// Joint torques that hold both arms against gravity (left, right).
    pub fn gravity(&self, q: &[f64]) -> [[f64; 7]; 2] {
        let frames = self.kin.forward(q);
        self.arms.each_ref().map(|a| {
            let t = self.kin.gravity(&frames, &a.joints);
            std::array::from_fn(|k| t[k])
        })
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use serde_json::Value;

    pub fn test_body() -> Body {
        Body::g1d(&crate::kin::tests::test_urdf(), 0.008).unwrap()
    }

    #[test]
    fn the_test_body_has_a_tcp_below_each_shoulder() {
        let body = test_body();
        let posture = Posture {
            lift: 0.1,
            waist_pitch: 0.0,
            waist_yaw: 0.0,
        };
        let q = body.q(&posture, &[[0.0; 7]; 2]);
        let left = body.tcp(&q, Arm::Left);
        let right = body.tcp(&q, Arm::Right);
        assert!((left.p[1] - 0.15).abs() < 1e-9 && (right.p[1] + 0.15).abs() < 1e-9);
        // 0.62 m with a 0.1 m TCP (kin tests); here 0.105 + 0.008
        assert!((left.p[2] - 0.607).abs() < 1e-9, "{:?}", left.p);
    }

    /// FK against the launcher's get_ee_pose for the same joint values (instance 0, 2026-12-17, tcp_offset
    /// 0.008): needs the G1-D URDF, which is not in the repository. Set EFFERENT_G1D_URDF to
    /// unitree_sim_isaaclab/assets/urdf/g1_d_description/g1_d_with_dex1_1.urdf to run it.
    #[test]
    fn forward_kinematics_matches_the_launcher() {
        let Ok(path) = std::env::var("EFFERENT_G1D_URDF") else {
            eprintln!("skipped: EFFERENT_G1D_URDF is not set");
            return;
        };
        let body = Body::g1d(&std::fs::read_to_string(path).unwrap(), 0.008).unwrap();
        let poses: Vec<Value> =
            serde_json::from_str(include_str!("testdata/launcher_poses.json")).unwrap();
        let mut worst = (0.0f64, 0.0f64);
        let mut home = None;
        let mut ik_ms = 0f64;
        for pose in &poses {
            let j = &pose["joints"];
            let arm = |s: &str| ARM_JOINTS.map(|n| j[format!("{s}_{n}")].as_f64().unwrap());
            let posture = Posture {
                lift: pose["lift"].as_f64().unwrap(),
                waist_pitch: j["waist_pitch"].as_f64().unwrap(),
                waist_yaw: j["waist_yaw"].as_f64().unwrap(),
            };
            let q = body.q(&posture, &[arm("left"), arm("right")]);
            for (name, a) in [("left", Arm::Left), ("right", Arm::Right)] {
                let ee = &pose["ee"][name];
                let p: Vec<f64> = ee["pos"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .map(|v| v.as_f64().unwrap())
                    .collect();
                let quat: Vec<f64> = ee["quat_xyzw"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .map(|v| v.as_f64().unwrap())
                    .collect();
                let want =
                    Pose::from_xyzw([p[0], p[1], p[2]], [quat[0], quat[1], quat[2], quat[3]]);
                let (pos, rot) = body.tcp(&q, a).error_to(&want);
                worst = (worst.0.max(pos), worst.1.max(rot));
                // IK from the home pose back to the launcher's pose, inside the limits with the driver's margin
                let seed = home.get_or_insert_with(|| q.clone());
                let t = std::time::Instant::now();
                let sol = body
                    .ik(a, seed, &want, 0.05)
                    .unwrap_or_else(|e| panic!("{name}: {e:?}"));
                ik_ms = ik_ms.max(t.elapsed().as_secs_f64() * 1e3);
                let arm = &body.arms[side(a)];
                for ((v, lo), hi) in sol.iter().zip(arm.lower).zip(arm.upper) {
                    assert!(*v >= lo + 0.05 - 1e-9 && *v <= hi - 0.05 + 1e-9);
                }
                let mut q2 = seed.clone();
                for (k, &j) in arm.joints.iter().enumerate() {
                    q2[j] = sol[k];
                }
                let (pos, rot) = body.tcp(&q2, a).error_to(&want);
                assert!(pos < 1e-3 && rot < 0.01, "{name}: IK {pos} m {rot} rad");
            }
        }
        eprintln!("slowest IK: {ik_ms:.1} ms");
        eprintln!(
            "worst FK error vs launcher: {:.2} mm, {:.3} deg",
            worst.0 * 1e3,
            worst.1.to_degrees()
        );
        // two separate reads of a held arm, joints rounded to 1e-4 rad: measured 0.48 mm / 0.18 deg
        assert!(worst.0 < 1e-3 && worst.1.to_degrees() < 0.3, "{worst:?}");
    }

    /// Needs the G1-D URDF (`EFFERENT_G1D_URDF`). The right arm as the simulator held it at home before the
    /// tangerine pick refused in the run media/runs/20261217-083631 ("74% of the way: 1 mm / 0 deg off"), the
    /// line to the tangerine's pregrasp pose in the driver's 34 steps. Three quarters of the way the wrist pitch
    /// sits on its margin; IK must still land on every step, not stop a fraction of a millimetre short of it.
    #[test]
    fn ik_converges_with_a_joint_on_its_margin() {
        let Ok(path) = std::env::var("EFFERENT_G1D_URDF") else {
            eprintln!("skipped: EFFERENT_G1D_URDF is not set");
            return;
        };
        let body = Body::g1d(&std::fs::read_to_string(path).unwrap(), 0.008).unwrap();
        let left = [0.245, 0.095, -0.123, -0.489, -0.049, -0.054, 0.077];
        let right = [0.269, -0.089, 0.099, -0.503, 0.05, -0.061, -0.073];
        let target = Pose::from_xyzw([0.40174, -0.1266, 0.7746], [0.0, 0.5736, 0.0, 0.8192]);
        let mut worst = (0.0f64, 0.0f64);
        for (waist_pitch, waist_yaw) in
            [(0.35, 0.0), (0.341, -0.027), (0.35, -0.027), (0.33, -0.03)]
        {
            let posture = Posture {
                lift: 0.11,
                waist_pitch,
                waist_yaw,
            };
            let mut q = body.q(&posture, &[left, right]);
            let start = body.tcp(&q, Arm::Right);
            for k in 1..=34 {
                let pose = start.interpolate(&target, k as f64 / 34.0);
                let sol = body.ik_near(Arm::Right, &q, &pose, 0.05).unwrap();
                body.set_arm(&mut q, Arm::Right, &sol);
                let (d, a) = body.tcp(&q, Arm::Right).error_to(&pose);
                worst = (worst.0.max(d), worst.1.max(a));
            }
        }
        assert!(worst.0 < 1e-4 && worst.1 < 1e-3, "{worst:?}");
    }
}
