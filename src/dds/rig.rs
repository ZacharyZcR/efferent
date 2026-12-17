//! The G1-D's cameras as the DDS driver knows them: the calibration file's intrinsics and mounts, placed by the
//! forward kinematics of the joint values on rt/lowstate. Nothing is asked from the launcher.

use super::g1d::Body;
use crate::Error;
use crate::kin::{Kinematics, Pose};
use crate::robot::Camera;
use crate::vision::{Calibration, Mount, View};

/// Where the wrist cameras' hand-eye result comes from when the robot's own file has none that fits this body: a
/// calibration made on another robot with the same gripper, and that robot's URDF. The simulator's G1-D with Dex1
/// takes the R1-D's this way (its `tasks/common_config/camera_calibration.py`, `dex1_wrist_from_r1d`).
pub struct BorrowedWrists<'a> {
    pub calibration: &'a Calibration,
    pub urdf: &'a Kinematics,
}

pub struct Rig {
    /// (link index, mount): head left and right eye, then the left and right wrist.
    head: [(usize, Mount); 2],
    wrists: [(usize, Mount); 2],
}

const SIDES: [&str; 2] = ["left", "right"];

fn gripper_link(side: &str) -> String {
    format!("{side}_dex1_base_link")
}

impl Rig {
    pub fn new(
        body: &Body,
        calibration: &Calibration,
        borrowed: Option<BorrowedWrists>,
    ) -> Result<Rig, Error> {
        let place = |m: Mount| -> Result<(usize, Mount), Error> { Ok((body.link(&m.link)?, m)) };
        let [l, r] = calibration.head()?;
        let wrist = |side: &str| -> Result<(usize, Mount), Error> {
            let own = calibration.wrist(side)?;
            let Some(b) = &borrowed else {
                return place(own);
            };
            // the borrowed hand-eye, carried to the gripper's base link by the other robot's fixed joints
            let m = b.calibration.wrist(side)?;
            let frames = b.urdf.forward(&vec![0.0; b.urdf.joint_count()]);
            let gripper = gripper_link(side);
            let at = |name: &str| -> Result<Pose, Error> { Ok(frames.links[b.urdf.link(name)?]) };
            let old_in_new = at(&gripper)?.inverse().mul(&at(&m.link)?);
            // the intrinsics stay the robot's own
            let moved = Mount {
                k: own.k,
                dist: own.dist,
                width: own.width,
                height: own.height,
                ..m.moved_to(&gripper, &old_in_new)
            };
            place(moved)
        };
        Ok(Rig {
            head: [place(l)?, place(r)?],
            wrists: [wrist(SIDES[0])?, wrist(SIDES[1])?],
        })
    }

    /// The views of `camera` (left to right in its image) at the joint values `q`.
    pub fn views(&self, body: &Body, q: &[f64], camera: Camera) -> Vec<View> {
        let mounts: &[(usize, Mount)] = match camera {
            Camera::Head => &self.head,
            Camera::LeftWrist => &self.wrists[..1],
            Camera::RightWrist => &self.wrists[1..],
        };
        let links: Vec<usize> = mounts.iter().map(|(l, _)| *l).collect();
        let poses = body.link_poses(q, &links);
        let mut x = 0;
        mounts
            .iter()
            .zip(poses)
            .map(|((_, m), pose)| {
                let v = m.view(&pose, x);
                x += m.width;
                v
            })
            .collect()
    }
}

/// How far a camera moved between two sets of its views: the largest shift of an optical centre [m] and the
/// largest turn of an optical axis [rad].
pub fn moved(a: &[View], b: &[View]) -> (f64, f64) {
    a.iter()
        .zip(b)
        .fold((0.0_f64, 0.0_f64), |(dp, dr), (x, y)| {
            let d = [0, 1, 2].map(|i| x.pose.p[i] - y.pose.p[i]);
            let axis = |v: &View| [0, 1, 2].map(|i| v.pose.r[i][2]);
            let (ax, ay) = (axis(x), axis(y));
            let cos = (0..3).map(|i| ax[i] * ay[i]).sum::<f64>().clamp(-1.0, 1.0);
            (dp.max(crate::kin::norm(d)), dr.max(cos.acos()))
        })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dds::g1d::Posture;
    use crate::robot::TCP_OFFSET;
    use serde_json::Value;

    const ARM: [&str; 7] = [
        "shoulder_pitch",
        "shoulder_roll",
        "shoulder_yaw",
        "elbow",
        "wrist_roll",
        "wrist_pitch",
        "wrist_yaw",
    ];

    /// The rig of the simulator's G1-D (its calibration file, the R1-D's wrist hand-eye), placed by our FK at the
    /// joints the launcher reported, against the camera poses the launcher computed in the same instant
    /// (`testdata/launcher_cameras.json`, four arm poses). Runs when EFFERENT_SIM_ROOT points at
    /// unitree_sim_isaaclab (calibration files and URDFs are not in this repository).
    #[test]
    fn camera_poses_match_the_launcher() {
        let Ok(root) = std::env::var("EFFERENT_SIM_ROOT") else {
            eprintln!("EFFERENT_SIM_ROOT not set: skipped");
            return;
        };
        let read = |p: &str| std::fs::read_to_string(format!("{root}/{p}")).unwrap();
        let body = Body::g1d(
            &read("assets/urdf/g1_d_description/g1_d_with_dex1_1.urdf"),
            TCP_OFFSET,
        )
        .unwrap();
        let own = Calibration::parse(&read("calib/uniclib_calibration_g1_d.json")).unwrap();
        let r1d = Calibration::parse(&read("calib/uniclib_calibration_r1_d.json")).unwrap();
        let r1d_urdf =
            Kinematics::from_urdf(&read("assets/urdf/r1_d_description/r1_d_with_dex1_1.urdf"))
                .unwrap();
        let rig = Rig::new(
            &body,
            &own,
            Some(BorrowedWrists {
                calibration: &r1d,
                urdf: &r1d_urdf,
            }),
        )
        .unwrap();
        let records: Vec<Value> =
            serde_json::from_str(include_str!("testdata/launcher_cameras.json")).unwrap();
        let mut worst = (0.0_f64, 0.0_f64);
        for r in &records {
            let j = &r["joints"];
            let arm = |s: &str| ARM.map(|n| j[format!("{s}_{n}")].as_f64().unwrap());
            let posture = Posture {
                lift: r["lift"].as_f64().unwrap(),
                waist_pitch: j["waist_pitch"].as_f64().unwrap(),
                waist_yaw: j["waist_yaw"].as_f64().unwrap(),
            };
            let q = body.q(&posture, &[arm("left"), arm("right")]);
            for (name, camera) in [
                ("head", Camera::Head),
                ("left_wrist", Camera::LeftWrist),
                ("right_wrist", Camera::RightWrist),
            ] {
                let ours = rig.views(&body, &q, camera);
                let theirs = r["cameras"][name].as_array().unwrap();
                assert_eq!(ours.len(), theirs.len());
                for (v, t) in ours.iter().zip(theirs) {
                    let f = |k: &str| -> Vec<f64> {
                        t["pose_base"][k]
                            .as_array()
                            .unwrap()
                            .iter()
                            .map(|x| x.as_f64().unwrap())
                            .collect()
                    };
                    let (p, q) = (f("pos"), f("quat_xyzw"));
                    let want = Pose::from_xyzw([p[0], p[1], p[2]], [q[0], q[1], q[2], q[3]]);
                    let (dp, dr) = v.pose.error_to(&want);
                    worst = (worst.0.max(dp), worst.1.max(dr));
                }
            }
        }
        eprintln!(
            "worst camera pose error: {:.2} mm, {:.3} deg",
            worst.0 * 1e3,
            worst.1.to_degrees()
        );
        assert!(worst.0 < 0.003 && worst.1.to_degrees() < 0.3, "{worst:?}");
    }
}
