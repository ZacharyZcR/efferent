//! Single-arm runtime model, deliberately not UR link geometry. The first three joints
//! map linearly to xyz, the wrist is a rotation vector relative to the home orientation.
//! Both commands interpolate one joint vector, so even a partial move has a consistent TCP.
use serde::Deserialize;
use serde_json::{Value, json};

use super::scene::Ur;
use super::{Goal, dist3};
use crate::Error;
use crate::driver::{Capabilities, CommandSpec, ProbeCall, ProbeSpec};
use crate::kin::{Pose, norm, rot_log};
use crate::pack::ur_arm::skills::{HOME_Q, check_joints, check_pose};

const HOME_POS: [f64; 3] = [-0.4, -0.2, 0.4];
const DOWN: [f64; 4] = [0.0, 1.0, 0.0, 0.0];
const METRES_PER_RAD: f64 = 0.25;

pub(super) fn home() -> [f64; 6] {
    // The pack sends joint targets at four decimal places.
    HOME_Q.map(|v| (v * 1e4).round() / 1e4)
}

pub(super) fn capabilities() -> Capabilities {
    let mut conflict = home();
    conflict[0] += 0.2;
    Capabilities {
        driver: "sim".into(),
        robot: "ur-e-series".into(),
        commands: ["move_ee", "move_j"]
            .map(|name| CommandSpec {
                name: name.into(),
                resumable: true,
                result_key: None,
            })
            .into(),
        observations: vec!["state".into()],
        probe: Some(ProbeSpec {
            start: ProbeCall {
                command: "move_ee".into(),
                args: json!({"pos": [-0.4, -0.2, 0.25], "quat_xyzw": DOWN}),
            },
            conflict: Some(ProbeCall {
                command: "move_j".into(),
                args: json!({"q": conflict}),
            }),
            independent: None,
            brakes: false,
            hold_pos: Some("/tcp/pos".into()),
        }),
        one_hand_contact_at_a_time: false,
    }
}

fn forward(q: [f64; 6]) -> Pose {
    let h = home();
    let p = [0, 1, 2].map(|i| HOME_POS[i] + (q[i] - h[i]) * METRES_PER_RAD);
    let v = [3, 4, 5].map(|i| q[i] - h[i]);
    let angle = norm(v);
    let (s, c) = (angle * 0.5).sin_cos();
    let [x, y, z] = v.map(|a| a * s / angle.max(1e-12));
    Pose::from_xyzw(p, [x, y, z, c]).mul(&Pose::from_xyzw([0.0; 3], DOWN))
}

fn inverse(pos: [f64; 3], quat: [f64; 4], current: [f64; 6]) -> [f64; 6] {
    let mut q = home();
    for i in 0..3 {
        q[i] += (pos[i] - HOME_POS[i]) / METRES_PER_RAD;
    }
    let target = Pose::from_xyzw(pos, quat);
    // Keep the wrist branch for relative moves, including rounded state readbacks.
    if forward(current).error_to(&target).1 < 0.0003 {
        q[3..].copy_from_slice(&current[3..]);
    } else {
        let v = rot_log(&target.mul(&Pose::from_xyzw([0.0; 3], DOWN).inverse()).r);
        for i in 0..3 {
            q[i + 3] += v[i];
        }
    }
    q
}

#[derive(Deserialize)]
#[serde(
    tag = "command",
    content = "args",
    rename_all = "snake_case",
    deny_unknown_fields
)]
enum Target {
    MoveEe { pos: [f64; 3], quat_xyzw: [f64; 4] },
    MoveJ { q: [f64; 6] },
}

struct Motion {
    goal: u64,
    start: [f64; 6],
    target: [f64; 6],
    tcp_target: Option<[f64; 3]>,
    elapsed_s: f64,
    duration_s: f64,
}

pub(super) struct Arm {
    config: Ur,
    q: [f64; 6],
    motion: Option<Motion>,
    speed: [f64; 6],
}

impl Arm {
    pub fn new(config: Ur) -> Self {
        Self {
            q: config.initial_q,
            config,
            motion: None,
            speed: [0.0; 6],
        }
    }

    pub fn reset(&mut self) {
        self.q = self.config.initial_q;
        self.hold();
    }

    fn hold(&mut self) {
        self.motion = None;
        self.speed = [0.0; 6];
    }

    /// Stop at once (a controller stop); returns the goal that was running.
    pub fn halt(&mut self) -> Option<u64> {
        let goal = self.motion.as_ref().map(|m| m.goal);
        self.hold();
        goal
    }

    pub fn cancel(&mut self, id: u64) -> bool {
        if self.motion.as_ref().is_some_and(|m| m.goal == id) {
            self.hold();
            return true;
        }
        false
    }

    pub fn start(&mut self, goal: u64, command: &str, args: &Value) -> Result<(), Error> {
        if self.motion.is_some() {
            return Err(Error::new("sim: arm is busy"));
        }
        if !args.is_object() {
            return Err(Error::new("sim: expected an argument object"));
        }
        let target = serde_json::from_value(json!({"command":command,"args":args}))
            .map_err(|e| Error::new(format!("{command}: {e}")))?;
        let (q, tcp_target, mut duration_s) = match target {
            Target::MoveJ { q } => (q, None, 0.0_f64),
            Target::MoveEe { pos, quat_xyzw } => {
                check_pose(pos, quat_xyzw).map_err(Error::new)?;
                let q = inverse(pos, quat_xyzw, self.q);
                let linear = dist3(forward(self.q).p, pos) / self.config.linear_mps;
                let angular = norm([3, 4, 5].map(|i| q[i] - self.q[i])) / self.config.angular_rad_s;
                (q, Some(pos), linear.max(angular))
            }
        };
        check_joints(q).map_err(Error::new)?;
        for (a, b) in self.q.iter().zip(q) {
            duration_s = duration_s.max((a - b).abs() / self.config.joint_rad_s);
        }
        self.motion = Some(Motion {
            goal,
            start: self.q,
            target: q,
            tcp_target,
            elapsed_s: 0.0,
            duration_s: duration_s.max(0.05),
        });
        Ok(())
    }

    pub fn step(&mut self, dt: f64, goals: &mut std::collections::BTreeMap<u64, Goal>) {
        let Some(m) = &mut self.motion else { return };
        m.elapsed_s += dt;
        let f = if m.duration_s - m.elapsed_s < 1e-9 {
            1.0
        } else {
            m.elapsed_s / m.duration_s
        };
        let before = forward(self.q);
        self.q = if f >= 1.0 {
            m.target
        } else {
            std::array::from_fn(|i| m.start[i] + f * (m.target[i] - m.start[i]))
        };
        let tcp = forward(self.q);
        let goal = goals.get_mut(&m.goal).expect("active goal");
        if let Some(p) = m.tcp_target {
            goal.pos_err_mm = json!((dist3(tcp.p, p) * 1e5).round() / 100.0);
        }
        if f >= 1.0 {
            goal.status = "succeeded".into();
            goal.message = "reached: holding".into();
            self.hold();
            return;
        }
        let delta = rot_log(&tcp.mul(&before.inverse()).r);
        for (i, angle) in delta.iter().enumerate() {
            self.speed[i] = (tcp.p[i] - before.p[i]) / dt;
            self.speed[i + 3] = angle / dt;
        }
    }

    pub fn state(&self) -> Value {
        let round = |v: f64| (v * 1e5).round() / 1e5;
        let tcp = forward(self.q);
        let q = self.q.map(round);
        json!({
            "tcp": {
                "pos": tcp.p.map(round),
                "quat_xyzw": tcp.quat_xyzw().map(round),
                "rotvec": rot_log(&tcp.r).map(round),
            },
            "tcp_speed": self.speed.map(round),
            "q": q, "joints": q,
            "robot_mode": 7, "safety_mode": 1,
        })
    }
}
