//! Skills are plain data: a plan of steps, checked as a whole before the
//! first command is sent. The runner executes any valid plan the same way.

use serde::Serialize;
use serde_json::{Value, json};

use crate::Error;
use crate::base;
use crate::robot::{Arm, Robot};

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(tag = "do", rename_all = "snake_case")]
pub enum Action {
    /// Move one arm's TCP; the other arm holds.
    Move {
        arm: Arm,
        pos: [f64; 3],
        quat_xyzw: [f64; 4],
    },
    /// Open or close one gripper.
    Grip { arm: Arm, close: bool },
    /// Turn the base in place, then drive straight (negative: backwards). The arms hold.
    Drive { forward_m: f64, turn_rad: f64 },
}

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Step {
    pub phase: &'static str,
    #[serde(flatten)]
    pub action: Action,
}

/// A validated plan. The only way to get one is `Plan::new`, so the runner
/// never sees a plan that failed validation.
#[derive(Clone, Debug, Serialize)]
pub struct Plan {
    kind: &'static str,
    steps: Vec<Step>,
    /// What the skill resolved (object, arm, ...), reported with the result.
    info: Value,
}

/// Where a TCP may be sent, in the base frame [m]: in front of the robot,
/// between the counter top and head height.
const WORKSPACE: [(f64, f64); 3] = [(0.20, 0.70), (-0.45, 0.45), (0.62, 1.10)];
const MAX_STEPS: usize = 8;

impl Plan {
    pub fn new(kind: &'static str, steps: Vec<Step>, info: Value) -> Result<Plan, Error> {
        if steps.is_empty() || steps.len() > MAX_STEPS {
            return Err(Error::new(format!(
                "{kind}: a plan has 1 to {MAX_STEPS} steps"
            )));
        }
        for step in &steps {
            check(step).map_err(|why| Error::new(format!("{kind}, step {}: {why}", step.phase)))?;
        }
        Ok(Plan { kind, steps, info })
    }

    pub fn kind(&self) -> &'static str {
        self.kind
    }

    pub fn steps(&self) -> &[Step] {
        &self.steps
    }

    pub fn info(&self) -> &Value {
        &self.info
    }

    /// One line per step, built from validated numbers only.
    pub fn describe(&self) -> String {
        let mut out = format!("{} {}\n", self.kind, self.info);
        for s in &self.steps {
            let line = match &s.action {
                Action::Move { arm, pos, .. } => {
                    format!(
                        "{:<9} move {} arm to [{:.3}, {:.3}, {:.3}]",
                        s.phase,
                        arm.name(),
                        pos[0],
                        pos[1],
                        pos[2]
                    )
                }
                Action::Grip { arm, close } => {
                    format!(
                        "{:<9} {} {} gripper",
                        s.phase,
                        if *close { "close" } else { "open" },
                        arm.name()
                    )
                }
                Action::Drive {
                    forward_m,
                    turn_rad,
                } => format!(
                    "{:<9} turn the base {:.1} deg, then drive {:.3} m",
                    s.phase,
                    turn_rad.to_degrees(),
                    forward_m
                ),
            };
            out += &format!("  {line}\n");
        }
        out
    }
}

fn check(step: &Step) -> Result<(), String> {
    let (pos, quat_xyzw) = match &step.action {
        Action::Move { pos, quat_xyzw, .. } => (pos, quat_xyzw),
        Action::Drive {
            forward_m,
            turn_rad,
        } => return base::check(*forward_m, *turn_rad),
        Action::Grip { .. } => return Ok(()),
    };
    for (axis, (v, (lo, hi))) in pos.iter().zip(WORKSPACE).enumerate() {
        if !(lo..=hi).contains(v) {
            return Err(format!(
                "{}={v} is outside [{lo}, {hi}]",
                ["x", "y", "z"][axis]
            ));
        }
    }
    let norm = quat_xyzw.iter().map(|q| q * q).sum::<f64>().sqrt();
    if (norm - 1.0).abs() >= 0.02 || norm.is_nan() {
        return Err(format!("quaternion norm {norm} is not 1"));
    }
    Ok(())
}

fn mv(phase: &'static str, arm: Arm, pos: [f64; 3], quat_xyzw: [f64; 4]) -> Step {
    Step {
        phase,
        action: Action::Move {
            arm,
            pos,
            quat_xyzw,
        },
    }
}

fn grip(phase: &'static str, arm: Arm, close: bool) -> Step {
    Step {
        phase,
        action: Action::Grip { arm, close },
    }
}

/// Approach tilted 70 deg from above, lift with the wrist at 60 deg.
const Q70: [f64; 4] = [0.0, 0.5736, 0.0, 0.8192];
const Q60: [f64; 4] = [0.0, 0.5, 0.0, 0.866];
/// Approach axis of Q70 in the base frame.
const APPROACH: [f64; 3] = [0.342, 0.0, -0.940];
const REST_QUAT: [f64; 4] = [0.0, 0.031, 0.0, 0.9995];

/// Pick plan from the object's bottom origin (pick_recipe.md, measured 6/6).
pub fn pick_plan(object: &str, name: &str, bottom: [f64; 3]) -> Result<Plan, Error> {
    let half = match object {
        "apple" => 0.036,
        "tangerine" | "orange" => 0.030,
        _ => 0.033,
    };
    let arm = if bottom[1] > 0.0 {
        Arm::Left
    } else {
        Arm::Right
    };
    let g = [bottom[0], bottom[1], bottom[2] + half];
    let back = |k: f64| [0, 1, 2].map(|i| g[i] - k * APPROACH[i]);
    let steps = vec![
        grip("open", arm, false),
        mv("pregrasp", arm, back(0.08), Q70),
        mv("approach", arm, back(0.04), Q70),
        mv("grasp", arm, g, Q70),
        grip("close", arm, true),
        mv("lift", arm, [g[0], g[1], g[2] + 0.12], Q60),
    ];
    Plan::new("pick", steps, json!({"object": name, "arm": arm}))
}

/// Find the object (read only), then plan. Nothing moves here.
pub async fn pick<R: Robot>(robot: &R, object: &str) -> Result<Plan, Error> {
    if object.is_empty()
        || object.len() > 32
        || !object.bytes().all(|b| b.is_ascii_lowercase() || b == b'_')
    {
        return Err(Error::new(
            "pick: object must be a lowercase name such as apple or tangerine",
        ));
    }
    let found = robot.find(object).await?;
    // The near one; the far row is out of reach.
    let target = found
        .iter()
        .filter(|o| !o.name.contains("basket"))
        .min_by(|a, b| a.pos_base[0].total_cmp(&b.pos_base[0]))
        .ok_or_else(|| Error::new(format!("pick: no {object} found")))?;
    pick_plan(object, &target.name, target.pos_base)
}

pub fn home(arm: Arm) -> Result<Plan, Error> {
    let y = if arm == Arm::Left { 0.15 } else { -0.15 };
    let steps = vec![mv("home", arm, [0.42, y, 0.87], REST_QUAT)];
    Plan::new("home", steps, json!({"arm": arm}))
}

pub fn reach(arm: Arm, pos: [f64; 3], quat_xyzw: [f64; 4]) -> Result<Plan, Error> {
    Plan::new(
        "reach",
        vec![mv("reach", arm, pos, quat_xyzw)],
        json!({"arm": arm, "pos": pos}),
    )
}

pub fn gripper(arm: Arm, close: bool) -> Result<Plan, Error> {
    let phase = if close { "close" } else { "open" };
    Plan::new(
        "grip",
        vec![grip(phase, arm, close)],
        json!({"arm": arm, "close": close}),
    )
}

/// Move the base: turn in place by `turn_rad`, then drive `forward_m` straight. Simulation only.
pub fn drive(forward_m: f64, turn_rad: f64) -> Result<Plan, Error> {
    Plan::new(
        "drive",
        vec![Step {
            phase: "drive",
            action: Action::Drive {
                forward_m,
                turn_rad,
            },
        }],
        json!({"forward_m": forward_m, "turn_rad": turn_rad}),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pick_matches_the_measured_recipe() {
        // apple_b01_00 at the stance in pick_recipe.md
        let plan = pick_plan("apple", "apple_b01_00", [0.4258, 0.1474, 0.6696]).unwrap();
        let moves: Vec<[f64; 3]> = plan
            .steps()
            .iter()
            .filter_map(|s| match s.action {
                Action::Move { pos, .. } => Some(pos),
                _ => None,
            })
            .collect();
        let want = [
            [0.3984, 0.1474, 0.7808],
            [0.4121, 0.1474, 0.7432],
            [0.4258, 0.1474, 0.7056],
            [0.4258, 0.1474, 0.8256],
        ];
        for (got, want) in moves.iter().zip(want) {
            for i in 0..3 {
                assert!((got[i] - want[i]).abs() < 2e-4, "{got:?} vs {want:?}");
            }
        }
        assert_eq!(plan.info()["arm"], "left");
    }

    #[test]
    fn one_bad_step_rejects_the_whole_plan() {
        let good = mv("a", Arm::Left, [0.4, 0.1, 0.8], Q70);
        let far = mv("b", Arm::Left, [0.4, 0.1, 0.3], Q70);
        let nan = mv("c", Arm::Left, [f64::NAN, 0.1, 0.8], Q70);
        let skew = mv("d", Arm::Left, [0.4, 0.1, 0.8], [0.0, 0.0, 0.0, 2.0]);
        let quat_nan = mv("e", Arm::Left, [0.4, 0.1, 0.8], [f64::NAN, 0.0, 0.0, 1.0]);
        for bad in [far, nan, skew, quat_nan] {
            assert!(
                Plan::new("t", vec![good.clone(), bad.clone()], json!({})).is_err(),
                "{bad:?}"
            );
        }
        assert!(Plan::new("t", vec![], json!({})).is_err());
        assert!(Plan::new("t", vec![good.clone(); 9], json!({})).is_err());
        assert!(Plan::new("t", vec![good], json!({})).is_ok());
    }

    #[test]
    fn drives_beyond_the_limits_are_refused() {
        assert!(drive(-0.3, 0.5).is_ok());
        for (f, t) in [(0.6, 0.0), (0.0, -2.0), (f64::NAN, 0.0)] {
            assert!(drive(f, t).is_err(), "{f} {t}");
        }
    }

    #[test]
    fn home_keeps_gripper_as_is() {
        for arm in [Arm::Left, Arm::Right] {
            let plan = home(arm).unwrap();
            assert!(
                plan.steps()
                    .iter()
                    .all(|s| !matches!(s.action, Action::Grip { .. })),
                "home must not open or close the gripper: {:?}",
                plan.steps()
            );
            assert_eq!(plan.steps().len(), 1);
            assert_eq!(plan.steps()[0].phase, "home");
        }
    }
}
