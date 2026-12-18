//! UR single-arm skill recipes and workspace bounds.
//!
//! The bounds are for a UR5e (the URSim default model, 850 mm reach) mounted on a table. They are the pack's own
//! fail-closed check; the driver still checks every target against the controller's safety limits and IK.

use std::f64::consts::{FRAC_PI_2, TAU};

use serde_json::json;

use crate::Error;
pub use crate::skill::{Action, Plan, Step};

/// Farthest a TCP target may be from the base origin [m] (UR5e reach 0.85 m, minus a margin).
pub const REACH_M: f64 = 0.80;
/// Closest a TCP target may be to the base's vertical axis [m]: wrist singularity and self-collision.
pub const MIN_RADIUS_M: f64 = 0.15;
/// Lowest a TCP target may be, above the mounting surface [m].
pub const MIN_Z_M: f64 = 0.05;
/// Longest relative move per call [m].
pub const MAX_OFFSET_M: f64 = 0.30;
/// Joint targets stay within one turn either way [rad].
pub const MAX_JOINT_RAD: f64 = TAU;
/// The safe reference pose: upper arm up, forearm level, tool pointing down.
pub const HOME_Q: [f64; 6] = [0.0, -FRAC_PI_2, FRAC_PI_2, -FRAC_PI_2, -FRAC_PI_2, 0.0];

/// Check a Cartesian TCP target: inside the reach sphere, outside the base column, above the table.
pub fn check_pose(pos: [f64; 3], quat_xyzw: [f64; 4]) -> Result<(), String> {
    if pos.iter().chain(&quat_xyzw).any(|v| !v.is_finite()) {
        return Err("pose has a non-finite value".into());
    }
    let [x, y, z] = pos;
    let reach = (x * x + y * y + z * z).sqrt();
    if reach > REACH_M {
        return Err(format!(
            "{reach:.3} m from the base is beyond the {REACH_M} m reach"
        ));
    }
    let radius = (x * x + y * y).sqrt();
    if radius < MIN_RADIUS_M {
        return Err(format!(
            "{radius:.3} m from the base axis is inside the {MIN_RADIUS_M} m column"
        ));
    }
    if z < MIN_Z_M {
        return Err(format!("z={z} is below {MIN_Z_M}"));
    }
    let norm = quat_xyzw.iter().map(|q| q * q).sum::<f64>().sqrt();
    if (norm - 1.0).abs() >= 0.02 {
        return Err(format!("quaternion norm {norm} is not 1"));
    }
    Ok(())
}

/// Check a joint target: six finite angles within one turn.
pub fn check_joints(q: [f64; 6]) -> Result<(), String> {
    match q
        .iter()
        .position(|v| !(v.is_finite() && v.abs() <= MAX_JOINT_RAD))
    {
        Some(i) => Err(format!(
            "joint {i} = {} is outside ±{MAX_JOINT_RAD:.4} rad",
            q[i]
        )),
        None => Ok(()),
    }
}

fn round(v: &[f64]) -> Vec<f64> {
    v.iter().map(|x| (x * 1e4).round() / 1e4).collect()
}

fn checked(kind: &'static str, step: Step, check: Result<(), String>) -> Result<Plan, Error> {
    check.map_err(|why| Error::new(format!("{kind}: {why}")))?;
    let info = match &step.action {
        Action::Command { args, .. } => args.clone(),
        _ => json!({}),
    };
    Plan::new(kind, vec![step], info)
}

fn command(
    phase: &'static str,
    command: &str,
    args: serde_json::Value,
    description: String,
) -> Step {
    Step {
        phase,
        action: Action::Command {
            command: command.into(),
            args,
            description,
        },
        contact_ok_mm: None,
        contact_err_key: None,
    }
}

/// Move the TCP in a straight line to an absolute pose in the base frame.
pub fn move_ee(kind: &'static str, pos: [f64; 3], quat_xyzw: [f64; 4]) -> Result<Plan, Error> {
    let step = command(
        "move",
        "move_ee",
        json!({"pos": round(&pos), "quat_xyzw": round(&quat_xyzw)}),
        format!("move TCP to [{:.3}, {:.3}, {:.3}]", pos[0], pos[1], pos[2]),
    );
    checked(kind, step, check_pose(pos, quat_xyzw))
}

/// Move the TCP in a straight line by `offset` from `pos`, keeping its orientation.
pub fn move_rel(pos: [f64; 3], quat_xyzw: [f64; 4], offset: [f64; 3]) -> Result<Plan, Error> {
    let len = offset.iter().map(|v| v * v).sum::<f64>().sqrt();
    if len > MAX_OFFSET_M {
        return Err(Error::new(format!(
            "move_rel: offset {len:.3} m is longer than {MAX_OFFSET_M} m"
        )));
    }
    move_ee("move_rel", [0, 1, 2].map(|i| pos[i] + offset[i]), quat_xyzw)
}

/// Move all six joints to `q` [rad].
pub fn move_j(kind: &'static str, q: [f64; 6]) -> Result<Plan, Error> {
    let step = command(
        "move",
        "move_j",
        json!({"q": round(&q)}),
        format!("move joints to {:?}", round(&q)),
    );
    checked(kind, step, check_joints(q))
}

/// Set the optional gripper output.
pub fn grip(close: bool) -> Result<Plan, Error> {
    let action = if close { "close" } else { "open" };
    let step = command(
        "grip",
        "grip",
        json!({"action": action}),
        format!("{action} gripper"),
    );
    checked("grip", step, Ok(()))
}

/// Bring the arm back to [`HOME_Q`].
pub fn home() -> Result<Plan, Error> {
    move_j("home", HOME_Q)
}

#[cfg(test)]
mod tests {
    use super::*;

    const DOWN: [f64; 4] = [1.0, 0.0, 0.0, 0.0];

    #[test]
    fn targets_outside_the_workspace_are_refused() {
        assert!(move_ee("move_ee", [-0.4, -0.2, 0.3], DOWN).is_ok());
        for (pos, why) in [
            ([0.7, 0.0, 0.5], "reach"),
            ([0.05, 0.05, 0.4], "column"),
            ([-0.4, -0.2, 0.0], "below"),
            ([f64::NAN, 0.0, 0.3], "non-finite"),
        ] {
            let err = move_ee("move_ee", pos, DOWN).unwrap_err().to_string();
            assert!(err.contains(why), "{pos:?}: {err}");
        }
        let err = move_ee("move_ee", [-0.4, -0.2, 0.3], [0.0, 0.0, 0.0, 0.5])
            .unwrap_err()
            .to_string();
        assert!(err.contains("quaternion"), "{err}");
    }

    #[test]
    fn a_relative_move_is_an_absolute_checked_target() {
        let plan = move_rel([-0.4, -0.2, 0.3], DOWN, [0.0, 0.1, -0.05]).unwrap();
        assert_eq!(plan.kind(), "move_rel");
        let (cmd, args) = plan.steps()[0].command_call().unwrap();
        assert_eq!(cmd, "move_ee");
        assert_eq!(args["pos"], json!([-0.4, -0.1, 0.25]));
        assert_eq!(args["quat_xyzw"], json!(DOWN));
        let err = move_rel([-0.4, -0.2, 0.3], DOWN, [0.0, 0.0, 0.31])
            .unwrap_err()
            .to_string();
        assert!(err.contains("longer"), "{err}");
        assert!(move_rel([-0.4, -0.2, 0.3], DOWN, [0.0, 0.0, f64::NAN]).is_err());
        let err = move_rel([-0.4, -0.2, 0.3], DOWN, [0.0, 0.0, -0.28])
            .unwrap_err()
            .to_string();
        assert!(err.contains("below"), "{err}");
    }

    #[test]
    fn joint_moves_and_home_stay_within_one_turn() {
        let plan = home().unwrap();
        assert_eq!(plan.kind(), "home");
        let (cmd, args) = plan.steps()[0].command_call().unwrap();
        assert_eq!(cmd, "move_j");
        assert_eq!(args["q"].as_array().unwrap().len(), 6);
        let err = move_j("move_j", [0.0, 0.0, 7.0, 0.0, 0.0, 0.0])
            .unwrap_err()
            .to_string();
        assert!(err.contains("joint 2"), "{err}");
        assert!(move_j("move_j", [0.0, 0.0, 0.0, f64::INFINITY, 0.0, 0.0]).is_err());
    }
}
