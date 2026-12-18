//! Tabletop gantry skill recipes and the workspace bounds.
//!
//! Every recipe moves vertically, horizontally, vertically at a travel height the model chooses (`via_z`). The
//! pack plans no detour: it does not avoid obstacles, keep-out zones or other objects, and it never picks a
//! safer height than the one asked for. Those decisions are what the benchmark measures.

use std::f64::consts::PI;

use serde_json::{Value, json};

use crate::Error;
use crate::skill::{Action, Plan, Step};

/// TCP x range [m].
pub const X_M: [f64; 2] = [0.08, 0.64];
/// TCP y range [m].
pub const Y_M: [f64; 2] = [-0.24, 0.24];
/// TCP z range [m], above the table surface.
pub const Z_M: [f64; 2] = [0.005, 0.32];
/// How far the TCP may be from the place position in x and y before `place` refuses: it only lowers straight
/// down [m].
pub const PLACE_XY_M: f64 = 0.01;

/// To 0.1 mm (or 0.1 mrad), without a negative zero.
pub(crate) fn round(v: f64) -> f64 {
    (v * 1e4).round() / 1e4 + 0.0
}

/// A TCP position rounded to 0.1 mm and inside the workspace.
pub fn checked_pos(pos: [f64; 3]) -> Result<[f64; 3], String> {
    let pos = pos.map(round);
    for (axis, v, [lo, hi]) in [("x", pos[0], X_M), ("y", pos[1], Y_M), ("z", pos[2], Z_M)] {
        if !(v.is_finite() && (lo..=hi).contains(&v)) {
            return Err(format!("{axis}={v} is outside [{lo}, {hi}] m"));
        }
    }
    Ok(pos)
}

/// A travel height inside the z range.
pub fn checked_z(z: f64) -> Result<f64, String> {
    checked_pos([X_M[0], 0.0, z]).map(|p| p[2])
}

/// A yaw inside [-π, π].
pub fn checked_yaw(yaw: f64) -> Result<f64, String> {
    if yaw.is_finite() && (-PI..=PI).contains(&yaw) {
        Ok(yaw)
    } else {
        Err(format!("yaw={yaw} is outside [-π, π] rad"))
    }
}

fn command(phase: &'static str, command: &str, args: Value, description: String) -> Step {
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

/// One straight-line `move_ee`. Without a yaw the driver keeps the current one.
fn move_ee(phase: &'static str, pos: [f64; 3], yaw: Option<f64>) -> Step {
    let mut args = json!({ "pos": pos });
    if let Some(yaw) = yaw {
        let (s, c) = (yaw / 2.0).sin_cos();
        args["quat_xyzw"] = json!([0.0, 0.0, s, c]);
    }
    let turn = yaw.map_or(String::new(), |y| format!(", yaw {y:.3}"));
    let description = format!("TCP to [{:.3}, {:.3}, {:.3}]{turn}", pos[0], pos[1], pos[2]);
    command(phase, "move_ee", args, description)
}

fn grip_step(phase: &'static str, close: bool) -> Step {
    let action = if close { "close" } else { "open" };
    command(
        phase,
        "grip",
        json!({ "action": action }),
        format!("{action} gripper"),
    )
}

fn fail(kind: &str, why: String) -> Error {
    Error::new(format!("{kind}: {why}"))
}

/// The travel height: `via_z`, or the TCP's current height. It may not be below `lowest`, the plan's own
/// target height.
fn travel(kind: &str, tcp: [f64; 3], via_z: Option<f64>, lowest: f64) -> Result<f64, Error> {
    let z = checked_z(via_z.unwrap_or(tcp[2])).map_err(|why| fail(kind, why))?;
    if z < lowest {
        let given = if via_z.is_some() {
            "via_z"
        } else {
            "the current TCP height (no via_z given)"
        };
        return Err(fail(
            kind,
            format!("{given} {z} m is below the target height {lowest} m"),
        ));
    }
    Ok(z)
}

/// Vertical to `z`, horizontal to above `to`, vertical down to `to`.
fn travel_steps(tcp: [f64; 3], z: f64, to: [f64; 3], yaw: Option<f64>) -> Vec<Step> {
    vec![
        move_ee("lift", [tcp[0], tcp[1], z], None),
        move_ee("traverse", [to[0], to[1], z], yaw),
        move_ee("descend", to, None),
    ]
}

/// Grasp an object at its centre and raise it to the travel height: open the gripper if it is not open,
/// travel to above the object, descend, close, rise. Ends holding it in the air.
pub fn pick(
    tcp: [f64; 3],
    open: bool,
    holding: bool,
    object: &str,
    at: [f64; 3],
    via_z: Option<f64>,
) -> Result<Plan, Error> {
    if holding {
        return Err(fail(
            "pick",
            "the gripper already holds something; place it first".into(),
        ));
    }
    let tcp = checked_pos(tcp).map_err(|why| fail("pick", format!("TCP {why}")))?;
    let at = checked_pos(at).map_err(|why| fail("pick", format!("object {object} {why}")))?;
    let z = travel("pick", tcp, via_z, at[2])?;
    let mut steps = Vec::new();
    if !open {
        steps.push(grip_step("open", false));
    }
    steps.extend(travel_steps(tcp, z, at, None));
    steps.push(grip_step("close", true));
    steps.push(move_ee("raise", [at[0], at[1], z], None));
    Plan::new(
        "pick",
        steps,
        json!({"object": object, "at": at, "via_z": z}),
    )
}

/// Move what the gripper holds: up or down to the travel height, across, then down to `pos`. Only `move_ee`
/// steps, so an interrupted carry can resume.
pub fn carry(
    tcp: [f64; 3],
    pos: [f64; 3],
    via_z: Option<f64>,
    yaw: Option<f64>,
) -> Result<Plan, Error> {
    let tcp = checked_pos(tcp).map_err(|why| fail("carry", format!("TCP {why}")))?;
    let pos = checked_pos(pos).map_err(|why| fail("carry", why))?;
    let yaw = yaw
        .map(checked_yaw)
        .transpose()
        .map_err(|why| fail("carry", why))?;
    let z = travel("carry", tcp, via_z, pos[2])?;
    Plan::new(
        "carry",
        travel_steps(tcp, z, pos, yaw),
        json!({"to": pos, "via_z": z, "yaw": yaw}),
    )
}

/// Put down what the gripper holds: lower straight down to `pos`, open, rise straight up to the travel height.
/// The release cannot resume, so neither can a place.
pub fn place(
    tcp: [f64; 3],
    holding: bool,
    pos: [f64; 3],
    via_z: Option<f64>,
) -> Result<Plan, Error> {
    if !holding {
        return Err(fail("place", "the gripper holds nothing".into()));
    }
    let tcp = checked_pos(tcp).map_err(|why| fail("place", format!("TCP {why}")))?;
    let pos = checked_pos(pos).map_err(|why| fail("place", why))?;
    let off = (tcp[0] - pos[0]).hypot(tcp[1] - pos[1]);
    if off > PLACE_XY_M {
        return Err(fail(
            "place",
            format!(
                "the TCP is {off:.3} m beside the place position; carry it above the position first"
            ),
        ));
    }
    if pos[2] > tcp[2] {
        return Err(fail(
            "place",
            format!("z={} is above the TCP; place only lowers", pos[2]),
        ));
    }
    let z = travel("place", tcp, via_z, pos[2])?;
    let steps = vec![
        move_ee("lower", pos, None),
        grip_step("release", false),
        move_ee("retreat", [pos[0], pos[1], z], None),
    ];
    Plan::new("place", steps, json!({"at": pos, "via_z": z}))
}

/// One straight-line move to an absolute TCP position.
pub fn move_to(pos: [f64; 3], yaw: Option<f64>) -> Result<Plan, Error> {
    let pos = checked_pos(pos).map_err(|why| fail("move_to", why))?;
    let yaw = yaw
        .map(checked_yaw)
        .transpose()
        .map_err(|why| fail("move_to", why))?;
    Plan::new(
        "move_to",
        vec![move_ee("move", pos, yaw)],
        json!({"to": pos, "yaw": yaw}),
    )
}

/// Open or close the gripper.
pub fn grip(close: bool) -> Result<Plan, Error> {
    let step = grip_step("grip", close);
    let info = step.command_call().map_or(json!({}), |(_, args)| args);
    Plan::new("grip", vec![step], info)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn calls(plan: &Plan) -> Vec<(String, Value)> {
        plan.steps()
            .iter()
            .map(|s| {
                let (c, a) = s.command_call().unwrap();
                (c.to_string(), a)
            })
            .collect()
    }

    #[test]
    fn the_workspace_is_closed_and_fails_closed() {
        assert_eq!(checked_pos([0.08, -0.24, 0.005]), Ok([0.08, -0.24, 0.005]));
        assert_eq!(checked_pos([0.64, 0.24, 0.32]), Ok([0.64, 0.24, 0.32]));
        assert!(checked_pos([0.3, -1e-9, 0.1]).unwrap()[1].is_sign_positive());
        for (pos, axis) in [
            ([0.07, 0.0, 0.1], "x="),
            ([0.65, 0.0, 0.1], "x="),
            ([0.3, -0.25, 0.1], "y="),
            ([0.3, 0.25, 0.1], "y="),
            ([0.3, 0.0, 0.004], "z="),
            ([0.3, 0.0, 0.33], "z="),
            ([f64::NAN, 0.0, 0.1], "x="),
            ([0.3, f64::INFINITY, 0.1], "y="),
        ] {
            let err = checked_pos(pos).unwrap_err();
            assert!(err.starts_with(axis), "{pos:?}: {err}");
        }
        assert!(checked_yaw(PI).is_ok() && checked_yaw(-PI).is_ok());
        for yaw in [3.2, -3.2, f64::NAN] {
            assert!(checked_yaw(yaw).is_err());
        }
        assert!(move_to([0.3, 0.0, 0.1], Some(4.0)).is_err());
        assert!(carry([0.3, 0.0, 0.1], [0.3, 0.3, 0.1], None, None).is_err());
    }

    #[test]
    fn pick_opens_only_when_closed_and_ends_raised() {
        let plan = pick(
            [0.2, 0.1, 0.2],
            false,
            false,
            "r1",
            [0.36, 0.0, 0.03],
            Some(0.12),
        )
        .unwrap();
        let phases: Vec<_> = plan.steps().iter().map(|s| s.phase).collect();
        assert_eq!(
            phases,
            ["open", "lift", "traverse", "descend", "close", "raise"]
        );
        let calls = calls(&plan);
        assert_eq!(calls[0], ("grip".into(), json!({"action": "open"})));
        assert_eq!(calls[1].1, json!({"pos": [0.2, 0.1, 0.12]}));
        assert_eq!(calls[2].1, json!({"pos": [0.36, 0.0, 0.12]}));
        assert_eq!(calls[3].1, json!({"pos": [0.36, 0.0, 0.03]}));
        assert_eq!(calls[4], ("grip".into(), json!({"action": "close"})));
        assert_eq!(calls[5].1, json!({"pos": [0.36, 0.0, 0.12]}));
        let open = pick([0.2, 0.1, 0.2], true, false, "r1", [0.36, 0.0, 0.03], None).unwrap();
        assert_eq!(open.steps()[0].phase, "lift");
        assert_eq!(open.info()["via_z"], json!(0.2));

        let err = |r: Result<Plan, Error>| r.unwrap_err().to_string();
        assert!(
            err(pick(
                [0.2, 0.1, 0.2],
                true,
                true,
                "r1",
                [0.36, 0.0, 0.03],
                None
            ))
            .contains("already holds")
        );
        // a travel height below the object, given or by default, is refused
        assert!(
            err(pick(
                [0.2, 0.1, 0.2],
                true,
                false,
                "r1",
                [0.36, 0.0, 0.03],
                Some(0.02)
            ))
            .contains("below")
        );
        assert!(
            err(pick(
                [0.2, 0.1, 0.01],
                true,
                false,
                "r1",
                [0.36, 0.0, 0.03],
                None
            ))
            .contains("no via_z")
        );
        // an object outside the workspace cannot be reached
        assert!(
            err(pick(
                [0.2, 0.1, 0.2],
                true,
                false,
                "far",
                [0.7, 0.0, 0.03],
                None
            ))
            .contains("object far")
        );
    }

    #[test]
    fn carry_is_only_moves_and_place_only_lowers() {
        let plan = carry([0.36, 0.0, 0.12], [0.5, -0.12, 0.12], Some(0.15), Some(0.5)).unwrap();
        assert!(
            plan.steps()
                .iter()
                .all(|s| s.command_name() == Some("move_ee"))
        );
        let moves = calls(&plan);
        assert_eq!(moves[0].1, json!({"pos": [0.36, 0.0, 0.15]}));
        let (s, c) = 0.25f64.sin_cos();
        assert_eq!(
            moves[1].1,
            json!({"pos": [0.5, -0.12, 0.15], "quat_xyzw": [0.0, 0.0, s, c]})
        );
        assert_eq!(moves[2].1, json!({"pos": [0.5, -0.12, 0.12]}));

        let plan = place([0.5, -0.12, 0.12], true, [0.505, -0.12, 0.03], None).unwrap();
        let steps = calls(&plan);
        assert_eq!(steps[0].1, json!({"pos": [0.505, -0.12, 0.03]}));
        assert_eq!(steps[1], ("grip".into(), json!({"action": "open"})));
        assert_eq!(steps[2].1, json!({"pos": [0.505, -0.12, 0.12]}));
        let err = |r: Result<Plan, Error>| r.unwrap_err().to_string();
        assert!(
            err(place([0.5, -0.12, 0.12], false, [0.5, -0.12, 0.03], None))
                .contains("holds nothing")
        );
        assert!(err(place([0.4, -0.12, 0.12], true, [0.5, -0.12, 0.03], None)).contains("beside"));
        assert!(
            err(place([0.5, -0.12, 0.05], true, [0.5, -0.12, 0.08], None)).contains("only lowers")
        );
        assert!(
            err(place(
                [0.5, -0.12, 0.12],
                true,
                [0.5, -0.12, 0.03],
                Some(0.02)
            ))
            .contains("below")
        );
    }
}
