//! G1-D supermarket skill recipes and workspace bounds.

use serde_json::{Value, json};

use crate::Error;
use crate::robot::{Arm, Camera, Robot};
pub use crate::skill::{Action, Plan, Step};

/// Where a TCP may be sent, in the base frame [m]: in front of the robot,
/// between the counter top and head height.
pub const WORKSPACE: [(f64, f64); 3] = [(0.20, 0.70), (-0.45, 0.45), (0.62, 1.10)];

fn plan(kind: &'static str, steps: Vec<Step>, info: Value) -> Result<Plan, Error> {
    Plan::in_workspace(kind, steps, info, WORKSPACE)
}

fn mv(phase: &'static str, arm: Arm, pos: [f64; 3], quat_xyzw: [f64; 4]) -> Step {
    Step {
        phase,
        action: Action::Move {
            arm,
            pos,
            quat_xyzw,
        },
        contact_ok_mm: None,
    }
}

fn grip(phase: &'static str, arm: Arm, close: bool) -> Step {
    Step {
        phase,
        action: Action::Grip { arm, close },
        contact_ok_mm: None,
    }
}

fn snap(phase: &'static str, camera: Camera) -> Step {
    Step {
        phase,
        action: Action::Snap { camera },
        contact_ok_mm: None,
    }
}

fn locate(object: &str) -> Step {
    Step {
        phase: "locate",
        action: Action::Locate {
            object: object.to_string(),
        },
        contact_ok_mm: None,
    }
}

/// Approach tilted 70 deg from above, lift with the wrist at 60 deg.
const Q70: [f64; 4] = [0.0, 0.5736, 0.0, 0.8192];
const Q60: [f64; 4] = [0.0, 0.5, 0.0, 0.866];
/// Approach axis of Q70 in the base frame.
const APPROACH: [f64; 3] = [0.342, 0.0, -0.940];
const REST_QUAT: [f64; 4] = [0.0, 0.031, 0.0, 0.9995];

/// Half the height of an object: its centre above its bottom origin [m].
pub fn half_height(object: &str) -> f64 {
    match object {
        "apple" => 0.036,
        "tangerine" | "orange" => 0.030,
        _ => 0.033,
    }
}

fn arm_for(y: f64) -> Arm {
    if y > 0.0 { Arm::Left } else { Arm::Right }
}

/// Pick plan from the object's bottom origin (pick_recipe.md, measured 6/6).
pub fn pick_plan(object: &str, name: &str, bottom: [f64; 3]) -> Result<Plan, Error> {
    let arm = arm_for(bottom[1]);
    let g = [bottom[0], bottom[1], bottom[2] + half_height(object)];
    let back = |k: f64| [0, 1, 2].map(|i| g[i] - k * APPROACH[i]);
    let steps = vec![
        grip("open", arm, false),
        mv("pregrasp", arm, back(0.08), Q70),
        mv("approach", arm, back(0.04), Q70),
        mv("grasp", arm, g, Q70),
        grip("close", arm, true),
        mv("lift", arm, [g[0], g[1], g[2] + 0.12], Q60),
    ];
    plan("pick", steps, json!({"object": name, "arm": arm}))
}

/// Arm poses that keep the grippers out of the head camera's view of the counter.
const LOOK: [[f64; 3]; 2] = [[0.30, 0.30, 0.98], [0.30, -0.30, 0.98]];
const LOOK_QUAT: [f64; 4] = [0.0, 0.0, 0.0, 1.0];
/// The wrist views: 2 cm above the pregrasp point, 15 mm to either side along the gripper's closing direction.
const VIEW_RISE: f64 = 0.02;
const VIEW_SIDE: f64 = 0.015;
/// The wrist camera may move the object at most this far from the head's estimate [m].
const MAX_REFINE: f64 = 0.03;
/// The final descent may stop this short on contact (pick tolerance measured in the simulator).
const GRASP_CONTACT_OK_MM: f64 = 15.0;
/// The wrist estimate sits 2-9 mm low (measured in the simulator), and a grasp too low stalls on the basket while
/// one up to 10-15 mm high still holds the fruit: aim this much above it.
const GRASP_RISE: f64 = 0.01;

/// An arm whose TCP is beside or above the counter does not hide it from the head camera.
fn out_of_view(tcp: &Value) -> bool {
    let p: Vec<f64> = tcp["pos"]
        .as_array()
        .map(|a| a.iter().filter_map(Value::as_f64).collect())
        .unwrap_or_default();
    matches!(p.as_slice(), [_, y, z] if y.abs() >= 0.25 || *z >= 0.95)
}

/// Vision, first stage: move the arms that hide the counter out of the way, take a head picture, find the object.
fn head_view(object: &str, hiding: &[Arm]) -> Result<Plan, Error> {
    let mut steps: Vec<Step> = hiding
        .iter()
        .map(|&arm| mv("clear", arm, LOOK[arm as usize], LOOK_QUAT))
        .collect();
    steps.push(snap("look", Camera::Head));
    steps.push(locate(object));
    let obj = object.to_string();
    Ok(plan(
        "pick",
        steps,
        json!({"object": object, "found_by": "head camera"}),
    )?
    .with_replan(move |centre| wrist_views(&obj, centre)))
}

/// Vision, second stage: from the head's estimate `centre`, two wrist pictures above the pregrasp point.
pub(crate) fn wrist_views(object: &str, centre: [f64; 3]) -> Result<Plan, Error> {
    let arm = arm_for(centre[1]);
    let camera = if arm == Arm::Left {
        Camera::LeftWrist
    } else {
        Camera::RightWrist
    };
    let above =
        [0, 1, 2].map(|i| centre[i] - 0.08 * APPROACH[i] + if i == 2 { VIEW_RISE } else { 0.0 });
    let side = |dy: f64| [above[0], above[1] + dy, above[2]];
    let steps = vec![
        grip("open", arm, false),
        // through the home pose: straight from the clear pose the hand sweeps the basket along the counter
        mv("ready", arm, home_pos(arm), REST_QUAT),
        mv("view_a", arm, side(-VIEW_SIDE), Q70),
        snap("snap_a", camera),
        mv("view_b", arm, side(VIEW_SIDE), Q70),
        snap("snap_b", camera),
        locate(object),
    ];
    let head = centre.map(|v| (v * 1e4).round() / 1e4);
    let obj = object.to_string();
    Ok(plan(
        "pick",
        steps,
        json!({"object": object, "arm": arm, "head_estimate": head}),
    )?
    .with_replan(move |seen| {
        let off = (0..3)
            .map(|i| (seen[i] - centre[i]).powi(2))
            .sum::<f64>()
            .sqrt();
        if off > MAX_REFINE {
            return Err(Error::new(format!(
                "pick: the wrist camera puts the {obj} {:.0} mm from where the head saw it: not trusted",
                off * 1000.0
            )));
        }
        grasp(&obj, arm, seen)
    }))
}

/// Vision, last stage: the grasp just above the wrist camera's `centre`; the descent may stop short on contact.
fn grasp(object: &str, arm: Arm, centre: [f64; 3]) -> Result<Plan, Error> {
    let g = [centre[0], centre[1], centre[2] + GRASP_RISE];
    let back = |k: f64| [0, 1, 2].map(|i| g[i] - k * APPROACH[i]);
    let mut descent = mv("grasp", arm, g, Q70);
    descent.contact_ok_mm = Some(GRASP_CONTACT_OK_MM);
    let steps = vec![
        mv("approach", arm, back(0.04), Q70),
        descent,
        grip("close", arm, true),
        // as high as from the estimate itself: 10 mm more runs the wrist into its limit
        mv("lift", arm, [g[0], g[1], centre[2] + 0.12], Q60),
    ];
    let seen = centre.map(|v| (v * 1e4).round() / 1e4);
    plan(
        "pick",
        steps,
        json!({"object": object, "arm": arm, "wrist_estimate": seen}),
    )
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
    if robot.sees() {
        let state = robot.state().await?;
        let hiding: Vec<Arm> = [Arm::Left, Arm::Right]
            .into_iter()
            .filter(|a| !out_of_view(&state[a.name()]))
            .collect();
        if !hiding.is_empty() {
            return head_view(object, &hiding);
        }
    }
    let found = robot.find(object).await?;
    // The near one; the far row is out of reach.
    let target = found
        .iter()
        .filter(|o| !o.name.contains("basket"))
        .min_by(|a, b| a.pos_base[0].total_cmp(&b.pos_base[0]))
        .ok_or_else(|| Error::new(format!("pick: no {object} found")))?;
    if robot.sees() {
        let b = target.pos_base;
        return wrist_views(object, [b[0], b[1], b[2] + half_height(object)]);
    }
    pick_plan(object, &target.name, target.pos_base)
}

fn home_pos(arm: Arm) -> [f64; 3] {
    let y = if arm == Arm::Left { 0.15 } else { -0.15 };
    [0.42, y, 0.87]
}

pub fn home(arm: Arm) -> Result<Plan, Error> {
    let steps = vec![mv("home", arm, home_pos(arm), REST_QUAT)];
    plan("home", steps, json!({"arm": arm}))
}

pub fn reach(arm: Arm, pos: [f64; 3], quat_xyzw: [f64; 4]) -> Result<Plan, Error> {
    plan(
        "reach",
        vec![mv("reach", arm, pos, quat_xyzw)],
        json!({"arm": arm, "pos": pos}),
    )
}

pub fn gripper(arm: Arm, close: bool) -> Result<Plan, Error> {
    let phase = if close { "close" } else { "open" };
    plan(
        "grip",
        vec![grip(phase, arm, close)],
        json!({"arm": arm, "close": close}),
    )
}

/// Move the base: turn in place by `turn_rad`, then drive `forward_m` straight. Simulation only.
pub fn drive(forward_m: f64, turn_rad: f64) -> Result<Plan, Error> {
    plan(
        "drive",
        vec![Step {
            phase: "drive",
            action: Action::Drive {
                forward_m,
                turn_rad,
            },
            contact_ok_mm: None,
        }],
        json!({"forward_m": forward_m, "turn_rad": turn_rad}),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[allow(non_snake_case)]
    mod Plan {
        pub fn new(
            kind: &'static str,
            steps: Vec<super::Step>,
            info: super::Value,
        ) -> Result<crate::skill::Plan, super::Error> {
            super::plan(kind, steps, info)
        }
    }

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
