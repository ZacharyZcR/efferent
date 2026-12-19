//! Unitree G1-D drawer manipulation skill recipes, scene observation and safety invariants.

use serde_json::{Value, json};

use crate::Error;
use crate::driver::Driver;
use crate::robot::{Arm, SceneObject};
pub use crate::skill::{Action, Plan, Step};

/// Reachable TCP workspace in the robot base frame [m], matching G1-D arm limits.
pub const WORKSPACE: [(f64, f64); 3] = [(0.20, 0.70), (-0.45, 0.45), (0.62, 1.10)];

/// Default target drawer opening distance [m].
pub const DEFAULT_OPEN_M: f64 = 0.18;
/// Minimum drawer opening required before `place_in_drawer` is allowed [m].
pub const MIN_OPEN_FOR_PLACE_M: f64 = 0.14;
/// Tolerance for considering the drawer already closed or already at the target opening [m].
pub const TRAVEL_EPS_M: f64 = 0.005;
/// Half-height of the standard 5 cm Unitree red block [m].
pub const RED_BLOCK_HALF_HEIGHT_M: f64 = 0.025;

/// Gripper level pointing straight forward (+x) for pulling and pushing the drawer handle.
const HANDLE_QUAT: [f64; 4] = [0.0, 0.0, 0.0, 1.0];
/// Approach tilted 70 deg from above, lift with wrist at 60 deg (matching G1-D pick recipe).
const Q70: [f64; 4] = [0.0, 0.5736, 0.0, 0.8192];
const Q60: [f64; 4] = [0.0, 0.5, 0.0, 0.866];
const APPROACH: [f64; 3] = [0.342, 0.0, -0.940];
const REST_QUAT: [f64; 4] = [0.0, 0.031, 0.0, 0.9995];

const PREGRASP_BACK_M: f64 = 0.06;
const RETREAT_RISE_M: f64 = 0.08;
const PLACE_CLEARANCE_Z_M: f64 = 0.16;
const SURFACE_Z_TOL_M: f64 = 0.04;

/// Snapshot of one arm's pose and gripper holding state.
#[derive(Clone, Debug, PartialEq)]
pub struct ArmState {
    pub pos: [f64; 3],
    pub quat_xyzw: [f64; 4],
    pub holding: bool,
    pub holding_object: Option<String>,
}

/// Read-only view of the G1-D drawer workstation built from `state` and `find`.
#[derive(Clone, Debug)]
pub struct DrawerScene {
    pub drawer_name: String,
    pub handle_pos: [f64; 3],
    pub interior_pos: [f64; 3],
    pub interior_half_xy: [f64; 2],
    pub drawer_open_m: f64,
    pub max_open_m: f64,
    pub gripped_by: Option<Arm>,
    pub red_block: Option<SceneObject>,
    pub red_block_in_drawer: bool,
    pub left: ArmState,
    pub right: ArmState,
}

impl DrawerScene {
    pub fn arm(&self, arm: Arm) -> &ArmState {
        match arm {
            Arm::Left => &self.left,
            Arm::Right => &self.right,
        }
    }

    /// Which arm currently holds an object, if any.
    pub fn holding_arm(&self) -> Option<(Arm, &str)> {
        for arm in [Arm::Right, Arm::Left] {
            if let Some(obj) = self.arm(arm).holding_object.as_deref() {
                return Some((arm, obj));
            }
        }
        None
    }

    pub fn closed_handle_x(&self) -> f64 {
        self.handle_pos[0] + self.drawer_open_m
    }

    pub fn to_json(&self) -> Value {
        let round4 = |v: f64| (v * 1e4).round() / 1e4;
        let red = self.red_block.as_ref().map(|b| {
            json!({
                "name": b.name,
                "pos_base": b.pos_base.map(round4),
                "in_drawer": self.red_block_in_drawer,
            })
        });
        let arm_json = |a: &ArmState| {
            json!({
                "pos": a.pos.map(round4),
                "quat_xyzw": a.quat_xyzw.map(round4),
                "holding": a.holding,
                "holding_object": a.holding_object,
            })
        };
        json!({
            "red_block": red,
            "drawer": {
                "name": self.drawer_name,
                "handle_pos": self.handle_pos.map(round4),
                "interior_pos": self.interior_pos.map(round4),
                "drawer_open_m": round4(self.drawer_open_m),
                "max_open_m": round4(self.max_open_m),
                "min_open_for_place_m": MIN_OPEN_FOR_PLACE_M,
                "ready_for_place": self.drawer_open_m >= MIN_OPEN_FOR_PLACE_M - 1e-4,
                "gripped_by": self.gripped_by.map(Arm::name),
            },
            "arms": {
                "left": arm_json(&self.left),
                "right": arm_json(&self.right),
            },
        })
    }
}

fn parse_vec3(v: &Value, what: &str) -> Result<[f64; 3], Error> {
    let arr: [f64; 3] = serde_json::from_value(v.clone())
        .map_err(|_| Error::new(format!("scene: missing {what}")))?;
    if !arr.iter().all(|x| x.is_finite()) {
        return Err(Error::new(format!("scene: non-finite {what}")));
    }
    Ok(arr)
}

fn parse_vec4(v: &Value, what: &str) -> Result<[f64; 4], Error> {
    let arr: [f64; 4] = serde_json::from_value(v.clone())
        .map_err(|_| Error::new(format!("scene: missing {what}")))?;
    if !arr.iter().all(|x| x.is_finite()) {
        return Err(Error::new(format!("scene: non-finite {what}")));
    }
    Ok(arr)
}

fn parse_arm_state(state: &Value, arm: Arm) -> Result<ArmState, Error> {
    let name = arm.name();
    let pos = parse_vec3(&state[name]["pos"], &format!("{name}.pos"))?;
    let quat_xyzw = parse_vec4(&state[name]["quat_xyzw"], &format!("{name}.quat_xyzw"))?;
    let g = &state["grippers"][name];
    let holding = g["holding"].as_bool().unwrap_or(false);
    let holding_object = g["holding_object"].as_str().map(str::to_string);
    Ok(ArmState {
        pos,
        quat_xyzw,
        holding,
        holding_object,
    })
}

fn parse_optional_arm(v: &Value) -> Result<Option<Arm>, Error> {
    if v.is_null() {
        return Ok(None);
    }
    serde_json::from_value::<Arm>(v.clone())
        .map(Some)
        .map_err(|_| Error::new("scene: invalid drawer.gripped_by"))
}

/// Read the live drawer scene (read-only). Fails closed if the driver does not expose drawer state.
pub async fn observe_scene<D: Driver>(driver: &D) -> Result<DrawerScene, Error> {
    let state = driver.observe("state", json!({})).await?.into_json()?;
    let drawer = state
        .get("drawer")
        .filter(|d| d.is_object())
        .ok_or_else(|| {
            Error::new("scene: driver state does not report a drawer (use SimScene::g1d_drawer)")
        })?;
    let drawer_name = drawer["name"]
        .as_str()
        .filter(|s| !s.is_empty())
        .ok_or_else(|| Error::new("scene: missing drawer.name"))?
        .to_string();
    let handle_pos = parse_vec3(&drawer["handle_pos"], "drawer.handle_pos")?;
    let interior_pos = parse_vec3(&drawer["interior_pos"], "drawer.interior_pos")?;
    let interior_half_xy: [f64; 2] =
        serde_json::from_value(drawer["interior_half_xy"].clone()).unwrap_or([0.08, 0.09]);
    let drawer_open_m = drawer["open_m"]
        .as_f64()
        .filter(|v| v.is_finite() && *v >= 0.0)
        .ok_or_else(|| Error::new("scene: missing or invalid drawer.open_m"))?;
    let max_open_m = drawer["max_open_m"]
        .as_f64()
        .filter(|v| v.is_finite() && *v > 0.0)
        .ok_or_else(|| Error::new("scene: missing or invalid drawer.max_open_m"))?;
    let gripped_by = parse_optional_arm(&drawer["gripped_by"])?;
    let left = parse_arm_state(&state, Arm::Left)?;
    let right = parse_arm_state(&state, Arm::Right)?;

    let found_val = driver
        .observe("find", json!({ "query": "red_block" }))
        .await?
        .into_json()?;
    let found: Vec<SceneObject> = serde_json::from_value(found_val)
        .map_err(|_| Error::new("scene: invalid find response"))?;
    let red_block = found
        .into_iter()
        .min_by(|a, b| a.pos_base[0].total_cmp(&b.pos_base[0]));

    let held_red = [&left, &right].iter().any(|a| {
        a.holding_object
            .as_deref()
            .is_some_and(|n| n.contains("red_block"))
    });
    let red_block_in_drawer = !held_red
        && red_block.as_ref().is_some_and(|b| {
            (b.pos_base[0] - interior_pos[0]).abs() <= interior_half_xy[0] + 0.01
                && (b.pos_base[1] - interior_pos[1]).abs() <= interior_half_xy[1] + 0.01
                && (b.pos_base[2] - interior_pos[2]).abs() <= SURFACE_Z_TOL_M
        });

    Ok(DrawerScene {
        drawer_name,
        handle_pos,
        interior_pos,
        interior_half_xy,
        drawer_open_m,
        max_open_m,
        gripped_by,
        red_block,
        red_block_in_drawer,
        left,
        right,
    })
}

fn check_step(step: &Step) -> Result<(), String> {
    let Action::Command { command, args, .. } = &step.action else {
        return Ok(());
    };
    if command == "move_ee" {
        let pos: [f64; 3] = serde_json::from_value(args["pos"].clone())
            .map_err(|_| "move_ee: invalid position".to_string())?;
        for (axis, (v, (lo, hi))) in pos.iter().zip(WORKSPACE).enumerate() {
            if !v.is_finite() || !(lo..=hi).contains(v) {
                return Err(format!(
                    "{}={v} is outside [{lo}, {hi}]",
                    ["x", "y", "z"][axis]
                ));
            }
        }
        let quat: [f64; 4] = serde_json::from_value(args["quat_xyzw"].clone())
            .map_err(|_| "move_ee: invalid quaternion".to_string())?;
        let norm = quat.iter().map(|q| q * q).sum::<f64>().sqrt();
        if (norm - 1.0).abs() >= 0.02 || !norm.is_finite() {
            return Err(format!("quaternion norm {norm} is not 1"));
        }
    } else if step.contact_ok_mm.is_some() {
        return Err("only a motion can stop short on contact".into());
    }
    Ok(())
}

fn build_plan(kind: &'static str, steps: Vec<Step>, info: Value) -> Result<Plan, Error> {
    for step in &steps {
        check_step(step)
            .map_err(|why| Error::new(format!("{kind}, step {}: {why}", step.phase)))?;
    }
    Plan::new(kind, steps, info)
}

fn round4(pos: [f64; 3]) -> [f64; 3] {
    pos.map(|v| (v * 1e4).round() / 1e4 + 0.0)
}

fn mv(phase: &'static str, arm: Arm, pos: [f64; 3], quat_xyzw: [f64; 4]) -> Step {
    let pos = round4(pos);
    Step {
        phase,
        action: Action::Command {
            command: "move_ee".into(),
            args: json!({
                "arm": arm,
                "pos": pos,
                "quat_xyzw": quat_xyzw,
            }),
            description: format!(
                "move {} arm to [{:.3}, {:.3}, {:.3}]",
                arm.name(),
                pos[0],
                pos[1],
                pos[2]
            ),
        },
        contact_ok_mm: None,
        contact_err_key: None,
    }
}

fn grip(phase: &'static str, arm: Arm, close: bool) -> Step {
    Step {
        phase,
        action: Action::Command {
            command: "grip".into(),
            args: json!({
                "arm": arm,
                "close": close,
            }),
            description: format!(
                "{} {} gripper",
                if close { "close" } else { "open" },
                arm.name()
            ),
        },
        contact_ok_mm: None,
        contact_err_key: None,
    }
}

fn side_arm(y: f64) -> Arm {
    if y >= 0.0 { Arm::Left } else { Arm::Right }
}

pub fn home_pos(arm: Arm) -> [f64; 3] {
    let y = if arm == Arm::Left { 0.15 } else { -0.15 };
    [0.42, y, 0.87]
}

/// Open the drawer to `target_open_m` (default 0.18 m): open -> pregrasp -> grasp -> close -> pull -> release -> retreat.
pub async fn open_drawer<D: Driver>(
    driver: &D,
    arm: Option<Arm>,
    target_open_m: Option<f64>,
) -> Result<Plan, Error> {
    let scene = observe_scene(driver).await?;
    let target = target_open_m.unwrap_or(DEFAULT_OPEN_M);
    if !target.is_finite() || target <= 0.0 || target > scene.max_open_m {
        return Err(Error::new(format!(
            "open_drawer: target_open_m={target} must be in (0, {:.3}] m",
            scene.max_open_m
        )));
    }
    if scene.drawer_open_m >= target - TRAVEL_EPS_M {
        return Err(Error::new(format!(
            "open_drawer: drawer is already open {:.3} m (target {:.3} m)",
            scene.drawer_open_m, target
        )));
    }
    let arm = arm.unwrap_or_else(|| side_arm(scene.handle_pos[1]));
    if let Some(obj) = &scene.arm(arm).holding_object {
        return Err(Error::new(format!(
            "open_drawer: {} arm is holding {obj}; release or use the other arm first",
            arm.name()
        )));
    }
    if let Some(holder) = scene.gripped_by
        && holder != arm
    {
        return Err(Error::new(format!(
            "open_drawer: {} arm is currently gripping the drawer handle",
            holder.name()
        )));
    }

    let h = scene.handle_pos;
    let target_x = scene.closed_handle_x() - target;
    let pregrasp = [h[0] - PREGRASP_BACK_M, h[1], h[2]];
    let pull = [target_x, h[1], h[2]];
    let retreat = [target_x - PREGRASP_BACK_M, h[1], h[2] + RETREAT_RISE_M];

    let steps = vec![
        grip("open", arm, false),
        mv("pregrasp", arm, pregrasp, HANDLE_QUAT),
        mv("grasp", arm, h, HANDLE_QUAT),
        grip("close", arm, true),
        mv("pull", arm, pull, HANDLE_QUAT),
        grip("release", arm, false),
        mv("retreat", arm, retreat, REST_QUAT),
    ];
    build_plan(
        "open_drawer",
        steps,
        json!({
            "drawer": scene.drawer_name,
            "arm": arm,
            "from_open_m": (scene.drawer_open_m * 1e4).round() / 1e4,
            "target_open_m": (target * 1e4).round() / 1e4,
        }),
    )
}

/// Pick the red block (or named object), selecting the same-side arm unless `arm` is specified.
pub async fn pick<D: Driver>(
    driver: &D,
    object: Option<&str>,
    arm: Option<Arm>,
) -> Result<Plan, Error> {
    let query = object.unwrap_or("red_block");
    if query.is_empty()
        || query.len() > 32
        || !query.bytes().all(|b| b.is_ascii_lowercase() || b == b'_')
    {
        return Err(Error::new(
            "pick: object must be a lowercase name such as red_block",
        ));
    }
    let scene = observe_scene(driver).await?;
    let found_val = driver
        .observe("find", json!({ "query": query }))
        .await?
        .into_json()?;
    let found: Vec<SceneObject> =
        serde_json::from_value(found_val).map_err(|_| Error::new("pick: invalid find response"))?;
    let target = found
        .into_iter()
        .min_by(|a, b| a.pos_base[0].total_cmp(&b.pos_base[0]))
        .ok_or_else(|| Error::new(format!("pick: no {query} found")))?;

    if let Some((holder, held_name)) = scene.holding_arm()
        && held_name == target.name
    {
        return Err(Error::new(format!(
            "pick: {} arm is already holding {}",
            holder.name(),
            target.name
        )));
    }
    let arm = arm.unwrap_or_else(|| side_arm(target.pos_base[1]));
    if let Some(obj) = &scene.arm(arm).holding_object {
        return Err(Error::new(format!(
            "pick: {} arm is already holding {obj}",
            arm.name()
        )));
    }
    if scene.gripped_by == Some(arm) {
        return Err(Error::new(format!(
            "pick: {} arm is gripping the drawer handle; release it first",
            arm.name()
        )));
    }

    let g = [
        target.pos_base[0],
        target.pos_base[1],
        target.pos_base[2] + RED_BLOCK_HALF_HEIGHT_M,
    ];
    let back = |k: f64| [0, 1, 2].map(|i| g[i] - k * APPROACH[i]);
    let steps = vec![
        grip("open", arm, false),
        mv("pregrasp", arm, back(0.08), Q70),
        mv("approach", arm, back(0.04), Q70),
        mv("grasp", arm, g, Q70),
        grip("close", arm, true),
        mv("lift", arm, [g[0], g[1], g[2] + 0.12], Q60),
    ];
    build_plan("pick", steps, json!({"object": target.name, "arm": arm}))
}

/// Place the currently held block into the open drawer cavity.
///
/// Safety invariants:
/// - Refuses when `drawer_open_m < MIN_OPEN_FOR_PLACE_M` (prevents front-panel collision).
/// - Refuses when the chosen arm (or both arms) holds no object.
/// - Refuses when the other arm is still gripping the drawer handle.
pub async fn place_in_drawer<D: Driver>(driver: &D, arm: Option<Arm>) -> Result<Plan, Error> {
    let scene = observe_scene(driver).await?;
    if scene.drawer_open_m < MIN_OPEN_FOR_PLACE_M - 1e-4 {
        return Err(Error::new(format!(
            "place_in_drawer: drawer is only open {:.3} m (need at least {:.2} m); open the drawer first to avoid colliding with the front panel",
            scene.drawer_open_m, MIN_OPEN_FOR_PLACE_M
        )));
    }
    let (arm, object) = match arm {
        Some(a) => match scene.arm(a).holding_object.as_deref() {
            Some(obj) => (a, obj.to_string()),
            None => {
                return Err(Error::new(format!(
                    "place_in_drawer: {} arm is not holding an object; pick the red block first",
                    a.name()
                )));
            }
        },
        None => match scene.holding_arm() {
            Some((a, obj)) => (a, obj.to_string()),
            None => {
                return Err(Error::new(
                    "place_in_drawer: neither arm is holding an object; pick the red block first",
                ));
            }
        },
    };
    if let Some(holder) = scene.gripped_by {
        return Err(Error::new(format!(
            "place_in_drawer: {} arm is still gripping the drawer handle; release it first",
            holder.name()
        )));
    }

    let tcp = scene.arm(arm).pos;
    let dst = scene.interior_pos;
    let travel_z = tcp[2]
        .max(dst[2] + PLACE_CLEARANCE_Z_M)
        .min(WORKSPACE[2].1 - 0.04);
    let drop = [dst[0], dst[1], dst[2] + RED_BLOCK_HALF_HEIGHT_M];

    let steps = vec![
        mv("lift", arm, [tcp[0], tcp[1], travel_z], Q60),
        mv("carry", arm, [dst[0], dst[1], travel_z], Q60),
        mv("lower", arm, drop, Q70),
        grip("release", arm, false),
        mv("retreat", arm, [dst[0], dst[1], travel_z], REST_QUAT),
    ];
    build_plan(
        "place_in_drawer",
        steps,
        json!({
            "drawer": scene.drawer_name,
            "object": object,
            "arm": arm,
            "target": round4(drop),
        }),
    )
}

/// Push the drawer closed to its travel limit (`open_m = 0`).
///
/// Safety invariants:
/// - Refuses if either arm is holding an object.
/// - Refuses if the red block is airborne or blocking the drawer front rail.
/// - Refuses if the drawer is already closed within `TRAVEL_EPS_M` (travel-limit protection).
pub async fn close_drawer<D: Driver>(driver: &D, arm: Option<Arm>) -> Result<Plan, Error> {
    let scene = observe_scene(driver).await?;
    if let Some((holder, obj)) = scene.holding_arm() {
        return Err(Error::new(format!(
            "close_drawer: {} arm is still holding {obj}; place or release it before closing the drawer",
            holder.name()
        )));
    }
    if let Some(b) = &scene.red_block {
        let on_drawer_floor = scene.red_block_in_drawer;
        let on_counter = !on_drawer_floor && (b.pos_base[2] - 0.73).abs() <= SURFACE_Z_TOL_M;
        let blocks_front = !on_drawer_floor
            && (b.pos_base[1] - scene.handle_pos[1]).abs() <= scene.interior_half_xy[1] + 0.03
            && b.pos_base[0] >= scene.handle_pos[0] - 0.08
            && b.pos_base[0] <= scene.closed_handle_x() + 0.06;
        if (!on_drawer_floor && !on_counter) || blocks_front {
            return Err(Error::new(
                "close_drawer: red_block is not safely settled clear of the drawer front; place it inside the drawer or on the counter first",
            ));
        }
    }
    if scene.drawer_open_m <= TRAVEL_EPS_M {
        return Err(Error::new(format!(
            "close_drawer: drawer is already closed (open {:.3} m)",
            scene.drawer_open_m
        )));
    }
    let arm = arm.unwrap_or_else(|| side_arm(scene.handle_pos[1]));
    if let Some(holder) = scene.gripped_by
        && holder != arm
    {
        return Err(Error::new(format!(
            "close_drawer: {} arm is currently gripping the drawer handle",
            holder.name()
        )));
    }

    let h = scene.handle_pos;
    let closed_x = scene
        .closed_handle_x()
        .clamp(WORKSPACE[0].0, WORKSPACE[0].1);
    let pregrasp = [h[0] - PREGRASP_BACK_M, h[1], h[2]];
    let push = [closed_x, h[1], h[2]];
    let retreat = [closed_x - 0.08, h[1], h[2] + RETREAT_RISE_M];

    let steps = vec![
        grip("open", arm, false),
        mv("pregrasp", arm, pregrasp, HANDLE_QUAT),
        mv("grasp", arm, h, HANDLE_QUAT),
        grip("close", arm, true),
        mv("push", arm, push, HANDLE_QUAT),
        grip("release", arm, false),
        mv("retreat", arm, retreat, REST_QUAT),
    ];
    build_plan(
        "close_drawer",
        steps,
        json!({
            "drawer": scene.drawer_name,
            "arm": arm,
            "from_open_m": (scene.drawer_open_m * 1e4).round() / 1e4,
            "target_open_m": 0.0,
        }),
    )
}

/// Bring one arm back to its rest pose without changing its gripper state.
pub fn home(arm: Arm) -> Result<Plan, Error> {
    build_plan(
        "home",
        vec![mv("home", arm, home_pos(arm), REST_QUAT)],
        json!({"arm": arm}),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::{Clock, SimRobot, SimScene};

    fn sim() -> SimRobot {
        SimRobot::with_scene(Clock::manual(), SimScene::g1d_drawer())
    }

    #[tokio::test]
    async fn open_drawer_validates_target_range_and_generates_7_steps() {
        let s = sim();
        let plan = open_drawer(&s, None, None).await.unwrap();
        let phases: Vec<_> = plan.steps().iter().map(|st| st.phase).collect();
        assert_eq!(
            phases,
            [
                "open", "pregrasp", "grasp", "close", "pull", "release", "retreat"
            ]
        );
        assert_eq!(plan.info()["arm"], "left");
        assert_eq!(plan.info()["target_open_m"], DEFAULT_OPEN_M);

        for bad in [0.0, -0.05, 0.30, f64::NAN] {
            assert!(open_drawer(&s, None, Some(bad)).await.is_err(), "{bad}");
        }
    }

    #[tokio::test]
    async fn place_refuses_when_drawer_is_closed_and_close_refuses_when_closed() {
        let s = sim();
        let err = place_in_drawer(&s, None).await.unwrap_err().to_string();
        assert!(err.contains("open the drawer first"), "{err}");
        let err = close_drawer(&s, None).await.unwrap_err().to_string();
        assert!(err.contains("already closed"), "{err}");
        assert!(
            s.commands().is_empty(),
            "refused plans must emit zero commands"
        );
    }

    #[test]
    fn workspace_check_rejects_out_of_bounds_and_non_unit_quaternion() {
        let bad_pos = mv("a", Arm::Left, [0.90, 0.0, 0.80], HANDLE_QUAT);
        let bad_quat = mv("b", Arm::Left, [0.40, 0.0, 0.80], [0.0, 0.0, 0.0, 2.0]);
        assert!(build_plan("t", vec![bad_pos], json!({})).is_err());
        assert!(build_plan("t", vec![bad_quat], json!({})).is_err());
    }

    #[test]
    fn home_preserves_gripper_state() {
        for arm in [Arm::Left, Arm::Right] {
            let p = home(arm).unwrap();
            assert_eq!(p.steps().len(), 1);
            assert_eq!(p.steps()[0].phase, "home");
            assert!(p.steps().iter().all(|s| s.command_name() != Some("grip")));
        }
    }
}
