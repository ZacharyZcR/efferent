use super::{Arm, Call, DeltaFrame, RoomTidy, nav};
use crate::{
    Error,
    base::{self, Odom},
    ext::Workspace,
    pack::universal::{Pos, named, pos},
    skill::{Action, Plan, Step},
};
use serde_json::{Value, json};

// Settle margin above the drawer fixture's open_q acceptance threshold so
// measured travel settles cleanly inside the open state.
const DRAWER_OPEN_SETTLE_MARGIN: f64 = 0.002;
// Vertical hover clearance above the drawer handle for approach and retract.
const DRAWER_HOVER_M: f64 = 0.12;

fn check_stop_on_contact(
    has_force_control: bool,
    limit: Option<f64>,
) -> Result<Option<f64>, Error> {
    let Some(v) = limit else {
        return Ok(None);
    };
    if !has_force_control {
        return Err(Error::new("force_control unavailable"));
    }
    if !v.is_finite() || v <= 0.0 {
        return Err(Error::new("stop_on_contact_n must be finite and positive"));
    }
    Ok(Some(v))
}

fn check_grip_force_args(
    has_force_control: bool,
    width_m: Option<f64>,
    max_force_n: Option<f64>,
) -> Result<(Option<f64>, Option<f64>), Error> {
    if (width_m.is_some() || max_force_n.is_some()) && !has_force_control {
        return Err(Error::new("force_control unavailable"));
    }
    if let Some(w) = width_m
        && (!w.is_finite() || w < 0.0)
    {
        return Err(Error::new("width_m must be finite and non-negative"));
    }
    if let Some(f) = max_force_n
        && (!f.is_finite() || f <= 0.0)
    {
        return Err(Error::new("max_force_n must be finite and positive"));
    }
    Ok((width_m, max_force_n))
}

fn step(phase: &'static str, command: &str, args: Value) -> Step {
    Step {
        phase,
        action: Action::Command {
            command: command.into(),
            args,
            description: String::new(),
        },
        contact_ok_mm: None,
        contact_err_key: None,
    }
}

fn drive(m: f64, r: f64) -> Result<Step, Error> {
    base::check(m, r).map_err(Error::new)?;
    Ok(step("drive", "drive", json!({"forward_m":m,"turn_rad":r})))
}

fn turn(steps: &mut Vec<Step>, angle: f64) -> Result<(), Error> {
    let angle = base::wrap(angle);
    let n = (angle.abs() / base::MAX_TURN).ceil() as usize;
    for _ in 0..n {
        steps.push(drive(0., angle / n as f64)?);
    }
    Ok(())
}

fn drive_steps(planned: Vec<nav::DriveStep>) -> Result<Vec<Step>, Error> {
    planned
        .into_iter()
        .map(|s| drive(s.forward_m, s.turn_rad))
        .collect()
}

fn navigate_via_center(s: &Value, base: Odom, target: Pos, station: &str) -> Result<Plan, Error> {
    let mut steps = vec![];
    let (mut x, mut y, mut yaw) = (base.x, base.y, base.yaw);
    if (target[0] - x).hypot(target[1] - y) > 1e-6 {
        for [tx, ty, _] in [pos(&s["stations"]["center"])?, target] {
            let (dx, dy) = (tx - x, ty - y);
            let dist = dx.hypot(dy);
            if dist < 1e-6 {
                continue;
            }
            if dist > 4.0 {
                return Err(Error::new("station outside room"));
            }
            // Back away from the furniture when that needs less turning.
            let heading = dy.atan2(dx);
            let reverse = base::wrap(heading - yaw).abs() > base::MAX_TURN;
            let next = if reverse {
                base::wrap(heading + std::f64::consts::PI)
            } else {
                heading
            };
            turn(&mut steps, next - yaw)?;
            let n = (dist / base::MAX_FORWARD).ceil() as usize;
            for _ in 0..n {
                steps.push(drive(if reverse { -dist } else { dist } / n as f64, 0.)?);
            }
            (x, y, yaw) = (tx, ty, next);
        }
    }
    turn(&mut steps, target[2] - yaw)?;
    if steps.is_empty() {
        steps.push(drive(0., 0.)?);
    }
    Plan::new("go_to", steps, json!({"station":station}))
}

fn navigate_station(s: &Value, base: Odom, station: &str) -> Result<Plan, Error> {
    let target = pos(&s["stations"][station])?;
    if let Some(planned) = nav::plan_to_pose(s, base, target)? {
        return Plan::new("go_to", drive_steps(planned)?, json!({"station":station}));
    }
    // Graceful fallback for legacy drivers that do not publish state.furniture.
    navigate_via_center(s, base, target, station)
}

fn navigate_pose(s: &Value, base: Odom, target: Pos) -> Result<Plan, Error> {
    let planned = nav::plan_to_pose(s, base, target)?
        .ok_or_else(|| Error::new("navigate_to requires state.furniture from the driver"))?;
    Plan::new(
        "navigate_to",
        drive_steps(planned)?,
        json!({"target":target}),
    )
}

pub(crate) fn body([x, y, yaw]: Pos, p: Pos) -> Pos {
    let (sin, cos) = yaw.sin_cos();
    [
        (p[0] - x) * cos + (p[1] - y) * sin,
        (p[1] - y) * cos - (p[0] - x) * sin,
        p[2],
    ]
}

pub(crate) fn reachable(w: Workspace, arm: &str, base: Pos, p: Pos) -> bool {
    body(base, p)
        .into_iter()
        .zip(w.limits(arm))
        .all(|(v, [a, b])| v >= a - 1e-9 && v <= b + 1e-9)
}

fn number(v: &Value) -> Result<f64, Error> {
    v.as_f64()
        .ok_or_else(|| Error::new("missing drawer coordinate"))
}

#[derive(serde::Deserialize)]
pub(crate) struct Torso {
    pub(crate) height_m: f64,
    pub(crate) min_m: f64,
    pub(crate) max_m: f64,
}

pub(crate) fn torso(s: &Value) -> Result<Option<Torso>, Error> {
    s.get("torso")
        .map(|v| {
            serde_json::from_value::<Torso>(v.clone())
                .ok()
                .filter(|t| (t.min_m..=t.max_m).contains(&t.height_m))
                .ok_or_else(|| Error::new("invalid torso state"))
        })
        .transpose()
}

fn move_ee_step(
    workspace: Workspace,
    arm: &str,
    pose: Pos,
    phase: &'static str,
    target: Pos,
    yaw: Option<f64>,
    stop_on_contact_n: Option<f64>,
) -> Result<Step, Error> {
    if !target.into_iter().all(f64::is_finite) || yaw.is_some_and(|a| !a.is_finite()) {
        return Err(Error::new("TCP target must be finite"));
    }
    if !reachable(workspace, arm, pose, target) {
        return Err(Error::new("TCP outside body workspace"));
    }
    let mut args = json!({"arm":arm,"pos":target});
    if let Some(a) = yaw {
        let (sin, cos) = (a * 0.5).sin_cos();
        args["quat_xyzw"] = json!([0., 0., sin, cos]);
    }
    if let Some(n) = stop_on_contact_n {
        args["stop_on_contact_n"] = json!(n);
    }
    Ok(step(phase, "move_ee", args))
}

fn plan_move_ee(
    workspace: Workspace,
    arm: &str,
    pose: Pos,
    target: Pos,
    yaw: Option<f64>,
    stop_on_contact_n: Option<f64>,
) -> Result<Plan, Error> {
    let s = move_ee_step(workspace, arm, pose, "move", target, yaw, stop_on_contact_n)?;
    Plan::new("move_ee", vec![s], json!({"arm":arm}))
}

fn tcp_quat(tcp: &Value, missing: &str) -> Result<[f64; 4], Error> {
    let [qx, qy, qz, qw]: [f64; 4] =
        serde_json::from_value(tcp["quat_xyzw"].clone()).map_err(|_| Error::new(missing))?;
    let norm2 = qx * qx + qy * qy + qz * qz + qw * qw;
    if !norm2.is_finite() || norm2 < 1e-12 {
        return Err(Error::new("invalid tcp.quat_xyzw"));
    }
    let inv = norm2.sqrt().recip();
    Ok([qx * inv, qy * inv, qz * inv, qw * inv])
}

fn rotate_quat([x, y, z, w]: [f64; 4], [vx, vy, vz]: Pos) -> Pos {
    [
        (1.0 - 2.0 * (y * y + z * z)) * vx
            + 2.0 * (x * y - w * z) * vy
            + 2.0 * (x * z + w * y) * vz,
        2.0 * (x * y + w * z) * vx
            + (1.0 - 2.0 * (x * x + z * z)) * vy
            + 2.0 * (y * z - w * x) * vz,
        2.0 * (x * z - w * y) * vx
            + 2.0 * (y * z + w * x) * vy
            + (1.0 - 2.0 * (x * x + y * y)) * vz,
    ]
}

fn tcp_yaw(tcp: &Value) -> Result<f64, Error> {
    let [qx, qy, qz, qw] = tcp_quat(tcp, "delta_ee with dyaw requires tcp.quat_xyzw")?;
    Ok(f64::atan2(
        2.0 * (qw * qz + qx * qy),
        qw * qw + qx * qx - qy * qy - qz * qz,
    ))
}

impl RoomTidy {
    pub(super) fn build(&self, s: &Value, call: Call) -> Result<Plan, Error> {
        use Call::*;
        let base = Odom::from_json(&s["base"]).ok_or_else(|| Error::new("missing base pose"))?;
        let pose = [base.x, base.y, base.yaw];
        let lift = torso(s)?;
        let offset = lift.as_ref().map_or(0., |t| t.height_m - t.max_m);
        let mut workspace = self.workspace;
        workspace.z = workspace.z.map(|z| z + offset);
        let (kind, arm, mut p, yaw) = match call {
            SetTorso { height_m } => {
                if !lift.is_some_and(|t| (t.min_m..=t.max_m).contains(&height_m)) {
                    return Err(Error::new(
                        "torso height outside limits or lift unavailable",
                    ));
                }
                return Plan::new(
                    "set_torso",
                    vec![step("lift", "set_torso", json!({"height_m":height_m}))],
                    json!({}),
                );
            }
            GoTo { station } => return navigate_station(s, base, &station),
            NavigateTo { x, y, yaw } => return navigate_pose(s, base, [x, y, yaw]),
            StepBase {
                forward_m,
                turn_rad,
            } => return Plan::new("step_base", vec![drive(forward_m, turn_rad)?], json!({})),
            LookHead { yaw_rad, pitch_rad } => {
                return Plan::new(
                    "look_head",
                    vec![step(
                        "aim",
                        "look_head",
                        json!({"yaw_rad":yaw_rad,"pitch_rad":pitch_rad}),
                    )],
                    json!({}),
                );
            }
            MoveEe {
                arm,
                pos,
                yaw,
                stop_on_contact_n,
            } => {
                let stop_n = check_stop_on_contact(self.has_force_control, stop_on_contact_n)?;
                return plan_move_ee(workspace, arm.as_str(), pose, pos, yaw, stop_n);
            }
            DeltaEe {
                arm,
                dpos,
                dyaw,
                frame,
                stop_on_contact_n,
            } => {
                let stop_n = check_stop_on_contact(self.has_force_control, stop_on_contact_n)?;
                let arm = arm.as_str();
                let tcp = &s[arm]["tcp"];
                let cur = pos(&tcp["pos"])?;
                let world_dpos = match frame {
                    DeltaFrame::World => dpos,
                    DeltaFrame::Tcp => {
                        let q = tcp_quat(tcp, "delta_ee with frame tcp requires tcp.quat_xyzw")?;
                        rotate_quat(q, dpos)
                    }
                };
                let target = std::array::from_fn(|i| cur[i] + world_dpos[i]);
                let yaw = match dyaw {
                    Some(dy) => Some(base::wrap(tcp_yaw(tcp)? + dy)),
                    None => None,
                };
                return plan_move_ee(workspace, arm, pose, target, yaw, stop_n);
            }
            Grip {
                arm,
                action,
                width_m,
                max_force_n,
            } => {
                let (width_m, max_force_n) =
                    check_grip_force_args(self.has_force_control, width_m, max_force_n)?;
                let arm = arm.as_str();
                let action = action.as_str();
                let mut args = json!({"arm":arm,"action":action});
                if let Some(w) = width_m {
                    args["width_m"] = json!(w);
                }
                if let Some(f) = max_force_n {
                    args["max_force_n"] = json!(f);
                }
                return Plan::new("grip", vec![step(action, "grip", args)], json!({"arm":arm}));
            }
            Pick { object_id, arm } => (
                "pick",
                arm,
                pos(&named(s, "objects", &object_id)?["pos"])?,
                None,
            ),
            PickAt { pos, arm, yaw } => ("pick_at", arm, pos, yaw),
            Place { pos, arm } => ("place", arm, pos, None),
            OpenDrawer { arm } | CloseDrawer { arm } => {
                let kind = if matches!(call, OpenDrawer { .. }) {
                    "open_drawer"
                } else {
                    "close_drawer"
                };
                (
                    kind,
                    arm,
                    pos(&named(s, "fixtures", "desk_drawer")?["handle_pos"])?,
                    None,
                )
            }
            _ => return Err(Error::new("expected motion")),
        };
        let place = kind == "place";
        let arms = match arm {
            Some(Arm::Left) => ["left", "left"],
            Some(Arm::Right) => ["right", "right"],
            None if body(pose, p)[1] < 0. => ["right", "left"],
            None => ["left", "right"],
        };
        let arm = arms
            .into_iter()
            .find(|a| s[a]["gripper"]["holding"] == place && reachable(workspace, a, pose, p))
            .ok_or_else(|| Error::new("no reachable arm with the required grasp state"))?;
        let tcp = pos(&s[arm]["tcp"]["pos"])?;
        let grip = &s[arm]["gripper"];
        if place
            && !self.vision
            && let Some(id) = grip["holding_id"].as_str()
        {
            let obj = pos(&named(s, "objects", id)?["pos"])?;
            p = std::array::from_fn(|i| p[i] + tcp[i] - obj[i]);
        }
        let drawer = kind.ends_with("_drawer");
        let height = if drawer {
            p[2] + DRAWER_HOVER_M
        } else {
            (p[2] + 0.08).max(0.92 + offset)
        };
        let (sin, cos) = pose[2].sin_cos();
        let side = if arm == "left" { 0.18 } else { -0.18 };
        let stow = [
            pose[0] + 0.32 * cos - side * sin,
            pose[1] + 0.32 * sin + side * cos,
            1.025 + offset,
        ];
        let above = |[x, y, _]: Pos| [x, y, height];
        let travel = |phase, q: Pos| -> Result<Step, Error> {
            move_ee_step(
                workspace,
                arm,
                pose,
                phase,
                q,
                (phase == "traverse").then_some(yaw).flatten(),
                None,
            )
        };
        let fingers = |action| step(action, "grip", json!({"arm":arm,"action":action}));
        let mut steps = vec![];
        if tcp[2] < height.min(0.90 + offset) {
            steps.push(travel("lift", above(tcp))?);
        }
        if !place && grip["open"] != true {
            steps.push(fingers("open"));
        }
        steps.extend([travel("traverse", above(p))?, travel("align", p)?]);
        if !place {
            steps.push(fingers("close"));
        }
        if drawer {
            let d = named(s, "fixtures", "desk_drawer")?;
            let axis = match d["axis"].as_str() {
                Some("x") => 0,
                Some("y") => 1,
                _ => return Err(Error::new("invalid drawer axis")),
            };
            // open_q and closed_q are acceptance thresholds. Leave room
            // for the measured travel to settle inside those thresholds.
            let goal = if kind == "open_drawer" {
                number(&d["open_q"])? + DRAWER_OPEN_SETTLE_MARGIN
            } else {
                0.
            };
            p[axis] += number(&d["q"])? - goal;
            steps.push(travel("slide", p)?);
        }
        if place || drawer {
            steps.push(fingers("open"));
        }
        steps.push(travel("raise", above(p))?);
        steps.push(travel("stow", stow)?);
        Plan::new(kind, steps, json!({"arm":arm}))
    }
}
