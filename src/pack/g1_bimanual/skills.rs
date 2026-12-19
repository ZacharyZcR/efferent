//! Unitree G1 bimanual skill recipes and per-arm workspaces, all in the bench frame of
//! `tools/drivers/g1_mujoco_driver.py` (table top at z = 0, +x away from the robot, +y to its left).
//!
//! A hand is described by its TCP and, while it holds something, the offset from the TCP to the held object's
//! centre. `carry`, `place` and `handover` take where the object's centre should go and subtract that offset,
//! so a top-down grasp and the side grasp a hand gets from a handover plan the same way.

use std::f64::consts::PI;

use serde_json::{Value, json};

use crate::Error;
use crate::pack::tabletop::skills::round;
use crate::robot::Arm;
use crate::skill::{Action, Plan, Step};

/// TCP x range [m] (the driver's safety box).
pub const X_M: [f64; 2] = [0.04, 0.30];
/// TCP z range [m]: the driver's box, with the floor raised so a side-gripping finger (11 mm below the TCP)
/// stays clear of the table.
pub const Z_M: [f64; 2] = [0.015, 0.26];
/// TCP y range of each arm [m]: its own half of the bench and 0.10 m past the middle.
pub fn y_m(arm: Arm) -> [f64; 2] {
    match arm {
        Arm::Left => [-0.10, 0.30],
        Arm::Right => [-0.30, 0.10],
    }
}

/// The driver's home TCP of each arm, gripper pointing down.
pub fn home_pos(arm: Arm) -> [f64; 3] {
    match arm {
        Arm::Left => [0.14, 0.18, 0.14],
        Arm::Right => [0.14, -0.18, 0.14],
    }
}

/// The receiving hand grips the object's lower part this far below the giving TCP, clear of its fingertips [m].
pub const HANDOVER_BELOW_M: f64 = 0.024;
/// ... and this far back toward its own side, so the giving fingers can open past its palm [m].
pub const HANDOVER_BACK_M: f64 = 0.012;
/// The receiving hand comes in sideways from this far away [m].
pub const HANDOVER_STANDOFF_M: f64 = 0.09;
/// How far the giving hand rises after letting go, clear of the object's top [m].
pub const RETREAT_UP_M: f64 = 0.06;
/// The shortest object a side grasp below the giving fingers can still hold [m].
pub const HANDOVER_MIN_HEIGHT_M: f64 = 0.046;
/// Hinge angle `open_drawer` pulls a drawer to [rad].
pub const DRAWER_OPEN_RAD: f64 = 0.55;
/// Height of the pregrasp above a drawer handle [m].
pub const HANDLE_ABOVE_M: f64 = 0.074;
/// Allowed Cartesian speed range for forceful contact skills (`strike`, `sweep`) [m/s].
pub const SPEED_M_S: [f64; 2] = [0.05, 1.0];
/// Default impact speed for `strike` [m/s].
pub const DEFAULT_STRIKE_SPEED: f64 = 0.60;
/// Default sweeping speed for `sweep` [m/s].
pub const DEFAULT_SWEEP_SPEED: f64 = 0.60;
/// Windup standoff behind the target along `-dir` for `strike` [m].
pub const STRIKE_WINDUP_M: f64 = 0.06;
/// Follow-through distance past the target along `+dir` for `strike` [m].
pub const STRIKE_FOLLOW_M: f64 = 0.04;
/// Clearance above the sweep plane for `sweep`'s approach and retreat [m].
pub const SWEEP_CLEAR_M: f64 = 0.06;

/// Side-grasp orientation of a receiving hand (quat_xyzw): gripper horizontal, pointing across the bench toward
/// the other arm, fingers closing along x.
fn side_quat(arm: Arm) -> [f64; 4] {
    match arm {
        Arm::Left => [0.5, 0.5, 0.5, -0.5],
        Arm::Right => [0.5, -0.5, 0.5, 0.5],
    }
}

/// +1 for the left arm, -1 for the right: the side of the bench it comes from.
fn side(arm: Arm) -> f64 {
    match arm {
        Arm::Left => 1.0,
        Arm::Right => -1.0,
    }
}

/// One hand as `scene` reports it.
#[derive(Clone, Debug, PartialEq)]
pub struct Hand {
    pub arm: Arm,
    pub tcp: [f64; 3],
    pub quat_xyzw: [f64; 4],
    pub open: bool,
    /// The held object's id and its centre minus the TCP.
    pub holding: Option<(String, [f64; 3])>,
}

impl Hand {
    fn offset(&self) -> [f64; 3] {
        self.holding.as_ref().map_or([0.0; 3], |(_, off)| *off)
    }

    /// Where the held object's centre is, or the TCP when empty.
    fn point(&self) -> [f64; 3] {
        add(self.tcp, self.offset())
    }

    /// The gripper points straight down (within 10°).
    fn top_down(&self) -> bool {
        let [x, y, _, _] = self.quat_xyzw;
        1.0 - 2.0 * (x * x + y * y) > 10f64.to_radians().cos()
    }

    fn empty(&self, kind: &str) -> Result<(), Error> {
        match &self.holding {
            Some((id, _)) => Err(fail(
                kind,
                format!("the {} hand holds {id}; place it first", self.arm.name()),
            )),
            None => Ok(()),
        }
    }

    fn held(&self, kind: &str) -> Result<&str, Error> {
        self.holding
            .as_ref()
            .map(|(id, _)| id.as_str())
            .ok_or_else(|| fail(kind, format!("the {} hand holds nothing", self.arm.name())))
    }
}

/// A hinged drawer as `scene` reports it.
#[derive(Clone, Debug, PartialEq)]
pub struct Drawer {
    pub id: String,
    pub q: f64,
    pub range: [f64; 2],
    pub handle: [f64; 3],
    pub pivot: [f64; 3],
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn fail(kind: &str, why: String) -> Error {
    Error::new(format!("{kind}: {why}"))
}

/// A TCP position rounded to 0.1 mm and inside `arm`'s workspace.
pub fn checked_tcp(arm: Arm, pos: [f64; 3]) -> Result<[f64; 3], String> {
    let pos = pos.map(round);
    for (axis, v, [lo, hi]) in [
        ("x", pos[0], X_M),
        ("y", pos[1], y_m(arm)),
        ("z", pos[2], Z_M),
    ] {
        if !(v.is_finite() && (lo..=hi).contains(&v)) {
            return Err(format!(
                "{} TCP {axis}={v} is outside [{lo}, {hi}] m",
                arm.name()
            ));
        }
    }
    Ok(pos)
}

/// A yaw inside [-π, π].
pub fn checked_yaw(yaw: f64) -> Result<f64, String> {
    if yaw.is_finite() && (-PI..=PI).contains(&yaw) {
        Ok(yaw)
    } else {
        Err(format!("yaw={yaw} is outside [-π, π] rad"))
    }
}

/// A finite height, for `via_z` before the workspace is known.
pub fn checked_z(z: f64) -> Result<f64, String> {
    if z.is_finite() {
        Ok(z)
    } else {
        Err(format!("via_z={z} is not a number"))
    }
}

/// A Cartesian speed inside [`SPEED_M_S`].
pub fn checked_speed(speed: f64) -> Result<f64, String> {
    if speed.is_finite() && (SPEED_M_S[0]..=SPEED_M_S[1]).contains(&speed) {
        Ok(round(speed))
    } else {
        Err(format!(
            "speed={speed} is outside [{}, {}] m/s",
            SPEED_M_S[0], SPEED_M_S[1]
        ))
    }
}

/// A non-zero finite direction vector, returned normalized.
pub fn checked_dir(dir: [f64; 3]) -> Result<[f64; 3], String> {
    if !dir.iter().all(|v| v.is_finite()) {
        return Err("dir has a non-finite component".into());
    }
    let norm = (dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]).sqrt();
    if norm < 1e-6 {
        return Err("dir must be a non-zero vector".into());
    }
    Ok([dir[0] / norm, dir[1] / norm, dir[2] / norm])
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

/// How a `move_ee` turns the hand.
#[derive(Clone, Copy)]
enum Turn {
    Keep,
    Yaw(f64),
    Quat([f64; 4]),
}

/// One straight-line `move_ee` of `arm`'s TCP, checked against its workspace.
fn move_ee(
    kind: &str,
    phase: &'static str,
    arm: Arm,
    pos: [f64; 3],
    turn: Turn,
) -> Result<Step, Error> {
    move_ee_with(kind, phase, arm, pos, turn, None, false)
}

/// One straight-line `move_ee` with optional speed override and `contact_ok` flag.
fn move_ee_with(
    kind: &str,
    phase: &'static str,
    arm: Arm,
    pos: [f64; 3],
    turn: Turn,
    speed: Option<f64>,
    contact_ok: bool,
) -> Result<Step, Error> {
    let pos = checked_tcp(arm, pos).map_err(|why| fail(kind, format!("{phase}: {why}")))?;
    let mut args = json!({"arm": arm.name(), "pos": pos});
    let how = match turn {
        Turn::Keep => String::new(),
        Turn::Yaw(yaw) => {
            args["yaw"] = json!(round(yaw));
            format!(", pointing down at yaw {yaw:.3}")
        }
        Turn::Quat(q) => {
            args["quat_xyzw"] = json!(q);
            ", gripper sideways".into()
        }
    };
    let mut extra = String::new();
    if let Some(v) = speed {
        let v = checked_speed(v).map_err(|why| fail(kind, format!("{phase}: {why}")))?;
        args["speed"] = json!(v);
        extra.push_str(&format!(" at {v:.2} m/s"));
    }
    if contact_ok {
        args["contact_ok"] = json!(true);
        extra.push_str(" (contact_ok)");
    }
    let description = format!(
        "{} TCP to [{:.3}, {:.3}, {:.3}]{how}{extra}",
        arm.name(),
        pos[0],
        pos[1],
        pos[2]
    );
    Ok(command(phase, "move_ee", args, description))
}

fn grip(phase: &'static str, arm: Arm, close: bool) -> Step {
    let action = if close { "close" } else { "open" };
    command(
        phase,
        "grip",
        json!({"arm": arm.name(), "action": action}),
        format!("{action} {} gripper", arm.name()),
    )
}

/// The travel height of the hand point: `via_z`, or where it is now. Never below `lowest`.
fn travel(kind: &str, hand: &Hand, via_z: Option<f64>, lowest: f64) -> Result<f64, Error> {
    let z = round(via_z.unwrap_or(hand.point()[2]));
    if !z.is_finite() || z < lowest {
        let given = if via_z.is_some() {
            "via_z"
        } else {
            "the current height (no via_z given)"
        };
        return Err(fail(
            kind,
            format!("{given} {z} m is below the target height {lowest} m"),
        ));
    }
    Ok(z)
}

/// Vertical to `z`, across to above `to`, down to `to`, for the hand point; the TCP keeps its offset to it.
fn travel_steps(kind: &str, hand: &Hand, z: f64, to: [f64; 3]) -> Result<Vec<Step>, Error> {
    let p = hand.point();
    let off = hand.offset();
    Ok(vec![
        move_ee(
            kind,
            "lift",
            hand.arm,
            sub([p[0], p[1], z], off),
            Turn::Keep,
        )?,
        move_ee(
            kind,
            "traverse",
            hand.arm,
            sub([to[0], to[1], z], off),
            Turn::Keep,
        )?,
        move_ee(kind, "descend", hand.arm, sub(to, off), Turn::Keep)?,
    ])
}

/// Grasp `object` at its centre from above and raise it to the travel height. The hand turns to point down
/// first.
pub fn pick(
    hand: &Hand,
    other: &Hand,
    object: &str,
    at: [f64; 3],
    via_z: Option<f64>,
) -> Result<Plan, Error> {
    hand.empty("pick")?;
    if other.holding.as_ref().is_some_and(|(id, _)| id == object) {
        return Err(fail(
            "pick",
            format!("{object} is in the {} hand; use handover", other.arm.name()),
        ));
    }
    let arm = hand.arm;
    let at = checked_tcp(arm, at).map_err(|why| fail("pick", format!("{object}: {why}")))?;
    let z = travel("pick", hand, via_z, at[2])?;
    let mut steps = Vec::new();
    if !hand.open {
        steps.push(grip("open", arm, false));
    }
    let down = Turn::Yaw(0.0);
    steps.extend([
        move_ee("pick", "lift", arm, [hand.tcp[0], hand.tcp[1], z], down)?,
        move_ee("pick", "traverse", arm, [at[0], at[1], z], down)?,
        move_ee("pick", "descend", arm, at, down)?,
        grip("close", arm, true),
        move_ee("pick", "raise", arm, [at[0], at[1], z], Turn::Keep)?,
    ]);
    Plan::new(
        "pick",
        steps,
        json!({"arm": arm.name(), "object": object, "at": at, "via_z": z}),
    )
}

/// Move the held object's centre up or down to `via_z`, across, then down to `pos`. Only `move_ee` steps, so an
/// interrupted carry can resume.
pub fn carry(hand: &Hand, pos: [f64; 3], via_z: Option<f64>) -> Result<Plan, Error> {
    let object = hand.held("carry")?;
    let z = travel("carry", hand, via_z, pos[2])?;
    Plan::new(
        "carry",
        travel_steps("carry", hand, z, pos)?,
        json!({"arm": hand.arm.name(), "object": object, "to": pos.map(round), "via_z": z}),
    )
}

/// Carry the held object's centre to `pos`, let go, and rise back to the travel height.
pub fn place(hand: &Hand, pos: [f64; 3], via_z: Option<f64>) -> Result<Plan, Error> {
    let object = hand.held("place")?;
    let z = travel("place", hand, via_z, pos[2])?;
    let mut steps = travel_steps("place", hand, z, pos)?;
    steps.push(grip("release", hand.arm, false));
    steps.push(move_ee(
        "place",
        "retreat",
        hand.arm,
        sub([pos[0], pos[1], z], hand.offset()),
        Turn::Keep,
    )?);
    Plan::new(
        "place",
        steps,
        json!({"arm": hand.arm.name(), "object": object, "at": pos.map(round), "via_z": z}),
    )
}

/// Hand the object from `from` to `to` in the air, its centre at `pos`: the giving hand brings it there, the
/// receiving hand opens and comes in sideways below the giving fingers, closes, then the giving hand lets go,
/// rises and goes home. Every step is its own driver goal, so a stop holds both arms between any two of them.
pub fn handover(from: &Hand, to: &Hand, height: f64, pos: [f64; 3]) -> Result<Plan, Error> {
    let kind = "handover";
    let object = from.held(kind)?;
    to.empty(kind)?;
    if !from.top_down() {
        return Err(fail(
            kind,
            format!(
                "the {} hand holds {object} from the side; place it and pick it from above first",
                from.arm.name()
            ),
        ));
    }
    if height < HANDOVER_MIN_HEIGHT_M {
        return Err(fail(
            kind,
            format!(
                "{object} is {height:.3} m tall; a handover needs at least {HANDOVER_MIN_HEIGHT_M} m"
            ),
        ));
    }
    let give = sub(pos, from.offset());
    let s = side(to.arm);
    let reach = [
        give[0],
        give[1] + s * HANDOVER_BACK_M,
        give[2] - HANDOVER_BELOW_M,
    ];
    let standoff = [reach[0], reach[1] + s * HANDOVER_STANDOFF_M, reach[2]];
    let sideways = Turn::Quat(side_quat(to.arm));
    let mut steps = vec![move_ee(kind, "present", from.arm, give, Turn::Keep)?];
    if !to.open {
        steps.push(grip("open", to.arm, false));
    }
    steps.extend([
        move_ee(kind, "approach", to.arm, standoff, sideways)?,
        move_ee(kind, "reach", to.arm, reach, sideways)?,
        grip("clamp", to.arm, true),
        grip("release", from.arm, false),
        move_ee(
            kind,
            "retreat",
            from.arm,
            [give[0], give[1], give[2] + RETREAT_UP_M],
            Turn::Keep,
        )?,
        move_ee(kind, "home", from.arm, home_pos(from.arm), Turn::Yaw(0.0))?,
    ]);
    Plan::new(
        kind,
        steps,
        json!({"object": object, "from": from.arm.name(), "to": to.arm.name(), "at": pos.map(round)}),
    )
}

/// One straight-line TCP move, keeping the hand's orientation unless `yaw` is given.
pub fn move_to(arm: Arm, pos: [f64; 3], yaw: Option<f64>) -> Result<Plan, Error> {
    let yaw = yaw
        .map(checked_yaw)
        .transpose()
        .map_err(|why| fail("move_to", why))?;
    let turn = yaw.map_or(Turn::Keep, Turn::Yaw);
    let step = move_ee("move_to", "move", arm, pos, turn)?;
    Plan::new(
        "move_to",
        vec![step],
        json!({"arm": arm.name(), "to": pos.map(round), "yaw": yaw}),
    )
}

/// Strike a target at `pos` along `dir` with an empty hand: close the gripper if open (so the parallel
/// fingers form a compact impact surface instead of straddling small targets), wind up behind `pos`,
/// thrust through it at `speed` (default [`DEFAULT_STRIKE_SPEED`]) with `contact_ok: true`, and retreat
/// to the windup point.
pub fn strike(
    hand: &Hand,
    pos: [f64; 3],
    dir: [f64; 3],
    speed: Option<f64>,
) -> Result<Plan, Error> {
    let kind = "strike";
    hand.empty(kind)?;
    let speed =
        checked_speed(speed.unwrap_or(DEFAULT_STRIKE_SPEED)).map_err(|why| fail(kind, why))?;
    let unit = checked_dir(dir).map_err(|why| fail(kind, why))?;
    let target = checked_tcp(hand.arm, pos).map_err(|why| fail(kind, format!("target: {why}")))?;
    let windup = [
        pos[0] - unit[0] * STRIKE_WINDUP_M,
        pos[1] - unit[1] * STRIKE_WINDUP_M,
        pos[2] - unit[2] * STRIKE_WINDUP_M,
    ];
    let impact = [
        pos[0] + unit[0] * STRIKE_FOLLOW_M,
        pos[1] + unit[1] * STRIKE_FOLLOW_M,
        pos[2] + unit[2] * STRIKE_FOLLOW_M,
    ];
    let arm = hand.arm;
    let mut steps = Vec::new();
    if hand.open {
        steps.push(grip("close", arm, true));
    }
    steps.extend([
        move_ee(kind, "windup", arm, windup, Turn::Yaw(0.0))?,
        move_ee_with(kind, "strike", arm, impact, Turn::Keep, Some(speed), true)?,
        move_ee(kind, "retreat", arm, windup, Turn::Keep)?,
    ]);
    Plan::new(
        kind,
        steps,
        json!({"arm": arm.name(), "pos": target, "dir": unit.map(round), "speed": speed}),
    )
}

/// Sweep across the bench from `from` to `to` at height `z` with an empty hand: close the gripper if open,
/// move above `from`, descend to `z`, sweep horizontally to `to` at `speed` (default
/// [`DEFAULT_SWEEP_SPEED`]) with `contact_ok: true`, and retreat upward.
pub fn sweep(
    hand: &Hand,
    from: [f64; 2],
    to: [f64; 2],
    z: f64,
    speed: Option<f64>,
) -> Result<Plan, Error> {
    let kind = "sweep";
    hand.empty(kind)?;
    let speed =
        checked_speed(speed.unwrap_or(DEFAULT_SWEEP_SPEED)).map_err(|why| fail(kind, why))?;
    if !(from[0].is_finite() && from[1].is_finite() && to[0].is_finite() && to[1].is_finite()) {
        return Err(fail(kind, "from/to has a non-finite coordinate".into()));
    }
    if (to[0] - from[0]).hypot(to[1] - from[1]) < 1e-4 {
        return Err(fail(kind, "from and to must be distinct".into()));
    }
    if !z.is_finite() {
        return Err(fail(kind, format!("z={z} is not a number")));
    }
    let arm = hand.arm;
    let clear_z = z + SWEEP_CLEAR_M;
    let mut steps = Vec::new();
    if hand.open {
        steps.push(grip("close", arm, true));
    }
    steps.extend([
        move_ee(
            kind,
            "above",
            arm,
            [from[0], from[1], clear_z],
            Turn::Yaw(0.0),
        )?,
        move_ee(kind, "descend", arm, [from[0], from[1], z], Turn::Keep)?,
        move_ee_with(
            kind,
            "sweep",
            arm,
            [to[0], to[1], z],
            Turn::Keep,
            Some(speed),
            true,
        )?,
        move_ee(kind, "retreat", arm, [to[0], to[1], clear_z], Turn::Keep)?,
    ]);
    Plan::new(
        kind,
        steps,
        json!({"arm": arm.name(), "from": from.map(round), "to": to.map(round), "z": round(z), "speed": speed}),
    )
}

/// Bring an empty arm back to its rest pose, gripper pointing down.
pub fn home(hand: &Hand) -> Result<Plan, Error> {
    hand.empty("home")?;
    let step = move_ee("home", "home", hand.arm, home_pos(hand.arm), Turn::Yaw(0.0))?;
    Plan::new("home", vec![step], json!({"arm": hand.arm.name()}))
}

/// Swing a hinged drawer open by its handle: above it, down, grasp, pull along the hinge's arc in two steps
/// (turning the hand with the drawer), let go, rise.
pub fn open_drawer(hand: &Hand, drawer: Option<&Drawer>) -> Result<Plan, Error> {
    let kind = "open_drawer";
    hand.empty(kind)?;
    let d = drawer.ok_or_else(|| fail(kind, "there is no drawer in this scene".into()))?;
    let target = DRAWER_OPEN_RAD.min(d.range[1]);
    if d.q >= target - 0.05 {
        return Err(fail(
            kind,
            format!("{} is already open ({:.2} rad)", d.id, d.q),
        ));
    }
    let r = sub(d.handle, d.pivot);
    let arc = |q: f64| {
        let (s, c) = (q - d.q).sin_cos();
        [
            d.pivot[0] + c * r[0] - s * r[1],
            d.pivot[1] + s * r[0] + c * r[1],
            d.handle[2],
        ]
    };
    let mid = (d.q + target) / 2.0;
    let up = |p: [f64; 3]| [p[0], p[1], p[2] + HANDLE_ABOVE_M];
    let arm = hand.arm;
    let mut steps = Vec::new();
    if !hand.open {
        steps.push(grip("open", arm, false));
    }
    steps.extend([
        move_ee(kind, "above", arm, up(d.handle), Turn::Yaw(d.q))?,
        move_ee(kind, "descend", arm, d.handle, Turn::Yaw(d.q))?,
        grip("grasp", arm, true),
        move_ee(kind, "pull", arm, arc(mid), Turn::Yaw(mid))?,
        move_ee(kind, "swing", arm, arc(target), Turn::Yaw(target))?,
        grip("release", arm, false),
        move_ee(kind, "retreat", arm, up(arc(target)), Turn::Keep)?,
    ]);
    Plan::new(
        kind,
        steps,
        json!({"arm": arm.name(), "drawer": d.id, "from_rad": round(d.q), "to_rad": target}),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    pub fn hand(arm: Arm, tcp: [f64; 3]) -> Hand {
        Hand {
            arm,
            tcp,
            quat_xyzw: [0.0, 0.0, 0.0, 1.0],
            open: true,
            holding: None,
        }
    }

    fn holding(arm: Arm, tcp: [f64; 3], off: [f64; 3]) -> Hand {
        Hand {
            open: false,
            holding: Some(("parcel".into(), off)),
            ..hand(arm, tcp)
        }
    }

    fn calls(plan: &Plan) -> Vec<(String, Value)> {
        plan.steps()
            .iter()
            .map(|s| {
                let (c, a) = s.command_call().unwrap();
                (c.to_string(), a)
            })
            .collect()
    }

    fn err(r: Result<Plan, Error>) -> String {
        r.unwrap_err().to_string()
    }

    #[test]
    fn each_arm_has_its_own_closed_workspace() {
        assert!(checked_tcp(Arm::Left, [0.04, -0.10, 0.015]).is_ok());
        assert!(checked_tcp(Arm::Right, [0.30, 0.10, 0.26]).is_ok());
        for (arm, pos, axis) in [
            (Arm::Left, [0.2, -0.11, 0.1], "y="),
            (Arm::Right, [0.2, 0.11, 0.1], "y="),
            (Arm::Left, [0.31, 0.0, 0.1], "x="),
            (Arm::Right, [0.2, 0.0, 0.01], "z="),
            (Arm::Right, [0.2, 0.0, 0.27], "z="),
            (Arm::Left, [f64::NAN, 0.0, 0.1], "x="),
        ] {
            let e = checked_tcp(arm, pos).unwrap_err();
            assert!(e.contains(axis) && e.starts_with(arm.name()), "{e}");
        }
        assert!(move_to(Arm::Left, [0.2, 0.0, 0.1], Some(3.3)).is_err());
    }

    #[test]
    fn pick_points_down_grasps_the_centre_and_refuses_a_full_hand() {
        let left = hand(Arm::Left, [0.14, 0.18, 0.14]);
        let right = hand(Arm::Right, [0.14, -0.18, 0.14]);
        let plan = pick(&left, &right, "parcel", [0.16, 0.18, 0.03], Some(0.12)).unwrap();
        let phases: Vec<_> = plan.steps().iter().map(|s| s.phase).collect();
        assert_eq!(phases, ["lift", "traverse", "descend", "close", "raise"]);
        let c = calls(&plan);
        assert_eq!(
            c[0].1,
            json!({"arm": "left", "pos": [0.14, 0.18, 0.12], "yaw": 0.0})
        );
        assert_eq!(
            c[2].1,
            json!({"arm": "left", "pos": [0.16, 0.18, 0.03], "yaw": 0.0})
        );
        assert_eq!(
            c[3],
            ("grip".into(), json!({"arm": "left", "action": "close"}))
        );
        assert_eq!(c[4].1, json!({"arm": "left", "pos": [0.16, 0.18, 0.12]}));

        let full = holding(Arm::Left, [0.14, 0.18, 0.14], [0.0; 3]);
        assert!(err(pick(&full, &right, "x", [0.16, 0.18, 0.03], None)).contains("place it first"));
        let other = holding(Arm::Right, [0.14, -0.18, 0.14], [0.0; 3]);
        assert!(err(pick(&left, &other, "parcel", [0.16, 0.0, 0.03], None)).contains("handover"));
        // outside the left arm's half of the bench, or below the table floor
        assert!(err(pick(&left, &right, "far", [0.16, -0.2, 0.03], None)).contains("y="));
        assert!(err(pick(&left, &right, "flat", [0.16, 0.18, 0.005], None)).contains("z="));
        assert!(
            err(pick(
                &left,
                &right,
                "parcel",
                [0.16, 0.18, 0.03],
                Some(0.02)
            ))
            .contains("below")
        );
    }

    #[test]
    fn carry_and_place_move_the_object_centre_through_the_grasp_offset() {
        // a side grasp: the object's centre is 17 mm toward +y and 24 mm above the TCP
        let side = holding(Arm::Right, [0.18, 0.008, 0.116], [0.0, 0.017, 0.024]);
        let plan = carry(&side, [0.14, -0.16, 0.06], Some(0.095)).unwrap();
        assert!(
            plan.steps()
                .iter()
                .all(|s| s.command_name() == Some("move_ee"))
        );
        let c = calls(&plan);
        assert_eq!(c[0].1["pos"], json!([0.18, 0.008, 0.071]));
        assert_eq!(c[1].1["pos"], json!([0.14, -0.177, 0.071]));
        assert_eq!(c[2].1["pos"], json!([0.14, -0.177, 0.036]));
        assert!(c.iter().all(|(_, a)| a.get("yaw").is_none()));

        let plan = place(&side, [0.14, -0.16, 0.04], Some(0.095)).unwrap();
        let phases: Vec<_> = plan.steps().iter().map(|s| s.phase).collect();
        assert_eq!(
            phases,
            ["lift", "traverse", "descend", "release", "retreat"]
        );
        let c = calls(&plan);
        assert_eq!(c[2].1["pos"], json!([0.14, -0.177, 0.016]));
        assert_eq!(
            c[3],
            ("grip".into(), json!({"arm": "right", "action": "open"}))
        );
        assert_eq!(c[4].1["pos"], json!([0.14, -0.177, 0.071]));

        let empty = hand(Arm::Right, [0.14, -0.18, 0.14]);
        assert!(err(carry(&empty, [0.14, -0.16, 0.06], None)).contains("holds nothing"));
        assert!(err(place(&empty, [0.14, -0.16, 0.04], None)).contains("holds nothing"));
        // the TCP would go below the floor to put the object's centre at 0.03
        assert!(err(place(&side, [0.14, -0.16, 0.03], Some(0.095))).contains("z="));
        // and the right arm may not reach far into the left half
        assert!(err(carry(&side, [0.14, 0.2, 0.06], Some(0.095))).contains("y="));
    }

    #[test]
    fn handover_presents_then_the_receiver_comes_in_sideways_clamps_and_the_giver_lets_go() {
        let left = holding(Arm::Left, [0.16, 0.18, 0.14], [0.0; 3]);
        let right = Hand {
            open: false,
            ..hand(Arm::Right, [0.14, -0.18, 0.14])
        };
        let plan = handover(&left, &right, 0.06, [0.18, 0.02, 0.14]).unwrap();
        let phases: Vec<_> = plan.steps().iter().map(|s| s.phase).collect();
        assert_eq!(
            phases,
            [
                "present", "open", "approach", "reach", "clamp", "release", "retreat", "home"
            ]
        );
        let c = calls(&plan);
        assert_eq!(c[0].1, json!({"arm": "left", "pos": [0.18, 0.02, 0.14]}));
        assert_eq!(
            c[1],
            ("grip".into(), json!({"arm": "right", "action": "open"}))
        );
        let q = json!([0.5, -0.5, 0.5, 0.5]);
        assert_eq!(
            c[2].1,
            json!({"arm": "right", "pos": [0.18, -0.082, 0.116], "quat_xyzw": q})
        );
        assert_eq!(
            c[3].1,
            json!({"arm": "right", "pos": [0.18, 0.008, 0.116], "quat_xyzw": q})
        );
        assert_eq!(
            c[4],
            ("grip".into(), json!({"arm": "right", "action": "close"}))
        );
        assert_eq!(
            c[5],
            ("grip".into(), json!({"arm": "left", "action": "open"}))
        );
        assert_eq!(c[6].1, json!({"arm": "left", "pos": [0.18, 0.02, 0.2]}));
        assert_eq!(
            c[7].1,
            json!({"arm": "left", "pos": [0.14, 0.18, 0.14], "yaw": 0.0})
        );
        assert_eq!(plan.info()["object"], "parcel");

        // mirrored: the left hand comes in from +y
        let right = holding(Arm::Right, [0.16, -0.16, 0.14], [0.0; 3]);
        let left = hand(Arm::Left, [0.14, 0.18, 0.14]);
        let plan = handover(&right, &left, 0.06, [0.18, -0.02, 0.14]).unwrap();
        let c = calls(&plan);
        assert_eq!(plan.steps()[1].phase, "approach");
        assert_eq!(
            c[1].1,
            json!({"arm": "left", "pos": [0.18, 0.082, 0.116], "quat_xyzw": [0.5, 0.5, 0.5, -0.5]})
        );
    }

    #[test]
    fn handover_refuses_before_anything_moves() {
        let left = holding(Arm::Left, [0.16, 0.18, 0.14], [0.0; 3]);
        let right = hand(Arm::Right, [0.14, -0.18, 0.14]);
        let at = [0.18, 0.02, 0.14];
        let empty = hand(Arm::Left, [0.14, 0.18, 0.14]);
        assert!(err(handover(&empty, &right, 0.06, at)).contains("holds nothing"));
        let full = holding(Arm::Right, [0.14, -0.18, 0.14], [0.0; 3]);
        assert!(err(handover(&left, &full, 0.06, at)).contains("place it first"));
        let sideways = Hand {
            quat_xyzw: [0.5, -0.5, 0.5, 0.5],
            ..holding(Arm::Left, [0.16, 0.18, 0.14], [0.0; 3])
        };
        assert!(err(handover(&sideways, &right, 0.06, at)).contains("from the side"));
        assert!(err(handover(&left, &right, 0.03, at)).contains("tall"));
        // too high to rise clear afterwards, or out of the receiver's reach
        assert!(err(handover(&left, &right, 0.06, [0.18, 0.02, 0.22])).contains("retreat"));
        assert!(err(handover(&left, &right, 0.06, [0.18, 0.2, 0.14])).contains("right TCP y="));
    }

    #[test]
    fn open_drawer_follows_the_hinge_arc_and_refuses_without_a_drawer() {
        let drawer = Drawer {
            id: "kitchen_drawer".into(),
            q: 0.0,
            range: [0.0, 1.35],
            handle: [0.214, -0.124, 0.066],
            pivot: [0.252, -0.282, 0.0],
        };
        let right = hand(Arm::Right, [0.14, -0.18, 0.14]);
        let plan = open_drawer(&right, Some(&drawer)).unwrap();
        let phases: Vec<_> = plan.steps().iter().map(|s| s.phase).collect();
        assert_eq!(
            phases,
            [
                "above", "descend", "grasp", "pull", "swing", "release", "retreat"
            ]
        );
        let c = calls(&plan);
        assert_eq!(
            c[1].1,
            json!({"arm": "right", "pos": [0.214, -0.124, 0.066], "yaw": 0.0})
        );
        // the same arc as the driver's own drawer test: arc(0.55)
        let (s, cs) = 0.55f64.sin_cos();
        let x = round(0.252 - 0.038 * cs - 0.158 * s);
        let y = round(-0.282 - 0.038 * s + 0.158 * cs);
        assert_eq!(
            c[4].1,
            json!({"arm": "right", "pos": [x, y, 0.066], "yaw": 0.55})
        );
        assert_eq!(c[3].1["yaw"], json!(0.275));

        let left = hand(Arm::Left, [0.14, 0.18, 0.14]);
        assert!(err(open_drawer(&left, Some(&drawer))).contains("left TCP y="));
        assert!(err(open_drawer(&right, None)).contains("no drawer"));
        let open = Drawer { q: 0.52, ..drawer };
        assert!(err(open_drawer(&right, Some(&open))).contains("already open"));
        let full = holding(Arm::Right, [0.14, -0.18, 0.14], [0.0; 3]);
        assert!(err(open_drawer(&full, Some(&open))).contains("place it first"));
    }

    #[test]
    fn home_points_down_and_refuses_while_holding() {
        let c = calls(&home(&hand(Arm::Right, [0.2, 0.0, 0.1])).unwrap());
        assert_eq!(
            c[0].1,
            json!({"arm": "right", "pos": [0.14, -0.18, 0.14], "yaw": 0.0})
        );
        let full = holding(Arm::Right, [0.2, 0.0, 0.1], [0.0; 3]);
        assert!(err(home(&full)).contains("place it first"));
    }

    #[test]
    fn strike_plans_windup_contact_and_retreat_and_refuses_bad_args() {
        let right = hand(Arm::Right, [0.14, -0.18, 0.14]);
        let plan = strike(&right, [0.17, -0.10, 0.035], [2.0, 0.0, 0.0], None).unwrap();
        let phases: Vec<_> = plan.steps().iter().map(|s| s.phase).collect();
        assert_eq!(phases, ["close", "windup", "strike", "retreat"]);
        let c = calls(&plan);
        assert_eq!(
            c[0],
            ("grip".into(), json!({"arm": "right", "action": "close"}))
        );
        assert_eq!(
            c[1].1,
            json!({"arm": "right", "pos": [0.11, -0.1, 0.035], "yaw": 0.0})
        );
        assert_eq!(
            c[2].1,
            json!({"arm": "right", "pos": [0.21, -0.1, 0.035], "speed": 0.60, "contact_ok": true})
        );
        assert_eq!(c[3].1, json!({"arm": "right", "pos": [0.11, -0.1, 0.035]}));
        assert!(c[1].1.get("contact_ok").is_none());
        assert!(c[3].1.get("contact_ok").is_none());

        // Already closed hand skips the close step; custom speed at upper boundary 1.0 m/s
        let closed = Hand {
            open: false,
            ..right.clone()
        };
        let plan = strike(&closed, [0.17, -0.10, 0.035], [1.0, 0.0, 0.0], Some(1.0)).unwrap();
        let phases: Vec<_> = plan.steps().iter().map(|s| s.phase).collect();
        assert_eq!(phases, ["windup", "strike", "retreat"]);
        assert_eq!(calls(&plan)[1].1["speed"], json!(1.0));

        // Refusals: speed out of range (> 1.0 or < 0.05), zero dir, workspace violation (target/windup/follow), holding
        assert!(
            err(strike(
                &right,
                [0.17, -0.10, 0.035],
                [1.0, 0.0, 0.0],
                Some(0.04)
            ))
            .contains("speed=")
        );
        assert!(
            err(strike(
                &right,
                [0.17, -0.10, 0.035],
                [1.0, 0.0, 0.0],
                Some(1.01)
            ))
            .contains("speed=")
        );
        assert!(
            err(strike(
                &right,
                [0.17, -0.10, 0.035],
                [1.0, 0.0, 0.0],
                Some(1.2)
            ))
            .contains("speed=")
        );
        assert!(
            err(strike(&right, [0.17, -0.10, 0.035], [0.0, 0.0, 0.0], None)).contains("non-zero")
        );
        assert!(
            err(strike(&right, [0.17, 0.20, 0.035], [1.0, 0.0, 0.0], None))
                .contains("right TCP y=")
        );
        assert!(
            err(strike(&right, [0.28, -0.10, 0.035], [1.0, 0.0, 0.0], None))
                .contains("strike: right TCP x=")
        );
        assert!(
            err(strike(&right, [0.08, -0.10, 0.035], [1.0, 0.0, 0.0], None))
                .contains("windup: right TCP x=")
        );
        let full = holding(Arm::Right, [0.14, -0.18, 0.14], [0.0; 3]);
        assert!(
            err(strike(&full, [0.17, -0.10, 0.035], [1.0, 0.0, 0.0], None))
                .contains("place it first")
        );
    }

    #[test]
    fn sweep_plans_above_descend_contact_and_retreat_and_refuses_bad_args() {
        let left = hand(Arm::Left, [0.14, 0.18, 0.14]);
        let plan = sweep(&left, [0.08, 0.085], [0.24, 0.085], 0.085, None).unwrap();
        let phases: Vec<_> = plan.steps().iter().map(|s| s.phase).collect();
        assert_eq!(phases, ["close", "above", "descend", "sweep", "retreat"]);
        let c = calls(&plan);
        assert_eq!(
            c[0],
            ("grip".into(), json!({"arm": "left", "action": "close"}))
        );
        assert_eq!(
            c[1].1,
            json!({"arm": "left", "pos": [0.08, 0.085, 0.145], "yaw": 0.0})
        );
        assert_eq!(c[2].1, json!({"arm": "left", "pos": [0.08, 0.085, 0.085]}));
        assert_eq!(
            c[3].1,
            json!({"arm": "left", "pos": [0.24, 0.085, 0.085], "speed": 0.60, "contact_ok": true})
        );
        assert_eq!(c[4].1, json!({"arm": "left", "pos": [0.24, 0.085, 0.145]}));

        let closed = Hand {
            open: false,
            ..left.clone()
        };
        let plan = sweep(&closed, [0.08, 0.085], [0.24, 0.085], 0.085, Some(0.6)).unwrap();
        let phases: Vec<_> = plan.steps().iter().map(|s| s.phase).collect();
        assert_eq!(phases, ["above", "descend", "sweep", "retreat"]);
        assert_eq!(calls(&plan)[2].1["speed"], json!(0.6));

        // Refusals: speed (> 1.0 or < 0.05), identical endpoints, arm workspace, ceiling clearance, holding
        assert!(
            err(sweep(&left, [0.14, 0.19], [0.14, 0.00], 0.055, Some(1.01))).contains("speed=")
        );
        assert!(err(sweep(&left, [0.14, 0.19], [0.14, 0.00], 0.055, Some(1.2))).contains("speed="));
        assert!(
            err(sweep(&left, [0.14, 0.19], [0.14, 0.00], 0.055, Some(0.01))).contains("speed=")
        );
        assert!(err(sweep(&left, [0.14, 0.10], [0.14, 0.10], 0.055, None)).contains("distinct"));
        assert!(
            err(sweep(&left, [0.14, 0.10], [0.14, -0.20], 0.055, None)).contains("left TCP y=")
        );
        assert!(
            err(sweep(&left, [0.14, 0.19], [0.14, 0.00], 0.22, None))
                .contains("above: left TCP z=")
        );
        let full = holding(Arm::Left, [0.14, 0.18, 0.14], [0.0; 3]);
        assert!(
            err(sweep(&full, [0.14, 0.19], [0.14, 0.00], 0.055, None)).contains("place it first")
        );
    }
}
