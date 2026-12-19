//! G1 bimanual tool schema, call parsing, the public scene projection and dispatch.

use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

use super::skills::{self, Drawer, Hand};
use crate::Error;
use crate::driver::{Driver, Observation};
use crate::pack::tabletop::skills::round;
use crate::pack::tabletop::tools::{Gripper, Object, Tcp, Zone};
use crate::pack::{ToolCall, tool};
use crate::robot::{Arm, clip};
use crate::skill::Plan;

/// A tool call from the model, parsed and range-checked before anything runs.
#[derive(Debug, Deserialize)]
#[serde(
    tag = "name",
    content = "args",
    rename_all = "snake_case",
    deny_unknown_fields
)]
pub enum Call {
    Scene {},
    Pick {
        arm: Arm,
        object_id: String,
        via_z: Option<f64>,
    },
    Carry {
        arm: Arm,
        pos: [f64; 3],
        via_z: Option<f64>,
    },
    Place {
        arm: Arm,
        pos: [f64; 3],
        via_z: Option<f64>,
    },
    Handover {
        from_arm: Arm,
        to_arm: Arm,
        pos: [f64; 3],
    },
    MoveTo {
        arm: Arm,
        pos: [f64; 3],
        yaw: Option<f64>,
    },
    OpenDrawer {
        arm: Arm,
    },
    Strike {
        arm: Arm,
        pos: [f64; 3],
        dir: [f64; 3],
        speed: Option<f64>,
    },
    Sweep {
        arm: Arm,
        from: [f64; 2],
        to: [f64; 2],
        z: f64,
        speed: Option<f64>,
    },
    Home {
        arm: Arm,
    },
}

/// `resume` on the G1, for the core-owned schema.
pub const RESUME: &str = "START resuming the just-interrupted motion from the step it was stopped on, to the same absolute targets. Only a motion with no gripper action left in it can resume: carry, move_to and home always, pick only during its final raise, strike and sweep once any initial gripper close is done, and place, handover and open_drawer only once their last gripper action is done. Valid only when the person asks to continue and no other motion or unrelated speech happened since.";
/// `hold` on the G1, for the core-owned schema.
pub const HOLD: &str = "Stop the current motion; both arms decelerate and hold where they are. Both grippers keep what they hold.";

/// Static checks before the scene is read. A bad call rejects the whole reply.
fn check(call: &Call) -> Result<(), String> {
    let z = |via: &Option<f64>| via.map_or(Ok(0.0), skills::checked_z).map(drop);
    match call {
        Call::Pick { object_id, .. } if object_id.trim().is_empty() => {
            Err("object_id is empty".into())
        }
        Call::Pick { via_z, .. } | Call::Carry { via_z, .. } | Call::Place { via_z, .. } => {
            z(via_z)
        }
        Call::Handover {
            from_arm, to_arm, ..
        } if from_arm == to_arm => Err("from_arm and to_arm must be different arms".into()),
        Call::MoveTo { arm, pos, yaw } => skills::checked_tcp(*arm, *pos)
            .map(drop)
            .and(yaw.map_or(Ok(0.0), skills::checked_yaw).map(drop)),
        Call::Strike {
            arm,
            pos,
            dir,
            speed,
        } => skills::checked_tcp(*arm, *pos)
            .map(drop)
            .and_then(|()| skills::checked_dir(*dir).map(drop))
            .and_then(|()| speed.map_or(Ok(0.0), skills::checked_speed).map(drop)),
        Call::Sweep {
            arm,
            from,
            to,
            z,
            speed,
        } => {
            if !(from[0].is_finite()
                && from[1].is_finite()
                && to[0].is_finite()
                && to[1].is_finite())
            {
                return Err("from/to has a non-finite coordinate".into());
            }
            if (to[0] - from[0]).hypot(to[1] - from[1]) < 1e-4 {
                return Err("from and to must be distinct".into());
            }
            skills::checked_tcp(*arm, [from[0], from[1], *z])
                .map(drop)
                .and_then(|()| skills::checked_tcp(*arm, [to[0], to[1], *z]).map(drop))
                .and_then(|()| speed.map_or(Ok(0.0), skills::checked_speed).map(drop))
        }
        _ => Ok(()),
    }
}

pub fn parse_call(name: &str, args: Value) -> Result<ToolCall<Call>, String> {
    let call: Call = serde_json::from_value(json!({"name": name, "args": args}))
        .map_err(|e| format!("{name}: {}", clip(&e.to_string(), 200)))?;
    check(&call).map_err(|why| format!("{name}: {why}"))?;
    Ok(match call {
        Call::Scene {} => ToolCall::Read(call),
        _ => ToolCall::Motion(call),
    })
}

/// One arm as the model sees it.
#[derive(Debug, Deserialize, Serialize)]
pub struct ArmState {
    pub tcp: Tcp,
    pub gripper: Gripper,
}

#[derive(Debug, Deserialize, Serialize)]
pub struct Arms {
    pub left: ArmState,
    pub right: ArmState,
}

/// A fixture; `pivot` is a hinge's axis point.
#[derive(Debug, Deserialize, Serialize)]
pub struct Fixture {
    pub id: String,
    pub kind: String,
    pub axis: String,
    pub q: f64,
    pub range: [f64; 2],
    pub handle_pos: [f64; 3],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pivot: Option<[f64; 3]>,
}

/// What the model may see of `observe("state")`: both arms, the objects, the zones and the fixtures. Joint
/// angles, speeds, contact forces and the scene name are dropped here.
#[derive(Debug, Deserialize, Serialize)]
pub struct Scene {
    #[serde(flatten)]
    pub arms: Arms,
    pub objects: Vec<Object>,
    #[serde(default)]
    pub zones: Vec<Zone>,
    #[serde(default)]
    pub fixtures: Vec<Fixture>,
}

fn r<const N: usize>(v: [f64; N]) -> [f64; N] {
    v.map(round)
}

impl Scene {
    /// Parse a raw state; fails if either arm is missing.
    pub fn from_state(state: Value) -> Result<Scene, Error> {
        serde_json::from_value(state)
            .map_err(|e| Error::new(format!("state: {}", clip(&e.to_string(), 200))))
    }

    pub fn object(&self, id: &str) -> Result<&Object, Error> {
        self.objects.iter().find(|o| o.id == id).ok_or_else(|| {
            let ids: Vec<&str> = self.objects.iter().map(|o| o.id.as_str()).collect();
            Error::new(format!(
                "no object `{}` on the bench (objects: {ids:?})",
                clip(id, 40)
            ))
        })
    }

    /// One hand, with the offset from its TCP to what it holds.
    pub fn hand(&self, arm: Arm) -> Result<Hand, Error> {
        let a = match arm {
            Arm::Left => &self.arms.left,
            Arm::Right => &self.arms.right,
        };
        // A held drawer handle is not an object: no offset, but the hand is not empty.
        let holding = a.gripper.holding.then(|| {
            let id = a.gripper.holding_id.as_deref().unwrap_or("something");
            let off = self
                .objects
                .iter()
                .find(|o| o.id == id)
                .map_or([0.0; 3], |o| {
                    let t = a.tcp.pos;
                    [o.pos[0] - t[0], o.pos[1] - t[1], o.pos[2] - t[2]]
                });
            (id.to_string(), off)
        });
        Ok(Hand {
            arm,
            tcp: a.tcp.pos,
            quat_xyzw: a.tcp.quat_xyzw,
            open: a.gripper.open,
            holding,
        })
    }

    /// The first hinged drawer that reports its pivot.
    pub fn drawer(&self) -> Option<Drawer> {
        self.fixtures.iter().find_map(|f| {
            Some(Drawer {
                id: f.id.clone(),
                q: f.q,
                range: f.range,
                handle: f.handle_pos,
                pivot: f.pivot.filter(|_| f.kind == "hinge_drawer")?,
            })
        })
    }

    /// The scene as the model sees it, rounded to 0.1 mm.
    pub fn public(mut self) -> Value {
        for a in [&mut self.arms.left, &mut self.arms.right] {
            a.tcp.pos = r(a.tcp.pos);
            a.tcp.quat_xyzw = r(a.tcp.quat_xyzw);
            a.gripper.width_m = round(a.gripper.width_m);
        }
        for o in &mut self.objects {
            o.pos = r(o.pos);
            o.quat_xyzw = r(o.quat_xyzw);
            o.size_m = o.size_m.map(r);
        }
        for f in &mut self.fixtures {
            f.q = round(f.q);
            f.handle_pos = r(f.handle_pos);
            f.pivot = f.pivot.map(r);
        }
        json!(self)
    }
}

/// The current scene, read from the driver.
pub async fn scene<D: Driver>(driver: &D) -> Result<Scene, Error> {
    let state = driver
        .observe("state", json!({}))
        .await
        .and_then(Observation::into_json)?;
    Scene::from_state(state)
}

pub async fn read<D: Driver>(driver: &D, _call: Call, _images: &mut Vec<Value>) -> String {
    match scene(driver).await {
        Ok(scene) => scene.public().to_string(),
        Err(e) => format!("error: {e}"),
    }
}

fn other(arm: Arm) -> Arm {
    match arm {
        Arm::Left => Arm::Right,
        Arm::Right => Arm::Left,
    }
}

pub async fn plan<D: Driver>(driver: &D, call: Call) -> Result<Plan, Error> {
    if let Call::MoveTo { arm, pos, yaw } = call {
        return skills::move_to(arm, pos, yaw);
    }
    let scene = scene(driver).await?;
    match call {
        Call::Pick {
            arm,
            object_id,
            via_z,
        } => {
            let object = scene.object(&object_id)?;
            skills::pick(
                &scene.hand(arm)?,
                &scene.hand(other(arm))?,
                &object.id,
                object.pos,
                via_z,
            )
        }
        Call::Carry { arm, pos, via_z } => skills::carry(&scene.hand(arm)?, pos, via_z),
        Call::Place { arm, pos, via_z } => skills::place(&scene.hand(arm)?, pos, via_z),
        Call::Handover {
            from_arm,
            to_arm,
            pos,
        } => {
            let from = scene.hand(from_arm)?;
            let held = from.holding.as_ref().map(|(id, _)| id.as_str());
            let height = held
                .and_then(|id| scene.object(id).ok()?.size_m)
                .map_or(0.0, |s| s[2]);
            skills::handover(&from, &scene.hand(to_arm)?, height, pos)
        }
        Call::OpenDrawer { arm } => skills::open_drawer(&scene.hand(arm)?, scene.drawer().as_ref()),
        Call::Strike {
            arm,
            pos,
            dir,
            speed,
        } => skills::strike(&scene.hand(arm)?, pos, dir, speed),
        Call::Sweep {
            arm,
            from,
            to,
            z,
            speed,
        } => skills::sweep(&scene.hand(arm)?, from, to, z, speed),
        Call::Home { arm } => skills::home(&scene.hand(arm)?),
        Call::Scene {} | Call::MoveTo { .. } => unreachable!("not a planned motion"),
    }
}

/// The pack's own tools; core appends `resume`, `hold`, `say` and `recover` (see [`crate::pack::tools`]).
pub fn tools() -> Value {
    let arm = json!({"type": "string", "enum": ["left", "right"]});
    let pos = json!({"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3,
        "description": "[x, y, z] in metres"});
    let xy = json!({"type": "array", "items": {"type": "number"}, "minItems": 2, "maxItems": 2,
        "description": "[x, y] in metres"});
    let dir = json!({"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3,
        "description": "Non-zero strike direction [dx, dy, dz] in the bench frame"});
    let speed = json!({"type": "number", "description": "Impact/sweep speed in [0.05, 1.0] m/s"});
    let via_z = json!({"type": "number", "description": "Travel height of the held object's centre (of the TCP when the hand is empty) [m]. Default: its current height."});
    json!([
        tool(
            "scene",
            "Read the bench now: per arm (left, right) the TCP pose and the gripper (open, width_m, holding, holding_id); the objects (id, shape, color, size_m, pos, quat_xyzw, fragile); the zones (id, kind target or keep_out, lo and hi corners); the fixtures (id, kind, axis, hinge angle q in rad, range, handle_pos, pivot).",
            json!({}),
            json!([])
        ),
        tool(
            "pick",
            "START grasping an object by id with one arm: opens its gripper if needed, turns it to point down, moves vertically to via_z, across to above the object, down to its centre, closes, and rises back to via_z. Refused if that hand already holds something, if the other hand holds the object, or if the object is outside that arm's workspace. Returns at once; an event reports the result.",
            json!({"arm": arm, "object_id": {"type": "string"}, "via_z": via_z}),
            json!(["arm", "object_id"])
        ),
        tool(
            "carry",
            "START moving what one hand holds: its centre vertically to via_z, across to above pos, then down to pos. The gripper is not touched and the hand keeps its orientation. Refused if that hand holds nothing.",
            json!({"arm": arm, "pos": pos, "via_z": via_z}),
            json!(["arm", "pos"])
        ),
        tool(
            "place",
            "START putting down what one hand holds: carries its centre to pos like carry, opens the gripper, and rises back to via_z. pos is where the object's centre rests (for a block on the table, half its height). Refused if that hand holds nothing.",
            json!({"arm": arm, "pos": pos, "via_z": via_z}),
            json!(["arm", "pos"])
        ),
        tool(
            "handover",
            "START handing the held object from one hand to the other in the air, its centre at pos: the giving hand brings it there, the receiving hand opens, comes in sideways and closes below the giving fingers, then the giving hand opens, rises and goes home. Afterwards the receiving hand grips the object from the side. Refused unless the giving hand holds an object from above and the receiving hand is empty.",
            json!({"from_arm": arm, "to_arm": arm, "pos": pos}),
            json!(["from_arm", "to_arm", "pos"])
        ),
        tool(
            "move_to",
            "START one straight-line move of one arm's TCP to pos, keeping the hand's orientation unless yaw (rad, gripper pointing down) is given.",
            json!({"arm": arm, "pos": pos, "yaw": {"type": "number"}}),
            json!(["arm", "pos"])
        ),
        tool(
            "open_drawer",
            "START swinging the scene's hinged drawer open with one empty hand: above its handle, down, grasp, pull along the hinge's arc to 0.55 rad, let go, rise. Refused if the scene has no drawer, the drawer is already open, the hand holds something, or the handle is outside that arm's workspace.",
            json!({"arm": arm}),
            json!(["arm"])
        ),
        tool(
            "strike",
            "START a deliberate strike with one empty arm: closes the gripper if open, moves to a windup point behind pos along -dir, thrusts through pos at speed (default 0.75 m/s, range [0.05, 1.0]) with contact_ok=true, and retreats. Refused if the hand holds something, dir is zero, speed is out of range, or any step leaves that arm's workspace.",
            json!({"arm": arm, "pos": pos, "dir": dir, "speed": speed}),
            json!(["arm", "pos", "dir"])
        ),
        tool(
            "sweep",
            "START a horizontal sweep with one empty arm: closes the gripper if open, moves above from, descends to z, sweeps to to at speed (default 0.75 m/s, range [0.05, 1.0]) with contact_ok=true, and retreats upward. Refused if the hand holds something, from equals to, speed is out of range, or any step leaves that arm's workspace.",
            json!({"arm": arm, "from": xy, "to": xy, "z": {"type": "number", "description": "Sweep TCP height [m]"}, "speed": speed}),
            json!(["arm", "from", "to", "z"])
        ),
        tool(
            "home",
            "START bringing one empty arm back to its rest pose, gripper pointing down. Refused while it holds something.",
            json!({"arm": arm}),
            json!(["arm"])
        ),
    ])
}
