//! Tabletop tool schema, call parsing, the public scene projection and dispatch.

use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

use super::skills;
use crate::Error;
use crate::driver::{Driver, Observation};
use crate::pack::{ToolCall, tool};
use crate::robot::clip;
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
    Look {},
    Pick {
        object_id: String,
        via_z: Option<f64>,
    },
    Carry {
        pos: [f64; 3],
        via_z: Option<f64>,
        yaw: Option<f64>,
    },
    Place {
        pos: [f64; 3],
        via_z: Option<f64>,
    },
    MoveTo {
        pos: [f64; 3],
        yaw: Option<f64>,
    },
    Grip {
        action: GripAction,
    },
}

#[derive(Debug, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum GripAction {
    Open,
    Close,
}

/// `resume` on the gantry, for the core-owned schema.
pub const RESUME: &str = "START resuming the just-interrupted motion from the step it was stopped on, to the same absolute targets. Only a motion with no gripper action left in it can resume: carry and move_to always, pick only during its final raise, place and grip never. Valid only when the person asks to continue and no other motion or unrelated speech happened since.";
/// `hold` on the gantry, for the core-owned schema.
pub const HOLD: &str = "Stop the current motion; the gantry decelerates and holds where it is. The gripper keeps what it holds.";

/// Static checks: every position, travel height and yaw inside the workspace. A bad call rejects the whole reply.
fn check(call: &Call) -> Result<(), String> {
    let z = |via: &Option<f64>| via.map_or(Ok(0.0), skills::checked_z).map(drop);
    let yaw = |y: &Option<f64>| y.map_or(Ok(0.0), skills::checked_yaw).map(drop);
    match call {
        Call::Scene {} | Call::Look {} | Call::Grip { .. } => Ok(()),
        Call::Pick { object_id, .. } if object_id.trim().is_empty() => {
            Err("object_id is empty".into())
        }
        Call::Pick { via_z, .. } => z(via_z),
        Call::Carry { pos, via_z, yaw: y } => skills::checked_pos(*pos)
            .map(drop)
            .and(z(via_z))
            .and(yaw(y)),
        Call::Place { pos, via_z } => skills::checked_pos(*pos).map(drop).and(z(via_z)),
        Call::MoveTo { pos, yaw: y } => skills::checked_pos(*pos).map(drop).and(yaw(y)),
    }
}

pub fn parse_call(name: &str, args: Value) -> Result<ToolCall<Call>, String> {
    if name == "grip" && !args["action"].is_string() {
        return Err("grip: expected a string action".into());
    }
    let call: Call = serde_json::from_value(json!({"name": name, "args": args}))
        .map_err(|e| format!("{name}: {}", clip(&e.to_string(), 200)))?;
    check(&call).map_err(|why| format!("{name}: {why}"))?;
    Ok(match call {
        Call::Scene {} | Call::Look {} => ToolCall::Read(call),
        _ => ToolCall::Motion(call),
    })
}

/// What the model may see of `observe("state")`. Anything else the driver reports (judge fields, contact forces,
/// peaks, the scene name) is dropped here.
#[derive(Debug, Deserialize, Serialize)]
pub struct Scene {
    pub tcp: Tcp,
    pub gripper: Gripper,
    pub objects: Vec<Object>,
    #[serde(default)]
    pub zones: Vec<Zone>,
    #[serde(default)]
    pub fixtures: Vec<Fixture>,
}

#[derive(Debug, Deserialize, Serialize)]
pub struct Tcp {
    pub pos: [f64; 3],
    pub quat_xyzw: [f64; 4],
}

#[derive(Debug, Deserialize, Serialize)]
pub struct Gripper {
    pub open: bool,
    pub width_m: f64,
    pub holding: bool,
    #[serde(default)]
    pub holding_id: Option<String>,
}

#[derive(Debug, Deserialize, Serialize)]
pub struct Object {
    pub id: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shape: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub color: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub size_m: Option<[f64; 3]>,
    pub pos: [f64; 3],
    pub quat_xyzw: [f64; 4],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fragile: Option<bool>,
}

#[derive(Debug, Deserialize, Serialize)]
pub struct Zone {
    pub id: String,
    pub kind: ZoneKind,
    pub lo: [f64; 3],
    pub hi: [f64; 3],
}

#[derive(Debug, Clone, Copy, PartialEq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum ZoneKind {
    Target,
    KeepOut,
}

#[derive(Debug, Deserialize, Serialize)]
pub struct Fixture {
    pub id: String,
    pub kind: String,
    pub axis: String,
    pub q: f64,
    pub range: [f64; 2],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub handle_pos: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lo: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hi: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub speed_mps: Option<f64>,
}

/// The single box of the default MuJoCo scene (`state.box`).
#[derive(Deserialize)]
struct Pose {
    pos: [f64; 3],
    quat_xyzw: [f64; 4],
}

#[derive(Deserialize)]
struct Raw {
    tcp: Tcp,
    gripper: Gripper,
    #[serde(default)]
    objects: Vec<Object>,
    #[serde(rename = "box")]
    single: Option<Pose>,
    #[serde(default)]
    zones: Vec<Zone>,
    #[serde(default)]
    fixtures: Vec<Fixture>,
}

fn r<const N: usize>(v: [f64; N]) -> [f64; N] {
    v.map(skills::round)
}

impl Scene {
    /// Parse a raw state, keeping only the public fields. Fails if the TCP or gripper is missing.
    pub fn from_state(state: Value) -> Result<Scene, Error> {
        let raw: Raw = serde_json::from_value(state)
            .map_err(|e| Error::new(format!("state: {}", clip(&e.to_string(), 200))))?;
        let single = raw.single.map(|b| Object {
            id: "box".into(),
            shape: None,
            color: None,
            size_m: None,
            pos: b.pos,
            quat_xyzw: b.quat_xyzw,
            fragile: None,
        });
        let objects = if raw.objects.is_empty() {
            single.into_iter().collect()
        } else {
            raw.objects
        };
        Ok(Scene {
            tcp: raw.tcp,
            gripper: raw.gripper,
            objects,
            zones: raw.zones,
            fixtures: raw.fixtures,
        })
    }

    pub fn object(&self, id: &str) -> Result<&Object, Error> {
        self.objects.iter().find(|o| o.id == id).ok_or_else(|| {
            let ids: Vec<&str> = self.objects.iter().map(|o| o.id.as_str()).collect();
            Error::new(format!(
                "no object `{}` on the table (objects: {ids:?})",
                clip(id, 40)
            ))
        })
    }

    /// The scene as the model sees it, rounded to 0.1 mm.
    pub fn public(mut self) -> Value {
        self.tcp.pos = r(self.tcp.pos);
        self.tcp.quat_xyzw = r(self.tcp.quat_xyzw);
        self.gripper.width_m = r([self.gripper.width_m])[0];
        for o in &mut self.objects {
            o.pos = r(o.pos);
            o.quat_xyzw = r(o.quat_xyzw);
            o.size_m = o.size_m.map(r);
        }
        for f in &mut self.fixtures {
            f.q = r([f.q])[0];
            f.handle_pos = f.handle_pos.map(r);
            f.lo = f.lo.map(r);
            f.hi = f.hi.map(r);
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

pub async fn read<D: Driver>(driver: &D, call: Call, images: &mut Vec<Value>) -> String {
    match call {
        Call::Look {} => match driver
            .observe("image", json!({"camera": "desk"}))
            .await
            .and_then(Observation::into_bytes)
        {
            Ok(jpg) => {
                let url = format!("data:image/jpeg;base64,{}", crate::session::base64(&jpg));
                images.push(json!({"type": "text", "text": "desk"}));
                images.push(json!({"type": "image_url", "image_url": {"url": url}}));
                "image attached below".into()
            }
            Err(e) => format!("error: {e}"),
        },
        _ => match scene(driver).await {
            Ok(scene) => scene.public().to_string(),
            Err(e) => format!("error: {e}"),
        },
    }
}

pub async fn plan<D: Driver>(driver: &D, call: Call) -> Result<Plan, Error> {
    match call {
        Call::MoveTo { pos, yaw } => skills::move_to(pos, yaw),
        Call::Grip { action } => skills::grip(matches!(action, GripAction::Close)),
        Call::Pick { object_id, via_z } => {
            let scene = scene(driver).await?;
            let object = scene.object(&object_id)?;
            let g = &scene.gripper;
            skills::pick(
                scene.tcp.pos,
                g.open,
                g.holding,
                &object.id,
                object.pos,
                via_z,
            )
        }
        Call::Carry { pos, via_z, yaw } => {
            skills::carry(scene(driver).await?.tcp.pos, pos, via_z, yaw)
        }
        Call::Place { pos, via_z } => {
            let scene = scene(driver).await?;
            skills::place(scene.tcp.pos, scene.gripper.holding, pos, via_z)
        }
        Call::Scene {} | Call::Look {} => unreachable!("not a motion call"),
    }
}

/// The pack's own tools; core appends `resume`, `hold`, `say` and `recover` (see [`crate::pack::tools`]).
pub fn tools(look: bool) -> Value {
    let pos = json!({"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3,
        "description": "TCP position [x, y, z] in metres"});
    let via_z = json!({"type": "number", "description": "Travel height of the TCP [m]. Default: its current height."});
    let yaw = json!({"type": "number", "description": "Gripper yaw about z [rad], in [-pi, pi]. Default: keep the current yaw."});
    let mut tools = vec![tool(
        "scene",
        "Read the table now: the TCP pose, the gripper (open, width_m, holding, holding_id), the objects (id, shape, color, size_m, pos, quat_xyzw, fragile), the zones (id, kind target or keep_out, lo and hi corners) and the fixtures (id, kind, axis, position q, range, handle_pos).",
        json!({}),
        json!([]),
    )];
    if look {
        tools.push(tool(
            "look",
            "Take a picture with the desk camera. The image is attached to the next message.",
            json!({}),
            json!([]),
        ));
    }
    tools.extend([
        tool(
            "pick",
            "START grasping an object by id and lifting it: opens the gripper if it is not open, moves vertically to via_z, horizontally to above the object, down to the object's centre, closes, and rises back to via_z. Ends holding the object in the air. Returns at once; an event reports the result.",
            json!({"object_id": {"type": "string"}, "via_z": via_z}),
            json!(["object_id"]),
        ),
        tool(
            "carry",
            "START moving the TCP (and whatever the gripper holds) vertically to via_z, horizontally to above pos, then vertically to pos. The gripper is not touched. Returns at once; an event reports the result.",
            json!({"pos": pos, "via_z": via_z, "yaw": yaw}),
            json!(["pos"]),
        ),
        tool(
            "place",
            "START putting down what the gripper holds, from directly above pos: lowers straight down to pos, opens the gripper, and rises straight up to via_z. Returns at once; an event reports the result.",
            json!({"pos": pos, "via_z": via_z}),
            json!(["pos"]),
        ),
        tool(
            "move_to",
            "START one straight-line TCP move to pos. Returns at once; an event reports the result.",
            json!({"pos": pos, "yaw": yaw}),
            json!(["pos"]),
        ),
        tool(
            "grip",
            "START opening or closing the gripper where it is. Returns at once; an event reports the result.",
            json!({"action": {"type": "string", "enum": ["open", "close"]}}),
            json!(["action"]),
        ),
    ]);
    Value::Array(tools)
}
