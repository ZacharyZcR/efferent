//! Cartesian skills for explicitly simulated external drivers.
use super::{Pack, ToolCall, tool};
use crate::{
    Error,
    driver::{Capabilities, Driver},
    ext::{Hello, Workspace},
    skill::{Action, Plan, Step},
};
use serde::Deserialize;
use serde_json::{Value, json};

pub(crate) mod vision;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, clap::ValueEnum, serde::Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Perception {
    #[default]
    Oracle,
    Vision,
}

pub type Pos = [f64; 3];
pub struct Universal {
    pub workspace: Workspace,
    vision: bool,
    depth: bool,
    impact: bool,
    drawer: bool,
    prompt: String,
}

impl Workspace {
    pub(crate) fn valid(self) -> bool {
        let range = |[a, b]: [f64; 2]| a.is_finite() && b.is_finite() && a < b;
        matches!(self.arms, 1 | 2)
            && [self.x, self.y, self.z].into_iter().all(range)
            && [
                (self.left_x, self.x),
                (self.right_x, self.x),
                (self.left_y, self.y),
                (self.right_y, self.y),
            ]
            .into_iter()
            .all(|(bounds, axis)| {
                bounds.is_none_or(|r| {
                    self.arms == 2 && range(r) && r[0] >= axis[0] && r[1] <= axis[1]
                })
            })
    }
    pub fn limits(self, arm: &str) -> [[f64; 2]; 3] {
        let (x, y) = match arm {
            "left" => (self.left_x, self.left_y),
            "right" => (self.right_x, self.right_y),
            _ => (None, None),
        };
        [x.unwrap_or(self.x), y.unwrap_or(self.y), self.z]
    }
    pub fn home(self, arm: &str) -> Pos {
        let [x, y, z] = self.limits(arm);
        let at = |r: [f64; 2], t: f64| r[0] + (r[1] - r[0]) * t;
        [
            at(x, 0.45),
            at(
                y,
                match arm {
                    "left" => 0.68,
                    "right" => 0.32,
                    _ => 0.5,
                },
            ),
            at(z, 0.54),
        ]
    }
}

impl Universal {
    fn cameras(&self) -> &'static [&'static str] {
        if self.workspace.arms == 2 {
            &["desk", "overhead", "studio", "left_wrist", "right_wrist"]
        } else {
            &["desk", "overhead", "studio", "wrist"]
        }
    }

    fn check(&self, arm: &str, p: Pos) -> Result<(), Error> {
        if p.into_iter()
            .zip(self.workspace.limits(arm))
            .all(|(v, [a, b])| (a..=b).contains(&v))
        {
            Ok(())
        } else if self.vision {
            Err(Error::new(format!("{arm} outside workspace").trim_start()))
        } else {
            Err(Error::new(format!("{arm} outside workspace: {p:?}")))
        }
    }

    pub fn require_simulator(simulated: bool) -> Result<(), String> {
        simulated.then_some(()).ok_or_else(|| {
            "--pack universal requires --robot ext with capabilities.simulated=true".into()
        })
    }
    pub fn new(hello: &Hello, allow_impact: bool) -> Result<Self, String> {
        Self::with_perception(hello, allow_impact, Perception::Oracle)
    }
    pub fn with_perception(
        hello: &Hello,
        allow_impact: bool,
        perception: Perception,
    ) -> Result<Self, String> {
        Self::require_simulator(hello.simulated)?;
        let vision = perception == Perception::Vision;
        let caps = &hello.capabilities;
        let workspace = caps.workspace.filter(|w| w.valid()).ok_or(
            "--pack universal requires a valid hello.capabilities.workspace with 1 or 2 arms and increasing axis limits"
        )?;
        let depth = vision && caps.base.supports_observation("depth");
        let impact = caps.impact && allow_impact;
        let drawer = !vision && workspace.arms == 2 && caps.drawer;
        let mut prompt = format!(
            "Simulated Cartesian protocol. Positions and workspace bounds in metres. One motion per reply. scene returns driver state. Workspace: {}. Impact enabled: {impact}. Impact speed 0.05 to 1.0 m/s, default 0.60. Drawer enabled: {drawer}.",
            json!(workspace)
        );
        if vision {
            prompt.push_str(" Vision mode (simulation only, untested on hardware). Use look from multiple cameras to localize by pinhole triangulation. Ray through pixel (u,v) from extrinsics.pos: rot_world_from_cam * [(u-cx)/fx, (cy-v)/fy, -1]. scene reports sensors and public calibrated zones. pick_at, carry and place use TCP targets without grasp offset correction.");
        }
        if depth {
            prompt.push_str(" Use probe_depth on image pixels for world coordinates. Depth holes have no position. Keep moving cameras still between reads.");
        }
        let pack = Self {
            vision,
            depth,
            workspace,
            impact,
            drawer,
            prompt,
        };
        pack.check_driver(&caps.base).map_err(|e| e.to_string())?;
        Ok(pack)
    }
}

#[derive(Debug, Deserialize)]
#[serde(
    tag = "name",
    content = "args",
    rename_all = "snake_case",
    deny_unknown_fields
)]
enum Motion {
    Home {},
    MoveTo {
        pos: Pos,
    },
    Pick {
        object_id: String,
        offset: Option<Pos>,
        yaw: Option<f64>,
    },
    #[serde(skip)]
    PickAt(PickTarget),
    Carry {
        pos: Pos,
    },
    Place {
        pos: Pos,
        yaw: Option<f64>,
    },
    Push {
        from: Pos,
        to: Pos,
    },
    Strike {
        pos: Pos,
        dir: Pos,
        speed: Option<f64>,
    },
    Sweep {
        from: [f64; 2],
        to: [f64; 2],
        z: f64,
        speed: Option<f64>,
    },
    Smash {
        pos: Pos,
        speed: Option<f64>,
    },
    Handover {
        pos: Pos,
    },
    OpenDrawer {},
    CloseDrawer {},
}
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct PickTarget {
    pos: Pos,
    yaw: Option<f64>,
}

pub struct Call(Request);
enum Request {
    Scene,
    Look(String),
    ProbeDepth(vision::Probe),
    Motion { arm: String, motion: Motion },
}

pub async fn state<D: Driver>(driver: &D) -> Result<Value, Error> {
    driver.observe("state", json!({})).await?.into_json()
}

impl Pack for Universal {
    type Call = Call;
    fn check_driver(&self, caps: &Capabilities) -> Result<(), Error> {
        if self.vision && !caps.supports_observation("image") {
            return Err(Error::new("--perception vision requires image observation"));
        }
        if caps.supports_command("move_ee")
            && caps.supports_command("grip")
            && caps.supports_observation("state")
        {
            Ok(())
        } else {
            Err(Error::new("universal needs move_ee, grip and state"))
        }
    }
    fn redact_for_model(&self, payload: &mut Value) {
        if self.vision {
            vision::redact(payload);
        }
    }
    fn expects_holding(&self, kind: &str, phase: &str) -> bool {
        matches!(
            (kind, phase),
            ("pick" | "pick_at", "raise") | ("carry", _) | ("place", "lift" | "traverse" | "align")
        )
    }
    fn system_prompt(&self) -> &str {
        &self.prompt
    }
    fn resume_description(&self) -> &'static str {
        "Resume a resumable motion at its interrupted step."
    }
    fn hold_description(&self) -> &'static str {
        "Cancel the active motion and hold."
    }
    fn tools(&self) -> Value {
        let vec =
            |n: usize| json!({"type":"array","items":{"type":"number"},"minItems":n,"maxItems":n});
        let speed = json!({"type":"number","minimum":0.05,"maximum":1.0,"default":0.60});
        let mut list = vec![tool(
            "scene",
            if self.vision {
                "Read TCP, grippers, encoders and calibrated zones."
            } else {
                "Read current TCP, grippers, objects, fixtures and zones."
            },
            json!({}),
            json!([]),
        )];
        if self.vision {
            list.push(tool(
                "look",
                "Get a JPEG and camera calibration if available.",
                json!({"camera":{"type":"string","enum":self.cameras(),"default":"desk"}}),
                json!([]),
            ));
        }
        if self.depth {
            list.push(tool(
                "probe_depth",
                "Read optical depth and world position in metres for each [u,v] pixel, in order.",
                json!({
                    "camera":{"type":"string","enum":self.cameras()},
                    "pixels":{"type":"array","minItems":1,"maxItems":vision::MAX_PIXELS,
                        "items":{"type":"array","minItems":2,"maxItems":2,
                            "items":{"type":"integer","minimum":0}}}
                }),
                json!(["camera", "pixels"]),
            ));
        }
        let mut add = |name, desc, mut props: Value, mut required: Value| {
            if self.workspace.arms == 2 {
                props["arm"] = json!({"type":"string","enum":["left","right"]});
                required.as_array_mut().unwrap().push(json!("arm"));
            }
            list.push(tool(name, desc, props, required));
        };
        add(
            "home",
            "Return to workspace-relative home.",
            json!({}),
            json!([]),
        );
        if self.vision {
            add(
                "pick_at",
                "Grasp at TCP pos with optional yaw in radians and lift.",
                json!({"pos":vec(3),"yaw":{"type":"number"}}),
                json!(["pos"]),
            );
        } else {
            add(
                "pick",
                "Grasp at the measured centre plus optional XYZ offset, with optional yaw in radians, and lift.",
                json!({"object_id":{"type":"string"},"offset":vec(3),"yaw":{"type":"number"}}),
                json!(["object_id"]),
            );
        }
        for (name, desc) in [
            (
                "carry",
                if self.vision {
                    "Move TCP to pos while holding."
                } else {
                    "Move a held object to pos."
                },
            ),
            ("move_to", "Straight TCP motion to pos."),
        ] {
            add(name, desc, json!({"pos":vec(3)}), json!(["pos"]));
        }
        add(
            "place",
            "Carry to pos, release and lift. Optional yaw in radians.",
            json!({"pos":vec(3),"yaw":{"type":"number"}}),
            json!(["pos"]),
        );
        add(
            "push",
            "Push between two XYZ positions with closed fingers.",
            json!({"from":vec(3),"to":vec(3)}),
            json!(["from", "to"]),
        );
        if self.impact {
            add(
                "strike",
                "Strike through pos along a nonzero direction.",
                json!({"pos":vec(3),"dir":vec(3),"speed":speed}),
                json!(["pos", "dir"]),
            );
            add(
                "sweep",
                "Sweep along XY at height z.",
                json!({"from":vec(2),"to":vec(2),"z":{"type":"number"},"speed":speed}),
                json!(["from", "to", "z"]),
            );
            add(
                "smash",
                "Downward impact at pos.",
                json!({"pos":vec(3),"speed":speed}),
                json!(["pos"]),
            );
        }
        if !self.vision && self.workspace.arms == 2 {
            add(
                "handover",
                "Transfer from arm to the other hand at pos.",
                json!({"pos":vec(3)}),
                json!(["pos"]),
            );
        }
        if self.drawer {
            add(
                "open_drawer",
                "Open the hinged drawer.",
                json!({}),
                json!([]),
            );
            add(
                "close_drawer",
                "Close the hinged drawer.",
                json!({}),
                json!([]),
            );
        }
        Value::Array(list)
    }

    fn parse_call(&self, name: &str, mut args: Value) -> Result<ToolCall<Call>, String> {
        if name == "scene" && args == json!({}) {
            return Ok(ToolCall::Read(Call(Request::Scene)));
        }
        if self.vision && name == "look" {
            let camera = if args == json!({}) {
                "desk"
            } else {
                match args["camera"].as_str() {
                    Some(c) if self.cameras().contains(&c) && args == json!({"camera":c}) => c,
                    _ => return Err("invalid camera".into()),
                }
            };
            return Ok(ToolCall::Read(Call(Request::Look(camera.into()))));
        }
        if name == "probe_depth" {
            if !self.depth {
                return Err("probe_depth unavailable".into());
            }
            let probe: vision::Probe = serde_json::from_value(args)
                .map_err(|_| "expected camera and integer pixel pairs")?;
            if !self.cameras().contains(&probe.camera.as_str()) {
                return Err("invalid camera".into());
            }
            if !(1..=vision::MAX_PIXELS).contains(&probe.pixels.len()) {
                return Err(format!("expected 1 to {} pixels", vision::MAX_PIXELS));
            }
            return Ok(ToolCall::Read(Call(Request::ProbeDepth(probe))));
        }
        if self.vision && matches!(name, "pick" | "handover") {
            return Err("tool unavailable in this perception mode".into());
        }
        let arm = if self.workspace.arms == 2 {
            let a = args
                .as_object_mut()
                .and_then(|a| a.remove("arm"))
                .ok_or("arm required")?;
            match a.as_str() {
                Some(side @ ("left" | "right")) => side.to_owned(),
                _ => return Err("arm must be left or right".into()),
            }
        } else {
            String::new()
        };
        // Keep the oracle deserializer (including unknown-tool diagnostics) unchanged.
        let motion = if self.vision && name == "pick_at" {
            serde_json::from_value(args).map(Motion::PickAt)
        } else {
            serde_json::from_value(json!({"name":name,"args":args}))
        }
        .map_err(|e| e.to_string())?;
        match motion {
            Motion::Strike { .. } | Motion::Sweep { .. } | Motion::Smash { .. } if !self.impact => {
                return Err("impact unavailable".into());
            }
            Motion::Handover { .. } if arm.is_empty() => {
                return Err("handover requires two arms".into());
            }
            Motion::OpenDrawer {} | Motion::CloseDrawer {} if !self.drawer => {
                return Err("drawer unavailable".into());
            }
            _ => {}
        }
        Ok(ToolCall::Motion(Call(Request::Motion { arm, motion })))
    }
    async fn read<D: Driver>(&self, driver: &D, call: Call, images: &mut Vec<Value>) -> String {
        match call.0 {
            Request::Look(camera) if self.vision => {
                return vision::look(driver, &camera, images).await;
            }
            Request::ProbeDepth(probe)
                if self.depth && driver.capabilities().supports_observation("depth") =>
            {
                return probe.read(driver).await.unwrap_or_else(String::from);
            }
            Request::Scene => {}
            _ => return "read unavailable".into(),
        }
        self.sensors(driver).await.map_or_else(
            |e| e.to_string(),
            |mut v| {
                v["workspace"] = json!(self.workspace);
                v.to_string()
            },
        )
    }
    async fn plan<D: Driver>(&self, driver: &D, call: Call) -> Result<Plan, Error> {
        self.build(&self.sensors(driver).await?, call)
    }
}

pub fn hand<'a>(scene: &'a Value, arm: &str) -> &'a Value {
    if arm.is_empty() { scene } else { &scene[arm] }
}
pub fn named<'a>(scene: &'a Value, kind: &str, id: &str) -> Result<&'a Value, Error> {
    scene[kind]
        .as_array()
        .and_then(|items| items.iter().find(|v| v["id"] == id))
        .ok_or_else(|| Error::new(format!("missing {kind}.{id}")))
}
pub fn pos(v: &Value) -> Result<Pos, Error> {
    serde_json::from_value(v.clone()).map_err(|e| Error::new(format!("expected XYZ: {e}")))
}

fn step(arm: &str, phase: &'static str, command: &str, mut args: Value) -> Step {
    if !arm.is_empty() {
        args["arm"] = json!(arm);
    }
    Step {
        phase,
        action: Action::Command {
            command: command.into(),
            args,
            description: phase.into(),
        },
        contact_ok_mm: None,
        contact_err_key: None,
    }
}
fn travel(arm: &str, phase: &'static str, p: Pos) -> Step {
    step(arm, phase, "move_ee", json!({"pos":p}))
}
fn grip(arm: &str, action: &'static str) -> Step {
    step(arm, action, "grip", json!({"action":action}))
}
fn at_z([x, y, _]: Pos, z: f64) -> Pos {
    [x, y, z]
}

impl Universal {
    async fn sensors<D: Driver>(&self, driver: &D) -> Result<Value, Error> {
        let mut s = state(driver).await?;
        if self.vision {
            vision::redact(&mut s);
            s = vision::scene(&s, self.workspace);
        }
        Ok(s)
    }
    fn build(&self, s: &Value, call: Call) -> Result<Plan, Error> {
        use Motion::*;
        let Request::Motion { arm, motion } = call.0 else {
            return Err(Error::new("read-only tool"));
        };
        let arm = arm.as_str();
        let w = self.workspace;
        let h = hand(s, arm);
        let tcp = pos(&h["tcp"]["pos"])?;
        let g = &h["gripper"];
        let held = g["holding"]
            .as_bool()
            .ok_or_else(|| Error::new("missing holding"))?;
        let home = w.home(arm);
        let via = home[2].max(tcp[2]).min(w.z[1]);
        let above = |p: Pos| at_z(p, via.max(p[2]));
        let approach = |p: Pos, yaw: Option<f64>| {
            let z = via.max(p[2]);
            let q = above(p);
            let mut target = json!({"pos":q});
            if let Some(yaw) = yaw {
                let (sin, cos) = (yaw / 2.).sin_cos();
                target["quat_xyzw"] = json!([0., 0., sin, cos]);
            }
            vec![
                travel(arm, "lift", at_z(tcp, z)),
                step(arm, "traverse", "move_ee", target),
                travel(arm, "align", p),
            ]
        };
        let contact = |kind: &'static str, from: Pos, to: Pos, speed: Option<f64>| {
            let speed = speed.unwrap_or(0.60);
            if held
                || from == to
                || !(0.05..=1.0).contains(&speed)
                || (kind != "push" && !self.impact)
            {
                return Err(Error::new(
                    "contact needs an empty hand, distinct endpoints and allowed speed 0.05..1.0",
                ));
            }
            let mut steps = approach(from, None);
            if g["open"] == true {
                steps.insert(1, grip(arm, "close"));
            }
            steps.push(if kind == "push" {
                travel(arm, kind, to)
            } else {
                step(
                    arm,
                    kind,
                    "move_ee",
                    json!({"pos":to,"speed":speed,"contact_ok":true}),
                )
            });
            steps.push(travel(arm, "retreat", at_z(to, via.max(to[2]))));
            Ok((kind, steps))
        };
        let grasp = |p, yaw| {
            let mut steps = approach(p, yaw);
            if g["open"] != true {
                steps.insert(1, grip(arm, "open"));
            }
            steps.extend([grip(arm, "close"), travel(arm, "raise", above(p))]);
            steps
        };
        let mut info = json!({"arm":arm});
        let (kind, steps) = match motion {
            Home {} if !held => ("home", approach(home, None)),
            MoveTo { pos: p } => ("move_to", vec![travel(arm, "move", p)]),
            Pick {
                object_id,
                offset,
                yaw,
            } if !self.vision && !held => {
                let center = pos(&named(s, "objects", &object_id)?["pos"])?;
                let offset = offset.unwrap_or_default();
                let p = std::array::from_fn(|i| center[i] + offset[i]);
                // A resting object's centre can sit below the lowest TCP height.
                // Require its XY in this arm's reach and validate the actual grasp point.
                self.check(arm, at_z(center, p[2]))?;
                info["object"] = json!(object_id);
                ("pick", grasp(p, yaw))
            }
            PickAt(PickTarget { pos: p, yaw }) if !held => ("pick_at", grasp(p, yaw)),
            Carry { pos: p } | Place { pos: p, .. } if held => {
                self.check(arm, p)?;
                let mut target = p;
                if !self.vision
                    && let Some(id) = g["holding_id"].as_str()
                {
                    let center = pos(&named(s, "objects", id)?["pos"])?;
                    target = std::array::from_fn(|i| p[i] + (tcp[i] - center[i]));
                }
                let yaw = if let Place { yaw, .. } = motion {
                    yaw
                } else {
                    None
                };
                let mut steps = approach(target, yaw);
                if matches!(motion, Place { .. }) {
                    steps.extend([grip(arm, "open"), travel(arm, "retreat", above(target))]);
                    ("place", steps)
                } else {
                    ("carry", steps)
                }
            }
            Push { from, to } => contact("push", from, to, None)?,
            Sweep {
                from: [x, y],
                to: [u, v],
                z,
                speed,
            } => contact("sweep", [x, y, z], [u, v, z], speed)?,
            Smash { pos: p, speed } => {
                contact("smash", at_z(p, p[2] + (w.z[1] - w.z[0]) * 0.35), p, speed)?
            }
            Strike { pos: p, dir, speed } => {
                self.check(arm, p)?;
                let n = dir[0].hypot(dir[1]).hypot(dir[2]);
                if n == 0. || !n.is_finite() {
                    return Err(Error::new("invalid direction"));
                }
                let offset = |d: f64| std::array::from_fn(|i| p[i] + d * dir[i] / n);
                let distance = (w.x[1] - w.x[0]) * 0.2;
                contact("strike", offset(-distance), offset(distance * 0.7), speed)?
            }
            Handover { pos: p } if !self.vision && held => {
                let other = if arm == "left" { "right" } else { "left" };
                let receiver = hand(s, other);
                if receiver["gripper"]["holding"] != false {
                    return Err(Error::new("receiver must be empty"));
                }
                let id = g["holding_id"]
                    .as_str()
                    .ok_or_else(|| Error::new("missing holding_id"))?;
                let size = pos(&named(s, "objects", id)?["size_m"])?;
                let sign = if other == "left" { 1. } else { -1. };
                let reach = [p[0], p[1] + sign * size[1] * 0.25, p[2] - 0.4 * size[2]];
                let side = |phase, q: Pos| {
                    step(
                        other,
                        phase,
                        "move_ee",
                        json!({"pos":q,"quat_xyzw":[0.5,sign*0.5,0.5,-sign*0.5]}),
                    )
                };
                (
                    "handover",
                    vec![
                        travel(arm, "present", p),
                        grip(other, "open"),
                        side(
                            "approach",
                            [reach[0], reach[1] + sign * size[1] * 1.5, reach[2]],
                        ),
                        side("reach", reach),
                        grip(other, "close"),
                        grip(arm, "open"),
                        travel(arm, "retreat", at_z(p, p[2] + size[2])),
                        travel(arm, "home", home),
                    ],
                )
            }
            OpenDrawer {} if !held => ("open_drawer", drawer(arm, s, via, true)?),
            CloseDrawer {} if !held => ("close_drawer", drawer(arm, s, via, false)?),
            _ => return Err(Error::new("incompatible gripper state")),
        };
        let mut last = [None; 2];
        for st in &steps {
            let Some(("move_ee", args)) = st.command_call() else {
                continue;
            };
            let a = args["arm"].as_str().unwrap_or("");
            let i = usize::from(a == "right");
            let prev = last[i].unwrap_or(pos(&hand(s, a)["tcp"]["pos"])?);
            let to = pos(&args["pos"])?;
            // A parked arm may enter vertically from above. Keep the actual
            // start for the keep-out segment test below.
            if last[i].is_none()
                && prev.into_iter().all(f64::is_finite)
                && prev[2] > w.z[1]
                && (to[0] - prev[0]).abs() < 1e-6
                && (to[1] - prev[1]).abs() < 1e-6
            {
                self.check(a, at_z(prev, w.z[1]))?;
            } else {
                self.check(a, prev)?;
            }
            self.check(a, to)?;
            for zone in s["zones"]
                .as_array()
                .into_iter()
                .flatten()
                .filter(|z| z["kind"] == "keep_out")
            {
                if super::strike::crosses(prev, to, pos(&zone["lo"])?, pos(&zone["hi"])?) {
                    return Err(Error::new("segment crosses keep-out"));
                }
            }
            last[i] = Some(to);
        }
        Plan::new(kind, steps, info)
    }
}

fn drawer(arm: &str, s: &Value, via: f64, open: bool) -> Result<Vec<Step>, Error> {
    let err = || Error::new("missing or invalid hinge drawer");
    let d = s["fixtures"]
        .as_array()
        .and_then(|fs| fs.iter().find(|f| f["kind"] == "hinge_drawer"))
        .ok_or_else(err)?;
    let h = pos(&d["handle_pos"])?;
    let p = pos(&d["pivot"])?;
    let q = d["q"].as_f64().ok_or_else(err)?;
    let end = if open {
        d["range"][1].as_f64().ok_or_else(err)?.min(0.55)
    } else {
        d["range"][0].as_f64().ok_or_else(err)?
    };
    if (open && end <= q) || (!open && end >= q) {
        return Err(Error::new("drawer already at target"));
    }
    let arc = |angle: f64| {
        let (sin, cos) = (angle - q).sin_cos();
        [
            p[0] + cos * (h[0] - p[0]) - sin * (h[1] - p[1]),
            p[1] + sin * (h[0] - p[0]) + cos * (h[1] - p[1]),
            h[2],
        ]
    };
    let pull = |phase, angle| step(arm, phase, "move_ee", json!({"pos":arc(angle),"yaw":angle}));
    Ok(vec![
        grip(arm, "open"),
        step(arm, "above", "move_ee", json!({"pos":at_z(h,via),"yaw":q})),
        pull("descend", q),
        grip(arm, "close"),
        pull("pull", (end + q) * 0.5),
        pull("swing", end),
        grip(arm, "open"),
        travel(arm, "retreat", at_z(arc(end), via)),
    ])
}
