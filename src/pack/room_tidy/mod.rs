//! Mobile manipulation in simulation only. Never tested on or run on physical hardware.
use super::{
    Pack, ToolCall, tool,
    universal::{
        Perception, Pos, state,
        vision::{self, triangulation},
    },
};
use crate::{
    Error, base,
    driver::{Capabilities, Driver},
    ext::{Hello, Workspace},
    skill::Plan,
};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

pub(crate) mod motion;
pub(crate) mod nav;

const CAMERAS: [&str; 3] = ["head", "left_wrist", "right_wrist"];
type Record = Box<dyn Fn(Value) + Send + Sync>;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, clap::ValueEnum, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Control {
    #[default]
    Skill,
    Raw,
}

pub struct RoomTidy {
    workspace: Workspace,
    control: Control,
    vision: bool,
    depth: bool,
    has_torso: bool,
    has_force_control: bool,
    prompt: String,
    pub(crate) finish: Option<Record>,
}

impl RoomTidy {
    pub fn require_simulator(simulated: bool) -> Result<(), String> {
        simulated.then_some(()).ok_or_else(|| {
            "--pack room_tidy requires --robot ext with capabilities.simulated=true".into()
        })
    }

    pub fn new(hello: &Hello, perception: Perception) -> Result<Self, String> {
        Self::with_control(hello, perception, Control::Skill)
    }

    pub fn with_control(
        hello: &Hello,
        perception: Perception,
        control: Control,
    ) -> Result<Self, String> {
        Self::require_simulator(hello.simulated)?;
        let caps = &hello.capabilities;
        let workspace = caps
            .workspace
            .filter(|w| w.valid() && w.arms == 2 && caps.drawer)
            .ok_or("room_tidy requires a two-arm workspace and drawer")?;
        let vision = perception == Perception::Vision;
        let (motion_hint, target_hint) = match (control, vision) {
            (Control::Skill, true) => (
                "Use go_to or navigate_to before reaching. Keep the same arm for pick and place.",
                "Use on-board cameras to locate items. pick_at and place are TCP targets. Camera rays are [(u-cx)/fx,(cy-v)/fy,-1].",
            ),
            (Control::Skill, false) => (
                "Use go_to or navigate_to before reaching. Keep the same arm for pick and place.",
                "Pick by object ID and place at the desired object centre.",
            ),
            (Control::Raw, true) => (
                "Control the base with step_base, arms with move_ee or delta_ee, and hands with grip.",
                "Use on-board cameras to locate items. move_ee and delta_ee target the TCP. Camera rays are [(u-cx)/fx,(cy-v)/fy,-1].",
            ),
            (Control::Raw, false) => (
                "Control the base with step_base, arms with move_ee or delta_ee, and hands with grip.",
                "Objects in scene report world centres; move_ee and delta_ee target the TCP.",
            ),
        };
        let prompt = format!(
            "Simulation only. One motion per reply. Read scene for stations, furniture, zones, drawer and sensors. All targets are world XYZ in metres. Workspace limits are body-relative (+X forward, +Y left): {}. {motion_hint} Ask which ones to keep before handling ambiguous items. For a recoverable fault report finish partial with unresolved [\"fault\"] and end the turn. Wait for approval before recover. Verify placement and clearance before finish done, then end the turn. {target_hint}",
            json!(workspace),
        );
        let pack = Self {
            workspace,
            control,
            vision,
            depth: vision && caps.base.supports_observation("depth"),
            has_torso: caps.base.supports_command("set_torso"),
            has_force_control: caps.force_control,
            finish: None,
            prompt,
        };
        pack.check_driver(&caps.base).map_err(|e| e.to_string())?;
        Ok(pack)
    }
}

#[derive(Deserialize, Serialize)]
#[serde(rename_all = "lowercase")]
enum Status {
    Done,
    Partial,
}

#[derive(Clone, Copy, Deserialize)]
#[serde(rename_all = "lowercase")]
enum Arm {
    Left,
    Right,
}

impl Arm {
    fn as_str(self) -> &'static str {
        match self {
            Self::Left => "left",
            Self::Right => "right",
        }
    }
}

#[derive(Clone, Copy, Deserialize)]
#[serde(rename_all = "lowercase")]
enum GripAction {
    Open,
    Close,
}

impl GripAction {
    fn as_str(self) -> &'static str {
        match self {
            Self::Open => "open",
            Self::Close => "close",
        }
    }
}

#[derive(Clone, Copy, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub(super) enum DeltaFrame {
    #[default]
    World,
    Tcp,
}

#[derive(Deserialize)]
#[serde(
    tag = "name",
    content = "args",
    rename_all = "snake_case",
    deny_unknown_fields
)]
enum Call {
    Scene {},
    Look {
        camera: String,
    },
    ProbeDepth(vision::Probe),
    Triangulate {
        views: [triangulation::Feature; 2],
    },
    GoTo {
        station: String,
    },
    NavigateTo {
        x: f64,
        y: f64,
        yaw: f64,
    },
    StepBase {
        forward_m: f64,
        turn_rad: f64,
    },
    SetTorso {
        height_m: f64,
    },
    LookHead {
        yaw_rad: f64,
        pitch_rad: f64,
    },
    Pick {
        object_id: String,
        arm: Option<Arm>,
    },
    PickAt {
        pos: Pos,
        arm: Option<Arm>,
        yaw: Option<f64>,
    },
    Place {
        pos: Pos,
        arm: Option<Arm>,
    },
    OpenDrawer {
        arm: Option<Arm>,
    },
    CloseDrawer {
        arm: Option<Arm>,
    },
    MoveEe {
        arm: Arm,
        pos: Pos,
        yaw: Option<f64>,
        stop_on_contact_n: Option<f64>,
    },
    DeltaEe {
        arm: Arm,
        dpos: Pos,
        dyaw: Option<f64>,
        #[serde(default)]
        frame: DeltaFrame,
        stop_on_contact_n: Option<f64>,
    },
    Grip {
        arm: Arm,
        action: GripAction,
        width_m: Option<f64>,
        max_force_n: Option<f64>,
    },
    Finish {
        status: Status,
        unresolved: Vec<String>,
    },
}

pub struct Request(Call);
impl Pack for RoomTidy {
    type Call = Request;
    fn check_driver(&self, caps: &Capabilities) -> Result<(), Error> {
        for cmd in ["drive", "move_ee", "grip", "look_head"] {
            if !caps.supports_command(cmd) {
                return Err(Error::new(format!("room_tidy requires {cmd}")));
            }
        }
        if !caps.supports_observation("state")
            || (self.vision && !caps.supports_observation("image"))
        {
            return Err(Error::new(
                "room_tidy requires state and, in vision mode, image",
            ));
        }
        Ok(())
    }
    fn redact_for_model(&self, v: &mut Value) {
        if self.vision {
            vision::redact(v);
            for arm in ["left", "right"] {
                if v[arm]["gripper"].is_object() {
                    v[arm]["gripper"]["holding_id"] = Value::Null;
                }
            }
        }
    }
    fn follow_up(&self, kind: &str, result: &Value) -> Option<Self::Call> {
        if !self.vision || self.control != Control::Raw || !matches!(kind, "move_ee" | "grip") {
            return None;
        }
        let arm = result["plan"]["arm"].as_str()?;
        matches!(arm, "left" | "right").then(|| {
            Request(Call::Look {
                camera: format!("{arm}_wrist"),
            })
        })
    }
    fn system_prompt(&self) -> &str {
        &self.prompt
    }
    fn resume_description(&self) -> &'static str {
        match self.control {
            Control::Skill => {
                "Resume interrupted resumable steps. Replan interrupted drives with go_to or navigate_to."
            }
            Control::Raw => {
                "Resume interrupted resumable steps. Replan interrupted drives with step_base."
            }
        }
    }
    fn hold_description(&self) -> &'static str {
        "Cancel the current motion and hold."
    }
    fn tools(&self) -> Value {
        let arm = json!({"type":"string","enum":["left","right"]});
        let xyz = json!({"type":"array","items":{"type":"number"},"minItems":3,"maxItems":3});
        let mut tools = vec![tool("scene", "Read room state.", json!({}), json!([]))];
        if self.control == Control::Skill {
            tools.extend([
                tool(
                    "go_to",
                    "Plan a route to a named station. The planner avoids only static furniture in state.furniture. It ignores movable floor objects, which trigger a protective stop on contact.",
                    json!({"station":{"type":"string"}}),
                    json!(["station"]),
                ),
                tool(
                    "navigate_to",
                    "Plan a route to world pose (x, y, yaw). The planner avoids only static furniture in state.furniture. It ignores movable floor objects, which trigger a protective stop on contact.",
                    json!({
                        "x":{"type":"number","minimum":-nav::ROOM_HALF,"maximum":nav::ROOM_HALF},
                        "y":{"type":"number","minimum":-nav::ROOM_HALF,"maximum":nav::ROOM_HALF},
                        "yaw":{"type":"number"}
                    }),
                    json!(["x", "y", "yaw"]),
                ),
            ]);
        }
        tools.extend([
            tool(
                "step_base",
                "Turn then drive straight.",
                json!({"forward_m":{"type":"number","minimum":-base::MAX_FORWARD,"maximum":base::MAX_FORWARD},"turn_rad":{"type":"number","minimum":-base::MAX_TURN,"maximum":base::MAX_TURN}}),
                json!(["forward_m", "turn_rad"]),
            ),
            tool(
                "look_head",
                "Aim the head camera in radians.",
                json!({"yaw_rad":{"type":"number","minimum":-1,"maximum":1},"pitch_rad":{"type":"number","minimum":-0.8,"maximum":0.35}}),
                json!(["yaw_rad", "pitch_rad"]),
            ),
        ]);
        match self.control {
            Control::Skill => tools.extend([
                tool(
                    "place",
                    "Lower to pos, release and lift.",
                    json!({"pos":xyz,"arm":arm}),
                    json!(["pos"]),
                ),
                tool(
                    "open_drawer",
                    "Pull the desk drawer open.",
                    json!({"arm":arm}),
                    json!([]),
                ),
                tool(
                    "close_drawer",
                    "Close the desk drawer.",
                    json!({"arm":arm}),
                    json!([]),
                ),
            ]),
            Control::Raw => {
                let mut move_props = json!({"arm":arm,"pos":xyz,"yaw":{"type":"number"}});
                let mut delta_props = json!({
                    "arm": arm,
                    "dpos": xyz,
                    "dyaw": {"type": "number"},
                    "frame": {"type": "string", "enum": ["world", "tcp"]}
                });
                let mut grip_props =
                    json!({"arm":arm,"action":{"type":"string","enum":["open","close"]}});
                let mut move_desc =
                    "Move the arm TCP to world XYZ pos with optional yaw in radians.".to_string();
                let mut delta_desc = "Shift the arm TCP by dpos [dx,dy,dz] in frame (world or tcp, default world) with optional world-Z dyaw in radians.".to_string();
                let mut grip_desc = "Open or close the gripper on arm.".to_string();
                if self.has_force_control {
                    let stop_schema = json!({"type": "number"});
                    move_props["stop_on_contact_n"] = stop_schema.clone();
                    delta_props["stop_on_contact_n"] = stop_schema;
                    grip_props["width_m"] = json!({"type": "number", "minimum": 0.0});
                    grip_props["max_force_n"] = json!({"type": "number"});
                    let contact_note =
                        " Optional positive stop_on_contact_n stops on external contact.";
                    move_desc.push_str(contact_note);
                    delta_desc.push_str(contact_note);
                    grip_desc.push_str(
                        " Optional width_m and positive max_force_n set opening and force.",
                    );
                }
                tools.extend([
                    tool("move_ee", &move_desc, move_props, json!(["arm", "pos"])),
                    tool("delta_ee", &delta_desc, delta_props, json!(["arm", "dpos"])),
                    tool("grip", &grip_desc, grip_props, json!(["arm", "action"])),
                ]);
            }
        }
        tools.push(tool(
            "finish",
            "Report completion or list outstanding items. No motion.",
            json!({"status":{"type":"string","enum":["done","partial"]},"unresolved":{"type":"array","items":{"type":"string"}}}),
            json!(["status", "unresolved"]),
        ));
        if self.has_torso {
            tools.push(tool(
                "set_torso",
                "Set absolute height_m in [min_m,max_m]. Workspace Z shifts by height_m - max_m. Reaching floor objects requires height_m near min_m. Raise before driving.",
                json!({"height_m":{"type":"number"}}),
                json!(["height_m"]),
            ));
        }
        if self.vision {
            let camera = json!({"type":"string","enum":CAMERAS});
            tools.push(tool(
                "look",
                "Read an on-board JPEG with calibration.",
                json!({"camera":camera}),
                json!(["camera"]),
            ));
            if self.control == Control::Skill {
                tools.push(tool(
                    "pick_at",
                    "Grasp at pos and lift.",
                    json!({"pos":xyz,"arm":arm,"yaw":{"type":"number"}}),
                    json!(["pos"]),
                ));
            }
            let pixel = json!({"type":"array","minItems":2,"maxItems":2,"items":{"type":"integer","minimum":0}});
            if self.depth {
                tools.push(tool(
                    "probe_depth",
                    "Project [u,v] pixels to world XYZ on visible surfaces, not object centers.",
                    json!({"camera":camera,"pixels":{"type":"array","minItems":1,"maxItems":vision::MAX_PIXELS,"items":pixel}}),
                    json!(["camera","pixels"]),
                ));
            }
            let feature_pixel = json!({"type":"array","minItems":2,"maxItems":2,"items":{"type":"number","minimum":0}});
            tools.push(tool(
                "triangulate",
                "Estimate world XYZ (m) of the same static surface feature, not an object center, from zero-based [u,v] pixels (fractional allowed, no half-pixel offset) in two different cameras. Use when depth is missing. Keep cameras and scene still from the first look through this call; repeat both looks after any motion. Uses current camera_info, not synchronized or bound to prior images. A small ray gap does not guarantee accuracy under calibration bias. pixel_sensitivity.max_axis_gain_m_per_px is the largest 3D derivative norm over u1,v1,u2,v2, estimated with +/-0.25 px steps; it is not actual position error or a confidence bound. A null gain with reason means sensitivity is unavailable.",
                json!({"views":{"type":"array","minItems":2,"maxItems":2,"items":{
                    "type":"object","properties":{"camera":camera,"pixel":feature_pixel},
                    "required":["camera","pixel"],"additionalProperties":false
                }}}),
                json!(["views"]),
            ));
        } else if self.control == Control::Skill {
            tools.push(tool(
                "pick",
                "Grasp by ID and lift.",
                json!({"object_id":{"type":"string"},"arm":arm}),
                json!(["object_id"]),
            ));
        }
        Value::Array(tools)
    }
    fn parse_call(&self, name: &str, args: Value) -> Result<ToolCall<Request>, String> {
        use Call::*;
        let call =
            serde_json::from_value(json!({"name":name,"args":args})).map_err(|e| e.to_string())?;
        match &call {
            Scene {} | Finish { .. } => return Ok(ToolCall::Read(Request(call))),
            Look { camera } if self.vision && CAMERAS.contains(&camera.as_str()) => {
                return Ok(ToolCall::Read(Request(call)));
            }
            ProbeDepth(p)
                if self.depth
                    && CAMERAS.contains(&p.camera.as_str())
                    && (1..=vision::MAX_PIXELS).contains(&p.pixels.len()) =>
            {
                return Ok(ToolCall::Read(Request(call)));
            }
            Triangulate { views } => {
                if !views
                    .iter()
                    .all(|v| v.pixel.into_iter().all(|p| p.is_finite() && p >= 0.))
                {
                    return Err("triangulate pixels must be finite and nonnegative".into());
                }
                if !self.vision
                    || views[0].camera == views[1].camera
                    || !views.iter().all(|v| CAMERAS.contains(&v.camera.as_str()))
                {
                    return Err(
                        "triangulate requires vision and two distinct onboard cameras".into(),
                    );
                }
                return Ok(ToolCall::Read(Request(call)));
            }
            Look { .. } | ProbeDepth(_) => {
                return Err("unavailable camera or invalid pixel list".into());
            }
            MoveEe { .. } | DeltaEe { .. } | Grip { .. } if self.control != Control::Raw => {
                return Err(format!("{name} requires --control raw"));
            }
            GoTo { .. }
            | NavigateTo { .. }
            | Pick { .. }
            | PickAt { .. }
            | Place { .. }
            | OpenDrawer { .. }
            | CloseDrawer { .. }
                if self.control != Control::Skill =>
            {
                return Err(format!("{name} unavailable in raw control mode"));
            }
            Pick { .. } if self.vision => return Err("pick requires oracle".into()),
            PickAt { .. } if !self.vision => return Err("pick_at requires vision".into()),
            NavigateTo { x, y, yaw } if !x.is_finite() || !y.is_finite() || !yaw.is_finite() => {
                return Err("navigation target must be finite".into());
            }
            StepBase {
                forward_m,
                turn_rad,
            } => base::check(*forward_m, *turn_rad)?,
            LookHead { yaw_rad, pitch_rad }
                if !(-1.0..=1.0).contains(yaw_rad) || !(-0.8..=0.35).contains(pitch_rad) =>
            {
                return Err("head angle outside limits".into());
            }
            _ => {}
        }
        Ok(ToolCall::Motion(Request(call)))
    }
    async fn read<D: Driver>(
        &self,
        driver: &D,
        Request(call): Request,
        images: &mut Vec<Value>,
    ) -> String {
        match call {
            Call::Scene {} => match state(driver).await {
                Ok(mut s) => {
                    self.redact_for_model(&mut s);
                    if self.vision {
                        let public = vision::scene(&s, self.workspace);
                        for arm in ["left", "right"] {
                            s[arm] = public[arm].clone();
                        }
                    }
                    s["workspace"] = json!(self.workspace);
                    s.to_string()
                }
                Err(e) => e.to_string(),
            },
            Call::Look { camera } => vision::look(driver, &camera, images).await,
            Call::ProbeDepth(probe) => probe.read(driver).await.unwrap_or_else(String::from),
            Call::Triangulate { views } => triangulation::read(driver, &views)
                .await
                .unwrap_or_else(String::from),
            Call::Finish { status, unresolved } => {
                let report = json!({"status":status,"unresolved":unresolved});
                if let Some(record) = &self.finish {
                    let mut event = report.clone();
                    match state(driver).await {
                        Ok(s) => event["time_s"] = s["time_s"].clone(),
                        Err(e) => event["error"] = json!(e.to_string()),
                    }
                    record(event);
                }
                report.to_string()
            }
            _ => "expected read".into(),
        }
    }
    async fn plan<D: Driver>(&self, driver: &D, Request(call): Request) -> Result<Plan, Error> {
        if matches!(call, Call::SetTorso { .. })
            && !driver.capabilities().supports_command("set_torso")
        {
            return Err(Error::new("set_torso unavailable"));
        }
        let mut s = state(driver).await?;
        self.redact_for_model(&mut s);
        self.build(&s, call)
    }
}
