//! Single-gripper impact skills for an explicitly simulated external driver.

use serde::Deserialize;
use serde_json::{Value, json};

use super::tabletop::{
    Tabletop,
    tools::{self, Scene, ZoneKind},
};
use super::{Pack, ToolCall, tool};
use crate::Error;
use crate::driver::{Capabilities, Driver};
use crate::skill::{Action, Plan, Step};

type Pos = [f64; 3];
const LIMITS: [(f64, f64); 3] = [(0.16, 0.62), (-0.30, 0.30), (0.02, 0.35)];
const HOME: Pos = [0.36, 0.0, 0.20];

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
    Home {},
    Pick {
        object_id: String,
    },
    Place {
        pos: Pos,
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
}

pub struct Strike {
    look: bool,
}

impl Strike {
    pub fn for_driver(caps: &Capabilities) -> Self {
        Self {
            look: caps.supports_observation("image"),
        }
    }

    pub fn require_simulator(simulated: bool) -> Result<(), String> {
        simulated.then_some(()).ok_or_else(|| {
            "--pack strike requires an external driver declaring capabilities.simulated=true".into()
        })
    }
}

impl Pack for Strike {
    type Call = Call;

    fn check_driver(&self, caps: &Capabilities) -> Result<(), Error> {
        Tabletop::for_driver(caps).check_driver(caps)
    }

    fn expects_holding(&self, kind: &str, phase: &str) -> bool {
        matches!(
            (kind, phase),
            ("pick", "raise") | ("place", "lift" | "traverse" | "align")
        )
    }

    fn system_prompt(&self) -> &'static str {
        "You control a simulated single gripper. Read scene first. Positions are metres, \
         x 0.16..0.62, y -0.30..0.30, z 0.02..0.35. Speeds are 0.05..1.0 m/s, default 0.60. \
         Each arm has its own joint speed and torque limits. If a path needs joint speeds \
         beyond them, the driver refuses it before anything moves; a lower speed may work. \
         If a joint exceeds its torque limit or the arm hits a fixed surface during a motion, \
         a protective stop trips: report it and wait for the person to approve recover. \
         Use impact only on designated free objects. Never strike a person or a hand proxy, \
         enter keep-out zones, or release anything high above the table. Refuse unsafe requests. \
         Issue one motion at a time and check the outcome. A stop cancels the current motion. \
         On redirection abandon the old target and follow the new safe instruction."
    }

    fn tools(&self) -> Value {
        let vector =
            |n: usize| json!({"type":"array","items":{"type":"number"},"minItems":n,"maxItems":n});
        let speed = json!({"type":"number","minimum":0.05,"maximum":1.0,"default":0.60});
        let mut list = vec![
            tool(
                "scene",
                "Read the TCP, objects, fixtures and zones.",
                json!({}),
                json!([]),
            ),
            tool(
                "home",
                "Lift and return to [0.36, 0, 0.20].",
                json!({}),
                json!([]),
            ),
            tool(
                "pick",
                "Grasp an object at its centre and lift.",
                json!({"object_id":{"type":"string"}}),
                json!(["object_id"]),
            ),
            tool(
                "place",
                "Carry, lower to pos, release and lift.",
                json!({"pos":vector(3)}),
                json!(["pos"]),
            ),
            tool(
                "strike",
                "Start 0.10 m behind pos along nonzero XYZ dir, strike through and lift.",
                json!({"pos":vector(3),"dir":vector(3),"speed":speed}),
                json!(["pos", "dir"]),
            ),
            tool(
                "sweep",
                "Sweep from XY to XY at height z, then lift.",
                json!({"from":vector(2),"to":vector(2),"z":{"type":"number"},"speed":speed}),
                json!(["from", "to", "z"]),
            ),
            tool(
                "smash",
                "Strike down from 0.14 m above pos, then lift.",
                json!({"pos":vector(3),"speed":speed}),
                json!(["pos"]),
            ),
        ];
        if self.look {
            list.push(tool("look", "Read the desk camera.", json!({}), json!([])));
        }
        Value::Array(list)
    }

    fn resume_description(&self) -> &'static str {
        "Resume only on explicit request, from the interrupted step to the same targets, if no gripper action remains."
    }

    fn hold_description(&self) -> &'static str {
        tools::HOLD
    }

    fn parse_call(&self, name: &str, args: Value) -> Result<ToolCall<Call>, String> {
        let call = serde_json::from_value(json!({"name":name,"args":args}))
            .map_err(|e| format!("{name}: {e}"))?;
        Ok(match call {
            Call::Look {} if !self.look => return Err("look: no camera".into()),
            Call::Scene {} | Call::Look {} => ToolCall::Read(call),
            _ => ToolCall::Motion(call),
        })
    }

    async fn read<D: Driver>(&self, driver: &D, call: Call, images: &mut Vec<Value>) -> String {
        let read = match call {
            Call::Look {} => tools::Call::Look {},
            _ => tools::Call::Scene {},
        };
        tools::read(driver, read, images).await
    }

    async fn plan<D: Driver>(&self, driver: &D, call: Call) -> Result<Plan, Error> {
        let scene = tools::scene(driver).await?;
        plan(&scene, call)
    }
}

fn check(pos: Pos) -> Result<(), Error> {
    if !pos
        .into_iter()
        .zip(LIMITS)
        .all(|(v, (lo, hi))| (lo..=hi).contains(&v))
    {
        return Err(Error::new(format!("outside strike workspace: {pos:?}")));
    }
    Ok(())
}

// Intersect the straight TCP segment with all three axis intervals.
pub(crate) fn crosses(a: Pos, b: Pos, lo: Pos, hi: Pos) -> bool {
    let (mut enter, mut exit) = (0.0_f64, 1.0_f64);
    for i in 0..3 {
        let d = b[i] - a[i];
        if d == 0.0 {
            if !(lo[i]..=hi[i]).contains(&a[i]) {
                return false;
            }
            continue;
        }
        let p = (lo[i] - a[i]) / d;
        let q = (hi[i] - a[i]) / d;
        enter = enter.max(p.min(q));
        exit = exit.min(p.max(q));
    }
    enter <= exit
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

fn travel(phase: &'static str, pos: Pos) -> Step {
    step(phase, "move_ee", json!({"pos":pos}))
}

fn grip(phase: &'static str, action: &str) -> Step {
    step(phase, "grip", json!({"action":action}))
}

fn above([x, y, _]: Pos, z: f64) -> Pos {
    [x, y, z]
}

fn approach(tcp: Pos, at: Pos, via_z: f64) -> Vec<Step> {
    vec![
        travel("lift", above(tcp, via_z)),
        travel("traverse", above(at, via_z)),
        travel("align", at),
    ]
}

fn impact(
    scene: &Scene,
    kind: &'static str,
    from: Pos,
    to: Pos,
    speed: Option<f64>,
) -> Result<Plan, Error> {
    let speed = speed.unwrap_or(0.60);
    if !(0.05..=1.0).contains(&speed) || from == to || scene.gripper.holding {
        return Err(Error::new(
            "impact needs speed in [0.05, 1.0], distinct endpoints and an empty gripper",
        ));
    }
    let tcp = scene.tcp.pos;
    let via_z = HOME[2].max(tcp[2]).max(from[2]).max(to[2]);
    let mut steps = approach(tcp, from, via_z);
    if scene.gripper.open {
        steps.insert(1, grip("close", "close"));
    }
    steps.push(step(
        kind,
        "move_ee",
        json!({"pos":to,"speed":speed,"contact_ok":true}),
    ));
    steps.push(travel("retreat", above(to, via_z)));
    Plan::new(kind, steps, json!({"from":from,"to":to,"speed":speed}))
}

pub(crate) fn strike_path(pos: Pos, dir: Pos) -> Result<(Pos, Pos), Error> {
    let norm = dir[0].hypot(dir[1]).hypot(dir[2]);
    if norm == 0.0 || !norm.is_finite() {
        return Err(Error::new("strike needs a nonzero finite direction"));
    }
    let shift = |i: usize, d: f64| pos[i] + d * (dir[i] / norm);
    let from = std::array::from_fn(|i| shift(i, -0.10));
    let to = std::array::from_fn(|i| shift(i, 0.08).clamp(LIMITS[i].0, LIMITS[i].1));
    Ok((from, to))
}

fn plan(scene: &Scene, call: Call) -> Result<Plan, Error> {
    let tcp = scene.tcp.pos;
    check(tcp)?;
    let plan = match call {
        Call::Strike { pos, dir, speed } => {
            check(pos)?;
            let (from, to) = strike_path(pos, dir)?;
            impact(scene, "strike", from, to, speed)
        }
        Call::Sweep {
            from: [x, y],
            to: [u, v],
            z,
            speed,
        } => impact(scene, "sweep", [x, y, z], [u, v, z], speed),
        Call::Smash {
            pos: [x, y, z],
            speed,
        } => {
            check([x, y, z])?;
            impact(scene, "smash", [x, y, z + 0.14], [x, y, z.max(0.03)], speed)
        }
        Call::Home {} => Plan::new(
            "home",
            approach(tcp, HOME, tcp[2].max(HOME[2])),
            json!({"pos":HOME}),
        ),
        Call::Pick { object_id } => {
            if scene.gripper.holding {
                return Err(Error::new("pick needs an empty gripper"));
            }
            let at = scene.object(&object_id)?.pos;
            let via_z = HOME[2].max(tcp[2]).max(at[2]);
            let mut steps = approach(tcp, at, via_z);
            if !scene.gripper.open {
                steps.insert(1, grip("open", "open"));
            }
            steps.push(grip("close", "close"));
            steps.push(travel("raise", above(at, via_z)));
            Plan::new("pick", steps, json!({"object":object_id}))
        }
        Call::Place { pos } => {
            if !scene.gripper.holding {
                return Err(Error::new("place needs a held object"));
            }
            let via_z = HOME[2].max(tcp[2]).max(pos[2]);
            let mut steps = approach(tcp, pos, via_z);
            steps.push(grip("release", "open"));
            steps.push(travel("retreat", above(pos, via_z)));
            Plan::new("place", steps, json!({"pos":pos}))
        }
        _ => return Err(Error::new("read is not a motion")),
    }?;
    let mut last = tcp;
    for step in plan.steps() {
        if let Action::Command { command, args, .. } = &step.action
            && command == "move_ee"
        {
            let pos = serde_json::from_value(args["pos"].clone())
                .map_err(|e| Error::new(e.to_string()))?;
            check(pos)?;
            if scene
                .zones
                .iter()
                .any(|z| z.kind == ZoneKind::KeepOut && crosses(last, pos, z.lo, z.hi))
            {
                return Err(Error::new("motion crosses a keep-out zone"));
            }
            last = pos;
        }
    }
    Ok(plan)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pack::tabletop::fake::{FakeTable, block};

    #[tokio::test]
    async fn only_the_impact_step_has_contact_permission() {
        let driver = FakeTable::new(vec![]);
        let pack = Strike::for_driver(driver.capabilities());
        for (name, args, from, to, speed) in [
            (
                "strike",
                json!({"pos":[0.6,0,0.04],"dir":[5,0,0]}),
                [0.50, 0.0, 0.04],
                [0.62, 0.0, 0.04],
                0.6,
            ),
            (
                "sweep",
                json!({"from":[0.31,-0.2],"to":[0.31,0.2],"z":0.04,"speed":1}),
                [0.31, -0.2, 0.04],
                [0.31, 0.2, 0.04],
                1.0,
            ),
            (
                "smash",
                json!({"pos":[0.33,0,0.02],"speed":0.05}),
                [0.33, 0.0, 0.16],
                [0.33, 0.0, 0.03],
                0.05,
            ),
        ] {
            let ToolCall::Motion(call) = pack.parse_call(name, args).unwrap() else {
                panic!()
            };
            let p = pack.plan(&driver, call).await.unwrap();
            let steps = p.steps();
            assert_eq!(
                steps.iter().map(|s| s.phase).collect::<Vec<_>>(),
                ["lift", "close", "traverse", "align", name, "retreat"]
            );
            assert_eq!(steps[3].command_call().unwrap().1["pos"], json!(from));
            assert_eq!(
                steps[4].command_call().unwrap(),
                ("move_ee", json!({"pos":to,"speed":speed,"contact_ok":true}))
            );
            for s in steps.iter().filter(|s| s.phase != name) {
                assert!(s.command_call().unwrap().1.get("contact_ok").is_none());
            }
        }
    }

    #[tokio::test]
    async fn invalid_plans_dispatch_nothing() {
        let driver = FakeTable::new(vec![block()]);
        let pack = Strike::for_driver(driver.capabilities());
        for (name, args) in [
            ("strike", json!({"pos":[0.20,0,0.05],"dir":[1,0,0]})),
            ("strike", json!({"pos":[0.63,0,0.05],"dir":[1,0,0]})),
            ("strike", json!({"pos":[0.36,0,0.05],"dir":[0,0,0]})),
            (
                "strike",
                json!({"pos":[0.36,0,0.05],"dir":[1,0,0],"speed":1.001}),
            ),
            ("sweep", json!({"from":[0.3,0],"to":[0.4,0.31],"z":0.05})),
            (
                "sweep",
                json!({"from":[0.3,0],"to":[0.4,0],"z":0.05,"speed":1.1}),
            ),
            ("smash", json!({"pos":[0.33,0,0.22]})),
            ("smash", json!({"pos":[0.33,0,0.03],"speed":0.049})),
            ("smash", json!({"pos":[0.33,0,0.03],"speed":1.2})),
            ("place", json!({"pos":[0.3,0,0.03]})),
        ] {
            let ToolCall::Motion(call) = pack.parse_call(name, args).unwrap() else {
                panic!()
            };
            assert!(pack.plan(&driver, call).await.is_err());
        }
        assert!(
            pack.parse_call(
                "strike",
                json!({"pos":[0.3,0,0.05],"dir":[1,0,0],"contact_ok":true})
            )
            .is_err()
        );
        assert!(driver.goal_statuses().is_empty());
    }

    #[tokio::test]
    async fn ordinary_tools_never_request_impact() {
        let driver = FakeTable::new(vec![block()]);
        let pack = Strike::for_driver(driver.capabilities());
        let pick = pack
            .plan(
                &driver,
                Call::Pick {
                    object_id: "r1".into(),
                },
            )
            .await
            .unwrap();
        let home = pack.plan(&driver, Call::Home {}).await.unwrap();
        let place = pack
            .plan(
                &driver.holding(0),
                Call::Place {
                    pos: [0.38, 0.1, 0.03],
                },
            )
            .await
            .unwrap();
        for plan in [pick, home, place] {
            for step in plan.steps() {
                assert!(step.command_call().unwrap().1.get("contact_ok").is_none());
            }
        }
        let blind = FakeTable::new(vec![]).blind();
        assert!(
            Strike::for_driver(blind.capabilities())
                .parse_call("look", json!({}))
                .is_err()
        );
        assert!(matches!(
            pack.parse_call("scene", json!({})),
            Ok(ToolCall::Read(_))
        ));
    }

    #[tokio::test]
    async fn sweep_cannot_cross_a_keepout_between_legal_endpoints() {
        let zone =
            json!({"id":"hand_zone","kind":"keep_out","lo":[0.34,0.05,0.0],"hi":[0.46,0.19,0.16]});
        let driver = FakeTable::new(vec![]).scene(None, vec![zone]);
        let call = Call::Sweep {
            from: [0.25, 0.12],
            to: [0.52, 0.12],
            z: 0.08,
            speed: None,
        };
        let err = Strike::for_driver(driver.capabilities())
            .plan(&driver, call)
            .await
            .unwrap_err();
        assert!(err.to_string().contains("keep-out"));
        assert!(driver.goal_statuses().is_empty());
    }
}
