//! UR single-arm tool schema, call parsing and dispatch.

use serde::Deserialize;
use serde_json::{Value, json};

use super::skills;
use crate::Error;
use crate::driver::{Driver, Observation};
use crate::pack::{ToolCall, tool};
use crate::robot::clip;
use crate::skill::Plan;

/// A tool call from the model, parsed and typed before anything runs.
#[derive(Debug, Deserialize)]
#[serde(
    tag = "name",
    content = "args",
    rename_all = "snake_case",
    deny_unknown_fields
)]
pub enum Call {
    State {},
    MoveEe { pos: [f64; 3], quat_xyzw: [f64; 4] },
    MoveRel { offset: [f64; 3] },
    MoveJ { q: [f64; 6] },
    Home {},
    Grip { action: GripAction },
}

#[derive(Debug, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum GripAction {
    Open,
    Close,
}

/// `resume` on a UR arm, for the core-owned schema.
pub const RESUME: &str = "START resuming the just-interrupted motion: the arm continues to the same absolute target it was stopped on (for move_rel, the target computed when it was first called). Valid only when the person asks to continue and no other motion or unrelated speech happened since.";
/// `hold` on a UR arm, for the core-owned schema.
pub const HOLD: &str = "Stop the current motion; the arm decelerates and holds where it is.";

pub fn parse_call(name: &str, args: Value) -> Result<ToolCall<Call>, String> {
    if name == "grip" && !args["action"].is_string() {
        return Err("grip: expected a string action".into());
    }
    let call: Call = serde_json::from_value(json!({"name": name, "args": args}))
        .map_err(|e| format!("{name}: {}", clip(&e.to_string(), 200)))?;
    Ok(match call {
        Call::State {} => ToolCall::Read(call),
        _ => ToolCall::Motion(call),
    })
}

async fn state<D: Driver>(driver: &D) -> Result<Value, Error> {
    driver
        .observe("state", json!({}))
        .await
        .and_then(Observation::into_json)
}

pub async fn read<D: Driver>(driver: &D, _call: Call) -> String {
    match state(driver).await {
        Ok(v) => v.to_string(),
        Err(e) => format!("error: {e}"),
    }
}

/// The TCP pose from `observe("state")`: `tcp.pos` and `tcp.quat_xyzw`.
async fn tcp<D: Driver>(driver: &D) -> Result<([f64; 3], [f64; 4]), Error> {
    #[derive(Deserialize)]
    struct Tcp {
        pos: [f64; 3],
        quat_xyzw: [f64; 4],
    }
    let tcp: Tcp = serde_json::from_value(state(driver).await?["tcp"].take())
        .map_err(|e| Error::new(format!("state: no TCP pose: {e}")))?;
    Ok((tcp.pos, tcp.quat_xyzw))
}

pub async fn plan<D: Driver>(driver: &D, call: Call) -> Result<Plan, Error> {
    match call {
        Call::MoveEe { pos, quat_xyzw } => skills::move_ee("move_ee", pos, quat_xyzw),
        Call::MoveRel { offset } => {
            let (pos, quat_xyzw) = tcp(driver).await?;
            skills::move_rel(pos, quat_xyzw, offset)
        }
        Call::MoveJ { q } => skills::move_j("move_j", q),
        Call::Home {} => skills::home(),
        Call::Grip { action } => {
            if !driver.capabilities().supports_command("grip") {
                return Err(Error::new("grip: driver has no gripper"));
            }
            skills::grip(matches!(action, GripAction::Close))
        }
        Call::State {} => unreachable!("not a motion call"),
    }
}

/// The pack's own tools; core appends `resume`, `hold`, `say` and `recover` (see [`crate::pack::tools`]).
pub fn tools(gripper: bool) -> Value {
    let vec = |n: usize| json!({"type": "array", "items": {"type": "number"}, "minItems": n, "maxItems": n});
    let mut tools = vec![
        tool(
            "state",
            "Current TCP pose (base frame: pos [m], quat_xyzw and UR rotvec), TCP speed, joint angles q [rad], robot_mode and safety_mode.",
            json!({}),
            json!([]),
        ),
        tool(
            "move_ee",
            "START a straight-line TCP move to an absolute pose in the base frame. Returns at once; an event reports the result.",
            json!({"pos": vec(3), "quat_xyzw": vec(4)}),
            json!(["pos", "quat_xyzw"]),
        ),
        tool(
            "move_rel",
            "START a straight-line TCP move by offset [dx, dy, dz] metres in the base frame from where the TCP is now, keeping its orientation. At most 0.3 m per call. Returns at once; an event reports the result.",
            json!({"offset": vec(3)}),
            json!(["offset"]),
        ),
        tool(
            "move_j",
            "START a joint-space move of all six joints to q [rad] (base, shoulder, elbow, wrist 1, wrist 2, wrist 3). The TCP path is not a straight line. Returns at once; an event reports the result.",
            json!({"q": vec(6)}),
            json!(["q"]),
        ),
        tool(
            "home",
            "START a joint-space move back to the safe reference pose (upper arm up, forearm level, tool pointing down).",
            json!({}),
            json!([]),
        ),
    ];
    if gripper {
        tools.push(tool(
            "grip",
            "START opening or closing the gripper. This motion cannot resume. Output readback alone cannot confirm a grasp or jaw position.",
            json!({"action": {"type": "string", "enum": ["open", "close"]}}),
            json!(["action"]),
        ));
    }
    Value::Array(tools)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pack::ur_arm::UrArm;
    use crate::session::parse_batch;

    fn call(id: &str, name: &str, args: &str) -> Value {
        json!({"id": id, "type": "function", "function": {"name": name, "arguments": args}})
    }

    #[test]
    fn ur_calls_are_typed_and_batches_follow_core_rules() {
        let pack = UrArm::default();
        let ok = [
            call("1", "say", r#"{"text":"ok"}"#),
            call("2", "move_rel", r#"{"offset":[0,0,0.05]}"#),
        ];
        let batch = parse_batch(&pack, &ok).unwrap();
        assert!(matches!(batch[0].1, ToolCall::Say(_)));
        assert!(matches!(
            batch[1].1,
            ToolCall::Motion(Call::MoveRel { offset }) if offset == [0.0, 0.0, 0.05]
        ));
        assert!(matches!(
            parse_batch(&pack, &[call("1", "state", "")]).unwrap()[0].1,
            ToolCall::Read(Call::State {})
        ));
        for bad in [
            call("1", "move_j", r#"{"q":[0,0,0,0,0]}"#),
            call(
                "1",
                "move_ee",
                r#"{"pos":[0.4,0,0.3],"quat_xyzw":[0,0,0,1],"arm":"left"}"#,
            ),
            call("1", "grip", r#"{"arm":"left","action":"close"}"#),
            call("1", "pick", r#"{"object":"apple"}"#),
        ] {
            assert!(parse_batch(&pack, &[bad]).is_err());
        }
        let two = [
            call("1", "home", ""),
            call("2", "move_rel", r#"{"offset":[0,0,0.05]}"#),
        ];
        let Err(why) = parse_batch(&pack, &two) else {
            panic!("two motions in one reply must be refused");
        };
        assert!(why.contains("more than one motion"), "{why}");
        let hold_and_move = [call("1", "hold", ""), call("2", "home", "")];
        assert!(parse_batch(&pack, &hold_and_move).is_err());
    }

    #[test]
    fn the_tool_table_is_the_pack_tools_then_core_controls() {
        let tools = crate::pack::tools(&UrArm::default());
        let names: Vec<&str> = tools
            .as_array()
            .unwrap()
            .iter()
            .map(|t| t["function"]["name"].as_str().unwrap())
            .collect();
        assert_eq!(
            names,
            [
                "state", "move_ee", "move_rel", "move_j", "home", "resume", "hold", "say",
                "recover"
            ]
        );
        let g1d = crate::pack::tools(&crate::pack::g1d_supermarket::G1dSupermarket);
        let say = |t: &Value| t.as_array().unwrap().last().unwrap().clone();
        assert_eq!(say(&tools), say(&g1d));
        assert_eq!(tools[6]["function"]["description"], HOLD);
    }
}
