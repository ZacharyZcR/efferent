//! G1-D drawer pack tool schema, call parsing and dispatch.

use serde::Deserialize;
use serde_json::{Value, json};

use super::skills;
use crate::Error;
use crate::driver::Driver;
use crate::pack::{ToolCall, tool};
use crate::robot::{Arm, clip};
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
    Scene {},
    OpenDrawer {
        #[serde(default)]
        arm: Option<Arm>,
        #[serde(default)]
        target_open_m: Option<f64>,
    },
    Pick {
        #[serde(default)]
        object: Option<String>,
        #[serde(default)]
        arm: Option<Arm>,
    },
    PlaceInDrawer {
        #[serde(default)]
        arm: Option<Arm>,
    },
    CloseDrawer {
        #[serde(default)]
        arm: Option<Arm>,
    },
    Home {
        arm: Arm,
    },
    Resume {},
    Hold {},
    Say {
        text: String,
    },
    Recover {},
}

pub fn parse_call(name: &str, args: Value) -> Result<ToolCall<Call>, String> {
    let call: Call = serde_json::from_value(json!({"name": name, "args": args}))
        .map_err(|e| format!("{name}: {}", clip(&e.to_string(), 200)))?;
    Ok(match call {
        Call::Hold {} => ToolCall::Hold,
        Call::Resume {} => ToolCall::Resume,
        Call::Say { text } => ToolCall::Say(text),
        Call::Recover {} => ToolCall::Recover,
        call @ Call::Scene {} => ToolCall::Read(call),
        call @ (Call::OpenDrawer { .. }
        | Call::Pick { .. }
        | Call::PlaceInDrawer { .. }
        | Call::CloseDrawer { .. }
        | Call::Home { .. }) => ToolCall::Motion(call),
    })
}

pub async fn read<D: Driver>(driver: &D, call: Call, _images: &mut Vec<Value>) -> String {
    match call {
        Call::Scene {} => match skills::observe_scene(driver).await {
            Ok(scene) => scene.to_json().to_string(),
            Err(e) => format!("error: {e}"),
        },
        _ => unreachable!("not a read call"),
    }
}

pub async fn plan<D: Driver>(driver: &D, call: Call) -> Result<Plan, Error> {
    match call {
        Call::OpenDrawer { arm, target_open_m } => {
            skills::open_drawer(driver, arm, target_open_m).await
        }
        Call::Pick { object, arm } => skills::pick(driver, object.as_deref(), arm).await,
        Call::PlaceInDrawer { arm } => skills::place_in_drawer(driver, arm).await,
        Call::CloseDrawer { arm } => skills::close_drawer(driver, arm).await,
        Call::Home { arm } => skills::home(arm),
        _ => unreachable!("not a motion call"),
    }
}

/// `resume` on the G1-D drawer workstation, for the core-owned schema.
pub const RESUME: &str = "START resuming the just-interrupted drawer task from the step where it was stopped (for example finishing a drawer pull, carry or close). Valid only when the person asks to continue and no other motion or unrelated speech happened since.";
/// `hold` on the G1-D drawer workstation, for the core-owned schema.
pub const HOLD: &str = "Stop the current motion; both arms hold where they are.";

/// The pack's own tools; core appends `resume`, `hold`, `say` and `recover` (see [`crate::pack::tools`]).
pub fn tools() -> Value {
    let arm = json!({"type": "string", "enum": ["left", "right"]});
    json!([
        tool(
            "scene",
            "Read-only workstation snapshot: current red_block coordinates, drawer handle position and drawer_open_m, and both arms' gripper holding states.",
            json!({}),
            json!([])
        ),
        tool(
            "open_drawer",
            "START opening the sliding drawer via its handle: open gripper, pregrasp, grasp handle, pull to target_open_m (default 0.18 m), release and retreat. Preemptible at any step.",
            json!({
                "arm": arm,
                "target_open_m": {"type": "number", "description": "Target drawer opening distance in metres (default 0.18, within max_open_m)."}
            }),
            json!([])
        ),
        tool(
            "pick",
            "START grasping the red block (default `red_block`) and lifting it clear of the surface, using the same-side arm unless `arm` is given. Preemptible at any step.",
            json!({
                "object": {"type": "string"},
                "arm": arm
            }),
            json!([])
        ),
        tool(
            "place_in_drawer",
            "START carrying the currently held block into the open drawer cavity, releasing it inside, and retreating clear. Refused without motion unless the drawer is open at least 0.14 m and an arm is holding the object.",
            json!({"arm": arm}),
            json!([])
        ),
        tool(
            "close_drawer",
            "START pushing the drawer back to its closed limit (open_m = 0). Refused without motion if either arm still holds an object, if the block blocks the drawer front, or if the drawer is already closed.",
            json!({"arm": arm}),
            json!([])
        ),
        tool(
            "home",
            "START bringing one arm back to its rest pose while keeping its gripper state unchanged.",
            json!({"arm": arm}),
            json!(["arm"])
        ),
    ])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pack::g1d_drawer::G1dDrawer;
    use crate::session::parse_batch;

    fn call(id: &str, name: &str, args: &str) -> Value {
        json!({"id": id, "type": "function", "function": {"name": name, "arguments": args}})
    }

    #[test]
    fn tool_table_has_drawer_tools_followed_by_core_controls() {
        let all = crate::pack::tools(&G1dDrawer);
        let names: Vec<_> = all
            .as_array()
            .unwrap()
            .iter()
            .map(|t| t["function"]["name"].as_str().unwrap())
            .collect();
        assert_eq!(
            names,
            [
                "scene",
                "open_drawer",
                "pick",
                "place_in_drawer",
                "close_drawer",
                "home",
                "resume",
                "hold",
                "say",
                "recover",
            ]
        );
    }

    #[test]
    fn batch_validation_accepts_valid_calls_and_rejects_bad_ones() {
        assert!(parse_batch(&G1dDrawer, &[call("1", "scene", "{}")]).is_ok());
        assert!(
            parse_batch(
                &G1dDrawer,
                &[
                    call("1", "say", r#"{"text":"opening drawer"}"#),
                    call("2", "open_drawer", r#"{"target_open_m":0.18}"#),
                ]
            )
            .is_ok()
        );
        assert!(parse_batch(&G1dDrawer, &[call("1", "place_in_drawer", "{}")]).is_ok());
        assert!(parse_batch(&G1dDrawer, &[call("1", "close_drawer", "{}")]).is_ok());

        for bad in [
            vec![call("1", "open_drawer", r#"{"arm":"middle"}"#)],
            vec![call("1", "open_drawer", r#"{"force":true}"#)],
            vec![call("1", "open_drawer", "{}"), call("2", "pick", "{}")],
            vec![call("1", "hold", "{}"), call("2", "close_drawer", "{}")],
            vec![call("1", "unknown_tool", "{}")],
        ] {
            assert!(parse_batch(&G1dDrawer, &bad).is_err(), "{bad:?}");
        }
    }
}
