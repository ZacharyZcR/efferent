//! G1-D supermarket tool schema, call parsing and dispatch.

use serde::Deserialize;
use serde_json::{Value, json};

use super::skills;
use crate::Error;
use crate::driver::{Driver, Observation};
use crate::pack::{ToolCall, tool};
use crate::robot::{Arm, Camera, clip};
use crate::session::base64;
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
    Look {
        camera: Camera,
    },
    Find {
        query: String,
    },
    State {},
    Pick {
        object: String,
    },
    Reach {
        arm: Arm,
        pos: [f64; 3],
        quat_xyzw: [f64; 4],
    },
    Home {
        arm: Arm,
    },
    Grip {
        arm: Arm,
        action: GripAction,
    },
    Drive {
        forward_m: f64,
        turn_deg: f64,
    },
    Resume {},
    Hold {},
    Say {
        text: String,
    },
    Recover {},
}

#[derive(Debug, Deserialize, Clone, Copy)]
#[serde(rename_all = "lowercase")]
pub enum GripAction {
    Open,
    Close,
}

pub fn parse_call(name: &str, args: Value) -> Result<ToolCall<Call>, String> {
    let call: Call = serde_json::from_value(json!({"name": name, "args": args}))
        .map_err(|e| format!("{name}: {}", clip(&e.to_string(), 200)))?;
    Ok(match call {
        Call::Hold {} => ToolCall::Hold,
        Call::Resume {} => ToolCall::Resume,
        Call::Say { text } => ToolCall::Say(text),
        Call::Recover {} => ToolCall::Recover,
        call @ (Call::Look { .. } | Call::Find { .. } | Call::State {}) => ToolCall::Read(call),
        call @ (Call::Pick { .. }
        | Call::Reach { .. }
        | Call::Home { .. }
        | Call::Grip { .. }
        | Call::Drive { .. }) => ToolCall::Motion(call),
    })
}

/// Parse a whole reply using the G1-D supermarket pack's tool schema and core's batch rules.
pub fn parse_batch(calls: &[Value]) -> Result<Vec<(String, Call)>, String> {
    let batch = crate::session::parse_batch(&super::G1dSupermarket, calls)?;
    Ok(batch
        .into_iter()
        .map(|(id, tc)| {
            let call = match tc {
                ToolCall::Hold => Call::Hold {},
                ToolCall::Resume => Call::Resume {},
                ToolCall::Say(text) => Call::Say { text },
                ToolCall::Recover => Call::Recover {},
                ToolCall::Read(c) | ToolCall::Motion(c) => c,
            };
            (id, call)
        })
        .collect())
}

pub async fn read<D: Driver>(driver: &D, call: Call, images: &mut Vec<Value>) -> String {
    let text = |r: Result<Value, Error>| match r {
        Ok(v) => v.to_string(),
        Err(e) => format!("error: {e}"),
    };
    match call {
        Call::Look { camera } => match driver
            .observe("image", json!({ "camera": camera }))
            .await
            .and_then(Observation::into_bytes)
        {
            Ok(jpg) => {
                images.push(json!({"type": "text", "text": camera.name()}));
                images.push(json!({"type": "image_url", "image_url": {"url": format!("data:image/jpeg;base64,{}", base64(&jpg))}}));
                "image attached below".into()
            }
            Err(e) => format!("error: {e}"),
        },
        Call::Find { query } => text(
            driver
                .observe("find", json!({ "query": query }))
                .await
                .and_then(Observation::into_json),
        ),
        Call::State {} => text(
            driver
                .observe("state", json!({}))
                .await
                .and_then(Observation::into_json),
        ),
        _ => unreachable!("not a read call"),
    }
}

pub async fn plan<D: Driver>(driver: &D, call: Call) -> Result<Plan, Error> {
    match call {
        Call::Pick { object } => skills::pick(driver, &object).await,
        Call::Reach {
            arm,
            pos,
            quat_xyzw,
        } => skills::reach(arm, pos, quat_xyzw),
        Call::Home { arm } => skills::home(arm),
        Call::Grip { arm, action } => skills::gripper(arm, matches!(action, GripAction::Close)),
        Call::Drive {
            forward_m,
            turn_deg,
        } => skills::drive(forward_m, turn_deg.to_radians()),
        _ => unreachable!("not a motion call"),
    }
}

/// `resume` on the G1-D, for the core-owned schema.
pub const RESUME: &str = "START resuming the just-interrupted task from the step where it was stopped (for example finishing a close or lift without dropping the object). Valid only when the person asks to continue and no other motion or unrelated speech happened since. A drive cannot be resumed: call drive again for what is left.";
/// `hold` on the G1-D, for the core-owned schema.
pub const HOLD: &str = "Stop the current motion; the arms hold where they are and the base stops.";

/// The pack's own tools; core appends `resume`, `hold`, `say` and `recover` (see [`crate::pack::tools`]).
pub fn tools() -> Value {
    let arm = json!({"type": "string", "enum": ["left", "right"]});
    let vec = |n: usize| json!({"type": "array", "items": {"type": "number"}, "minItems": n, "maxItems": n});
    json!([
        tool(
            "look",
            "Take a picture with a camera (head: stereo pair side by side; left_wrist; right_wrist). The image is attached to the next message.",
            json!({"camera": {"type": "string", "enum": ["head", "left_wrist", "right_wrist"]}}),
            json!(["camera"])
        ),
        tool(
            "find",
            "Ground-truth positions of scene objects matching a word (e.g. apple, tangerine, basket), in the robot base frame [m]. Simulator only.",
            json!({"query": {"type": "string"}}),
            json!(["query"])
        ),
        tool(
            "state",
            "Current TCP poses of both arms, lift height and waist angles.",
            json!({}),
            json!([])
        ),
        tool(
            "pick",
            "START the pick skill for one object type (apple, tangerine, ...): open gripper, approach from above, grasp, lift 12 cm, using the arm on the object's side. Returns at once; an event reports the result (gripper.holding). Preemptible: if the person speaks, it stops and the arm holds.",
            json!({"object": {"type": "string"}}),
            json!(["object"])
        ),
        tool(
            "reach",
            "START moving one arm's TCP to a pose (the other arm holds). Returns at once; an event reports the result.",
            json!({"arm": arm, "pos": vec(3), "quat_xyzw": vec(4)}),
            json!(["arm", "pos", "quat_xyzw"])
        ),
        tool(
            "home",
            "START bringing one arm back to its rest pose. Keeps the gripper as it is (holds whatever it is carrying); call grip open first to release an object.",
            json!({"arm": arm}),
            json!(["arm"])
        ),
        tool(
            "grip",
            "START opening or closing a gripper. An event reports the measured opening and whether it holds something.",
            json!({"arm": arm, "action": {"type": "string", "enum": ["open", "close"]}}),
            json!(["arm", "action"])
        ),
        tool(
            "drive",
            "START moving the mobile base (simulation only, no obstacle detection): turn in place by turn_deg (positive: left), then drive forward_m straight (negative: backwards). At most 0.5 m and 90 deg per call, at 0.1 m/s. Not while an arm or gripper moves; the arms hold meanwhile. Returns at once; an event reports the result.",
            json!({"forward_m": {"type": "number"}, "turn_deg": {"type": "number"}}),
            json!(["forward_m", "turn_deg"])
        ),
    ])
}

#[cfg(test)]
mod tests {
    use super::*;

    fn call(id: &str, name: &str, args: &str) -> Value {
        json!({"id": id, "type": "function", "function": {"name": name, "arguments": args}})
    }

    #[test]
    fn a_reply_runs_only_if_every_call_is_valid() {
        let ok = [
            call("1", "say", r#"{"text":"ok"}"#),
            call("2", "pick", r#"{"object":"apple"}"#),
        ];
        assert_eq!(parse_batch(&ok).unwrap().len(), 2);
        let bad_arm = [
            call("1", "say", r#"{"text":"ok"}"#),
            call("2", "home", r#"{"arm":"middle"}"#),
        ];
        assert!(parse_batch(&bad_arm).is_err());
        let two_motions = [
            call("1", "pick", r#"{"object":"apple"}"#),
            call("2", "home", r#"{"arm":"left"}"#),
        ];
        assert!(
            parse_batch(&two_motions)
                .unwrap_err()
                .contains("more than one motion")
        );
        let drive_and_home = [
            call("1", "drive", r#"{"forward_m":-0.2,"turn_deg":30}"#),
            call("2", "home", r#"{"arm":"left"}"#),
        ];
        assert!(parse_batch(&drive_and_home).is_err());
        let drive = [call("1", "drive", r#"{"forward_m":-0.2,"turn_deg":30}"#)];
        assert!(matches!(
            parse_batch(&drive).unwrap()[0].1,
            Call::Drive { forward_m, turn_deg } if forward_m == -0.2 && turn_deg == 30.0
        ));
        let unknown = [call("1", "reset_sim", "{}")];
        assert!(parse_batch(&unknown).is_err());
        let extra = [call("1", "pick", r#"{"object":"apple","approve":true}"#)];
        assert!(parse_batch(&extra).is_err());
        let short_pos = [call(
            "1",
            "reach",
            r#"{"arm":"left","pos":[0.4,0.1],"quat_xyzw":[0,0,0,1]}"#,
        )];
        assert!(parse_batch(&short_pos).is_err());
        assert!(parse_batch(&[call("1", "hold", "")]).is_ok());
    }

    #[test]
    fn the_model_sees_the_same_tools_as_before_core_owned_controls() {
        let tools = crate::pack::tools(&super::super::G1dSupermarket);
        let before: Value = serde_json::from_str(include_str!("testdata/tools.json")).unwrap();
        assert_eq!(
            serde_json::to_string(&tools).unwrap(),
            serde_json::to_string(&before).unwrap()
        );
    }

    #[test]
    fn parse_batch_rejects_motion_combined_with_hold() {
        let pick_then_hold = [
            call("1", "pick", r#"{"object":"apple"}"#),
            call("2", "hold", "{}"),
        ];
        assert!(parse_batch(&pick_then_hold).is_err());
        let hold_then_pick = [
            call("1", "hold", "{}"),
            call("2", "pick", r#"{"object":"apple"}"#),
        ];
        assert!(parse_batch(&hold_then_pick).is_err());
    }
}
