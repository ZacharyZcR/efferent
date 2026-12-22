//! Robot and task packs. Core (`session`, `runner`, `skill`) talks to a pack only through [`Pack`]:
//! the tool schema, system prompt, and turning parsed tool calls into reads or validated [`Plan`]s.
//! Core owns the control tools `resume`, `hold`, `say` and `recover`; a pack declares only its reads and motions.

use std::future::Future;

use serde::Deserialize;
use serde_json::{Value, json};

use crate::Error;
use crate::driver::{Capabilities, Driver};
use crate::robot::clip;
use crate::skill::Plan;

pub mod g1_bimanual;
pub mod g1d_drawer;
pub mod g1d_supermarket;
pub mod room_tidy;
pub mod strike;
pub mod tabletop;
pub mod universal;
pub mod ur_arm;

/// What a parsed tool call means to the session.
pub enum ToolCall<C> {
    /// Stop the current motion and hold.
    Hold,
    /// Continue the just-interrupted task from its interrupted step.
    Resume,
    /// Speak a short sentence to the person.
    Say(String),
    /// Ask the person to clear a recoverable robot fault.
    Recover,
    /// Read-only robot query handled immediately by the pack.
    Read(C),
    /// Motion request turned into a validated [`Plan`] by the pack.
    Motion(C),
}

/// Narrow interface between the core runtime and a concrete robot/task pack.
pub trait Pack: Send + Sync + 'static {
    type Call: Send + 'static;

    /// Verify that a driver declares every command and observation this pack requires.
    fn check_driver(&self, caps: &Capabilities) -> Result<(), Error>;
    /// Whether this phase requires a continuous grasp reported by state.gripper.holding.
    fn expects_holding(&self, _kind: &str, _phase: &str) -> bool {
        false
    }
    /// Remove private fields from structured feedback after logging and before formatting.
    fn redact_for_model(&self, _payload: &mut Value) {}
    /// Optional read-only follow-up call after a job finishes cleanly.
    fn follow_up(&self, _kind: &str, _result: &Value) -> Option<Self::Call> {
        None
    }
    fn system_prompt(&self) -> &str;
    /// Schemas of the pack's own reads and motions; [`tools`] appends the core control tools.
    fn tools(&self) -> Value;
    /// What `resume` does on this robot, for its core-owned schema.
    fn resume_description(&self) -> &'static str;
    /// What `hold` does on this robot, for its core-owned schema.
    fn hold_description(&self) -> &'static str;
    /// Parse one of the pack's own tool calls (never `resume`, `hold`, `say` or `recover`).
    fn parse_call(&self, name: &str, args: Value) -> Result<ToolCall<Self::Call>, String>;
    fn read<D: Driver>(
        &self,
        driver: &D,
        call: Self::Call,
        images: &mut Vec<Value>,
    ) -> impl Future<Output = String> + Send;
    fn plan<D: Driver>(
        &self,
        driver: &D,
        call: Self::Call,
    ) -> impl Future<Output = Result<Plan, Error>> + Send;
}

/// One function tool schema in the OpenAI chat format.
pub fn tool(name: &str, description: &str, properties: Value, required: Value) -> Value {
    json!({"type": "function", "function": {"name": name, "description": description,
        "parameters": {"type": "object", "properties": properties, "required": required}}})
}

/// The whole tool table the model sees: the pack's tools, then `resume`, `hold`, `say` and `recover`.
pub fn tools<P: Pack>(pack: &P) -> Value {
    let mut all = pack.tools();
    let list = all.as_array_mut().expect("Pack::tools returns an array");
    list.push(tool(
        "resume",
        pack.resume_description(),
        json!({}),
        json!([]),
    ));
    list.push(tool("hold", pack.hold_description(), json!({}), json!([])));
    list.push(tool(
        "say",
        "Say one short sentence to the person.",
        json!({"text": {"type": "string"}}),
        json!(["text"]),
    ));
    list.push(tool("recover", RECOVER, json!({}), json!([])));
    all
}

/// What `recover` does, for its core-owned schema.
pub const RECOVER: &str = "Only after the runtime reported a recoverable robot fault (such as a protective stop) and the person asked to clear it: the person must approve clearing the fault at the terminal. Nothing moves; afterwards new motions are allowed again. A fatal fault or an unconfirmed stop cannot be recovered.";

#[derive(Deserialize)]
#[serde(
    tag = "name",
    content = "args",
    rename_all = "snake_case",
    deny_unknown_fields
)]
enum Control {
    Resume {},
    Hold {},
    Say { text: String },
    Recover {},
}

/// Parse a call to a core control tool. `None` if `name` is not one, so the pack parses it.
pub fn parse_control<C>(name: &str, args: &Value) -> Option<Result<ToolCall<C>, String>> {
    if !matches!(name, "resume" | "hold" | "say" | "recover") {
        return None;
    }
    let control = serde_json::from_value(json!({"name": name, "args": args}))
        .map_err(|e| format!("{name}: {}", clip(&e.to_string(), 200)));
    Some(control.map(|c| match c {
        Control::Resume {} => ToolCall::Resume,
        Control::Hold {} => ToolCall::Hold,
        Control::Say { text } => ToolCall::Say(text),
        Control::Recover {} => ToolCall::Recover,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn core_parses_only_its_control_tools_and_checks_their_fields() {
        let parse = |name: &str, args: Value| parse_control::<()>(name, &args);
        assert!(matches!(parse("hold", json!({})), Some(Ok(ToolCall::Hold))));
        assert!(matches!(
            parse("resume", json!({})),
            Some(Ok(ToolCall::Resume))
        ));
        assert!(
            matches!(parse("say", json!({"text": "ok"})), Some(Ok(ToolCall::Say(t))) if t == "ok")
        );
        assert!(matches!(parse("hold", json!({"now": true})), Some(Err(_))));
        assert!(matches!(parse("say", json!({})), Some(Err(_))));
        assert!(matches!(
            parse("recover", json!({})),
            Some(Ok(ToolCall::Recover))
        ));
        assert!(matches!(
            parse("recover", json!({"force": true})),
            Some(Err(_))
        ));
        assert!(parse("home", json!({})).is_none());
    }
}
