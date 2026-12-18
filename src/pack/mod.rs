//! Robot and task packs. Core (`session`, `runner`, `skill`) talks to a pack only through [`Pack`]:
//! the tool schema, system prompt, and turning parsed tool calls into reads or validated [`Plan`]s.
//! Core owns the control tools `resume`, `hold` and `say`; a pack declares only its reads and motions.

use std::future::Future;

use serde::Deserialize;
use serde_json::{Value, json};

use crate::Error;
use crate::driver::{Capabilities, Driver};
use crate::robot::clip;
use crate::skill::Plan;

pub mod g1d_supermarket;
pub mod ur_arm;

/// What a parsed tool call means to the session.
pub enum ToolCall<C> {
    /// Stop the current motion and hold.
    Hold,
    /// Continue the just-interrupted task from its interrupted step.
    Resume,
    /// Speak a short sentence to the person.
    Say(String),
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
    fn system_prompt(&self) -> &'static str;
    /// Schemas of the pack's own reads and motions; [`tools`] appends the core control tools.
    fn tools(&self) -> Value;
    /// What `resume` does on this robot, for its core-owned schema.
    fn resume_description(&self) -> &'static str;
    /// What `hold` does on this robot, for its core-owned schema.
    fn hold_description(&self) -> &'static str;
    /// Parse one of the pack's own tool calls (never `resume`, `hold` or `say`).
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

/// The whole tool table the model sees: the pack's tools, then `resume`, `hold` and `say`.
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
    all
}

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
}

/// Parse a call to a core control tool. `None` if `name` is not one, so the pack parses it.
pub fn parse_control<C>(name: &str, args: &Value) -> Option<Result<ToolCall<C>, String>> {
    if !matches!(name, "resume" | "hold" | "say") {
        return None;
    }
    let control = serde_json::from_value(json!({"name": name, "args": args}))
        .map_err(|e| format!("{name}: {}", clip(&e.to_string(), 200)));
    Some(control.map(|c| match c {
        Control::Resume {} => ToolCall::Resume,
        Control::Hold {} => ToolCall::Hold,
        Control::Say { text } => ToolCall::Say(text),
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
        assert!(parse("home", json!({})).is_none());
    }
}
