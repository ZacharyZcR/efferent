//! Robot and task packs. Core (`session`, `runner`, `skill`) talks to a pack only through [`Pack`]:
//! the tool schema, system prompt, and turning parsed tool calls into reads or validated [`Plan`]s.

use std::future::Future;

use serde_json::Value;

use crate::Error;
use crate::robot::Robot;
use crate::skill::Plan;

pub mod g1d_supermarket;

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

    fn system_prompt(&self) -> &'static str;
    fn tools(&self) -> Value;
    fn parse_call(&self, name: &str, args: Value) -> Result<ToolCall<Self::Call>, String>;
    fn read<R: Robot>(
        &self,
        robot: &R,
        call: Self::Call,
        images: &mut Vec<Value>,
    ) -> impl Future<Output = String> + Send;
    fn plan<R: Robot>(
        &self,
        robot: &R,
        call: Self::Call,
    ) -> impl Future<Output = Result<Plan, Error>> + Send;
}
