//! Reference pack for the Unitree G1-D with Dex1 grippers at the Isaac Sim supermarket produce counter.

pub mod eval;
pub mod skills;
pub mod tools;

use serde_json::Value;

use crate::Error;
use crate::pack::{Pack, ToolCall};
use crate::robot::Robot;
use crate::skill::Plan;

const SYSTEM: &str = include_str!("system.md");

/// Default pack: Unitree G1-D supermarket manipulation (pick, reach, home, grip, drive).
#[derive(Clone, Copy, Debug, Default)]
pub struct G1dSupermarket;

impl Pack for G1dSupermarket {
    type Call = tools::Call;

    fn system_prompt(&self) -> &'static str {
        SYSTEM
    }

    fn tools(&self) -> Value {
        tools::tools()
    }

    fn parse_call(&self, name: &str, args: Value) -> Result<ToolCall<Self::Call>, String> {
        tools::parse_call(name, args)
    }

    async fn read<R: Robot>(&self, robot: &R, call: Self::Call, images: &mut Vec<Value>) -> String {
        tools::read(robot, call, images).await
    }

    async fn plan<R: Robot>(&self, robot: &R, call: Self::Call) -> Result<Plan, Error> {
        tools::plan(robot, call).await
    }
}
