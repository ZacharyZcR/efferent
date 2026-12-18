//! Reference pack for the Unitree G1-D with Dex1 grippers at the Isaac Sim supermarket produce counter.

pub mod eval;
pub mod skills;
pub mod tools;

use serde_json::Value;

use crate::Error;
use crate::driver::{Capabilities, Driver};
use crate::pack::{Pack, ToolCall};
use crate::skill::Plan;

const SYSTEM: &str = include_str!("system.md");

/// Default pack: Unitree G1-D supermarket manipulation (pick, reach, home, grip, drive).
#[derive(Clone, Copy, Debug, Default)]
pub struct G1dSupermarket;

impl Pack for G1dSupermarket {
    type Call = tools::Call;

    fn check_driver(&self, caps: &Capabilities) -> Result<(), Error> {
        for cmd in ["move_ee", "grip", "drive"] {
            if !caps.supports_command(cmd) {
                return Err(Error::new(format!(
                    "g1d_supermarket pack requires command `{cmd}`, but driver `{}` does not declare it",
                    caps.driver
                )));
            }
        }
        for obs in ["state", "find"] {
            if !caps.supports_observation(obs) {
                return Err(Error::new(format!(
                    "g1d_supermarket pack requires observation `{obs}`, but driver `{}` does not declare it",
                    caps.driver
                )));
            }
        }
        Ok(())
    }

    fn system_prompt(&self) -> &'static str {
        SYSTEM
    }

    fn tools(&self) -> Value {
        tools::tools()
    }

    fn resume_description(&self) -> &'static str {
        tools::RESUME
    }

    fn hold_description(&self) -> &'static str {
        tools::HOLD
    }

    fn parse_call(&self, name: &str, args: Value) -> Result<ToolCall<Self::Call>, String> {
        tools::parse_call(name, args)
    }

    async fn read<D: Driver>(
        &self,
        driver: &D,
        call: Self::Call,
        images: &mut Vec<Value>,
    ) -> String {
        tools::read(driver, call, images).await
    }

    async fn plan<D: Driver>(&self, driver: &D, call: Self::Call) -> Result<Plan, Error> {
        tools::plan(driver, call).await
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::driver::CommandSpec;
    use crate::robot::g1d_capabilities;

    #[test]
    fn check_driver_accepts_g1d_and_rejects_single_arm_ur() {
        let g1d = g1d_capabilities("sim", vec!["state".into(), "find".into()], true);
        assert!(G1dSupermarket.check_driver(&g1d).is_ok());

        let ur = Capabilities {
            driver: "ur-rtde".into(),
            robot: "ur-e-series".into(),
            commands: vec![CommandSpec {
                name: "move_ee".into(),
                resumable: true,
                result_key: None,
            }],
            observations: vec!["state".into()],
            probe: None,
            one_hand_contact_at_a_time: false,
        };
        let err = G1dSupermarket.check_driver(&ur).unwrap_err().to_string();
        assert!(err.contains("requires command `grip`"), "{err}");
    }
}
