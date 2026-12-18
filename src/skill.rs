//! Core skill plan representation: plain data checked as a whole before the
//! first command is sent. The runner executes any valid [`Plan`] the same way;
//! concrete robot recipes and workspace bounds live in a [`crate::pack::Pack`].

use std::fmt;
use std::sync::Arc;

use serde::Serialize;
use serde_json::{Value, json};

use crate::Error;
use crate::base;
use crate::robot::{Arm, Camera};

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(tag = "do", rename_all = "snake_case")]
pub enum Action {
    /// Move one arm's TCP; the other arm holds.
    Move {
        arm: Arm,
        pos: [f64; 3],
        quat_xyzw: [f64; 4],
    },
    /// Open or close one gripper.
    Grip { arm: Arm, close: bool },
    /// Turn the base in place, then drive straight (negative: backwards). The arms hold.
    Drive { forward_m: f64, turn_rad: f64 },
    /// Take a frame with its camera geometry; kept for the next `Locate`.
    Snap { camera: Camera },
    /// Find `object` in the frames taken since the last `Locate`; the plan's remaining steps are then made
    /// again from where it is, and checked as a whole before anything moves.
    Locate { object: String },
    /// Generic driver command `(command, args)`.
    Command {
        command: String,
        args: Value,
        #[serde(skip)]
        description: String,
    },
}

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Step {
    pub phase: &'static str,
    #[serde(flatten)]
    pub action: Action,
    /// A motion that stops short on contact (the backend reports it stalled or did not settle) at most this far
    /// from its target counts as reached. Only the final descent of a pick has it.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub contact_ok_mm: Option<f64>,
}

impl Step {
    /// Driver command name if this step executes a driver goal.
    pub fn command_name(&self) -> Option<&str> {
        match &self.action {
            Action::Command { command, .. } => Some(command.as_str()),
            Action::Move { .. } => Some("move_ee"),
            Action::Grip { .. } => Some("grip"),
            Action::Drive { .. } => Some("drive"),
            Action::Snap { .. } | Action::Locate { .. } => None,
        }
    }

    /// Driver command and JSON arguments if this step executes a driver goal.
    pub fn command_call(&self) -> Option<(&str, Value)> {
        match &self.action {
            Action::Command { command, args, .. } => Some((command.as_str(), args.clone())),
            Action::Move {
                arm,
                pos,
                quat_xyzw,
            } => Some((
                "move_ee",
                json!({ "arm": arm, "pos": pos, "quat_xyzw": quat_xyzw }),
            )),
            Action::Grip { arm, close } => Some(("grip", json!({ "arm": arm, "close": close }))),
            Action::Drive {
                forward_m,
                turn_rad,
            } => Some((
                "drive",
                json!({ "forward_m": forward_m, "turn_rad": turn_rad }),
            )),
            Action::Snap { .. } | Action::Locate { .. } => None,
        }
    }

    /// Arm name targeted by this step, if any (used for per-arm contact error lookup).
    pub fn arm_name(&self) -> Option<&str> {
        match &self.action {
            Action::Move { arm, .. } | Action::Grip { arm, .. } => Some(arm.name()),
            Action::Command { args, .. } => args.get("arm").and_then(Value::as_str),
            Action::Drive { .. } | Action::Snap { .. } | Action::Locate { .. } => None,
        }
    }

    /// Named slot in the job result summary for commands that report stateful output.
    pub fn result_slot(&self) -> Option<&'static str> {
        match self.command_name() {
            Some("grip") => Some("gripper"),
            Some("drive") => Some("base"),
            _ => None,
        }
    }
}

type Replan = Arc<dyn Fn([f64; 3]) -> Result<Plan, Error> + Send + Sync>;

/// A validated plan. The only way to get one is [`Plan::new`] or [`Plan::in_workspace`],
/// so the runner never sees a plan that failed validation.
#[derive(Clone, Serialize)]
pub struct Plan {
    kind: &'static str,
    steps: Vec<Step>,
    /// What the skill resolved (object, arm, ...), reported with the result.
    info: Value,
    #[serde(skip)]
    workspace: Option<[(f64, f64); 3]>,
    #[serde(skip)]
    next: Option<Replan>,
}

impl fmt::Debug for Plan {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Plan")
            .field("kind", &self.kind)
            .field("steps", &self.steps)
            .field("info", &self.info)
            .field("workspace", &self.workspace)
            .field("has_next", &self.next.is_some())
            .finish()
    }
}

const MAX_STEPS: usize = 8;
/// The largest stop short on contact a step may accept [mm].
const MAX_CONTACT_OK_MM: f64 = 15.0;

impl Plan {
    pub fn new(kind: &'static str, steps: Vec<Step>, info: Value) -> Result<Plan, Error> {
        Self::checked(kind, steps, info, None)
    }

    pub fn in_workspace(
        kind: &'static str,
        steps: Vec<Step>,
        info: Value,
        workspace: [(f64, f64); 3],
    ) -> Result<Plan, Error> {
        Self::checked(kind, steps, info, Some(workspace))
    }

    fn checked(
        kind: &'static str,
        steps: Vec<Step>,
        info: Value,
        workspace: Option<[(f64, f64); 3]>,
    ) -> Result<Plan, Error> {
        if steps.is_empty() || steps.len() > MAX_STEPS {
            return Err(Error::new(format!(
                "{kind}: a plan has 1 to {MAX_STEPS} steps"
            )));
        }
        for step in &steps {
            check(step, workspace)
                .map_err(|why| Error::new(format!("{kind}, step {}: {why}", step.phase)))?;
        }
        let locates = steps
            .iter()
            .filter(|s| matches!(s.action, Action::Locate { .. }))
            .count();
        if locates > 1
            || (locates == 1
                && !matches!(steps.last().map(|s| &s.action), Some(Action::Locate { .. })))
        {
            return Err(Error::new(format!(
                "{kind}: a locate step can only be the last step"
            )));
        }
        Ok(Plan {
            kind,
            steps,
            info,
            workspace,
            next: None,
        })
    }

    /// Attach the continuation that builds the next validated stage once a `Locate` step resolves `centre`.
    pub fn with_replan(
        mut self,
        f: impl Fn([f64; 3]) -> Result<Plan, Error> + Send + Sync + 'static,
    ) -> Plan {
        self.next = Some(Arc::new(f));
        self
    }

    /// The steps from `from` on, to resume an interrupted job, checked again. Pictures taken before the
    /// interruption are gone: if a picture or a locate step remains, its stage starts over from its first step.
    pub fn rest(&self, from: usize, job: u64) -> Result<Plan, Error> {
        let seeing = self
            .steps
            .get(from..)
            .unwrap_or_default()
            .iter()
            .any(|s| matches!(s.action, Action::Snap { .. } | Action::Locate { .. }));
        let from = if seeing { 0 } else { from };
        let remaining = self
            .steps
            .get(from..)
            .filter(|s| !s.is_empty())
            .ok_or_else(|| Error::new("the interrupted task has no remaining steps"))?
            .to_vec();
        let mut info = self.info.clone();
        if let Some(obj) = info.as_object_mut() {
            obj.insert("resumed_from".into(), json!(job));
            obj.insert("from_phase".into(), json!(remaining[0].phase));
        }
        let mut plan = Self::checked(self.kind, remaining, info, self.workspace)?;
        plan.next = self.next.clone();
        Ok(plan)
    }

    /// The plan after its `Locate` step found the object at `centre`: new steps, checked as a whole.
    pub fn resume(&self, centre: [f64; 3]) -> Result<Plan, Error> {
        match &self.next {
            Some(next) => next(centre),
            None => Err(Error::new(format!(
                "{}: nothing follows a locate step",
                self.kind
            ))),
        }
    }

    pub fn kind(&self) -> &'static str {
        self.kind
    }

    pub fn steps(&self) -> &[Step] {
        &self.steps
    }

    pub fn info(&self) -> &Value {
        &self.info
    }

    /// One line per step, built from validated numbers only.
    pub fn describe(&self) -> String {
        let mut out = format!("{} {}\n", self.kind, self.info);
        for s in &self.steps {
            let line = match &s.action {
                Action::Move { arm, pos, .. } => {
                    format!(
                        "{:<9} move {} arm to [{:.3}, {:.3}, {:.3}]",
                        s.phase,
                        arm.name(),
                        pos[0],
                        pos[1],
                        pos[2]
                    )
                }
                Action::Grip { arm, close } => {
                    format!(
                        "{:<9} {} {} gripper",
                        s.phase,
                        if *close { "close" } else { "open" },
                        arm.name()
                    )
                }
                Action::Drive {
                    forward_m,
                    turn_rad,
                } => format!(
                    "{:<9} turn the base {:.1} deg, then drive {:.3} m",
                    s.phase,
                    turn_rad.to_degrees(),
                    forward_m
                ),
                Action::Snap { camera } => {
                    format!("{:<9} picture with the {} camera", s.phase, camera.name())
                }
                Action::Locate { object } => {
                    format!(
                        "{:<9} find the {object} in them; the rest is planned from there",
                        s.phase
                    )
                }
                Action::Command {
                    command,
                    args,
                    description,
                } => {
                    if description.is_empty() {
                        format!("{:<9} {command} {args}", s.phase)
                    } else {
                        format!("{:<9} {description}", s.phase)
                    }
                }
            };
            out += &format!("  {line}\n");
        }
        out
    }
}

fn check(step: &Step, workspace: Option<[(f64, f64); 3]>) -> Result<(), String> {
    if let Action::Command { command, args, .. } = &step.action {
        if command.trim().is_empty() {
            return Err("command name is empty".into());
        }
        if !args.is_object() {
            return Err("command args must be a JSON object".into());
        }
        if let Some(mm) = step.contact_ok_mm
            && !(0.0..=MAX_CONTACT_OK_MM).contains(&mm)
        {
            return Err(format!(
                "contact_ok_mm {mm} is outside [0, {MAX_CONTACT_OK_MM}]"
            ));
        }
        if let Some(bounds) = workspace
            && let Some(pos_val) = args.get("pos")
            && let Ok(pos) = serde_json::from_value::<[f64; 3]>(pos_val.clone())
        {
            for (axis, (v, (lo, hi))) in pos.iter().zip(bounds).enumerate() {
                if !(lo..=hi).contains(v) {
                    return Err(format!(
                        "{}={v} is outside [{lo}, {hi}]",
                        ["x", "y", "z"][axis]
                    ));
                }
            }
        }
        return Ok(());
    }
    let (pos, quat_xyzw) = match &step.action {
        Action::Move { pos, quat_xyzw, .. } => (pos, quat_xyzw),
        _ if step.contact_ok_mm.is_some() => {
            return Err("only a motion can stop short on contact".into());
        }
        Action::Drive {
            forward_m,
            turn_rad,
        } => return base::check(*forward_m, *turn_rad),
        _ => return Ok(()),
    };
    if let Some(mm) = step.contact_ok_mm
        && !(0.0..=MAX_CONTACT_OK_MM).contains(&mm)
    {
        return Err(format!(
            "contact_ok_mm {mm} is outside [0, {MAX_CONTACT_OK_MM}]"
        ));
    }
    if let Some(bounds) = workspace {
        for (axis, (v, (lo, hi))) in pos.iter().zip(bounds).enumerate() {
            if !(lo..=hi).contains(v) {
                return Err(format!(
                    "{}={v} is outside [{lo}, {hi}]",
                    ["x", "y", "z"][axis]
                ));
            }
        }
    } else if pos.iter().any(|v| !v.is_finite()) {
        return Err("position is not finite".into());
    }
    let norm = quat_xyzw.iter().map(|q| q * q).sum::<f64>().sqrt();
    if (norm - 1.0).abs() >= 0.02 || norm.is_nan() {
        return Err(format!("quaternion norm {norm} is not 1"));
    }
    Ok(())
}
