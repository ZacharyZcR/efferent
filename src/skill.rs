//! Core skill plan representation: plain data checked as a whole before the
//! first command is sent. The runner executes any valid [`Plan`] the same way;
//! concrete robot recipes and workspace bounds live in a [`crate::pack::Pack`].

use std::fmt;
use std::sync::Arc;

use serde::Serialize;
use serde_json::{Value, json};

use crate::Error;

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(tag = "do", rename_all = "snake_case")]
pub enum Action {
    /// Generic driver command `(command, args)`.
    Command {
        command: String,
        args: Value,
        #[serde(skip)]
        description: String,
    },
    /// Take a frame with its camera geometry; kept for the next `Locate`.
    Snap { camera: String },
    /// Find `object` in the frames taken since the last `Locate`; the plan's remaining steps are then made
    /// again from where it is, and checked as a whole before anything moves.
    Locate { object: String },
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
    /// Optional sub-key inside `GoalState::pos_err_mm` for contact tolerance lookup
    /// (for multi-actuator drivers that report an object map instead of a scalar).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub contact_err_key: Option<String>,
}

impl Step {
    /// Driver command name if this step executes a driver goal.
    pub fn command_name(&self) -> Option<&str> {
        match &self.action {
            Action::Command { command, .. } => Some(command.as_str()),
            Action::Snap { .. } | Action::Locate { .. } => None,
        }
    }

    /// Driver command and JSON arguments if this step executes a driver goal.
    pub fn command_call(&self) -> Option<(&str, Value)> {
        match &self.action {
            Action::Command { command, args, .. } => Some((command.as_str(), args.clone())),
            Action::Snap { .. } | Action::Locate { .. } => None,
        }
    }

    /// Key inside `GoalState::pos_err_mm` to inspect when `contact_ok_mm` is set.
    pub fn contact_error_key(&self) -> Option<&str> {
        self.contact_err_key.as_deref()
    }
}

type Replan = Arc<dyn Fn([f64; 3]) -> Result<Plan, Error> + Send + Sync>;

/// A validated plan. The only way to get one is [`Plan::new`], so the runner
/// never sees a plan that failed structural validation.
#[derive(Clone, Serialize)]
pub struct Plan {
    kind: &'static str,
    steps: Vec<Step>,
    /// What the skill resolved (object, target, ...), reported with the result.
    info: Value,
    #[serde(skip)]
    next: Option<Replan>,
}

impl fmt::Debug for Plan {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Plan")
            .field("kind", &self.kind)
            .field("steps", &self.steps)
            .field("info", &self.info)
            .field("has_next", &self.next.is_some())
            .finish()
    }
}

const MAX_STEPS: usize = 8;
/// The largest stop short on contact a step may accept [mm].
const MAX_CONTACT_OK_MM: f64 = 15.0;

impl Plan {
    pub fn new(kind: &'static str, steps: Vec<Step>, info: Value) -> Result<Plan, Error> {
        if steps.is_empty() || steps.len() > MAX_STEPS {
            return Err(Error::new(format!(
                "{kind}: a plan has 1 to {MAX_STEPS} steps"
            )));
        }
        for step in &steps {
            check(step).map_err(|why| Error::new(format!("{kind}, step {}: {why}", step.phase)))?;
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
        let mut plan = Self::new(self.kind, remaining, info)?;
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
                Action::Snap { camera } => {
                    format!("{:<9} picture with the {camera} camera", s.phase)
                }
                Action::Locate { object } => {
                    format!(
                        "{:<9} find the {object} in them; the rest is planned from there",
                        s.phase
                    )
                }
            };
            out += &format!("  {line}\n");
        }
        out
    }
}

fn check(step: &Step) -> Result<(), String> {
    match &step.action {
        Action::Command { command, args, .. } => {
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
            Ok(())
        }
        Action::Snap { .. } | Action::Locate { .. } => {
            if step.contact_ok_mm.is_some() {
                return Err("only a motion can stop short on contact".into());
            }
            Ok(())
        }
    }
}
