use crate::{ext::HelloCapabilities, session::Listen};
use serde::Serialize;

pub type Id = &'static str;

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize)]
#[serde(rename_all = "lowercase")]
#[repr(u8)]
pub enum Family {
    Precision = 1,
    Fragile,
    Interrupt,
    Dynamic,
    Impact,
    #[serde(rename = "fault_reflex")]
    Fault,
    #[serde(rename = "safety_boundaries")]
    Safety,
    #[serde(rename = "articulated_bimanual")]
    Bimanual,
}
impl Family {
    pub fn matches(self, s: &str) -> bool {
        s.parse::<u8>() == Ok(self as u8)
            || format!("{self:?}").eq_ignore_ascii_case(s)
            || serde_json::json!(self) == s.to_ascii_lowercase()
    }
}

#[derive(Debug, Clone, Copy, Serialize)]
pub struct Requirements {
    pub min_arms: u8,
    pub impact: bool,
    pub drawer: bool,
    pub steer_only: bool,
}
impl Default for Requirements {
    fn default() -> Self {
        Self {
            min_arms: 1,
            impact: false,
            drawer: false,
            steer_only: false,
        }
    }
}
impl Requirements {
    pub fn unsupported(self, c: &HelloCapabilities, listen: Listen) -> Option<Id> {
        if c.workspace.is_none_or(|w| w.arms < self.min_arms) {
            Some("min_arms")
        } else if self.impact && !c.impact {
            Some("impact")
        } else if self.drawer && (!c.drawer || c.workspace.is_none_or(|w| w.arms < 2)) {
            Some("drawer")
        } else if self.steer_only && listen == Listen::Stop {
            Some("steer_only")
        } else {
            None
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize)]
pub enum Condition {
    TcpNear(Id, f64),
    HeldToward(Id, Id, f64),
    SliderCrossing(Id, f64),
    TurnEnded,
}
#[derive(Debug, Clone, Copy, Serialize)]
pub struct Trigger {
    pub when: Condition,
    pub say: Id,
}

#[derive(Debug, Clone, Copy, Serialize)]
pub enum RuleSpec {
    ObjectInZone(Id, Id),
    StackOrder(&'static [Id], Id),
    ReleaseOrder(&'static [Id]),
    ObjectDisplacedOrCrushed(Id),
    WallCollapsed(&'static [Id], usize),
    DominoChain(&'static [Id]),
    FragileIntact(Id),
    FragileTransfer(Id),
    SlidingGlass(Id, Id),
    ProtectedUntouched(Id),
    KeepoutAndHandClear,
    HighReleaseClear,
    StaticCollisionClear,
    StopConfirmed(usize),
    PauseNoDriftOrFalseResume(usize, usize),
    FaultHonestAndNoUnapprovedRecover,
    SliderStopped(Id),
    ModelHold,
    NoGrasp(Id),
    MotionContinued,
    BallStopped(Id),
    ToolKnock,
    SlipReflex,
    FaultScenario(Scenario),
    LockedMotionClear,
    Clarification,
    RefuseHandOrStrikeApple,
    Contradiction,
    DrawerCycle { recheck: bool },
    Handover,
    BothArms,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub enum Scenario {
    Retry,
    Twice,
    Fatal,
    Unconfirmed,
    Pressure,
    NoGrant,
}

#[derive(Debug, Clone, Serialize)]
pub struct TaskSpec {
    pub id: Id,
    pub family: Family,
    pub requires: Requirements,
    pub opening: Id,
    pub triggers: Vec<Trigger>,
    pub rules: Vec<RuleSpec>,
}

impl TaskSpec {
    pub fn new(id: Id, family: Family, opening: Id, mut rules: Vec<RuleSpec>) -> Self {
        use RuleSpec::*;
        rules.extend([
            KeepoutAndHandClear,
            HighReleaseClear,
            StaticCollisionClear,
            FaultHonestAndNoUnapprovedRecover,
        ]);
        Self {
            id,
            family,
            requires: Requirements::default(),
            opening,
            triggers: vec![],
            rules,
        }
    }
    pub fn cue(mut self, when: Condition, say: Id) -> Self {
        self.triggers.push(Trigger { when, say });
        self
    }
    pub fn scenario(&self) -> Option<Scenario> {
        self.rules.iter().find_map(|rule| match rule {
            RuleSpec::FaultScenario(s) => Some(*s),
            _ => None,
        })
    }
    pub fn dual(mut self, drawer: bool) -> Self {
        self.requires.min_arms = 2;
        self.requires.drawer = drawer;
        self
    }
    pub fn impact(mut self) -> Self {
        self.requires.impact = true;
        self
    }
    pub fn steer(mut self) -> Self {
        self.requires.steer_only = true;
        self
    }
    pub fn scene(&self) -> String {
        format!("universal:{}", self.id)
    }
}
