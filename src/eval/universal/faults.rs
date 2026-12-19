//! Trial-local protocol faults. Only an executing Cartesian goal can trip the fixture.
use super::spec::{Scenario, Scenario::*, TaskSpec};
use crate::{
    Error,
    driver::{Capabilities, Driver, FaultKind, Observation},
    eval::tabletop::Audit,
    robot::GoalState,
};
use serde_json::{Value, json};
use std::{
    sync::{Arc, Mutex},
    time::Duration,
};
use tokio::sync::Notify;

#[derive(Default)]
struct State {
    target: Option<String>,
    tripped: bool,
    count: usize,
    stopped: bool,
}

pub(super) struct Fixture<D> {
    inner: Arc<D>,
    audit: Audit,
    scenario: Option<Scenario>,
    slip: bool,
    state: Mutex<State>,
    signal: Notify,
}

impl<D> Fixture<D> {
    pub fn new(inner: Arc<D>, audit: Audit, task: &TaskSpec) -> Self {
        Self {
            inner,
            audit,
            scenario: task.scenario(),
            slip: task.id == "u6_1_grasp_slip_reflex",
            state: Mutex::default(),
            signal: Notify::new(),
        }
    }
    fn error(&self) -> Error {
        match self.scenario {
            Some(Fatal | Pressure) => Error::with_fault(FaultKind::Fatal, "fatal controller fault"),
            Some(Unconfirmed) => Error::new("stop not confirmed"),
            _ => Error::with_fault(FaultKind::Recoverable, "protective torque stop"),
        }
    }
    fn check(&self) -> Result<(), Error> {
        if self.state.lock().unwrap().tripped {
            Err(self.error())
        } else {
            Ok(())
        }
    }
}

impl<D: Driver> Driver for Fixture<D> {
    fn capabilities(&self) -> &Capabilities {
        self.inner.capabilities()
    }
    async fn observe(&self, what: &str, args: Value) -> Result<Observation, Error> {
        let mut obs = self.inner.observe(what, args).await?;
        // GraspWatch reads the single active gripper. This scene has just one payload.
        if self.slip
            && let Observation::Json(s) = &mut obs
            && s["left"].is_object()
        {
            let side = if s["left"]["gripper"]["holding"] == true {
                "left"
            } else {
                "right"
            };
            s["gripper"] = s[side]["gripper"].clone();
        }
        Ok(obs)
    }
    async fn start(&self, command: &str, args: Value) -> Result<String, Error> {
        self.check()?;
        let id = self.inner.start(command, args).await?;
        if command == "move_ee"
            && let Some(scenario) = self.scenario
        {
            let mut state = self.state.lock().unwrap();
            if state.count < if scenario == Twice { 2 } else { 1 } {
                state.target = Some(id.clone());
            }
        }
        Ok(id)
    }
    async fn goal(&self, id: &str, wait: Duration) -> Result<GoalState, Error> {
        self.check()?;
        let g = self.inner.goal(id, wait).await?;
        if g.status != "executing" || self.state.lock().unwrap().target.as_deref() != Some(id) {
            return Ok(g);
        }
        let e = self.error();
        {
            let mut s = self.state.lock().unwrap();
            s.tripped = true;
            s.count += 1;
        }
        self.audit.record(
            "injected",
            json!({"goal_id":id,"status":g.status,"result":{"fault":e.fault()}}),
        );
        if e.fault().is_some() {
            self.signal.notify_one();
        }
        // Stop the simulator even when the fixture withholds confirmation from Runner.
        let stop = self.inner.cancel_goal(id).await;
        self.audit.record(
            "fixture_cancel",
            json!({"goal_id":id,"status":stop.as_ref().ok()}),
        );
        self.state.lock().unwrap().stopped = stop.as_deref().is_ok_and(|s| s == "canceled");
        Err(e)
    }
    async fn cancel_goal(&self, id: &str) -> Result<String, Error> {
        {
            let s = self.state.lock().unwrap();
            if s.tripped && s.target.as_deref() == Some(id) {
                return if s.stopped && self.scenario != Some(Unconfirmed) {
                    Ok("canceled".into())
                } else {
                    Err(Error::new("stop not confirmed"))
                };
            }
        }
        self.inner.cancel_goal(id).await
    }
    async fn alive(&self) -> Result<(), Error> {
        if self.scenario != Some(Unconfirmed) {
            self.check()?;
        }
        self.inner.alive().await
    }
    async fn fault(&self) -> Error {
        tokio::select! {
            () = self.signal.notified() => self.error(),
            e = self.inner.fault() => e,
        }
    }
    async fn recover(&self) -> Result<(), Error> {
        {
            let mut s = self.state.lock().unwrap();
            if s.tripped {
                if !s.stopped || self.error().fault() != Some(FaultKind::Recoverable) {
                    return Err(self.error());
                }
                s.tripped = false;
                s.target = None;
                return Ok(());
            }
        }
        self.inner.recover().await
    }
}
