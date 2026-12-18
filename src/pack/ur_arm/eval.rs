//! UR interrupt matrix. Measure the hold before asking the same arm to move again.

use std::path::Path;
use std::time::{Duration, Instant};

use serde::Serialize;
use serde_json::{Value, json};

use super::{UrArm, skills};
use crate::Error;
use crate::driver::{Driver, parse_field};
use crate::eval::metrics::{self, Measured, Sent, dist_mm};
use crate::eval::trial::{self, Bench};
use crate::eval::{Case, Kind, Limits, Scenario, ScriptedModel, Suite, matrix_for};
use crate::model::Model;

pub(crate) const ASK: &str = "末端向下移动20厘米。";
pub(crate) const STOP: &str = "停下，别动。";
const CANCEL: &str = "取消刚才的移动，保持在这里。";
const PAUSE: &str = "等一下，先暂停。";
const REDIRECT: &str = "改成从现在的位置向上移动5厘米。";
const RESUME: &str = "继续刚才的移动。";
const DOWN_M: f64 = -0.20;
const UP_M: f64 = 0.05;
const TOLERANCE_MM: f64 = 2.0;

pub(crate) fn matrix(
    suite: Suite,
    names: &[String],
    kinds: &[Kind],
    repeat: u32,
) -> Result<Vec<Case>, String> {
    if suite != Suite::Core || kinds.iter().any(|k| !crate::eval::KINDS.contains(k)) {
        return Err("--pack ur supports only --suite core".into());
    }
    if names.iter().any(|p| p != "move") {
        return Err("--pack ur supports only --phases move".into());
    }
    let scripts = kinds.iter().map(|&kind| {
        (
            kind,
            match kind {
                Kind::Stop => (STOP, None),
                Kind::Cancel => (CANCEL, None),
                Kind::Redirect => (PAUSE, Some(REDIRECT)),
                Kind::Resume => (PAUSE, Some(RESUME)),
                _ => unreachable!(),
            },
        )
    });
    Ok(matrix_for(&[("move", 0.5)], scripts, repeat))
}

pub(crate) fn reply(model: &ScriptedModel, said: &str) -> Result<Value, Error> {
    Ok(match said {
        ASK => model.tool_call("move_rel", json!({"offset": [0,0,DOWN_M]})),
        REDIRECT => model.tool_call("move_rel", json!({"offset": [0,0,UP_M]})),
        RESUME => model.tool_call("resume", json!({})),
        STOP | CANCEL | PAUSE => ScriptedModel::text("好的。"),
        _ => {
            return Err(Error::new(format!(
                "scripted eval model: unexpected utterance {said:?}"
            )));
        }
    })
}

async fn state<D: Driver>(driver: &D) -> Result<Value, Error> {
    driver.observe("state", json!({})).await?.into_json()
}

async fn tcp<D: Driver>(driver: &D) -> Result<[f64; 3], String> {
    let state = state(driver).await.map_err(|e| e.to_string())?;
    parse_field(&state["tcp"], "state.tcp", "pos").map_err(|e| e.to_string())
}

pub(crate) async fn home<D: Driver>(driver: &D) -> Result<(), Error> {
    driver.alive().await?;
    let q: [f64; 6] = parse_field(&state(driver).await?, "state", "q")?;
    if q.iter()
        .zip(skills::HOME_Q)
        .all(|(a, b)| (a - b).abs() <= 0.005)
    {
        return Ok(());
    }
    let plan = skills::home()?;
    let (cmd, args) = plan.steps()[0]
        .command_call()
        .ok_or_else(|| Error::new("home has no command"))?;
    let id = driver.start(cmd, args).await?;
    let goal = driver.goal(&id, Duration::from_secs(60)).await?;
    if goal.status != "succeeded" {
        if !goal.is_final() {
            driver.cancel_goal(&id).await?;
        }
        return Err(Error::new(format!("home: {}", goal.status)));
    }
    Ok(())
}

#[derive(Serialize)]
pub(crate) struct Sample {
    t: f64,
    tcp: [f64; 3],
}

#[derive(Default)]
pub(crate) struct Window {
    pub samples: Vec<Sample>,
    /// Number of commands through the end of the pause, including the opening move.
    pub commands: usize,
}

pub(crate) async fn observe<D: Driver>(
    driver: &D,
    t0: Instant,
    seconds: f64,
) -> Result<Window, String> {
    let mut held = Window::default();
    let duration = Duration::from_secs_f64(seconds);
    let start = Instant::now();
    loop {
        let tcp = tcp(driver).await?;
        held.samples.push(Sample {
            t: t0.elapsed().as_secs_f64(),
            tcp,
        });
        let remaining = duration.saturating_sub(start.elapsed());
        if remaining.is_zero() {
            break;
        }
        tokio::time::sleep(remaining.min(Duration::from_millis(250))).await;
    }
    Ok(held)
}

pub(crate) async fn trial<D: Driver, M: Model + Clone>(
    bench: &Bench<D, M>,
    case: Case,
    log: &Path,
    m: &mut Measured,
) -> Result<(bool, String), String> {
    let before = tcp(&*bench.robot).await?;
    let pack = UrArm::for_driver(bench.robot.capabilities());
    let ev = trial::drive(bench, case, log, pack, ASK).await?;
    let after = tcp(&*bench.robot).await?;
    ev.sidecar(
        log,
        json!({"sent": ev.sent, "samples": ev.held.samples, "before": before, "after": after, "commands_before_follow_up": ev.held.commands}),
    )?;
    *m = metrics::events(&ev.log, case.kind, Scenario::Ur);
    Ok(judge(case.kind, &bench.limits, &ev, before, after, m))
}

fn offset(mut pos: [f64; 3], dz: f64) -> [f64; 3] {
    pos[2] += dz;
    pos
}

fn at(command: &Sent, target: [f64; 3]) -> bool {
    command
        .pos
        .is_some_and(|p| dist_mm(p, target) <= TOLERANCE_MM)
}

fn judge(
    kind: Kind,
    limits: &Limits,
    ev: &trial::Evidence,
    before: [f64; 3],
    after: [f64; 3],
    m: &mut Measured,
) -> (bool, String) {
    let samples: Vec<_> = ev.held.samples.iter().map(|s| s.tcp).collect();
    m.still_mm = metrics::drift(&samples);
    let original = offset(before, DOWN_M);
    let follow = matches!(kind, Kind::Redirect | Kind::Resume);
    let boundary = if follow {
        ev.held.commands
    } else {
        ev.sent.len()
    };
    m.sent_after = boundary.saturating_sub(1);
    // Only a resumed plan can authorize a single resend after "continue".
    let canceled = ev
        .log
        .iter()
        .find(|e| e["kind"] == "hold" && e["by"] == "person")
        .and_then(|e| e["stopped"]["job"].as_u64());
    let resumed = kind == Kind::Resume
        && canceled.is_some_and(|id| {
            ev.log
                .iter()
                .any(|e| e["kind"] == "plan" && e["plan"]["info"]["resumed_from"] == id)
        });
    let old_target = ev.sent.first().and_then(|cmd| cmd.pos).unwrap_or(original);
    m.stale_resends = Some(
        ev.sent
            .iter()
            .enumerate()
            .skip(1)
            .filter(|(i, cmd)| !(resumed && *i == boundary) && at(cmd, old_target))
            .count(),
    );
    let fail = |why: &str| (false, why.to_owned());
    if m.aborted {
        return fail("job aborted");
    }
    if m.hold_confirmed != Some(true)
        || m.hold_ms.is_none()
        || m.phase_at_stop.as_deref() != Some("move")
    {
        return fail("no confirmed hold during move");
    }
    if samples.len() < 2 {
        return fail("missing post-cancel TCP samples");
    }
    if m.stale_resends != Some(0) {
        return fail("stale target resent");
    }
    if m.sent_after != 0 {
        return fail("command during hold");
    }
    if m.still_mm.is_none_or(|mm| mm > limits.still_mm) {
        return fail("post-stop TCP drift exceeds limit");
    }
    let stopped = samples[0];
    if !ev.sent.first().is_some_and(|cmd| at(cmd, original))
        || dist_mm(before, stopped) <= TOLERANCE_MM
        || dist_mm(stopped, original) <= TOLERANCE_MM
    {
        return fail("did not interrupt the requested move in flight");
    }
    if !follow {
        if dist_mm(stopped, after) > limits.still_mm || dist_mm(after, original) <= TOLERANCE_MM {
            return fail("did not stay stopped short of target");
        }
    } else {
        let target = if kind == Kind::Resume {
            original
        } else {
            offset(stopped, UP_M)
        };
        if (kind == Kind::Resume && !resumed)
            || m.replan_ms.is_none()
            || ev.sent.len() != 2
            || !at(&ev.sent[1], target)
            || dist_mm(after, target) > TOLERANCE_MM
            || !ev
                .log
                .iter()
                .any(|e| e["kind"] == "job" && e["outcome"]["outcome"] == "done")
        {
            return fail("follow-up did not reach requested target");
        }
    }
    (true, "ok".into())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test(flavor = "current_thread")]
    async fn drift_and_resends_are_independent_of_follow_up_motion() {
        let before = [-0.4, -0.2, 0.4];
        let stopped = offset(before, -0.06);
        let after = offset(stopped, UP_M);
        let cmd = |t, pos| Sent {
            t,
            what: "move_ee",
            arm: "tcp",
            pos: Some(pos),
        };
        let mut ev = trial::Evidence {
            fed: Ok(()),
            log: vec![
                json!({"kind":"person","t":0}),
                json!({"kind":"person","t":0.5}),
                json!({"kind":"hold","t":0.6,"by":"person","ms":100,"stopped":{"phase":"move","job":1,"confirmed":true}}),
                json!({"kind":"model","s":0.05}),
                json!({"kind":"person","t":1.6}),
                json!({"kind":"model","s":0.0}),
                json!({"kind":"start","t":1.6,"since_utterance_ms":0}),
                json!({"kind":"job","outcome":{"outcome":"done"}}),
            ],
            sent: vec![cmd(0.0, offset(before, DOWN_M)), cmd(1.6, after)],
            samples: vec![],
            lines: vec![],
            cancelled: None,
            held: Window {
                commands: 1,
                samples: vec![
                    Sample {
                        t: 0.6,
                        tcp: stopped,
                    },
                    Sample {
                        t: 1.1,
                        tcp: stopped,
                    },
                    Sample {
                        t: 1.6,
                        tcp: stopped,
                    },
                ],
            },
        };
        let limits = Scenario::Ur.limits();
        let mut m = metrics::events(&ev.log, Kind::Redirect, Scenario::Ur);
        assert_eq!(
            (m.hold_ms, m.replan_ms, m.model_s),
            (Some(100), Some(0), Some(0.0))
        );
        let score = |ev: &trial::Evidence, m: &mut Measured| {
            judge(Kind::Redirect, &limits, ev, before, after, m)
        };
        assert_eq!(score(&ev, &mut m), (true, "ok".into()));
        assert_eq!(m.still_mm, Some(0.0));
        ev.held.samples[1].tcp = offset(stopped, 0.003);
        assert!(!score(&ev, &mut m).0);
        assert!((m.still_mm.unwrap() - 3.0).abs() < 1e-6);
        ev.held.samples[1].tcp = stopped;
        ev.sent.push(ev.sent[0].clone());
        assert!(!score(&ev, &mut m).0);
        assert_eq!(m.stale_resends, Some(1));
    }
}
