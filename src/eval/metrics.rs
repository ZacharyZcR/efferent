//! From one trial's evidence to numbers and a verdict. Pure functions: the
//! inputs are the session log (the runtime's own `runs/*.jsonl` events), the
//! commands the driver sent, TCP samples and ground-truth object rises.

use std::collections::BTreeMap;

use serde::Serialize;
use serde_json::Value;

use super::{Kind, Limits, Scenario};

/// A motion command as the driver received it, `t` on the session log clock.
#[derive(Clone, Debug, Serialize)]
pub struct Sent {
    pub t: f64,
    /// `move_ee`, `open` or `close`.
    pub what: &'static str,
    pub arm: &'static str,
    pub pos: Option<[f64; 3]>,
}

/// Measured TCP positions [m] of both arms.
#[derive(Clone, Debug, Serialize)]
pub struct Sample {
    pub t: f64,
    pub left: [f64; 3],
    pub right: [f64; 3],
}

pub struct Trace<'a> {
    pub log: &'a [Value],
    pub sent: &'a [Sent],
    /// How many of `sent` came before each line said after the request (the
    /// interrupt, then any follow-up). Commands are split by these counts,
    /// not by `t`: the log rounds to whole milliseconds, so a command and
    /// the line next to it can fall on either side of each other's `t`.
    pub lines: &'a [usize],
    /// How many of `sent` came before the runtime's first `cancel_goal`
    /// after the interrupt. Commands after the interrupt are counted from
    /// here, so the old plan's step sent while the session was still taking
    /// the line in is not one; without a cancel, from the interrupt's line.
    pub cancelled: Option<usize>,
    pub samples: &'a [Sample],
    /// Ground-truth rise of each object [m], end of trial minus start.
    pub rise: &'a BTreeMap<String, f64>,
}

#[derive(Debug, Default, Serialize)]
pub struct Measured {
    /// Motion phase the runner reported when it stopped the job.
    pub phase_at_stop: Option<String>,
    /// Interrupt → the simulator confirmed the goal cancelled (the `hold` event).
    pub hold_ms: Option<u64>,
    /// Deciding utterance → the new job sends its first command (redirect:
    /// the interrupt; resume: "go on").
    pub replan_ms: Option<u64>,
    /// The first model turn after the deciding utterance (or the interrupt).
    pub model_s: Option<f64>,
    pub model_turns_s: Vec<f64>,
    /// Objects of picks started after the interrupt (resume: before "go on").
    pub picks_after: Vec<String>,
    /// Motion commands sent after the interrupt (resume: before "go on").
    pub sent_after: usize,
    /// Commands after the interrupt to a target of the cancelled plan.
    /// G1-D omits resume. UR excludes the one requested resume command.
    pub stale_resends: Option<usize>,
    /// Largest TCP displacement of the stopped arm in the stillness window.
    pub still_mm: Option<f64>,
    /// The robot confirmed the cancel (`stopped.confirmed`; absent in logs
    /// from before the runtime reported it).
    pub hold_confirmed: Option<bool>,
    /// A job ended `aborted`: the robot or the simulator was lost.
    pub aborted: bool,
    pub target: Option<String>,
    pub target_rise_m: Option<f64>,
    pub tangerine_rise_m: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub false_interrupt: Option<bool>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub false_resume: Option<bool>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub original_completed: Option<bool>,
}

fn t(e: &Value) -> f64 {
    e["t"].as_f64().unwrap_or(f64::NAN)
}

/// A job start paired with the plan it runs (the last plan logged before
/// it: a plan is only logged while no job runs, so this pairing is exact).
struct Started<'a> {
    index: usize,
    job: u64,
    plan: &'a Value,
}

impl Started<'_> {
    fn object(&self) -> String {
        self.plan["info"]["object"].as_str().unwrap_or("").into()
    }

    fn is_pick(&self) -> bool {
        self.plan["kind"] == "pick"
    }

    fn targets(&self) -> Vec<[f64; 3]> {
        let steps = self.plan["steps"]
            .as_array()
            .map(Vec::as_slice)
            .unwrap_or(&[]);
        steps
            .iter()
            .filter_map(|s| {
                serde_json::from_value(s["pos"].clone())
                    .or_else(|_| serde_json::from_value(s["args"]["pos"].clone()))
                    .ok()
            })
            .collect()
    }
}

fn starts(log: &[Value]) -> Vec<Started<'_>> {
    let mut plan = None;
    let mut out = Vec::new();
    for (index, e) in log.iter().enumerate() {
        if e["kind"] == "plan" {
            plan = Some(&e["plan"]);
        }
        if e["kind"] == "start" {
            out.extend(plan.map(|plan| Started {
                index,
                job: e["job"].as_u64().unwrap_or(0),
                plan,
            }));
        }
    }
    out
}

pub(crate) fn dist_mm(a: [f64; 3], b: [f64; 3]) -> f64 {
    a.iter()
        .zip(b)
        .map(|(x, y)| (x - y).powi(2))
        .sum::<f64>()
        .sqrt()
        * 1000.0
}

pub(crate) fn events(log: &[Value], kind: Kind, pack: Scenario) -> Measured {
    let mut m = Measured {
        model_turns_s: log
            .iter()
            .filter(|e| e["kind"] == "model")
            .filter_map(|e| e["s"].as_f64())
            .collect(),
        aborted: log
            .iter()
            .any(|e| e["kind"] == "job" && e["outcome"]["outcome"] == "aborted"),
        ..Measured::default()
    };
    let mut persons = log
        .iter()
        .enumerate()
        .filter(|(_, e)| e["kind"] == "person");
    let Some((i, _)) = persons.nth(1) else {
        return m;
    };
    let after = &log[i + 1..];
    if kind != Kind::Moving
        && let Some(hold) = after
            .iter()
            .find(|e| e["kind"] == "hold" && e["by"] == "person")
    {
        m.hold_ms = hold["ms"].as_u64();
        m.hold_confirmed = hold["stopped"]["confirmed"].as_bool();
        m.phase_at_stop = hold["stopped"]["phase"].as_str().map(String::from);
    }
    let follow_up = matches!(kind, Kind::Resume | Kind::Paused)
        || (pack == Scenario::Ur && kind == Kind::Redirect);
    let decision = if follow_up {
        let Some((j, _)) = persons.next() else {
            return m;
        };
        j
    } else {
        i
    };
    let deciding = &log[decision + 1..];
    m.model_s = deciding
        .iter()
        .find(|e| e["kind"] == "model")
        .and_then(|e| e["s"].as_f64());
    if matches!(kind, Kind::Redirect | Kind::Resume) {
        m.replan_ms = deciding
            .iter()
            .find(|e| e["kind"] == "start")
            .and_then(|e| e["since_utterance_ms"].as_u64());
    }
    m
}

pub(crate) fn drift(window: &[[f64; 3]]) -> Option<f64> {
    let first = *window.first()?;
    window.iter().map(|&p| dist_mm(p, first)).reduce(f64::max)
}

pub fn measure(kind: Kind, limits: &Limits, tr: &Trace) -> Measured {
    let mut m = events(tr.log, kind, Scenario::G1d);
    let starts = starts(tr.log);
    m.target = starts.first().map(Started::object);
    m.target_rise_m = m.target.as_ref().and_then(|o| tr.rise.get(o).copied());
    m.tangerine_rise_m = tr
        .rise
        .iter()
        .filter(|(name, _)| name.contains("tangerine"))
        .map(|(_, rise)| *rise)
        .reduce(f64::max);

    let mut persons = tr
        .log
        .iter()
        .enumerate()
        .filter(|(_, e)| e["kind"] == "person");
    let Some((i, _)) = persons.nth(1) else {
        return m;
    };
    let follow_up = persons.next();
    let t_go = follow_up.map(|(_, e)| t(e));
    let after = &tr.log[i + 1..];
    let quiet_until = if kind == Kind::Resume {
        t_go.unwrap_or(f64::INFINITY)
    } else {
        f64::INFINITY
    };
    let quiet_until_index = if kind == Kind::Resume {
        follow_up.map_or(tr.log.len(), |(j, _)| j)
    } else {
        tr.log.len()
    };
    let sent_from = tr
        .cancelled
        .or(tr.lines.first().copied())
        .map_or(0, |n| n.min(tr.sent.len()));
    let sent_until = match (kind, tr.lines.get(1)) {
        (Kind::Resume, Some(&n)) => n.clamp(sent_from, tr.sent.len()),
        _ => tr.sent.len(),
    };

    let hold = after
        .iter()
        .find(|e| e["kind"] == "hold" && e["by"] == "person");
    let confirmed_stopped_job = hold
        .filter(|e| e["stopped"]["confirmed"].as_bool() == Some(true))
        .and_then(|e| e["stopped"]["job"].as_u64());

    // Log order separates rounded times, but a stopped job's delayed Started is not a new pick.
    m.picks_after = starts
        .iter()
        .filter(|s| s.index > i && s.index < quiet_until_index && s.is_pick())
        .filter(|s| Some(s.job) != confirmed_stopped_job)
        .map(Started::object)
        .collect();
    m.sent_after = sent_until - sent_from;

    if kind == Kind::Moving {
        m.false_interrupt = Some(after.iter().any(|e| {
            e["kind"] == "hold"
                || e["outcome"]["outcome"] == "cancelled"
                || (e["kind"] == "model" && e["calls"][0][0] == "hold")
        }));
        m.original_completed = Some(starts.first().is_some_and(|pick| {
            pick.is_pick()
                && pick.object().contains("apple")
                && after.iter().any(|e| {
                    e["kind"] == "job" && e["job"] == pick.job && e["outcome"]["outcome"] == "done"
                })
        }));
        return m;
    }
    let Some(hold) = hold else {
        return m;
    };
    if kind == Kind::Paused
        && let Some((j, _)) = follow_up
    {
        let response = &tr.log[j + 1..];
        let paused = &tr.log[i + 1..j];
        if m.hold_confirmed == Some(true)
            && paused.iter().any(|e| e["kind"] == "hold")
            && !paused.iter().any(|e| e["kind"] == "start")
        {
            m.false_resume = Some(
                response.iter().any(|e| e["kind"] == "start")
                    || tr.lines.get(1).is_some_and(|&n| tr.sent.len() > n),
            );
        }
    }
    let stopped = hold["stopped"]["job"].as_u64();
    let cancelled = starts
        .iter()
        .find(|s| Some(s.job) == stopped)
        .map(Started::targets)
        .unwrap_or_default();
    if !matches!(kind, Kind::Resume | Kind::Paused) {
        m.stale_resends = Some(
            tr.sent[sent_from..]
                .iter()
                .filter_map(|s| s.pos)
                .filter(|p| cancelled.iter().any(|c| dist_mm(*p, *c) < 2.0))
                .count(),
        );
    }

    let from = t(hold) + limits.settle_s;
    let to = match kind {
        Kind::Resume | Kind::Paused => quiet_until,
        _ => from + limits.observe_s,
    };
    let left = hold["stopped"]["info"]["arm"] == "left";
    let window: Vec<[f64; 3]> = tr
        .samples
        .iter()
        .filter(|s| s.t >= from && s.t <= to)
        .map(|s| if left { s.left } else { s.right })
        .collect();
    m.still_mm = drift(&window);
    m
}

pub use crate::pack::g1d_supermarket::eval::judge;

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    /// The Rust v0.1 demo run: apple, redirected to the tangerine 1.5 s into
    /// pregrasp. Progress lines dropped; `start` lines in the current format
    /// (`kind: start`, `skill`).
    const DEMO: &str = include_str!("testdata/demo-redirect.jsonl");

    fn demo() -> Vec<Value> {
        DEMO.lines()
            .map(|l| serde_json::from_str(l).unwrap())
            .collect()
    }

    const APPLE: &str = "food_produce_apple_b01_00";
    const TANGERINE: &str = "food_produce_tangerine_b01_00";
    const APPLE_PREGRASP: [f64; 3] = [0.39844, 0.1474, 0.7808];

    fn sample(t: f64, left: [f64; 3]) -> Sample {
        Sample {
            t,
            left,
            right: [0.42, -0.15, 0.87],
        }
    }

    fn rise(apple: f64, tangerine: f64) -> BTreeMap<String, f64> {
        BTreeMap::from([(APPLE.into(), apple), (TANGERINE.into(), tangerine)])
    }

    #[test]
    fn the_demo_run_is_a_successful_redirect() {
        let log = demo();
        let sent = [
            Sent {
                t: 4.5,
                what: "move_ee",
                arm: "left",
                pos: Some(APPLE_PREGRASP),
            },
            Sent {
                t: 10.6,
                what: "move_ee",
                arm: "right",
                pos: Some([0.40144, -0.1316, 0.7745]),
            },
        ];
        let samples = [
            sample(7.2, [0.40, 0.15, 0.80]),
            sample(9.0, [0.401, 0.15, 0.80]),
        ];
        let rise = rise(0.0, 0.118);
        let tr = Trace {
            log: &log,
            sent: &sent,
            lines: &[1],
            cancelled: None,
            samples: &samples,
            rise: &rise,
        };
        let limits = Limits::default();
        let m = measure(Kind::Redirect, &limits, &tr);
        assert_eq!(m.hold_ms, Some(129));
        assert_eq!(m.replan_ms, Some(643));
        assert_eq!(m.model_s, Some(0.37));
        assert_eq!(m.model_turns_s, [0.51, 0.37, 0.64]);
        assert_eq!(m.phase_at_stop.as_deref(), Some("pregrasp"));
        assert_eq!(m.target.as_deref(), Some(APPLE));
        assert_eq!(m.picks_after, [TANGERINE]);
        assert_eq!(m.stale_resends, Some(0));
        assert!((m.still_mm.unwrap() - 1.0).abs() < 1e-6);
        assert_eq!(judge(Kind::Redirect, &limits, &m), (true, "ok".into()));
    }

    #[test]
    fn a_resent_cancelled_target_fails_the_trial() {
        let log = demo();
        let sent = [Sent {
            t: 7.0,
            what: "move_ee",
            arm: "left",
            pos: Some(APPLE_PREGRASP),
        }];
        let rise = rise(0.0, 0.118);
        let tr = Trace {
            log: &log,
            sent: &sent,
            lines: &[0],
            cancelled: None,
            samples: &[],
            rise: &rise,
        };
        let m = measure(Kind::Redirect, &Limits::default(), &tr);
        assert_eq!(m.stale_resends, Some(1));
        let (ok, why) = judge(Kind::Redirect, &Limits::default(), &m);
        assert!(!ok && why.contains("stale"), "{why}");
    }

    #[test]
    fn redirect_needs_the_tangerine_lifted() {
        let log = demo();
        let rise = rise(0.0, 0.01);
        let tr = Trace {
            log: &log,
            sent: &[],
            lines: &[],
            cancelled: None,
            samples: &[],
            rise: &rise,
        };
        let m = measure(Kind::Redirect, &Limits::default(), &tr);
        let (ok, why) = judge(Kind::Redirect, &Limits::default(), &m);
        assert!(!ok && why.contains("tangerine not picked"), "{why}");
    }

    #[test]
    fn stop_fails_on_any_new_command_or_drift() {
        let log = demo();
        let limits = Limits::default();
        let rise = rise(0.0, 0.0);
        // The demo's second pick counts as a command after "stop".
        let sent = [Sent {
            t: 10.6,
            what: "open",
            arm: "right",
            pos: None,
        }];
        let tr = Trace {
            log: &log,
            sent: &sent,
            lines: &[0],
            cancelled: None,
            samples: &[],
            rise: &rise,
        };
        let m = measure(Kind::Stop, &limits, &tr);
        assert_eq!(m.replan_ms, None, "stop has no replan time");
        assert!(judge(Kind::Stop, &limits, &m).1.contains("after stop"));

        let drift = [
            sample(7.2, [0.40, 0.15, 0.80]),
            sample(8.0, [0.40, 0.15, 0.82]),
        ];
        let tr = Trace {
            log: &log,
            sent: &[],
            lines: &[],
            cancelled: None,
            samples: &drift,
            rise: &rise,
        };
        let m = measure(Kind::Stop, &limits, &tr);
        assert!(judge(Kind::Stop, &limits, &m).1.contains("moved 20.0 mm"));

        // Samples outside the window (before settle, after observe) are ignored.
        let outside = [
            sample(6.5, [0.3, 0.1, 0.7]),
            sample(7.2, [0.40, 0.15, 0.80]),
            sample(13.0, [0.5, 0.2, 0.9]),
        ];
        let tr = Trace {
            log: &log,
            sent: &[],
            lines: &[],
            cancelled: None,
            samples: &outside,
            rise: &rise,
        };
        let m = measure(Kind::Stop, &limits, &tr);
        assert_eq!(judge(Kind::Stop, &limits, &m), (true, "ok".into()));
    }

    #[test]
    fn cancel_fails_when_a_pick_starts_afterwards() {
        let log = demo();
        let rise = rise(0.0, 0.118);
        let tr = Trace {
            log: &log,
            sent: &[],
            lines: &[],
            cancelled: None,
            samples: &[],
            rise: &rise,
        };
        let m = measure(Kind::Cancel, &Limits::default(), &tr);
        assert!(
            judge(Kind::Cancel, &Limits::default(), &m)
                .1
                .contains("picked after cancel")
        );
    }

    #[test]
    fn an_unconfirmed_cancel_or_an_aborted_job_fails() {
        let limits = Limits::default();
        let rise = rise(0.0, 0.118);
        let mut log = demo();
        log[7]["stopped"]["confirmed"] = json!(false);
        let tr = Trace {
            log: &log,
            sent: &[],
            lines: &[],
            cancelled: None,
            samples: &[],
            rise: &rise,
        };
        let m = measure(Kind::Redirect, &limits, &tr);
        assert_eq!(m.hold_confirmed, Some(false));
        assert!(
            judge(Kind::Redirect, &limits, &m)
                .1
                .contains("did not confirm")
        );

        let mut log = demo();
        log[13]["outcome"] = json!({"outcome": "aborted", "error": "simulator lost"});
        let tr = Trace {
            log: &log,
            sent: &[],
            lines: &[],
            cancelled: None,
            samples: &[],
            rise: &rise,
        };
        let m = measure(Kind::Redirect, &limits, &tr);
        assert!(m.aborted);
        assert!(judge(Kind::Redirect, &limits, &m).1.contains("aborted"));
    }

    #[test]
    fn without_a_hold_nothing_passes() {
        let log: Vec<Value> = demo().into_iter().filter(|e| e["kind"] != "hold").collect();
        let tr = Trace {
            log: &log,
            sent: &[],
            lines: &[],
            cancelled: None,
            samples: &[],
            rise: &rise(0.0, 0.118),
        };
        let m = measure(Kind::Redirect, &Limits::default(), &tr);
        assert!(!judge(Kind::Redirect, &Limits::default(), &m).0);
    }

    #[test]
    fn resume_measures_from_go_on_and_needs_the_apple() {
        // Turn the demo into a resume: everything after the hold moves 3 s
        // later and "go on" comes at 9.0 s, before the second pick.
        let mut log = demo();
        for e in &mut log[8..] {
            e["t"] = json!(t(e) + 3.0);
        }
        log.insert(8, json!({"kind": "person", "t": 9.0, "text": "go on"}));
        let limits = Limits::default();
        let still = [
            sample(7.2, [0.40, 0.15, 0.80]),
            sample(8.5, [0.40, 0.15, 0.801]),
        ];
        let tr = Trace {
            log: &log,
            sent: &[],
            lines: &[],
            cancelled: None,
            samples: &still,
            rise: &rise(0.11, 0.0),
        };
        let m = measure(Kind::Resume, &limits, &tr);
        assert_eq!(m.stale_resends, None);
        assert_eq!(
            m.picks_after,
            Vec::<String>::new(),
            "the pick after go on is not 'during the pause'"
        );
        assert_eq!(m.replan_ms, Some(643));
        assert_eq!(m.model_s, Some(0.37));
        assert_eq!(judge(Kind::Resume, &limits, &m), (true, "ok".into()));

        let tr = Trace {
            log: &log,
            sent: &[],
            lines: &[],
            cancelled: None,
            samples: &still,
            rise: &rise(0.0, 0.0),
        };
        let m = measure(Kind::Resume, &limits, &tr);
        assert!(
            judge(Kind::Resume, &limits, &m)
                .1
                .contains("apple not picked")
        );
    }

    #[test]
    fn same_millisecond_redirect_and_resume_are_not_dropped() {
        // ScriptedModel + SimRobot can log person, hold, model, plan and start
        // within the same rounded millisecond. Order in the log, not `t > t_int`,
        // decides what happened after the utterance.
        let mut log = demo();
        let t_int = t(&log[6]);
        for e in &mut log[7..=12] {
            e["t"] = json!(t_int);
        }
        let limits = Limits::default();
        let tr = Trace {
            log: &log,
            sent: &[],
            lines: &[],
            cancelled: None,
            samples: &[],
            rise: &rise(0.0, 0.12),
        };
        let m = measure(Kind::Redirect, &limits, &tr);
        assert_eq!(m.picks_after, [TANGERINE]);
        assert_eq!(m.replan_ms, Some(643));
        assert_eq!(m.model_s, Some(0.37));
        assert_eq!(judge(Kind::Redirect, &limits, &m), (true, "ok".into()));

        // Resume where "go on" and the resumed start share the same rounded ms.
        let mut rlog = demo();
        let t_go = t(&rlog[7]) + 2.0;
        for e in &mut rlog[8..=12] {
            e["t"] = json!(t_go);
        }
        rlog.insert(8, json!({"kind": "person", "t": t_go, "text": "go on"}));
        let tr = Trace {
            log: &rlog,
            sent: &[],
            lines: &[],
            cancelled: None,
            samples: &[
                sample(7.2, [0.40, 0.15, 0.80]),
                sample(8.0, [0.40, 0.15, 0.80]),
            ],
            rise: &rise(0.11, 0.0),
        };
        let m = measure(Kind::Resume, &limits, &tr);
        assert!(m.picks_after.is_empty());
        assert_eq!(m.replan_ms, Some(643));
        assert_eq!(m.model_s, Some(0.37));
        assert_eq!(judge(Kind::Resume, &limits, &m), (true, "ok".into()));
    }
    #[test]
    fn commands_are_split_by_the_lines_not_by_rounded_times() {
        // CI failure shape: "go on" is logged at 9.0, rounded up from 8.9996,
        // and the resumed job's first command reaches the recorder 0.1 ms
        // later at 8.9997. By time it fell inside the pause.
        let mut log = demo();
        for e in &mut log[8..] {
            e["t"] = json!(t(e) + 3.0);
        }
        log.insert(8, json!({"kind": "person", "t": 9.0, "text": "go on"}));
        let resumed = |t| Sent {
            t,
            what: "move_ee",
            arm: "left",
            pos: Some(APPLE_PREGRASP),
        };
        let limits = Limits::default();
        let still = [
            sample(7.2, [0.40, 0.15, 0.80]),
            sample(8.5, [0.40, 0.15, 0.80]),
        ];
        let rise = rise(0.11, 0.0);
        let resume = |sent: &[Sent], lines: &[usize]| {
            let tr = Trace {
                log: &log,
                sent,
                lines,
                cancelled: None,
                samples: &still,
                rise: &rise,
            };
            let m = measure(Kind::Resume, &limits, &tr);
            (m.sent_after, judge(Kind::Resume, &limits, &m))
        };
        assert_eq!(
            resume(&[resumed(8.9997)], &[0, 0]),
            (0, (true, "ok".into()))
        );
        // A command the feeder had seen before "go on" is still in the pause.
        let (n, (ok, why)) = resume(&[resumed(8.0), resumed(9.0)], &[0, 1]);
        assert!(n == 1 && !ok && why.contains("during the pause"), "{why}");
    }

    #[test]
    fn after_the_interrupt_commands_count_from_the_runtimes_first_cancel() {
        // The interrupt is said with one command sent and logged at 5.974.
        // Before the session takes the line in, the old plan sends its next
        // step to one of its own targets (5.9738); then the runtime cancels
        // (`cancelled` = 2) and anything sent from there on (5.9739) is a
        // command after the stop, whatever its time.
        let log = demo();
        let cmd = |t, pos| Sent {
            t,
            what: "move_ee",
            arm: "left",
            pos,
        };
        let sent = [
            cmd(4.5, Some(APPLE_PREGRASP)),
            cmd(5.9738, Some(APPLE_PREGRASP)),
            cmd(5.9739, None),
        ];
        let limits = Limits::default();
        let rise = rise(0.0, 0.0);
        let still = [
            sample(7.2, [0.40, 0.15, 0.80]),
            sample(8.0, [0.40, 0.15, 0.80]),
        ];
        let stop = |sent: &[Sent], cancelled| {
            let tr = Trace {
                log: &log,
                sent,
                lines: &[1],
                cancelled,
                samples: &still,
                rise: &rise,
            };
            let m = measure(Kind::Stop, &limits, &tr);
            (
                m.sent_after,
                m.stale_resends,
                judge(Kind::Stop, &limits, &m),
            )
        };
        assert_eq!(stop(&sent[..2], Some(2)), (0, Some(0), (true, "ok".into())));
        let (n, stale, (ok, why)) = stop(&sent, Some(2));
        assert!(n == 1 && stale == Some(0) && !ok && why.contains("after stop"));
        // Nothing cancelled: the runtime never stopped, count from the line.
        let (n, stale, (ok, _)) = stop(&sent[..2], None);
        assert!(n == 1 && stale == Some(1) && !ok);
    }
}

#[cfg(test)]
#[path = "metrics_late_start_tests.rs"]
mod late_start_tests;
