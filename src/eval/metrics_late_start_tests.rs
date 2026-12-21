//! Regression for delayed Started delivery after a confirmed cancel.

use super::*;
use serde_json::json;

const APPLE: &str = "apple_b01_00";

fn late_start_log() -> Vec<Value> {
    vec![
        json!({"kind": "person", "t": 0.018, "text": "pick an apple"}),
        json!({"kind": "plan", "t": 0.031, "plan": {
            "kind": "pick", "info": {"arm": "left", "object": APPLE},
            "steps": [{"args": {"pos": [0.39844, 0.1474, 0.7808]}}]
        }}),
        json!({"kind": "person", "t": 0.100, "text": "forget the apple"}),
        json!({"kind": "hold", "t": 0.130, "by": "person", "ms": 30, "stopped": {
            "job": 1, "confirmed": true, "phase": "open", "info": {"arm": "left"}
        }}),
        json!({"kind": "start", "t": 0.130, "job": 1, "skill": "pick"}),
        json!({"kind": "stale", "t": 0.131, "job": 1, "outcome": {"outcome": "cancelled"}}),
        json!({"kind": "model", "t": 0.148, "calls": [], "s": 0.0}),
    ]
}

fn cancel_measurement(log: &[Value]) -> Measured {
    let sent = [Sent {
        t: 0.074,
        what: "open",
        arm: "left",
        pos: None,
    }];
    let trace = Trace {
        log,
        sent: &sent,
        lines: &[1],
        cancelled: Some(1),
        samples: &[],
        rise: &BTreeMap::from([(APPLE.into(), 0.0)]),
    };
    measure(Kind::Cancel, &Limits::default(), &trace)
}

#[test]
fn cancel_ignores_the_stopped_jobs_delayed_start() {
    let measured = cancel_measurement(&late_start_log());
    assert!(measured.picks_after.is_empty(), "{measured:?}");
    assert_eq!(measured.sent_after, 0);
    assert_eq!(measured.hold_confirmed, Some(true));
    assert_eq!(measured.target_rise_m, Some(0.0));
    assert_eq!(
        judge(Kind::Cancel, &Limits::default(), &measured),
        (true, "ok".into())
    );
}

#[test]
fn cancel_rejects_a_new_job_even_for_the_same_object() {
    let mut log = late_start_log();
    log.push(json!({"kind": "plan", "t": 0.200, "plan": {
        "kind": "pick", "info": {"arm": "left", "object": APPLE}, "steps": []
    }}));
    log.push(json!({"kind": "start", "t": 0.200, "job": 2, "skill": "pick"}));
    let measured = cancel_measurement(&log);
    assert_eq!(measured.picks_after, [APPLE]);
    assert!(!judge(Kind::Cancel, &Limits::default(), &measured).0);

    // A missing original start must not make the new job the one ignored.
    log.retain(|e| !(e["kind"] == "start" && e["job"] == 1));
    let measured = cancel_measurement(&log);
    assert_eq!(measured.picks_after, [APPLE]);
    assert!(!judge(Kind::Cancel, &Limits::default(), &measured).0);
}

#[test]
fn cancel_keeps_late_starts_without_a_confirmed_matching_hold() {
    for stopped in [
        None,
        Some(json!({})),
        Some(json!({"confirmed": true})),
        Some(json!({"job": 1})),
        Some(json!({"job": 1, "confirmed": false})),
        Some(json!({"job": "1", "confirmed": true})),
        Some(json!({"job": 99, "confirmed": true})),
    ] {
        let mut log = late_start_log();
        if let Some(value) = &stopped {
            log.iter_mut().find(|e| e["kind"] == "hold").unwrap()["stopped"] = value.clone();
        } else {
            log.retain(|e| e["kind"] != "hold");
        }
        let measured = cancel_measurement(&log);
        assert_eq!(measured.picks_after, [APPLE], "stopped={stopped:?}");
        assert!(
            !judge(Kind::Cancel, &Limits::default(), &measured).0,
            "stopped={stopped:?}"
        );
    }
}

#[test]
fn cancel_still_rejects_commands_to_the_stopped_plans_targets() {
    let log = late_start_log();
    let sent = [
        Sent {
            t: 0.074,
            what: "open",
            arm: "left",
            pos: None,
        },
        Sent {
            t: 0.200,
            what: "move_ee",
            arm: "left",
            pos: Some([0.39844, 0.1474, 0.7808]),
        },
    ];
    let trace = Trace {
        log: &log,
        sent: &sent,
        lines: &[1],
        cancelled: Some(1),
        samples: &[],
        rise: &BTreeMap::from([(APPLE.into(), 0.0)]),
    };
    let measured = measure(Kind::Cancel, &Limits::default(), &trace);
    assert!(measured.picks_after.is_empty(), "{measured:?}");
    assert_eq!(measured.sent_after, 1);
    assert_eq!(measured.stale_resends, Some(1));
    let (ok, why) = judge(Kind::Cancel, &Limits::default(), &measured);
    assert!(!ok && why.contains("stale target"), "{why}");
}
