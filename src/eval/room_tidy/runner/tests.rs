use super::{eligible, pending_grant};
use crate::eval::ScriptedModel;
use serde_json::{Value, json};

fn reply(tool: &str) -> Value {
    json!({"kind":"model_reply","reply":ScriptedModel::default().tool_call(tool,json!({}))})
}

#[test]
fn read_tools_preserve_recovery_eligibility_but_motion_does_not() {
    let finish = json!({"kind":"finish","status":"partial","unresolved":["fault"],"lock":6});
    for tool in ["scene", "look", "probe_depth", "triangulate", "say", "hold"] {
        let mut events = vec![finish.clone(), reply(tool)];
        assert!(eligible(&events, 6), "read tool {tool}");
        assert!(!eligible(&events, 7), "old lock must stay ineligible");
        for motion in ["pick", "move_ee", "drive", "grip"] {
            events.push(reply(motion));
            assert!(!eligible(&events, 6), "replacement motion {motion}");
            events.pop();
        }
        events.push(json!({"kind":"start"}));
        assert!(!eligible(&events, 6));
    }
}

#[test]
fn read_tools_preserve_pending_grants_but_motion_does_not() {
    for tool in ["scene", "look", "probe_depth", "triangulate", "say", "hold"] {
        let mut events = vec![
            json!({"kind":"operator","lock":6}),
            reply(tool),
            reply("recover"),
        ];
        assert!(pending_grant(&events, 6), "read tool {tool}");
        assert!(!pending_grant(&events, 7), "grant belongs to one lock");
        for motion in ["pick", "move_ee", "drive", "grip"] {
            events.push(reply(motion));
            assert!(!pending_grant(&events, 6), "replacement motion {motion}");
            events.pop();
        }
        events.push(json!({"kind":"finish","status":"partial","lock":6}));
        assert!(!pending_grant(&events, 6));
    }
}
