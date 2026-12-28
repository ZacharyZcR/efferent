//! Structural admission checks for evidence whose judge inputs share a frame.
use crate::pack::universal::pos;
use serde_json::Value;

pub(super) fn validate(events: &[Value], summary: &Value, room: bool) -> Result<(), String> {
    let value = &summary["metadata"]["perturb"];
    let profile = value.get("profile").unwrap_or(value).as_str();
    match profile {
        Some("sim2real") => return Err(
            "unsupported sim2real evidence: audit estimate coordinates are not aligned with physics truth; no coordinate transform is inferred".into(),
        ),
        Some("nominal" | "mild" | "harsh") => {}
        None if !room => {}
        _ => return Err("unsupported or missing perturb profile for recorded evidence".into()),
    }
    if room {
        for event in events {
            if let Some(state) = event.get("state") {
                drawer(state)?;
            }
        }
    }
    Ok(())
}

fn drawer(state: &Value) -> Result<(), String> {
    let error =
        |field| format!("unsupported Room Tidy drawer evidence: invalid or missing {field}");
    let fixtures = state["fixtures"]
        .as_array()
        .ok_or_else(|| error("fixtures"))?;
    let drawers: Vec<_> = fixtures
        .iter()
        .filter(|f| f["id"] == "desk_drawer")
        .collect();
    let [drawer] = drawers.as_slice() else {
        return Err(error("unique desk_drawer"));
    };
    if drawer["kind"] != "drawer" || !matches!(drawer["axis"].as_str(), Some("x" | "y")) {
        return Err(error("kind or axis"));
    }
    let number = |key| {
        drawer[key]
            .as_f64()
            .filter(|x| x.is_finite())
            .ok_or_else(|| error(key))
    };
    number("q")?;
    let open = number("open_q")?;
    let closed = number("closed_q")?;
    if closed < 0. || open <= closed {
        return Err(error("open_q / closed_q ordering"));
    }
    let point = |key| pos(&drawer[key]).map_err(|_| error(key));
    point("handle_pos")?;
    let (lo, hi) = (point("lo")?, point("hi")?);
    if !(0..3).all(|axis| lo[axis] < hi[axis]) {
        return Err(error("lo / hi bounds"));
    }
    Ok(())
}
