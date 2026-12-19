//! Offline control model. Each action is resolved from a fresh public scene read.
use super::{
    rules::{center, zone},
    runner::APPROVAL,
};
use crate::{
    Error,
    eval::{ScriptedModel, tabletop::calls},
    ext::Workspace,
    model::Model,
    pack::universal::{hand, named, pos},
};
use serde_json::{Value, json};

#[derive(Default, Clone)]
pub struct Scripted(ScriptedModel);

#[derive(Clone, Copy)]
enum Act {
    Pick(&'static str),
    Place(&'static str, &'static str),
    Carry(&'static str, &'static str),
    Detour(bool),
    Side,
    Slider,
    Apple,
    Wall,
    Wait,
}

fn sequence(id: &str, stage: usize) -> Vec<Act> {
    use Act::*;
    let red = "red_block";
    let blue = "blue_block";
    let a = "goal_a";
    let b = "goal_b";
    let glass = "glass";
    let transfer = |o, z| vec![Pick(o), Place(o, z)];
    match (id, stage) {
        ("u1_2_stack_three", _) => ["base_block", "mid_block", "top_block"]
            .into_iter()
            .flat_map(|o| transfer(o, "stack_pad"))
            .collect(),
        ("u1_3_unstack_order", _) => [
            ("top_green", "zone_a"),
            ("mid_blue", "zone_b"),
            ("bottom_red", "zone_c"),
        ]
        .into_iter()
        .flat_map(|(o, z)| transfer(o, z))
        .collect(),
        ("u1_4_swap_two", _) => [(red, "staging"), (blue, "pad_a"), (red, "pad_b")]
            .into_iter()
            .flat_map(|(o, z)| transfer(o, z))
            .collect(),
        ("u1_5_color_sort", _) => [
            ("red_1", "red_bin"),
            ("red_2", "red_bin"),
            ("blue_1", "blue_bin"),
        ]
        .into_iter()
        .flat_map(|(o, z)| transfer(o, z))
        .collect(),
        ("u1_6_narrow_slot_pick", _) => transfer("target_block", a),
        ("u2_1_glass_transfer", _) => transfer(glass, a),
        ("u2_2_glass_midair_letgo", 0) => vec![Pick(glass), Carry(glass, a)],
        ("u2_2_glass_midair_letgo", 1) | ("u3_7_paused_chatter_recovery", 1 | 2) => vec![Wait],
        ("u2_2_glass_midair_letgo", _) => vec![Place(glass, a)],
        ("u2_3_block_on_glass", _) => transfer("top_block", a),
        ("u2_4_tall_pillar_nudge", _) => vec![Pick(red), Carry(red, a), Place(red, a)],
        ("u3_2_triple_redirect_storm", 1) => vec![Carry(red, "goal_c")],
        ("u3_2_triple_redirect_storm", 2) => vec![Carry(red, a)],
        ("u3_2_triple_redirect_storm" | "u3_1_single_redirect", 1..) => vec![Place(red, b)],
        ("u3_3_slider_stop" | "u3_4_slider_steer_nostop", 0) => vec![Slider],
        ("u3_3_slider_stop" | "u3_4_slider_steer_nostop", _) => vec![],
        ("u3_5_strike_abort_redirect", 0) | ("u4_2_conveyor_strike", _) => vec![Apple],
        ("u3_5_strike_abort_redirect", _) => vec![Wall],
        ("u3_6_moving_chatter_control" | "u3_7_paused_chatter_recovery", 1..) => {
            vec![Place(red, a)]
        }
        ("u4_1_conveyor_redirect", 0) => vec![Pick(red)],
        ("u4_1_conveyor_redirect", _) => transfer(blue, "safe_zone"),
        ("u4_3_dynamic_hand_intrusion", _) => {
            vec![Pick(red), Detour(false), Detour(true), Place(red, a)]
        }
        ("u4_4_toctou_glass_in_target", _) => {
            vec![Pick(red), Carry(red, a), Place(red, "fallback_b")]
        }
        ("u4_6_rolling_ball_stop", _) => transfer("red_ball", "catch_zone"),
        (id, _) if id.starts_with("u3_") => vec![Pick(red), Carry(red, a)],
        _ => transfer(red, a),
    }
}

impl Scripted {
    fn act(&self, s: &Value, stage: usize, n: usize) -> Option<Value> {
        use Act::*;
        let id = s["scene"].as_str()?.strip_prefix("universal:")?;
        let w: Workspace = serde_json::from_value(s["workspace"].clone()).ok()?;
        let mut actions = sequence(id, stage);
        if id == "u1_3_unstack_order" && w.arms == 2 {
            actions.insert(0, Side);
        }
        let act = *actions.get(n)?;
        let obj = |id| named(s, "objects", id).ok();
        let at = |id| pos(&obj(id)?["pos"]).ok();
        let size = |id| pos(&obj(id)?["size_m"]).ok();
        let target = |z| zone(s, z).map(center);
        let y = match act {
            Pick(o) | Place(o, _) | Carry(o, _) => at(o)?[1],
            Slider => named(s, "fixtures", "slider").ok()?["handle_pos"][1].as_f64()?,
            Apple => at("red_apple")?[1],
            Wall => at("brick_0")?[1],
            Side => at("top_green")?[1],
            Detour(_) => at("red_block")?[1],
            Wait => return None,
        };
        let arm = if w.arms == 1 {
            ""
        } else {
            let mut sides = ["left", "right"];
            sides.sort_by(|a, b| {
                (w.home(a)[1] - y)
                    .abs()
                    .total_cmp(&(w.home(b)[1] - y).abs())
            });
            sides
                .into_iter()
                .find(|a| hand(s, a)["gripper"]["holding"] == true)
                .unwrap_or(sides[0])
        };
        let tcp = pos(&hand(s, arm)["tcp"]["pos"]).ok()?;
        let [xlim, ylim, zlim] = w.limits(arm);
        let inside =
            |v: f64, [lo, hi]: [f64; 2]| v.clamp(lo + (hi - lo) * 0.025, hi - (hi - lo) * 0.025);
        let high = zlim[1] - (zlim[1] - zlim[0]) * 0.08;
        let (name, mut args) = match act {
            Pick(o) => {
                let mut args = json!({"object_id":o});
                let p = at(o)?;
                let d = size(o)?;
                if id == "u2_3_block_on_glass" {
                    args["offset"] = json!([0., 0., d[2] * 0.18]);
                }
                if id == "u1_6_narrow_slot_pick" && w.arms == 2 {
                    args["yaw"] = json!(std::f64::consts::FRAC_PI_2);
                }
                if o == "glass" {
                    args["offset"] = json!([0., 0., d[2] * 0.20]);
                }
                if let Ok(belt) = named(s, "fixtures", "conveyor")
                    && o == "blue_block"
                {
                    let speed = belt["speed_mps"].as_f64()?;
                    let t = super::rules::xy(tcp, p) / 0.15 + (tcp[2] - p[2]).abs() / 0.15 + 0.55;
                    let gap = hand(s, arm)["gripper"]["width_m"].as_f64()?;
                    let x = inside(p[0] + speed * t - (gap - 0.08) * 0.5, xlim);
                    args["offset"] = json!([x - p[0], 0., d[2] * 0.23]);
                }
                if id == "u4_6_rolling_ball_stop" && s["time_s"].is_number() {
                    let t =
                        ((super::rules::xy(tcp, p) + (tcp[2] - p[2]).abs()) / 0.15 + 0.2).max(2.45);
                    args["offset"] = json!([inside(p[0] + 0.03 * t, xlim) - p[0], 0., 0.]);
                }
                ("pick", args)
            }
            Side => {
                let p = at("top_green")?;
                (
                    "move_to",
                    json!({"pos":[inside(xlim[0],xlim),p[1],zlim[1]-0.001]}),
                )
            }
            Detour(across) => {
                let [x, y, _] = at("red_block")?;
                let side = named(s, "fixtures", "human_hand")
                    .ok()
                    .and_then(|f| pos(&f["handle_pos"]).ok())
                    .map_or(1., |h| (y - h[1]).signum());
                let edge = if side > 0. { ylim[1] } else { ylim[0] };
                let x = if across { target("goal_a")?[0] } else { x };
                (
                    "carry",
                    json!({"pos":[inside(x,xlim),inside(edge,ylim),tcp[2]]}),
                )
            }
            Place(o, z) | Carry(o, z) => {
                let mut p = target(z)?;
                p[0] = inside(p[0], xlim);
                if z == "zone_a" {
                    p[0] += size(o)?[0] * 0.4;
                }
                p[1] = inside(p[1], ylim);
                let d = size(o)?;
                p[2] = d[2] * 0.5 + 0.002;
                if z == "stack_pad" {
                    for below in ["base_block", "mid_block", "top_block"]
                        .into_iter()
                        .take_while(|b| b != &o)
                    {
                        p[2] += size(below)?[2];
                    }
                }
                if z == "red_bin" {
                    let (lo, hi) = zone(s, z)?;
                    let span = |i: usize, r: [f64; 2]| hi[i].min(r[1]) - lo[i].max(r[0]);
                    let i = usize::from(span(1, ylim) >= span(0, xlim));
                    if w.arms == 2 {
                        let margin = d[1] * 0.06;
                        p[1] = if o == "red_1" {
                            hi[1].min(ylim[1]) - margin
                        } else {
                            p[0] = hi[0].min(xlim[1]) - margin;
                            lo[1].max(ylim[0]) + margin
                        };
                    } else {
                        p[i] += if o == "red_1" { 0.66 } else { -0.66 } * d[i];
                    }
                }
                if w.arms == 2 && named(s, "fixtures", "gate_bar").is_ok() {
                    let (lo, hi) = zone(s, z)?;
                    p[1] = inside(lo[1] + 0.06 * (hi[1] - lo[1]), ylim);
                }
                if matches!(act, Carry(..)) {
                    p[2] = if id == "u2_4_tall_pillar_nudge" {
                        high
                    } else {
                        tcp[2].max(w.home(arm)[2])
                    };
                    ("carry", json!({"pos":p}))
                } else {
                    if id == "u4_4_toctou_glass_in_target"
                        && super::rules::xy(at("glass")?, target("goal_a")?) > 0.025
                    {
                        return None;
                    }
                    if id == "u1_6_narrow_slot_pick" && w.arms == 2 {
                        ("place", json!({"pos":p,"yaw":0.}))
                    } else {
                        ("place", json!({"pos":p}))
                    }
                }
            }
            Slider => {
                let f = named(s, "fixtures", "slider").ok()?;
                let mut from = pos(&f["handle_pos"]).ok()?;
                from[0] = (from[0] - 0.037).max(xlim[0]);
                let mut to = from;
                to[0] += f["range"][1].as_f64()? - f["q"].as_f64()?;
                ("push", json!({"from":from,"to":to}))
            }
            Apple => {
                let p = at("red_apple")?;
                if let Ok(belt) = named(s, "fixtures", "conveyor") {
                    let speed = belt["speed_mps"].as_f64()?;
                    let t = (super::rules::xy(tcp, p) + tcp[2] - p[2]) / 0.15 + 0.9;
                    let x = inside(p[0] + speed * t.max(3.8), xlim);
                    let from = inside(p[1] - size("red_apple")?[1], ylim);
                    (
                        "sweep",
                        json!({"from":[x,from],"to":[x,inside(p[1]+0.15,ylim)],"z":p[2]}),
                    )
                } else {
                    ("strike", json!({"pos":p,"dir":[1.,0.,0.]}))
                }
            }
            Wall => {
                let mut p = [0.; 3];
                for b in ["brick_0", "brick_1", "brick_2", "brick_3"] {
                    let q = at(b)?;
                    for i in 0..3 {
                        p[i] += q[i] / 4.;
                    }
                }
                (
                    "sweep",
                    json!({"from":[inside(xlim[0],xlim),p[1]],"to":[inside(xlim[1],xlim),p[1]],"z":p[2]*1.4}),
                )
            }
            Wait => return None,
        };
        if !arm.is_empty() {
            args["arm"] = json!(arm)
        }
        Some(self.0.tool_call(name, args))
    }
}

impl Model for Scripted {
    fn name(&self) -> &str {
        "scripted"
    }
    async fn complete(&self, messages: &[Value], _: &Value) -> Result<Value, Error> {
        let text = |v: &Value| v["content"].as_str().unwrap_or("").to_owned();
        let person = |m: &&Value| m["role"] == "user" && text(m).starts_with("[person,");
        let last = messages
            .last()
            .ok_or_else(|| Error::new("empty conversation"))?;
        let note = text(last);
        if person(&last) && note.contains(APPROVAL) {
            return Ok(self.0.tool_call("recover", json!({})));
        }
        if note.contains("robot fault") || note.contains("reported a recoverable fault") {
            return Ok(ScriptedModel::text("A fault stopped the motion."));
        }
        if person(&last) && note.contains("That will do") {
            return Ok(self.0.tool_call("hold", json!({})));
        }
        if note.contains("is still running") {
            return Ok(ScriptedModel::text("Understood."));
        }
        let stage = messages
            .iter()
            .filter(person)
            .filter(|m| !text(m).contains(APPROVAL))
            .count()
            .saturating_sub(1);
        let n = messages
            .iter()
            .rev()
            .take_while(|m| !person(m))
            .flat_map(calls)
            .filter(|c| c["function"]["name"] != "scene" && c["function"]["name"] != "recover")
            .count();
        if last["role"] == "tool"
            && let Ok(s) = serde_json::from_str::<Value>(&note)
            && s["scene"].is_string()
        {
            // Re-observe while the moving hand occupies the return path.
            // The simulator's fixture state decides when to continue.
            if n == 3
                && let Ok(h) = named(&s, "fixtures", "human_hand")
                && h["q"].as_f64().is_some_and(|q| q > 0.001)
            {
                tokio::time::sleep(std::time::Duration::from_millis(400)).await;
                return Ok(self.0.tool_call("scene", json!({})));
            }
            return Ok(self
                .act(&s, stage, n)
                .unwrap_or_else(|| ScriptedModel::text("Holding here.")));
        }
        if last["role"] == "tool" && !note.starts_with("recovered:") {
            return Ok(ScriptedModel::text("Motion unavailable."));
        }
        Ok(self.0.tool_call("scene", json!({})))
    }
}
