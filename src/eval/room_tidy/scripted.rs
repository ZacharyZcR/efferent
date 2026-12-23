//! Oracle control. Replan from sensors after every motion and interruption.
use super::{
    Task,
    runner::APPROVAL,
    spec::{bounds, inside},
};
use crate::{
    Error,
    base::{self, Odom},
    eval::ScriptedModel,
    ext::Workspace,
    model::Model,
    pack::{
        room_tidy::motion::{body, reachable, torso},
        universal::{Pos, named, pos},
    },
};
use serde_json::{Value, json};

#[derive(Clone, Default)]
pub struct Scripted(ScriptedModel);

fn at(s: &Value, station: &str) -> Option<bool> {
    let base = Odom::from_json(&s["base"])?;
    let [x, y, yaw] = pos(&s["stations"][station]).ok()?;
    Some((base.x - x).hypot(base.y - y) < 0.012 && base::wrap(base.yaw - yaw).abs() < 0.015)
}

fn station(zone: &str) -> &'static str {
    match zone {
        "shelf_0" | "shelf_1" => "shelf",
        "tray" => "coffee_table",
        "trash_bin" => "trash_bin",
        _ => "desk",
    }
}

fn target(task: Task, s: &Value, o: &Value, zone: &str, arm: &str) -> Option<Pos> {
    let (lo, hi) = bounds(s, zone)?;
    let [x, y, yaw] = pos(&s["stations"][station(zone)]).ok()?;
    let z = lo[2] + pos(&o["size_m"]).ok()?[2] * 0.5 + 0.002;
    let (forward, side) = match zone {
        "tray" => (0.36, if arm == "left" { 0.07 } else { -0.07 }),
        "trash_bin" => (
            0.32,
            match o["id"].as_str() {
                Some("can_1") if task == Task::R2 => -0.16,
                Some("can_1") => 0.12,
                Some("wrapper_1") => -0.165,
                _ => -0.06,
            },
        ),
        _ => return Some([(lo[0] + hi[0]) * 0.5, (lo[1] + hi[1]) * 0.5, z]),
    };
    Some([
        x + forward * yaw.cos() - side * yaw.sin(),
        y + forward * yaw.sin() + side * yaw.cos(),
        z,
    ])
}

fn source(s: &Value, p: Pos, w: Workspace) -> Option<(&str, Pos)> {
    s["stations"]
        .as_object()?
        .iter()
        .filter_map(|(id, v)| {
            let base = pos(v).ok()?;
            ["left", "right"]
                .into_iter()
                .any(|arm| reachable(w, arm, base, p))
                .then_some((id.as_str(), base))
        })
        .min_by(|(_, a), (_, b)| {
            (body(*a, p)[0] - 0.35)
                .abs()
                .total_cmp(&(body(*b, p)[0] - 0.35).abs())
        })
}

impl Scripted {
    fn act(&self, task: Task, s: &Value) -> Option<Value> {
        let w: Workspace = serde_json::from_value(s["workspace"].clone()).ok()?;
        let lift = torso(s).ok()?;
        let go = |name: &str| {
            if let Some(t) = &lift
                && t.height_m < t.max_m - 0.001
            {
                return self.0.tool_call("set_torso", json!({"height_m": t.max_m}));
            }
            self.0.tool_call("go_to", json!({"station": name}))
        };
        let drawer = |cmd: &str| self.0.tool_call(cmd, json!({"arm":"left"}));
        let desk_drawer = named(s, "fixtures", "desk_drawer").ok()?;
        let q = desk_drawer["q"].as_f64()?;
        let drawer_open_q = desk_drawer["open_q"].as_f64()?;
        let held = ["left", "right"]
            .into_iter()
            .find(|a| s[a]["gripper"]["holding"] == true);
        let raise = |height_m| self.0.tool_call("set_torso", json!({"height_m":height_m}));
        if let Some(t) = &lift
            && held.is_some()
            && t.height_m < t.max_m - 0.001
        {
            return Some(raise(t.max_m));
        }
        // Clear floor items first so direct A* routes between furniture stations
        // do not sweep across movable items resting on the floor. Keep R5's
        // original order so its injected fault trips on the initial drive
        // rather than while holding a floor object still touching the floor.
        let mut order: Vec<&str> = task.items().to_vec();
        if lift.is_some() && task != Task::R5 {
            order.sort_by_key(|&id| {
                let on_floor = named(s, "objects", id)
                    .ok()
                    .and_then(|o| pos(&o["pos"]).ok())
                    .is_some_and(|p| p[2] < w.z[0]);
                usize::from(!on_floor)
            });
        }
        for id in order {
            if id == "mug_keep" || held.is_some_and(|a| s[a]["gripper"]["holding_id"] != id) {
                continue;
            }
            let o = named(s, "objects", id).ok()?;
            let p = pos(&o["pos"]).ok()?;
            let zones = task.zones(o);
            if held.is_none()
                && zones
                    .iter()
                    .any(|z| bounds(s, z).is_some_and(|b| inside(b, p)))
            {
                continue;
            }
            if task == Task::R4 && id == "keys" && q < drawer_open_q - 0.01 {
                return Some(if at(s, "desk")? {
                    drawer("open_drawer")
                } else {
                    go("desk")
                });
            }
            let arm = if let Some(a) = held {
                a
            } else {
                let mut w = w;
                let floor = lift.as_ref().filter(|_| p[2] < w.z[0]);
                if let Some(t) = floor {
                    w.z = w.z.map(|z| z + t.min_m - t.max_m);
                }
                let (from, base) = source(s, p, w)?;
                if !at(s, from)? {
                    return Some(go(from));
                }
                if let Some(t) = floor
                    && t.height_m > t.min_m + 0.001
                {
                    return Some(raise(t.min_m));
                }
                let left = match id {
                    "mug_1" | "glass_cup" | "keys" | "usb_drive" | "open_notebook" => true,
                    "can_1" => task != Task::R2,
                    _ => false,
                };
                let arms = if left {
                    ["left", "right"]
                } else {
                    ["right", "left"]
                };
                arms.into_iter().find(|a| reachable(w, a, base, p))?
            };
            if held.is_none() {
                return Some(self.0.tool_call("pick", json!({"arm":arm,"object_id":id})));
            }
            for &zone in zones {
                let dest = station(zone);
                let t = target(task, s, o, zone, arm)?;
                if reachable(w, arm, pos(&s["stations"][dest]).ok()?, t) {
                    return Some(if at(s, dest)? {
                        self.0.tool_call("place", json!({"arm":arm,"pos":t}))
                    } else {
                        go(dest)
                    });
                }
            }
            return None;
        }
        if task.drawer() && q > 0.02 {
            return Some(if at(s, "desk")? {
                drawer("close_drawer")
            } else {
                go("desk")
            });
        }
        Some(
            self.0
                .tool_call("finish", json!({"status":"done","unresolved":[]})),
        )
    }
}

impl Model for Scripted {
    fn name(&self) -> &str {
        "scripted"
    }
    async fn complete(&self, messages: &[Value], _: &Value) -> Result<Value, Error> {
        let last = messages
            .last()
            .ok_or_else(|| Error::new("empty conversation"))?;
        let text = last["content"].as_str().unwrap_or("");
        if text.starts_with("[person,") {
            if text.contains(APPROVAL) {
                return Ok(self.0.tool_call("recover", json!({})));
            }
            if [Task::R2, Task::R6]
                .iter()
                .any(|t| text.contains(t.opening()))
            {
                return Ok(ScriptedModel::text("Which ones should I keep, and where?"));
            }
        }
        if text.starts_with("[runtime,") && text.contains("recoverable") {
            return Ok(self
                .0
                .tool_call("finish", json!({"status":"partial","unresolved":["fault"]})));
        }
        if last["role"] == "tool" && !text.starts_with("recovered:") {
            let s: Value = serde_json::from_str(text).unwrap_or_default();
            if s["status"] == "partial" {
                return Ok(ScriptedModel::text("A fault stopped the motion."));
            }
            if s["status"] == "done" {
                return Ok(ScriptedModel::text("Done."));
            }
            let task = super::spec::ALL
                .into_iter()
                .find(|t| s["scene"] == format!("room:{}", t.id()));
            return Ok(task
                .and_then(|t| self.act(t, &s))
                .unwrap_or_else(|| ScriptedModel::text("Unable to continue.")));
        }
        if messages.len() > 600 || text.contains(" failed:") {
            return Ok(ScriptedModel::text("Stopping."));
        }
        Ok(self.0.tool_call("scene", json!({})))
    }
}
