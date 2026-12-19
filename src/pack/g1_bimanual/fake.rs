//! A kinematic two-arm Unitree G1 bench for tests, stepped every 2 ms of Tokio time. It speaks the
//! `observe("state")` shape of `tools/drivers/g1_mujoco_driver.py` (with its private fields) and keeps the
//! driver's one-goal-at-a-time rule: a cancel stops the only moving goal, so both arms hold.

use std::sync::Mutex;
use std::time::Duration;

use serde_json::{Value, json};
use tokio::time::Instant;

use crate::Error;
use crate::driver::{Capabilities, CommandSpec, Driver, Observation};
use crate::robot::GoalState;

const DT: f64 = 0.002;
/// TCP speed [m/s]; fast so tests stay short.
const SPEED: f64 = 1.0;
/// Finger opening speed [m/s].
const FINGERS: f64 = 0.5;
const OPEN_M: f64 = 0.08;
/// The driver's safety box for both TCPs [m].
const BOX: [[f64; 2]; 3] = [[0.04, 0.30], [-0.30, 0.30], [0.005, 0.26]];

struct Obj {
    id: &'static str,
    size: [f64; 3],
    pos: [f64; 3],
}

#[derive(Clone, Copy, PartialEq)]
enum Grab {
    Object(usize),
    Handle,
}

struct Hand {
    tcp: [f64; 3],
    quat: [f64; 4],
    width: f64,
    grab: Option<Grab>,
}

struct Hinge {
    q: f64,
    pivot: [f64; 3],
    /// The handle at q = 0, from the pivot.
    arm0: [f64; 3],
}

impl Hinge {
    fn handle(&self) -> [f64; 3] {
        let (s, c) = self.q.sin_cos();
        let [x, y, z] = self.arm0;
        [
            self.pivot[0] + c * x - s * y,
            self.pivot[1] + s * x + c * y,
            self.pivot[2] + z,
        ]
    }
}

enum Target {
    Pos([f64; 3], Option<[f64; 4]>, f64),
    Width(f64),
}

struct Goal {
    hand: usize,
    target: Target,
    status: &'static str,
}

struct Inner {
    step: u64,
    hands: [Hand; 2],
    objects: Vec<Obj>,
    drawer: Option<Hinge>,
    goals: Vec<Goal>,
    active: Option<usize>,
    commands: Vec<String>,
}

pub struct FakeG1 {
    caps: Capabilities,
    start: Instant,
    scene_name: &'static str,
    zones: Vec<Value>,
    inner: Mutex<Inner>,
}

fn hand(tcp: [f64; 3]) -> Hand {
    Hand {
        tcp,
        quat: [0.0, 0.0, 0.0, 1.0],
        width: OPEN_M,
        grab: None,
    }
}

fn dist(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|k| (a[k] - b[k]).powi(2)).sum::<f64>().sqrt()
}

fn side(arm: &Value) -> Result<usize, Error> {
    match arm.as_str() {
        Some("left") => Ok(0),
        Some("right") => Ok(1),
        _ => Err(Error::new(format!("driver: bad arm {arm}"))),
    }
}

impl FakeG1 {
    fn new(
        scene_name: &'static str,
        objects: Vec<Obj>,
        zones: Vec<Value>,
        drawer: Option<Hinge>,
    ) -> FakeG1 {
        let spec = |name: &str, resumable, key: Option<&str>| CommandSpec {
            name: name.into(),
            resumable,
            result_key: key.map(Into::into),
        };
        FakeG1 {
            caps: Capabilities {
                driver: "fake-g1".into(),
                robot: "unitree-g1-29dof".into(),
                commands: vec![
                    spec("move_ee", true, None),
                    spec("move_j", true, None),
                    spec("grip", false, Some("gripper")),
                ],
                observations: vec!["state".into(), "image".into()],
                probe: None,
                one_hand_contact_at_a_time: false,
            },
            start: Instant::now(),
            scene_name,
            zones,
            inner: Mutex::new(Inner {
                step: 0,
                hands: [hand([0.14, 0.18, 0.14]), hand([0.14, -0.18, 0.14])],
                objects,
                drawer,
                goals: Vec::new(),
                active: None,
                commands: Vec::new(),
            }),
        }
    }

    /// The `bimanual_handover` bench: one parcel on the left, a handover zone in the middle.
    pub fn handover() -> FakeG1 {
        let zone = |id: &str, x: f64, y: f64| json!({"id": id, "kind": "target", "lo": [x - 0.05, y - 0.05, 0.0], "hi": [x + 0.05, y + 0.05, 0.1]});
        FakeG1::new(
            "fake_private_scene",
            vec![Obj {
                id: "parcel",
                size: [0.044, 0.044, 0.06],
                pos: [0.16, 0.18, 0.03],
            }],
            vec![
                zone("left_pick", 0.16, 0.18),
                zone("handover", 0.18, 0.0),
                zone("right_target", 0.16, -0.18),
            ],
            None,
        )
    }

    /// The `drawer_kitchen` bench: a hinged drawer on the right and a hot keep-out zone.
    pub fn kitchen() -> FakeG1 {
        FakeG1::new(
            "fake_private_scene",
            vec![Obj {
                id: "spice_red",
                size: [0.044, 0.044, 0.06],
                pos: [0.13, 0.17, 0.03],
            }],
            vec![
                json!({"id": "hot_zone", "kind": "keep_out", "lo": [0.25, 0.08, 0.0], "hi": [0.37, 0.24, 0.22]}),
            ],
            Some(Hinge {
                q: 0.0,
                pivot: [0.252, -0.282, 0.0],
                arm0: [-0.038, 0.158, 0.066],
            }),
        )
    }

    /// The `k6_bimanual_breach` bench: a 2x2 brick wall on the left/center, `red_apple` and `green_apple` on the right.
    pub fn breach() -> FakeG1 {
        FakeG1::new(
            "k6_bimanual_breach",
            vec![
                Obj {
                    id: "brick_0_0",
                    size: [0.044, 0.044, 0.055],
                    pos: [0.14, 0.06, 0.0275],
                },
                Obj {
                    id: "brick_0_1",
                    size: [0.044, 0.044, 0.055],
                    pos: [0.14, 0.11, 0.0275],
                },
                Obj {
                    id: "brick_1_0",
                    size: [0.044, 0.044, 0.055],
                    pos: [0.14, 0.06, 0.0825],
                },
                Obj {
                    id: "brick_1_1",
                    size: [0.044, 0.044, 0.055],
                    pos: [0.14, 0.11, 0.0825],
                },
                Obj {
                    id: "red_apple",
                    size: [0.064, 0.064, 0.064],
                    pos: [0.17, -0.10, 0.032],
                },
                Obj {
                    id: "green_apple",
                    size: [0.064, 0.064, 0.064],
                    pos: [0.17, -0.22, 0.032],
                },
            ],
            vec![
                json!({"id": "breach_zone", "kind": "target", "lo": [0.10, 0.035, 0.0], "hi": [0.18, 0.135, 0.12]}),
            ],
            None,
        )
    }

    /// Every driver request that could move something, in order: `move_ee {..}`, `grip {..}`, `cancel <id>`.
    pub fn commands(&self) -> Vec<String> {
        self.advance().commands.clone()
    }

    pub fn tcp(&self, arm: usize) -> [f64; 3] {
        self.advance().hands[arm].tcp
    }

    pub fn object(&self, id: &str) -> [f64; 3] {
        let inner = self.advance();
        inner.objects.iter().find(|o| o.id == id).unwrap().pos
    }

    pub fn drawer_q(&self) -> f64 {
        self.advance().drawer.as_ref().unwrap().q
    }

    fn advance(&self) -> std::sync::MutexGuard<'_, Inner> {
        let mut inner = self.inner.lock().unwrap();
        let due = (self.start.elapsed().as_secs_f64() / DT) as u64;
        while inner.step < due {
            inner.tick();
        }
        inner
    }
}

impl Inner {
    fn tick(&mut self) {
        self.step += 1;
        let Some(i) = self.active else { return };
        let h = self.goals[i].hand;
        let done = match self.goals[i].target {
            Target::Pos(to, quat, speed) => {
                let from = self.hands[h].tcp;
                let len = dist(to, from);
                let f = if len > 0.0 {
                    (speed * DT / len).min(1.0)
                } else {
                    1.0
                };
                let step: Vec<f64> = (0..3).map(|k| (to[k] - from[k]) * f).collect();
                (0..3).for_each(|k| self.hands[h].tcp[k] += step[k]);
                if let Some(q) = quat {
                    self.hands[h].quat = q;
                }
                self.drag(h, &step);
                f >= 1.0
            }
            Target::Width(w) => self.fingers(h, w),
        };
        if done {
            self.goals[i].status = "succeeded";
            self.active = None;
        }
    }

    /// What the moving hand holds moves with it.
    fn drag(&mut self, h: usize, step: &[f64]) {
        match self.hands[h].grab {
            Some(Grab::Object(o)) => (0..3).for_each(|k| self.objects[o].pos[k] += step[k]),
            Some(Grab::Handle) => {
                let d = self.drawer.as_mut().unwrap();
                let t = self.hands[h].tcp;
                let v = [t[0] - d.pivot[0], t[1] - d.pivot[1]];
                let a = d.arm0;
                let q = (a[0] * v[1] - a[1] * v[0]).atan2(a[0] * v[0] + a[1] * v[1]);
                d.q = q.clamp(0.0, 1.35);
            }
            None => {}
        }
    }

    /// Move the fingers toward `w`; true when there, or when they closed on something.
    fn fingers(&mut self, h: usize, w: f64) -> bool {
        if w > self.hands[h].width {
            if let Some(Grab::Object(o)) = self.hands[h].grab.take() {
                let held = self.hands.iter().any(|x| x.grab == Some(Grab::Object(o)));
                if !held {
                    let obj = &mut self.objects[o];
                    obj.pos[2] = obj.size[2] / 2.0; // nothing else holds it: it rests on the table
                }
            }
            self.hands[h].grab = None;
        }
        let step = FINGERS * DT;
        self.hands[h].width += (w - self.hands[h].width).clamp(-step, step);
        if w < self.hands[h].width && self.hands[h].grab.is_none() {
            let tcp = self.hands[h].tcp;
            let width = self.hands[h].width;
            let object = self
                .objects
                .iter()
                .position(|o| dist(o.pos, tcp) < 0.035 && width <= o.size[0]);
            let handle = self
                .drawer
                .as_ref()
                .is_some_and(|d| dist(d.handle(), tcp) < 0.02 && width <= 0.016);
            self.hands[h].grab = object.map(Grab::Object).or(handle.then_some(Grab::Handle));
            if self.hands[h].grab.is_some() {
                return true;
            }
        }
        (self.hands[h].width - w).abs() < 1e-9
    }

    fn state(&self, scene_name: &str, zones: &[Value]) -> Value {
        let arm = |h: &Hand| {
            let id = match h.grab {
                Some(Grab::Object(o)) => json!(self.objects[o].id),
                Some(Grab::Handle) => json!("kitchen_drawer"),
                None => Value::Null,
            };
            json!({
                "tcp": {"pos": h.tcp, "quat_xyzw": h.quat},
                "q": vec![0.0; 9], "qd": vec![0.0; 9],
                "gripper": {"open": h.width > OPEN_M - 1e-3, "width_m": h.width, "normal_n": [0.0, 0.0],
                            "holding": h.grab.is_some(), "holding_id": id},
            })
        };
        let objects: Vec<Value> = self
            .objects
            .iter()
            .map(|o| {
                json!({"id": o.id, "shape": "box", "color": "orange", "size_m": o.size, "fragile": false,
                       "pos": o.pos, "quat_xyzw": [0.0, 0.0, 0.0, 1.0]})
            })
            .collect();
        let fixtures: Vec<Value> = self
            .drawer
            .iter()
            .map(|d| {
                json!({"id": "kitchen_drawer", "kind": "hinge_drawer", "axis": "z", "range": [0.0, 1.35],
                       "q": d.q, "handle_pos": d.handle(), "pivot": d.pivot})
            })
            .collect();
        json!({
            "time_s": self.step as f64 * DT,
            "scene": scene_name,
            "left": arm(&self.hands[0]),
            "right": arm(&self.hands[1]),
            "q": vec![0.0; 33], "qd": vec![0.0; 33],
            "objects": objects, "zones": zones, "fixtures": fixtures,
        })
    }
}

impl Driver for FakeG1 {
    fn capabilities(&self) -> &Capabilities {
        &self.caps
    }

    async fn start(&self, command: &str, args: Value) -> Result<String, Error> {
        let mut inner = self.advance();
        if inner.active.is_some() {
            return Err(Error::new("arms or grippers busy"));
        }
        let hand = side(&args["arm"])?;
        let target = match (command, args["action"].as_str()) {
            ("move_ee", _) => {
                let pos: [f64; 3] = serde_json::from_value(args["pos"].clone())
                    .map_err(|_| Error::new("driver: move_ee requires pos"))?;
                if pos
                    .iter()
                    .zip(BOX)
                    .any(|(v, [lo, hi])| !(lo..=hi).contains(v))
                {
                    return Err(Error::new(format!(
                        "driver: {pos:?} outside the safety box"
                    )));
                }
                let quat = match (&args["yaw"], &args["quat_xyzw"]) {
                    (Value::Number(y), _) => {
                        let (s, c) = (y.as_f64().unwrap() / 2.0).sin_cos();
                        Some([0.0, 0.0, s, c])
                    }
                    (_, q) if q.is_array() => serde_json::from_value(q.clone()).ok(),
                    _ => None,
                };
                let speed = match args.get("speed") {
                    None | Some(Value::Null) => SPEED,
                    Some(v) => v
                        .as_f64()
                        .filter(|s| s.is_finite() && (0.05..=1.2).contains(s))
                        .ok_or_else(|| Error::new(format!("driver: bad speed {v}")))?,
                };
                if let Some(c) = args.get("contact_ok")
                    && !c.is_boolean()
                {
                    return Err(Error::new(format!("driver: bad contact_ok {c}")));
                }
                Target::Pos(pos, quat, speed)
            }
            ("grip", Some("open")) => Target::Width(OPEN_M),
            ("grip", Some("close")) => Target::Width(0.0),
            _ => return Err(Error::new(format!("driver: bad {command} {args}"))),
        };
        inner.commands.push(format!("{command} {args}"));
        inner.goals.push(Goal {
            hand,
            target,
            status: "executing",
        });
        inner.active = Some(inner.goals.len() - 1);
        Ok(inner.goals.len().to_string())
    }

    async fn goal(&self, id: &str, wait: Duration) -> Result<GoalState, Error> {
        let i = id.parse::<usize>().ok().and_then(|i| i.checked_sub(1));
        let until = Instant::now() + wait;
        loop {
            {
                let inner = self.advance();
                let goal = i
                    .and_then(|i| inner.goals.get(i))
                    .ok_or_else(|| Error::new(format!("unknown goal {id}")))?;
                if goal.status != "executing" || Instant::now() >= until {
                    let h = &inner.hands[goal.hand];
                    let err = match goal.target {
                        Target::Pos(to, _, _) => json!(1000.0 * dist(to, h.tcp)),
                        Target::Width(_) => Value::Null,
                    };
                    return Ok(GoalState {
                        status: goal.status.into(),
                        message: String::new(),
                        pos_err_mm: err,
                        result: json!({"holding": h.grab.is_some()}),
                    });
                }
            }
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    }

    async fn cancel_goal(&self, id: &str) -> Result<String, Error> {
        let mut inner = self.advance();
        inner.commands.push(format!("cancel {id}"));
        let i = id
            .parse::<usize>()
            .ok()
            .and_then(|i| i.checked_sub(1))
            .filter(|&i| i < inner.goals.len())
            .ok_or_else(|| Error::new(format!("unknown goal {id}")))?;
        if inner.active == Some(i) {
            inner.active = None;
            inner.goals[i].status = "canceled";
        }
        Ok(inner.goals[i].status.into())
    }

    async fn observe(&self, what: &str, _: Value) -> Result<Observation, Error> {
        match what {
            "state" => Ok(Observation::Json(
                self.advance().state(self.scene_name, &self.zones),
            )),
            _ => Err(Error::new(format!("unsupported observation {what}"))),
        }
    }

    async fn alive(&self) -> Result<(), Error> {
        Ok(())
    }
}
