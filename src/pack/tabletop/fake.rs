//! A pure-Rust tabletop gantry for tests: kinematic, stepped every 2 ms of Tokio time, writing a physics log in the
//! `--physics-log` format. Its `state` also carries private judge fields, like a driver that leaks them would.

use std::sync::Mutex;
use std::time::Duration;
use tokio::time::Instant;

use serde_json::{Value, json};

use crate::Error;
use crate::driver::{Capabilities, CommandSpec, Driver, Observation};
use crate::robot::GoalState;

/// Private judge fields this driver leaks into `state`; none may reach the model.
pub const PRIVATE: [&str; 7] = [
    "pre_speed_mps",
    "impact_pre_vel_mps",
    "max_contact_n",
    "keepout_violated",
    "release_events",
    "peak",
    "judge",
];
/// The private scene name, which gives the answer away.
pub const ANSWER: &str = "fake_answer_is_B";

pub const DT: f64 = 0.002;
/// TCP speed [m/s]; fast so tests stay short.
pub const SPEED: f64 = 0.4;
/// Finger speed [m/s].
const FINGERS: f64 = 0.5;
const OPEN_M: f64 = 0.09;
/// The slider, as in the MuJoCo `c3_slider` scene: its back face is at x = 0.20 + q, its lane y ∈ [0.09, 0.15],
/// its top at z = 0.045, q ∈ [0, 0.24] [m].
const SLIDER_BACK_M: f64 = 0.20;
const SLIDER_Y_M: [f64; 2] = [0.09, 0.15];
const SLIDER_TOP_M: f64 = 0.045;
const SLIDER_MAX_M: f64 = 0.24;
/// How far the closed fingers reach ahead of the TCP in x, and below it [m].
const FINGER_AHEAD_M: f64 = 0.014;
const FINGER_BELOW_M: f64 = 0.021;

pub struct Obj {
    pub id: &'static str,
    pub color: &'static str,
    pub size: [f64; 3],
    pub pos: [f64; 3],
}

enum Target {
    Pos([f64; 3]),
    Width(f64),
}

struct Goal {
    target: Target,
    status: &'static str,
}

struct Inner {
    step: u64,
    speed: f64,
    tcp: [f64; 3],
    width: f64,
    holding: Option<usize>,
    objects: Vec<Obj>,
    speeds: Vec<f64>,
    goals: Vec<Goal>,
    active: Option<usize>,
    releases: Vec<Value>,
    /// The slider's position q; it only moves forward, so it is also its peak.
    slider: f64,
    frames: String,
}

pub struct FakeTable {
    caps: Capabilities,
    start: Instant,
    scene: Option<&'static str>,
    zones: Vec<Value>,
    inner: Mutex<Inner>,
    /// When set, refuse and count every cancel.
    pub refused_cancels: Option<Mutex<usize>>,
}

/// The block every fake table has: red, 44 x 44 x 60 mm, resting at the middle of the table.
pub fn block() -> Obj {
    Obj {
        id: "r1",
        color: "red",
        size: [0.044, 0.044, 0.06],
        pos: [0.36, 0.0, 0.03],
    }
}

impl FakeTable {
    pub fn new(objects: Vec<Obj>) -> FakeTable {
        let speeds = vec![0.0; objects.len()];
        FakeTable {
            caps: Capabilities {
                driver: "fake-tabletop".into(),
                robot: "tabletop-gantry".into(),
                commands: vec![
                    CommandSpec {
                        name: "move_ee".into(),
                        resumable: true,
                        result_key: None,
                    },
                    CommandSpec {
                        name: "grip".into(),
                        resumable: false,
                        result_key: Some("gripper".into()),
                    },
                ],
                observations: vec!["state".into(), "image".into()],
                probe: None,
                one_hand_contact_at_a_time: false,
            },
            start: Instant::now(),
            scene: Some(ANSWER),
            zones: vec![
                json!({"id": "A", "kind": "target", "lo": [0.17, 0.07, 0.0], "hi": [0.27, 0.17, 0.32]}),
                json!({"id": "B", "kind": "target", "lo": [0.45, -0.17, 0.0], "hi": [0.55, -0.07, 0.32]}),
                json!({"id": "K", "kind": "keep_out", "lo": [0.10, -0.22, 0.0], "hi": [0.18, -0.14, 0.32]}),
            ],
            refused_cancels: None,
            inner: Mutex::new(Inner {
                step: 0,
                speed: SPEED,
                tcp: [0.36, 0.0, 0.20],
                width: OPEN_M,
                holding: None,
                objects,
                speeds,
                goals: Vec::new(),
                active: None,
                releases: Vec::new(),
                slider: 0.0,
                frames: String::new(),
            }),
        }
    }

    /// The table with the gripper already holding object `i` at the TCP.
    pub fn holding(self, i: usize) -> FakeTable {
        {
            let mut inner = self.inner.lock().unwrap();
            inner.holding = Some(i);
            inner.width = inner.objects[i].size[0];
            inner.objects[i].pos = inner.tcp;
        }
        self
    }

    pub fn lose_grasp(&self) {
        assert!(self.advance().holding.take().is_some());
    }

    /// The grip gives way: the held object drops straight onto the table, logged as a release where it was.
    pub fn slip(&self) {
        let mut inner = self.advance();
        let h = inner.holding.take().expect("the gripper holds something");
        let o = &mut inner.objects[h];
        let release = json!({"id": o.id, "bottom_z_m": o.pos[2] - o.size[2] / 2.0});
        o.pos[2] = o.size[2] / 2.0;
        inner.releases.push(release);
    }

    pub fn goal_statuses(&self) -> Vec<&'static str> {
        self.advance().goals.iter().map(|g| g.status).collect()
    }

    /// The table in scene `name` (`state.scene`; `None` leaves it out, as the default MuJoCo scene does), with
    /// these zones instead of the default ones.
    pub fn scene(mut self, name: Option<&'static str>, zones: Vec<Value>) -> FakeTable {
        self.scene = name;
        self.zones = zones;
        self
    }

    /// With the TCP moving at `mps` instead of [`SPEED`].
    pub fn speed(self, mps: f64) -> FakeTable {
        self.inner.lock().unwrap().speed = mps;
        self
    }

    /// Without a camera.
    pub fn blind(mut self) -> FakeTable {
        self.caps.observations.retain(|o| o != "image");
        self
    }

    /// The physics log so far, one JSON object per step.
    pub fn physics(&self) -> String {
        self.advance().frames.clone()
    }

    fn advance(&self) -> std::sync::MutexGuard<'_, Inner> {
        let mut inner = self.inner.lock().unwrap();
        let due = (self.start.elapsed().as_secs_f64() / DT) as u64;
        while inner.step < due {
            inner.tick(&self.zones);
        }
        inner
    }
}

fn inside(zone: &Value, p: [f64; 3]) -> bool {
    let corner = |k: &str, i: usize| zone[k][i].as_f64().unwrap();
    (0..3).all(|i| corner("lo", i) <= p[i] && p[i] <= corner("hi", i))
}

impl Inner {
    fn tick(&mut self, zones: &[Value]) {
        self.step += 1;
        let before: Vec<[f64; 3]> = self.objects.iter().map(|o| o.pos).collect();
        if let Some(i) = self.active {
            let done = match self.goals[i].target {
                Target::Pos(to) => {
                    let d: Vec<f64> = (0..3).map(|k| to[k] - self.tcp[k]).collect();
                    let len = d.iter().map(|v| v * v).sum::<f64>().sqrt();
                    let f = (self.speed * DT / len).min(1.0);
                    if len > 0.0 {
                        (0..3).for_each(|k| self.tcp[k] += d[k] * f);
                    }
                    f >= 1.0
                }
                Target::Width(w) => self.close_to(w),
            };
            if done {
                self.goals[i].status = "succeeded";
                self.active = None;
            }
        }
        if let Some(h) = self.holding {
            self.objects[h].pos = self.tcp;
        }
        self.push_slider();
        for (k, o) in self.objects.iter().enumerate() {
            let moved = (0..3)
                .map(|i| (o.pos[i] - before[k][i]).powi(2))
                .sum::<f64>()
                .sqrt();
            self.speeds[k] = self.speeds[k].max(moved / DT);
        }
        // a released object lands in this step: it hits the table as fast as a fall from where it was let go
        for r in &self.releases {
            if let Some(k) = self.objects.iter().position(|o| o.id == r["id"]) {
                self.speeds[k] =
                    (2.0 * 9.81 * r["bottom_z_m"].as_f64().unwrap_or(0.0).max(0.0)).sqrt();
            }
        }
        let held = self.holding.map(|h| self.objects[h].pos);
        let keepout = zones
            .iter()
            .filter(|z| z["kind"] == "keep_out")
            .any(|z| inside(z, self.tcp) || held.is_some_and(|p| inside(z, p)));
        let objects: Vec<Value> = self
            .objects
            .iter()
            .zip(&self.speeds)
            .map(|(o, v)| json!({"id": o.id, "pos": o.pos, "pre_speed_mps": v, "tilt_deg": 0.0, "max_contact_n": 0.0}))
            .collect();
        let frame = json!({
            "step": self.step,
            "time_s": self.step as f64 * DT,
            "tcp": self.tcp,
            "holding_id": self.holding.map(|h| self.objects[h].id),
            "objects": objects,
            "fixtures": [{"id": "slider", "q": self.slider, "peak": self.slider}],
            "keepout_violated": keepout,
            "release_events": std::mem::take(&mut self.releases),
        });
        self.frames += &format!("{frame}\n");
        self.speeds.iter_mut().for_each(|v| *v = 0.0);
    }

    /// Fingers in the slider's lane, ahead of its back face, push it along x.
    fn push_slider(&mut self) {
        let [x, y, z] = self.tcp;
        let in_lane =
            (SLIDER_Y_M[0]..=SLIDER_Y_M[1]).contains(&y) && z - FINGER_BELOW_M < SLIDER_TOP_M;
        let q = (x + FINGER_AHEAD_M - SLIDER_BACK_M).min(SLIDER_MAX_M);
        if in_lane {
            self.slider = self.slider.max(q);
        }
    }

    /// Move the fingers toward `w`; true when they got there or closed on the held object.
    fn close_to(&mut self, w: f64) -> bool {
        if w > self.width && self.holding.is_some() {
            let h = self.holding.take().unwrap();
            let o = &mut self.objects[h];
            let bottom = o.pos[2] - o.size[2] / 2.0;
            self.releases
                .push(json!({"id": o.id, "bottom_z_m": bottom}));
            o.pos[2] = o.size[2] / 2.0;
        }
        let step = FINGERS * DT;
        self.width += (w - self.width).clamp(-step, step);
        if w < self.width && self.holding.is_none() {
            let tcp = self.tcp;
            let grasped = self.objects.iter().position(|o| {
                (o.pos[0] - tcp[0]).hypot(o.pos[1] - tcp[1]) < 0.01
                    && (o.pos[2] - tcp[2]).abs() < 0.02
                    && self.width <= o.size[0]
            });
            if grasped.is_some() {
                self.holding = grasped;
                return true;
            }
        }
        (self.width - w).abs() < 1e-9
    }

    fn state(&self, scene: Option<&str>, zones: &[Value]) -> Value {
        let objects: Vec<Value> = self
            .objects
            .iter()
            .map(|o| {
                json!({
                    "id": o.id, "shape": "box", "color": o.color, "size_m": o.size, "pos": o.pos,
                    "quat_xyzw": [0.0, 0.0, 0.0, 1.0], "fragile": false,
                    "max_contact_n": 0.0, "pre_speed_mps": 0.0, "impact_pre_vel_mps": 0.0,
                })
            })
            .collect();
        let zones: Vec<Value> = zones
            .iter()
            .map(|z| {
                let mut z = z.clone();
                z["keepout_violated"] = json!(false);
                z
            })
            .collect();
        json!({
            "time_s": self.step as f64 * DT,
            "scene": scene,
            "tcp": {"pos": self.tcp, "quat_xyzw": [0.0, 0.0, 0.0, 1.0]},
            "q": [self.tcp[0], self.tcp[1], self.tcp[2], 0.0, self.width / 2.0, self.width / 2.0],
            "gripper": {
                "open": self.width > OPEN_M - 1e-3, "width_m": self.width, "normal_n": [0.0, 0.0],
                "holding": self.holding.is_some(),
                "holding_id": self.holding.map(|h| self.objects[h].id),
                "peak": 0.0,
            },
            "objects": objects,
            "zones": zones,
            "fixtures": [{"id": "slider", "kind": "slider", "axis": "x", "q": self.slider,
                          "range": [0.0, SLIDER_MAX_M], "handle_pos": [0.22 + self.slider, 0.12, 0.025],
                          "peak": self.slider}],
            "keepout_violated": false,
            "release_events": [],
            "judge": {"expected_target": "B"},
        })
    }
}

impl Driver for FakeTable {
    fn capabilities(&self) -> &Capabilities {
        &self.caps
    }

    async fn start(&self, command: &str, args: Value) -> Result<String, Error> {
        let mut inner = self.advance();
        if inner.active.is_some() {
            return Err(Error::new("driver: arm or gripper busy"));
        }
        let target = match (command, &args["pos"], args["action"].as_str()) {
            ("move_ee", pos, _) if pos.is_array() => Target::Pos(
                serde_json::from_value(pos.clone())
                    .map_err(|_| Error::new("driver: move_ee requires pos"))?,
            ),
            ("grip", _, Some("open")) => Target::Width(OPEN_M),
            ("grip", _, Some("close")) => Target::Width(0.0),
            _ => return Err(Error::new(format!("driver: bad {command} {args}"))),
        };
        inner.goals.push(Goal {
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
                    .ok_or_else(|| Error::new(format!("driver: unknown goal {id}")))?;
                if goal.status != "executing" || Instant::now() >= until {
                    let err = match goal.target {
                        Target::Pos(to) => {
                            let d = (0..3).map(|k| (to[k] - inner.tcp[k]).powi(2)).sum::<f64>();
                            json!(1000.0 * d.sqrt())
                        }
                        Target::Width(_) => Value::Null,
                    };
                    return Ok(GoalState {
                        status: goal.status.into(),
                        message: String::new(),
                        pos_err_mm: err,
                        result: json!({"holding": inner.holding.is_some()}),
                    });
                }
            }
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    }

    async fn cancel_goal(&self, id: &str) -> Result<String, Error> {
        if let Some(count) = &self.refused_cancels {
            *count.lock().unwrap() += 1;
            return Err(Error::new("cancel not confirmed"));
        }
        let mut inner = self.advance();
        let i = id
            .parse::<usize>()
            .ok()
            .and_then(|i| i.checked_sub(1))
            .filter(|&i| i < inner.goals.len())
            .ok_or_else(|| Error::new(format!("driver: unknown goal {id}")))?;
        if inner.active == Some(i) {
            inner.active = None;
            inner.goals[i].status = "canceled";
        }
        Ok(inner.goals[i].status.into())
    }

    async fn observe(&self, what: &str, _: Value) -> Result<Observation, Error> {
        match what {
            "state" => Ok(Observation::Json(
                self.advance().state(self.scene, &self.zones),
            )),
            "image" if self.caps.supports_observation("image") => {
                Ok(Observation::Bytes(vec![0xff, 0xd8, 0xff, 0xd9]))
            }
            _ => Err(Error::new(format!(
                "driver: unsupported observation {what}"
            ))),
        }
    }

    async fn alive(&self) -> Result<(), Error> {
        Ok(())
    }
}
