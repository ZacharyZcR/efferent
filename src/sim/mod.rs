//! Built-in deterministic simulator backend (`--robot sim`).
//!
//! Pure Rust, no GPU, no extra dependencies. Implements [`crate::driver::Driver`] with simple
//! kinematic arms, rate-limited grippers that carry objects grasped within range,
//! a delayed/braking mobile base driven by [`crate::base`], an injectable clock
//! (wall time for CLI runs, manual stepping for deterministic tests), and fault
//! injection for driver conformance tests.

use std::collections::{BTreeMap, VecDeque};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use serde_json::{Value, json};
use tokio::sync::Notify;

use crate::Error;
use crate::base::{self, Cmd, Leg, Odom, Stall};
use crate::driver::{Capabilities, FaultKind, Observation, parse_field};
use crate::kin::Pose;
use crate::pack::g1d_supermarket::skills;
use crate::robot::{Arm, GoalState, SceneObject};

mod scene;
mod ur;
use scene::{G1d, Profile};
pub use scene::{SimDrawer, SimScene};

/// Fixed integration step [s] so stepping 1.0 s once or 100 × 10 ms yields the same trajectory.
const DT: f64 = 0.01;
/// Gripper full-stroke opening [m], grasped object width [m] and grasp radius [m].
const FULL_WIDTH_M: f64 = 0.082;
const HELD_WIDTH_M: f64 = 0.068;
const GRASP_RADIUS_M: f64 = 0.025;
/// Base response parameters matching `crate::base` (G1-D sysid): command delay [s], decel [m/s², rad/s²], brake [s].
const BASE_LIN_DELAY_S: f64 = 0.14;
const BASE_ANG_DELAY_S: f64 = 0.10;
const BASE_LIN_ACCEL: f64 = 1.2;
const BASE_ANG_ACCEL: f64 = 4.0;
const BASE_BRAKE_S: f64 = 0.5;
const STALL_STRETCH_S: f64 = 0.5;
const POLL_STEP: Duration = Duration::from_millis(20);
const KEPT_GOALS: usize = 64;

/// Clock driving simulated time.
#[derive(Clone)]
pub enum Clock {
    /// Wall clock anchored at creation (for CLI runs).
    Wall(Instant),
    /// Manually stepped clock (for deterministic tests).
    Manual {
        now: Arc<Mutex<Duration>>,
        notify: Arc<Notify>,
    },
}

impl Clock {
    pub fn wall() -> Self {
        Self::Wall(Instant::now())
    }

    pub fn manual() -> Self {
        Self::Manual {
            now: Arc::new(Mutex::new(Duration::ZERO)),
            notify: Arc::new(Notify::new()),
        }
    }

    pub fn now(&self) -> Duration {
        match self {
            Clock::Wall(origin) => origin.elapsed(),
            Clock::Manual { now, .. } => *now.lock().unwrap(),
        }
    }

    /// Advance a manual clock by `dt` and wake any waiters. No-op on a wall clock.
    pub fn advance(&self, dt: Duration) {
        if let Clock::Manual { now, notify } = self {
            *now.lock().unwrap() += dt;
            notify.notify_waiters();
        }
    }

    async fn wait_step(
        &self,
        max_wait: Duration,
        notified: Option<tokio::sync::futures::Notified<'_>>,
    ) {
        match notified {
            None => tokio::time::sleep(max_wait.min(POLL_STEP)).await,
            Some(n) => {
                tokio::select! {
                    () = n => {}
                    () = tokio::time::sleep(max_wait.min(POLL_STEP)) => {}
                }
            }
        }
    }
}

/// Faults that can be injected into [`SimRobot`] for conformance and failure-handling tests.
#[derive(Clone, Debug, Default)]
pub struct Faults {
    /// `cancel_goal` fails with an error and leaves the goal running.
    pub refuse_cancel: bool,
    /// The robot stops answering: every command, poll, cancel and `alive()` fails.
    pub lost: bool,
    /// `goal()` fails as if the goal's status is missing or unreadable.
    pub missing_goal: bool,
    /// A protective stop: running goals end `aborted`, new motions are refused
    /// and `alive()` reports a recoverable fault until `recover` clears it.
    pub protective_stop: bool,
    /// An emergency stop: like `protective_stop`, but the fault is fatal and
    /// `recover` cannot clear it.
    pub estop: bool,
    /// `recover` fails and leaves the protective stop in place.
    pub refuse_recover: bool,
}

impl Faults {
    /// The fault that stops the robot, if any, and its message.
    fn stop(&self) -> Option<(FaultKind, &'static str)> {
        if self.estop {
            Some((FaultKind::Fatal, "sim: emergency stop"))
        } else if self.protective_stop {
            Some((FaultKind::Recoverable, "sim: protective stop"))
        } else {
            None
        }
    }
}

/// One simulated movable object (axis-aligned box represented by its bottom origin).
#[derive(Clone, Debug, serde::Deserialize)]
#[serde(from = "scene::Object")]
pub struct SimObject {
    pub name: String,
    pub initial_pos: [f64; 3],
    pub pos_base: [f64; 3],
    pub half_height_m: f64,
}

impl SimObject {
    pub fn new(name: impl Into<String>, pos_base: [f64; 3], half_height_m: f64) -> Self {
        Self {
            name: name.into(),
            initial_pos: pos_base,
            pos_base,
            half_height_m,
        }
    }

    fn centre(&self) -> [f64; 3] {
        [
            self.pos_base[0],
            self.pos_base[1],
            self.pos_base[2] + self.half_height_m,
        ]
    }
}

#[derive(Clone, Copy)]
enum GoalKind {
    Arm(usize),
    Ur,
    Grip(usize),
    Base,
}

struct Goal {
    kind: GoalKind,
    status: String,
    message: String,
    pos_err_mm: Value,
    result: Value,
}

impl Goal {
    fn is_final(&self) -> bool {
        !matches!(self.status.as_str(), "accepted" | "executing")
    }

    fn state(&self) -> GoalState {
        GoalState {
            status: self.status.clone(),
            message: self.message.clone(),
            pos_err_mm: self.pos_err_mm.clone(),
            result: self.result.clone(),
        }
    }
}

struct ArmMotion {
    goal: u64,
    start: Pose,
    target: Pose,
    duration_s: f64,
    elapsed_s: f64,
}

struct GripMotion {
    goal: u64,
    from: f64,
    to: f64,
    close: bool,
    duration_s: f64,
    elapsed_s: f64,
}

struct SimDrive {
    goal: u64,
    start: Odom,
    legs: Vec<Leg>,
    leg: usize,
    stall: Stall,
    stretch_start: (f64, Odom),
    commanded: f64,
}

enum Robot {
    G1d(G1d),
    Ur(ur::Arm),
}

struct DrawerState {
    cfg: SimDrawer,
    open_m: f64,
    /// `(arm index, handle_x - tcp_x)` while a gripper holds the drawer handle.
    gripped_by: Option<(usize, f64)>,
}

impl DrawerState {
    fn new(cfg: SimDrawer) -> Self {
        let open_m = cfg.initial_open_m;
        Self {
            cfg,
            open_m,
            gripped_by: None,
        }
    }

    fn handle_pos(&self) -> [f64; 3] {
        [
            self.cfg.handle_closed_pos[0] - self.open_m,
            self.cfg.handle_closed_pos[1],
            self.cfg.handle_closed_pos[2],
        ]
    }

    fn interior_pos(&self) -> [f64; 3] {
        let h = self.handle_pos();
        [h[0] + self.cfg.interior_offset_x, h[1], self.cfg.interior_z]
    }

    fn contains_xy(&self, pos: [f64; 3]) -> bool {
        let c = self.interior_pos();
        (pos[0] - c[0]).abs() <= self.cfg.interior_half_xy[0]
            && (pos[1] - c[1]).abs() <= self.cfg.interior_half_xy[1]
    }

    fn reset(&mut self) {
        self.open_m = self.cfg.initial_open_m;
        self.gripped_by = None;
    }
}

struct World {
    robot: Robot,
    time_s: f64,
    arms: Vec<Pose>,
    arm_motion: [Option<ArmMotion>; 2],
    grip_width: [f64; 2],
    grip_motion: [Option<GripMotion>; 2],
    /// `(object index, bottom_pos - tcp_pos)` while carried by a gripper.
    held: [Option<(usize, [f64; 3])>; 2],
    odom: Odom,
    drive: Option<SimDrive>,
    brake_left_s: f64,
    /// `(apply_at_s, lin_target, ang_target)` for base command delay.
    lin_queue: VecDeque<(f64, f64)>,
    ang_queue: VecDeque<(f64, f64)>,
    lin_target: f64,
    ang_target: f64,
    objects: Vec<SimObject>,
    in_drawer: Vec<bool>,
    drawer: Option<DrawerState>,
    goals: BTreeMap<u64, Goal>,
    next_goal: u64,
    faults: Faults,
    commands: Vec<String>,
}

fn arm_idx(arm: Arm) -> usize {
    match arm {
        Arm::Left => 0,
        Arm::Right => 1,
    }
}

fn arm_name(idx: usize) -> &'static str {
    if idx == 0 { "left" } else { "right" }
}

fn goal_id(n: u64) -> String {
    format!("sim-{n}")
}

fn parse_id(id: &str) -> Result<u64, Error> {
    id.strip_prefix("sim-")
        .and_then(|n| n.parse().ok())
        .ok_or_else(|| Error::new(format!("unknown goal {id}")))
}

fn dist3(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|i| (a[i] - b[i]).powi(2)).sum::<f64>().sqrt()
}

fn approach(cur: f64, target: f64, max_delta: f64) -> f64 {
    let diff = target - cur;
    if diff.abs() <= max_delta {
        target
    } else {
        cur + max_delta.copysign(diff)
    }
}

impl World {
    fn new(scene: SimScene) -> Self {
        let (robot, arms, objects, drawer) = match scene.0 {
            Profile::G1d(mut g) => {
                let objects = std::mem::take(&mut g.objects);
                let drawer = g.drawer.take().map(DrawerState::new);
                let arms = g.initial_arms().into();
                (Robot::G1d(g), arms, objects, drawer)
            }
            Profile::Ur(u) => (Robot::Ur(ur::Arm::new(u)), vec![], vec![], None),
        };
        let in_drawer = vec![false; objects.len()];
        Self {
            robot,
            time_s: 0.0,
            arms,
            arm_motion: [None, None],
            grip_width: [FULL_WIDTH_M, FULL_WIDTH_M],
            grip_motion: [None, None],
            held: [None, None],
            odom: Odom::default(),
            drive: None,
            brake_left_s: 0.0,
            lin_queue: VecDeque::new(),
            ang_queue: VecDeque::new(),
            lin_target: 0.0,
            ang_target: 0.0,
            objects,
            in_drawer,
            drawer,
            goals: BTreeMap::new(),
            next_goal: 1,
            faults: Faults::default(),
            commands: Vec::new(),
        }
    }

    fn reset(&mut self) {
        match &mut self.robot {
            Robot::G1d(g) => self.arms.copy_from_slice(&g.initial_arms()),
            Robot::Ur(arm) => arm.reset(),
        }
        self.arm_motion = [None, None];
        self.grip_width = [FULL_WIDTH_M, FULL_WIDTH_M];
        self.grip_motion = [None, None];
        self.held = [None, None];
        self.odom = Odom::default();
        self.drive = None;
        self.brake_left_s = 0.0;
        self.lin_queue.clear();
        self.ang_queue.clear();
        self.lin_target = 0.0;
        self.ang_target = 0.0;
        for g in self.goals.values_mut() {
            if !g.is_final() {
                g.status = "canceled".into();
                g.message = "scene reset".into();
            }
        }
        for o in &mut self.objects {
            o.pos_base = o.initial_pos;
        }
        self.in_drawer.fill(false);
        if let Some(drawer) = &mut self.drawer {
            drawer.reset();
        }
    }

    fn sync_to(&mut self, target_s: f64) {
        let mut remaining = target_s - self.time_s;
        if remaining <= 0.0 {
            return;
        }
        while remaining > 1e-9 {
            let dt = remaining.min(DT);
            self.step(dt);
            remaining -= dt;
        }
    }

    fn step(&mut self, dt: f64) {
        self.time_s += dt;
        match &mut self.robot {
            Robot::Ur(arm) => arm.step(dt, &mut self.goals),
            Robot::G1d(_) => {
                self.step_arms(dt);
                self.step_grips(dt);
                self.step_base(dt);
            }
        }
    }

    fn step_arms(&mut self, dt: f64) {
        for idx in 0..2 {
            let Some(mut m) = self.arm_motion[idx].take() else {
                continue;
            };
            m.elapsed_s += dt;
            let f = if m.duration_s <= 1e-9 {
                1.0
            } else {
                (m.elapsed_s / m.duration_s).clamp(0.0, 1.0)
            };
            self.arms[idx] = m.start.interpolate(&m.target, f);
            self.sync_held_object(idx);
            self.sync_drawer(idx);
            let (pos_err_m, _) = self.arms[idx].error_to(&m.target);
            let err_mm = (pos_err_m * 1e5).round() / 100.0;
            if let Some(g) = self.goals.get_mut(&m.goal) {
                g.pos_err_mm = json!({ arm_name(idx): err_mm });
                if f >= 1.0 {
                    g.status = "succeeded".into();
                    g.message = "reached: holding".into();
                }
            }
            if f < 1.0 {
                self.arm_motion[idx] = Some(m);
            }
        }
    }

    fn sync_held_object(&mut self, idx: usize) {
        if let Some((obj_i, offset)) = self.held[idx] {
            let p = self.arms[idx].p;
            self.objects[obj_i].pos_base = [p[0] + offset[0], p[1] + offset[1], p[2] + offset[2]];
        }
    }

    fn sync_drawer(&mut self, idx: usize) {
        let Some(drawer) = &mut self.drawer else {
            return;
        };
        let tcp = self.arms[idx].p;
        let old_open = drawer.open_m;
        let handle = drawer.handle_pos();
        let mut new_open = old_open;
        if let Some((holder, offset_x)) = drawer.gripped_by {
            if holder == idx {
                if (tcp[1] - handle[1]).abs() > 0.05 || (tcp[2] - handle[2]).abs() > 0.05 {
                    drawer.gripped_by = None;
                } else {
                    new_open = (drawer.cfg.handle_closed_pos[0] - (tcp[0] + offset_x))
                        .clamp(0.0, drawer.cfg.max_open_m);
                }
            }
        } else if self.held[idx].is_none()
            && (tcp[1] - handle[1]).abs() <= 0.06
            && (tcp[2] - handle[2]).abs() <= 0.05
            && tcp[0] > handle[0]
            && tcp[0] <= drawer.cfg.handle_closed_pos[0] + 0.04
        {
            new_open = (drawer.cfg.handle_closed_pos[0] - tcp[0]).clamp(0.0, old_open);
        }
        drawer.open_m = new_open;
        let delta = new_open - old_open;
        if delta.abs() > 1e-12 {
            for (i, obj) in self.objects.iter_mut().enumerate() {
                if self.in_drawer[i]
                    && self.held[0].is_none_or(|(h, _)| h != i)
                    && self.held[1].is_none_or(|(h, _)| h != i)
                {
                    obj.pos_base[0] -= delta;
                }
            }
        }
    }

    fn holds_drawer(&self, idx: usize) -> bool {
        self.drawer
            .as_ref()
            .and_then(|d| d.gripped_by)
            .is_some_and(|(h, _)| h == idx)
    }

    fn step_grips(&mut self, dt: f64) {
        for idx in 0..2 {
            let Some(mut m) = self.grip_motion[idx].take() else {
                continue;
            };
            m.elapsed_s += dt;
            let f = if m.duration_s <= 1e-9 {
                1.0
            } else {
                (m.elapsed_s / m.duration_s).clamp(0.0, 1.0)
            };
            let next_width = m.from + f * (m.to - m.from);
            if m.close {
                // Check grasp when fingers close to or past object/handle width.
                if self.held[idx].is_none() && !self.holds_drawer(idx) && next_width <= HELD_WIDTH_M
                {
                    let tcp = self.arms[idx].p;
                    let other_held = self.held[1 - idx].map(|(i, _)| i);
                    if let Some((obj_i, obj)) = self
                        .objects
                        .iter()
                        .enumerate()
                        .filter(|(i, _)| Some(*i) != other_held)
                        .find(|(_, o)| dist3(tcp, o.centre()) <= GRASP_RADIUS_M)
                    {
                        let off = [
                            obj.pos_base[0] - tcp[0],
                            obj.pos_base[1] - tcp[1],
                            obj.pos_base[2] - tcp[2],
                        ];
                        self.held[idx] = Some((obj_i, off));
                        self.in_drawer[obj_i] = false;
                    } else if let Some(drawer) = &mut self.drawer
                        && drawer.gripped_by.is_none()
                        && dist3(tcp, drawer.handle_pos()) <= GRASP_RADIUS_M
                    {
                        let offset_x = drawer.handle_pos()[0] - tcp[0];
                        drawer.gripped_by = Some((idx, offset_x));
                    }
                }
                self.grip_width[idx] = if self.held[idx].is_some() || self.holds_drawer(idx) {
                    next_width.max(HELD_WIDTH_M)
                } else {
                    next_width
                };
            } else {
                if let Some(drawer) = &mut self.drawer
                    && drawer.gripped_by.is_some_and(|(h, _)| h == idx)
                {
                    drawer.gripped_by = None;
                }
                if let Some((obj_i, _)) = self.held[idx].take() {
                    // Released object settles into the open drawer interior or back onto the counter.
                    let o = &mut self.objects[obj_i];
                    if let Some(drawer) = &self.drawer
                        && drawer.open_m >= 0.10
                        && drawer.contains_xy(o.pos_base)
                    {
                        o.pos_base[2] = drawer.cfg.interior_z;
                        self.in_drawer[obj_i] = true;
                    } else {
                        o.pos_base[2] = o.initial_pos[2];
                        self.in_drawer[obj_i] = false;
                    }
                }
                self.grip_width[idx] = next_width;
            }
            if f >= 1.0 {
                let measured = (self.grip_width[idx] * 1e4).round() / 1e4;
                let commanded = (m.to * 1e4).round() / 1e4;
                if let Some(g) = self.goals.get_mut(&m.goal) {
                    g.status = "succeeded".into();
                    g.message = format!("gripper at {measured:.4} m");
                    g.result = json!({
                        "commanded_m": commanded,
                        "measured_m": measured,
                        "holding": measured - commanded > 0.003,
                    });
                }
            } else {
                self.grip_motion[idx] = Some(m);
            }
        }
    }

    fn step_base(&mut self, dt: f64) {
        let mut cmd = None;
        if self.brake_left_s > 0.0 {
            self.brake_left_s = (self.brake_left_s - dt).max(0.0);
            cmd = Some((0.0, 0.0));
        } else if let Some(mut d) = self.drive.take() {
            let at = self.odom;
            let mut finished = None;
            loop {
                let Some(&leg) = d.legs.get(d.leg) else {
                    finished = Some(("succeeded", "arrived".to_string()));
                    break;
                };
                if self.time_s - d.stretch_start.0 >= STALL_STRETCH_S {
                    d.stall.push(d.commanded, d.stretch_start.1);
                    d.stretch_start = (self.time_s, at);
                    d.commanded = 0.0;
                    if let Some(why) = d.stall.blocked(leg, at) {
                        finished = Some(("aborted", why));
                        break;
                    }
                    if d.stall.count() >= base::MAX_SEGMENTS {
                        finished =
                            Some(("aborted", format!("{} did not arrive in time", leg.name())));
                        break;
                    }
                }
                match leg.command(at) {
                    Cmd::Arrived => {
                        d.leg += 1;
                        d.stall = Stall::default();
                        d.stretch_start = (self.time_s, at);
                        d.commanded = 0.0;
                        if let Some(next) = d.legs.get_mut(d.leg) {
                            *next = next.restart(at);
                        }
                    }
                    Cmd::Wait => {
                        cmd = Some((0.0, 0.0));
                        break;
                    }
                    Cmd::Go { lin, ang, .. } => {
                        d.commanded += (lin.abs() + ang.abs()) * dt;
                        cmd = Some((lin, ang));
                        break;
                    }
                }
            }
            if let Some((status, why)) = finished {
                self.finish_drive(d, status, why);
                cmd = Some((0.0, 0.0));
            } else {
                self.drive = Some(d);
            }
        }

        if let Some((lin, ang)) = cmd {
            self.lin_queue
                .push_back((self.time_s + BASE_LIN_DELAY_S, lin));
            self.ang_queue
                .push_back((self.time_s + BASE_ANG_DELAY_S, ang));
        } else if self.odom.lin.abs() > 1e-6 || self.odom.ang.abs() > 1e-6 {
            self.lin_target = 0.0;
            self.ang_target = 0.0;
        }
        while self
            .lin_queue
            .front()
            .is_some_and(|(t, _)| *t <= self.time_s + 1e-9)
        {
            self.lin_target = self.lin_queue.pop_front().unwrap().1;
        }
        while self
            .ang_queue
            .front()
            .is_some_and(|(t, _)| *t <= self.time_s + 1e-9)
        {
            self.ang_target = self.ang_queue.pop_front().unwrap().1;
        }

        self.odom.lin = approach(self.odom.lin, self.lin_target, BASE_LIN_ACCEL * dt);
        self.odom.ang = approach(self.odom.ang, self.ang_target, BASE_ANG_ACCEL * dt);
        self.odom.yaw = base::wrap(self.odom.yaw + self.odom.ang * dt);
        self.odom.x += self.odom.lin * self.odom.yaw.cos() * dt;
        self.odom.y += self.odom.lin * self.odom.yaw.sin() * dt;
    }

    fn finish_drive(&mut self, d: SimDrive, status: &str, message: String) {
        if let Some(g) = self.goals.get_mut(&d.goal) {
            g.status = status.into();
            g.message = message;
            g.result = base::report(d.start, self.odom);
        }
        self.brake_left_s = BASE_BRAKE_S;
        self.lin_queue
            .push_back((self.time_s + BASE_LIN_DELAY_S, 0.0));
        self.ang_queue
            .push_back((self.time_s + BASE_ANG_DELAY_S, 0.0));
    }

    fn check_reachable(&mut self, what: Option<&str>) -> Result<(), Error> {
        if self.faults.lost {
            if let Some(w) = what {
                self.commands.push(format!("{w} while lost"));
            }
            return Err(Error::new("sim: robot lost"));
        }
        Ok(())
    }

    /// Refuse new motions while a protective or emergency stop holds the robot.
    fn check_not_stopped(&mut self, what: &str) -> Result<(), Error> {
        if let Some((kind, why)) = self.faults.stop() {
            self.commands.push(format!("{what} while stopped"));
            return Err(Error::with_fault(kind, format!("{what}: {why}")));
        }
        Ok(())
    }

    /// The controller stops every motion at once: goals end `aborted`.
    fn halt(&mut self, why: &str) {
        let mut goals: Vec<u64> = Vec::new();
        for idx in 0..2 {
            goals.extend(self.arm_motion[idx].take().map(|m| m.goal));
            goals.extend(self.grip_motion[idx].take().map(|m| m.goal));
        }
        if let Robot::Ur(arm) = &mut self.robot {
            goals.extend(arm.halt());
        }
        for goal in goals {
            if let Some(g) = self.goals.get_mut(&goal) {
                g.status = "aborted".into();
                g.message = why.into();
            }
        }
        if let Some(d) = self.drive.take() {
            self.finish_drive(d, "aborted", why.into());
        }
    }

    fn idle_g1d_base(&self, what: &str) -> Result<&G1d, Error> {
        if self.drive.is_some() || self.brake_left_s > 0.0 {
            return Err(Error::new(format!(
                "{what}: the base is driving or braking; wait for it or stop it first"
            )));
        }
        match &self.robot {
            Robot::G1d(config) => Ok(config),
            Robot::Ur(_) => Err(Error::new("sim: expected a G1-D scene")),
        }
    }

    fn arms_idle(&self) -> Result<(), Error> {
        if self.arm_motion.iter().any(Option::is_some)
            || self.grip_motion.iter().any(Option::is_some)
        {
            return Err(Error::new(
                "drive: an arm or gripper is moving; wait for it or stop it first",
            ));
        }
        Ok(())
    }

    fn insert_goal(&mut self, kind: GoalKind) -> u64 {
        let id = self.next_goal;
        self.next_goal += 1;
        self.goals.insert(
            id,
            Goal {
                kind,
                status: "executing".into(),
                message: String::new(),
                pos_err_mm: Value::Null,
                result: Value::Null,
            },
        );
        while self.goals.len() > KEPT_GOALS {
            let Some(&old) = self
                .goals
                .iter()
                .find(|(_, g)| g.is_final())
                .map(|(k, _)| k)
            else {
                break;
            };
            self.goals.remove(&old);
        }
        id
    }
}

/// Deterministic in-process simulator implementing [`crate::driver::Driver`].
pub struct SimRobot {
    clock: Clock,
    caps: Capabilities,
    world: Mutex<World>,
}

impl Default for SimRobot {
    fn default() -> Self {
        Self::new()
    }
}

impl SimRobot {
    pub fn new() -> Self {
        Self::supermarket()
    }

    /// Default supermarket produce counter scene with a wall clock (for `--robot sim`).
    pub fn supermarket() -> Self {
        Self::with_scene(Clock::wall(), SimScene::supermarket())
    }

    /// Supermarket scene with a caller-controlled clock (for deterministic tests / CI).
    pub fn with_clock(clock: Clock, objects: Vec<SimObject>) -> Self {
        Self::with_scene(clock, SimScene(Profile::G1d(G1d::with_objects(objects))))
    }

    pub fn with_scene(clock: Clock, scene: SimScene) -> Self {
        Self {
            clock,
            caps: scene.capabilities(),
            world: Mutex::new(World::new(scene)),
        }
    }

    pub fn clock(&self) -> &Clock {
        &self.clock
    }

    /// Advance a manual clock by `dt` and step the simulated world to the new time.
    pub fn advance(&self, dt: Duration) {
        self.clock.advance(dt);
        let t = self.clock.now().as_secs_f64();
        self.world.lock().unwrap().sync_to(t);
    }

    /// Inject faults. A protective or emergency stop halts every motion now.
    pub fn set_faults(&self, faults: Faults) {
        let mut w = self.synced();
        if let Some((_, why)) = faults.stop() {
            w.halt(why);
        }
        w.faults = faults;
    }

    pub fn faults(&self) -> Faults {
        self.world.lock().unwrap().faults.clone()
    }

    /// Reset arms, grippers, base and objects back to their starting poses (for eval trials).
    pub fn reset_scene(&self) {
        let t = self.clock.now().as_secs_f64();
        let mut w = self.world.lock().unwrap();
        w.sync_to(t);
        w.reset();
    }

    /// Recorded high-level command log (for tests and conformance assertions).
    pub fn commands(&self) -> Vec<String> {
        self.world.lock().unwrap().commands.clone()
    }

    fn synced(&self) -> std::sync::MutexGuard<'_, World> {
        let t = self.clock.now().as_secs_f64();
        let mut w = self.world.lock().unwrap();
        w.sync_to(t);
        w
    }
}

/// Default supermarket produce counter objects matching `pick_recipe.md`.
pub fn supermarket_objects() -> Vec<SimObject> {
    vec![
        SimObject::new(
            "apple_b01_00",
            [0.4258, 0.1474, 0.6696],
            skills::half_height("apple"),
        ),
        SimObject::new(
            "tangerine_b01_00",
            [0.4288, -0.1316, 0.6694],
            skills::half_height("tangerine"),
        ),
    ]
}

impl SimRobot {
    async fn move_ee(&self, arm: Arm, pos: [f64; 3], quat_xyzw: [f64; 4]) -> Result<String, Error> {
        let mut w = self.synced();
        w.check_reachable(Some("move_ee"))?;
        w.check_not_stopped("move_ee")?;
        let g = w.idle_g1d_base("move_ee")?;
        let (linear, angular) = (g.linear_mps, g.angular_rad_s);
        let idx = arm_idx(arm);
        if let Some(old) = w.arm_motion[idx].take()
            && let Some(g) = w.goals.get_mut(&old.goal)
        {
            g.status = "preempted".into();
            g.message = "preempted by a newer arm goal".into();
        }
        let start = w.arms[idx];
        let target = Pose::from_xyzw(pos, quat_xyzw);
        let (dist, angle) = start.error_to(&target);
        let duration_s = (dist / linear).max(angle / angular).max(0.05);
        let id = w.insert_goal(GoalKind::Arm(idx));
        w.arm_motion[idx] = Some(ArmMotion {
            goal: id,
            start,
            target,
            duration_s,
            elapsed_s: 0.0,
        });
        w.commands
            .push(format!("move_ee {} {} {pos:?}", goal_id(id), arm.name()));
        Ok(goal_id(id))
    }

    async fn goal(&self, id: &str, wait: Duration) -> Result<GoalState, Error> {
        let n = parse_id(id)?;
        let deadline = self.clock.now() + wait;
        loop {
            let notified = match &self.clock {
                Clock::Wall(_) => None,
                Clock::Manual { notify, .. } => Some(notify.notified()),
            };
            {
                let mut w = self.synced();
                w.check_reachable(None)?;
                if w.faults.missing_goal {
                    return Err(Error::new(format!("sim: missing state for goal {id}")));
                }
                let g = w
                    .goals
                    .get(&n)
                    .ok_or_else(|| Error::new(format!("unknown goal {id}")))?;
                if g.is_final() || self.clock.now() >= deadline {
                    return Ok(g.state());
                }
            }
            let left = deadline.saturating_sub(self.clock.now());
            if left.is_zero() {
                continue;
            }
            self.clock.wait_step(left, notified).await;
        }
    }

    async fn cancel_goal(&self, id: &str) -> Result<String, Error> {
        let n = parse_id(id)?;
        let mut w = self.synced();
        w.check_reachable(Some("cancel_goal"))?;
        if w.faults.refuse_cancel {
            w.commands.push(format!("cancel_goal {id} refused"));
            return Err(Error::new(format!("sim: cancel of {id} refused")));
        }
        let kind = w
            .goals
            .get(&n)
            .ok_or_else(|| Error::new(format!("unknown goal {id}")))?
            .kind;
        match kind {
            GoalKind::Ur => {
                if let Robot::Ur(arm) = &mut w.robot
                    && arm.cancel(n)
                {
                    let g = w.goals.get_mut(&n).unwrap();
                    g.status = "canceled".into();
                    g.message = "canceled: the arm holds where it is".into();
                }
            }
            GoalKind::Arm(idx) => {
                if w.arm_motion[idx].as_ref().is_some_and(|m| m.goal == n) {
                    w.arm_motion[idx] = None;
                    if let Some(g) = w.goals.get_mut(&n) {
                        g.status = "canceled".into();
                        g.message = "canceled: the arm holds where it is".into();
                    }
                }
            }
            GoalKind::Grip(idx) => {
                if w.grip_motion[idx].as_ref().is_some_and(|m| m.goal == n) {
                    w.grip_motion[idx] = None;
                    let width = (w.grip_width[idx] * 1e4).round() / 1e4;
                    if let Some(g) = w.goals.get_mut(&n) {
                        g.status = "canceled".into();
                        g.message = format!("canceled: gripper held at {width:.4} m");
                    }
                }
            }
            GoalKind::Base => {
                if let Some(d) = w.drive.take_if(|d| d.goal == n) {
                    w.finish_drive(d, "canceled", "canceled: the base brakes".into());
                }
            }
        }
        w.commands.push(format!("cancel_goal {id}"));
        Ok(w.goals[&n].status.clone())
    }

    async fn grip(&self, arm: Arm, close: bool) -> Result<String, Error> {
        let mut w = self.synced();
        w.check_reachable(Some("grip"))?;
        w.check_not_stopped("grip")?;
        let duration_s = w.idle_g1d_base("grip")?.grip_duration_s;
        let idx = arm_idx(arm);
        if let Some(old) = w.grip_motion[idx].take()
            && let Some(g) = w.goals.get_mut(&old.goal)
        {
            g.status = "preempted".into();
            g.message = "preempted by a newer grip goal".into();
        }
        let from = w.grip_width[idx];
        let to = if close { 0.0 } else { FULL_WIDTH_M };
        let id = w.insert_goal(GoalKind::Grip(idx));
        w.grip_motion[idx] = Some(GripMotion {
            goal: id,
            from,
            to,
            close,
            duration_s,
            elapsed_s: 0.0,
        });
        w.commands.push(format!(
            "grip {} {} {}",
            goal_id(id),
            arm.name(),
            if close { "close" } else { "open" }
        ));
        Ok(goal_id(id))
    }

    async fn drive(&self, forward_m: f64, turn_rad: f64) -> Result<String, Error> {
        base::check(forward_m, turn_rad).map_err(|why| Error::new(format!("drive: {why}")))?;
        let mut w = self.synced();
        w.check_reachable(Some("drive"))?;
        w.check_not_stopped("drive")?;
        w.arms_idle()?;
        if w.brake_left_s > 0.0 {
            return Err(Error::new(
                "drive: the base is braking; wait for it to stop first",
            ));
        }
        if let Some(old) = w.drive.take() {
            w.finish_drive(old, "preempted", "preempted by a newer drive".into());
        }
        let start = w.odom;
        let legs = Leg::plan(start, forward_m, turn_rad);
        let id = w.insert_goal(GoalKind::Base);
        let now = w.time_s;
        w.drive = Some(SimDrive {
            goal: id,
            start,
            legs,
            leg: 0,
            stall: Stall::default(),
            stretch_start: (now, start),
            commanded: 0.0,
        });
        w.commands
            .push(format!("drive {} {forward_m} {turn_rad}", goal_id(id)));
        Ok(goal_id(id))
    }

    async fn find(&self, query: &str) -> Result<Vec<SceneObject>, Error> {
        let mut w = self.synced();
        w.check_reachable(None)?;
        let mut found: Vec<SceneObject> = w
            .objects
            .iter()
            .filter(|o| o.name.contains(query))
            .map(|o| SceneObject {
                name: o.name.clone(),
                pos_base: o.pos_base.map(|v| (v * 1e4).round() / 1e4),
            })
            .collect();
        found.sort_by(|a, b| a.pos_base[0].total_cmp(&b.pos_base[0]));
        Ok(found)
    }

    async fn state(&self) -> Result<Value, Error> {
        let mut w = self.synced();
        w.check_reachable(None)?;
        let config = match &w.robot {
            Robot::Ur(arm) => return Ok(arm.state()),
            Robot::G1d(g) => g,
        };
        let pose = |idx: usize| {
            let p = w.arms[idx];
            json!({
                "pos": p.p.map(|v| (v * 1e5).round() / 1e5),
                "quat_xyzw": p.quat_xyzw().map(|v| (v * 1e5).round() / 1e5),
            })
        };
        let mut state = json!({
            "left": pose(0),
            "right": pose(1),
            "lift": 0.11,
            "waist_pitch": 0.34,
            "waist_yaw": 0.0,
        });
        if config.base {
            state["base"] = json!({
                "x": (w.odom.x * 1e4).round() / 1e4,
                "y": (w.odom.y * 1e4).round() / 1e4,
                "yaw": (w.odom.yaw * 1e4).round() / 1e4,
                "lin": (w.odom.lin * 1e4).round() / 1e4,
                "ang": (w.odom.ang * 1e4).round() / 1e4,
            });
        }
        if let Some(drawer) = &w.drawer {
            if config.grippers {
                let grip = |idx: usize| {
                    let holding_object = w.held[idx].map(|(i, _)| w.objects[i].name.clone());
                    let holding = holding_object.is_some() || w.holds_drawer(idx);
                    json!({
                        "width_m": (w.grip_width[idx] * 1e4).round() / 1e4,
                        "holding": holding,
                        "holding_object": holding_object,
                    })
                };
                state["grippers"] = json!({
                    "left": grip(0),
                    "right": grip(1),
                });
            }
            let round4 = |p: [f64; 3]| p.map(|v| (v * 1e4).round() / 1e4);
            state["drawer"] = json!({
                "name": drawer.cfg.name,
                "open_m": (drawer.open_m * 1e4).round() / 1e4,
                "max_open_m": (drawer.cfg.max_open_m * 1e4).round() / 1e4,
                "handle_pos": round4(drawer.handle_pos()),
                "interior_pos": round4(drawer.interior_pos()),
                "interior_half_xy": drawer.cfg.interior_half_xy,
                "gripped_by": drawer.gripped_by.map(|(idx, _)| arm_name(idx)),
            });
        }
        Ok(state)
    }

    async fn alive(&self) -> Result<(), Error> {
        let mut w = self.synced();
        w.check_reachable(None)?;
        match w.faults.stop() {
            Some((kind, why)) => Err(Error::with_fault(kind, why)),
            None => Ok(()),
        }
    }

    /// Clear a protective stop. An emergency stop or a lost robot stays.
    async fn recover(&self) -> Result<(), Error> {
        let mut w = self.synced();
        w.check_reachable(Some("recover"))?;
        if w.faults.estop {
            w.commands.push("recover refused".into());
            return Err(Error::with_fault(
                FaultKind::Fatal,
                "sim: an emergency stop cannot be cleared remotely",
            ));
        }
        if w.faults.refuse_recover {
            w.commands.push("recover refused".into());
            return Err(Error::new("sim: recover refused"));
        }
        w.faults.protective_stop = false;
        w.commands.push("recover".into());
        Ok(())
    }
}

impl crate::driver::Driver for SimRobot {
    fn capabilities(&self) -> &Capabilities {
        &self.caps
    }

    async fn start(&self, command: &str, args: Value) -> Result<String, Error> {
        if !self.caps.supports_command(command) {
            return Err(Error::new(format!("unsupported command: {command}")));
        }
        if self.caps.supports_command("move_j") {
            let mut w = self.synced();
            w.check_reachable(Some(command))?;
            w.check_not_stopped(command)?;
            let next = w.next_goal;
            let Robot::Ur(arm) = &mut w.robot else {
                return Err(Error::new("sim: expected a UR scene"));
            };
            arm.start(next, command, &args)?;
            let id = goal_id(w.insert_goal(GoalKind::Ur));
            w.commands.push(format!("{command} {id} {args}"));
            return Ok(id);
        }
        match command {
            "move_ee" => {
                let arm: Arm = parse_field(&args, command, "arm")?;
                let pos: [f64; 3] = parse_field(&args, command, "pos")?;
                let quat: [f64; 4] = parse_field(&args, command, "quat_xyzw")?;
                self.move_ee(arm, pos, quat).await
            }
            "grip" => {
                let arm: Arm = parse_field(&args, command, "arm")?;
                let close: bool = parse_field(&args, command, "close")?;
                self.grip(arm, close).await
            }
            "drive" => {
                let forward_m: f64 = parse_field(&args, command, "forward_m")?;
                let turn_rad: f64 = parse_field(&args, command, "turn_rad")?;
                self.drive(forward_m, turn_rad).await
            }
            other => Err(Error::new(format!("unsupported command: {other}"))),
        }
    }

    async fn goal(&self, id: &str, wait: Duration) -> Result<GoalState, Error> {
        self.goal(id, wait).await
    }

    async fn cancel_goal(&self, id: &str) -> Result<String, Error> {
        self.cancel_goal(id).await
    }

    async fn observe(&self, what: &str, args: Value) -> Result<Observation, Error> {
        match what {
            "state" => Ok(Observation::Json(self.state().await?)),
            "find" if self.caps.supports_observation("find") => {
                let query: String = parse_field(&args, "find", "query")?;
                let objs = self.find(&query).await?;
                Ok(Observation::Json(serde_json::to_value(objs).map_err(
                    |e| Error::new(format!("find: serialize objects: {e}")),
                )?))
            }
            other => Err(Error::new(format!("sim: unsupported observation: {other}"))),
        }
    }

    async fn alive(&self) -> Result<(), Error> {
        self.alive().await
    }

    async fn recover(&self) -> Result<(), Error> {
        self.recover().await
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::runner::{Event, Outcome, Runner};
    use scene::REST_QUAT;
    use tokio::sync::mpsc;

    fn manual_sim() -> Arc<SimRobot> {
        Arc::new(SimRobot::with_clock(Clock::manual(), supermarket_objects()))
    }

    #[tokio::test]
    async fn manual_clock_pick_is_deterministic_and_lifts_tangerine() {
        let run = || async {
            let sim = manual_sim();
            let before = sim.find("tangerine").await.unwrap()[0].pos_base[2];
            let plan = skills::pick(&*sim, "tangerine").await.unwrap();
            let (tx, mut rx) = mpsc::unbounded_channel();
            let runner = Runner::new(sim.clone(), tx);
            let job = runner.start(runner.epoch(), plan).unwrap();
            // Step deterministically until the pick finishes.
            let outcome = loop {
                if let Ok(Event::Ended { job: j, outcome }) = rx.try_recv()
                    && j == job
                {
                    break outcome;
                }
                sim.advance(Duration::from_millis(100));
                tokio::task::yield_now().await;
            };
            let after = sim.find("tangerine").await.unwrap()[0].pos_base[2];
            let state = sim.state().await.unwrap();
            (outcome, after - before, state)
        };
        let (o1, rise1, st1) = run().await;
        let (o2, rise2, st2) = run().await;
        assert_eq!(o1, o2);
        assert_eq!(rise1, rise2);
        assert_eq!(st1, st2);
        let Outcome::Done { result } = o1 else {
            panic!("expected Done, got {o1:?}");
        };
        assert_eq!(result["gripper"]["holding"], true);
        assert!(rise1 > 0.10, "tangerine should rise >10 cm, got {rise1}");
    }

    #[tokio::test]
    async fn cancelling_arm_freezes_tcp_and_drive_brakes_before_arm_starts() {
        let sim = manual_sim();
        let id = sim
            .move_ee(Arm::Left, [0.40, 0.15, 0.78], [0.0, 0.5736, 0.0, 0.8192])
            .await
            .unwrap();
        sim.advance(Duration::from_secs(1));
        let mid = sim.state().await.unwrap()["left"]["pos"].clone();
        assert_eq!(sim.cancel_goal(&id).await.unwrap(), "canceled");
        sim.advance(Duration::from_secs(2));
        assert_eq!(sim.state().await.unwrap()["left"]["pos"], mid);

        // Drive, cancel into brake window, confirm arm is refused while braking, allowed after.
        let drive_id = sim.drive(-0.2, 0.0).await.unwrap();
        sim.advance(Duration::from_millis(400));
        assert_eq!(sim.cancel_goal(&drive_id).await.unwrap(), "canceled");
        assert!(
            sim.move_ee(Arm::Left, [0.42, 0.15, 0.87], REST_QUAT)
                .await
                .is_err(),
            "arm move must be refused while base is braking"
        );
        sim.advance(Duration::from_millis(600));
        assert!(
            sim.move_ee(Arm::Left, [0.42, 0.15, 0.87], REST_QUAT)
                .await
                .is_ok()
        );
    }

    #[tokio::test]
    async fn fault_injection_covers_refuse_cancel_lost_and_missing_goal() {
        let sim = manual_sim();
        let id = sim
            .move_ee(Arm::Left, [0.40, 0.15, 0.78], [0.0, 0.5736, 0.0, 0.8192])
            .await
            .unwrap();
        sim.set_faults(Faults {
            refuse_cancel: true,
            ..Default::default()
        });
        assert!(sim.cancel_goal(&id).await.is_err());
        assert_eq!(
            sim.goal(&id, Duration::ZERO).await.unwrap().status,
            "executing"
        );

        sim.set_faults(Faults {
            missing_goal: true,
            ..Default::default()
        });
        assert!(sim.goal(&id, Duration::ZERO).await.is_err());

        sim.set_faults(Faults {
            lost: true,
            ..Default::default()
        });
        assert!(sim.alive().await.is_err());
        assert!(
            sim.move_ee(Arm::Right, [0.42, -0.15, 0.87], REST_QUAT)
                .await
                .is_err()
        );
    }

    #[tokio::test]
    async fn base_drive_integrates_odom_with_delay_and_arrives() {
        let sim = manual_sim();
        let id = sim.drive(-0.25, 0.4).await.unwrap();
        // During command delay, odom stays at zero.
        sim.advance(Duration::from_millis(80));
        let st = sim.state().await.unwrap();
        assert_eq!(st["base"]["yaw"], 0.0);
        assert_eq!(st["base"]["x"], 0.0);
        // Step until the drive completes (turn + straight legs).
        let final_state = loop {
            sim.advance(Duration::from_millis(50));
            let g = sim.goal(&id, Duration::ZERO).await.unwrap();
            if g.is_final() {
                break g;
            }
            assert!(
                sim.clock().now() < Duration::from_secs(20),
                "drive did not finish"
            );
        };
        assert_eq!(final_state.status, "succeeded", "{final_state:?}");
        let turned = final_state.result["turned_rad"].as_f64().unwrap();
        let moved = final_state.result["moved_m"].as_f64().unwrap();
        assert!((turned - 0.4).abs() < 0.06, "turned={turned}");
        assert!((moved - 0.25).abs() < 0.05, "moved={moved}");
        assert!(
            final_state.result["odom"][0].as_f64().unwrap() < -0.15,
            "backing up should move x negative: {:?}",
            final_state.result
        );
        // Immediately after arrival the base is in its brake window, refusing arm moves and new drives.
        assert!(
            sim.move_ee(Arm::Left, [0.42, 0.15, 0.87], REST_QUAT)
                .await
                .is_err()
        );
        assert!(sim.drive(0.1, 0.0).await.is_err());
        sim.advance(Duration::from_millis(600));
        assert!(
            sim.move_ee(Arm::Left, [0.42, 0.15, 0.87], REST_QUAT)
                .await
                .is_ok()
        );
    }

    #[tokio::test]
    async fn gripper_empty_close_and_open_release_work() {
        let sim = manual_sim();
        // At home pose there is no object within grasp radius: closing yields holding=false.
        let id = sim.grip(Arm::Left, true).await.unwrap();
        sim.advance(Duration::from_secs(2));
        let g = sim.goal(&id, Duration::ZERO).await.unwrap();
        assert_eq!(g.status, "succeeded");
        assert_eq!(g.result["holding"], false);
        assert_eq!(g.result["measured_m"], 0.0);

        // Pick apple, verify lifted, then open gripper and verify it returns to counter height.
        let apple_z0 = sim.find("apple").await.unwrap()[0].pos_base[2];
        let plan = skills::pick(&*sim, "apple").await.unwrap();
        let (tx, mut rx) = mpsc::unbounded_channel();
        let runner = Runner::new(sim.clone(), tx);
        let job = runner.start(runner.epoch(), plan).unwrap();
        loop {
            if let Ok(Event::Ended { job: j, outcome }) = rx.try_recv()
                && j == job
            {
                assert!(matches!(outcome, Outcome::Done { .. }), "{outcome:?}");
                break;
            }
            sim.advance(Duration::from_millis(100));
            tokio::task::yield_now().await;
        }
        let lifted_z = sim.find("apple").await.unwrap()[0].pos_base[2];
        assert!(lifted_z - apple_z0 > 0.10);

        let open_id = sim.grip(Arm::Left, false).await.unwrap();
        sim.advance(Duration::from_secs(2));
        assert_eq!(
            sim.goal(&open_id, Duration::ZERO).await.unwrap().status,
            "succeeded"
        );
        let dropped_z = sim.find("apple").await.unwrap()[0].pos_base[2];
        assert!((dropped_z - apple_z0).abs() < 1e-4);
    }

    fn reach_left() -> crate::skill::Plan {
        skills::reach(Arm::Left, [0.40, 0.15, 0.78], [0.0, 0.5736, 0.0, 0.8192]).unwrap()
    }

    /// Step the manual clock until `job` ends.
    async fn until_end(
        sim: &SimRobot,
        rx: &mut mpsc::UnboundedReceiver<Event>,
        job: u64,
    ) -> Outcome {
        loop {
            while let Ok(event) = rx.try_recv() {
                if let Event::Ended { job: j, outcome } = event
                    && j == job
                {
                    return outcome;
                }
            }
            sim.advance(Duration::from_millis(20));
            tokio::task::yield_now().await;
        }
    }

    /// Step the manual clock until `job` has started its first goal.
    async fn until_moving(sim: &SimRobot) {
        while !sim.commands().iter().any(|c| c.starts_with("move_ee sim-")) {
            sim.advance(Duration::from_millis(20));
            tokio::task::yield_now().await;
        }
    }

    fn sent(sim: &SimRobot, prefix: &str) -> usize {
        sim.commands()
            .iter()
            .filter(|c| c.starts_with(prefix))
            .count()
    }

    fn within_10s<F: std::future::Future>(f: F) -> tokio::time::Timeout<F> {
        tokio::time::timeout(Duration::from_secs(10), f)
    }

    #[tokio::test]
    async fn a_protective_stop_locks_motion_and_confirm_or_a_failed_recover_keep_it() {
        within_10s(async {
            let sim = manual_sim();
            let (tx, mut rx) = mpsc::unbounded_channel();
            let runner = Runner::new(sim.clone(), tx);
            let job = runner.start(runner.epoch(), reach_left()).unwrap();
            until_moving(&sim).await;
            sim.set_faults(Faults {
                protective_stop: true,
                ..Default::default()
            });
            let outcome = until_end(&sim, &mut rx, job).await;
            assert!(
                matches!(&outcome, Outcome::Aborted { error, fault: Some(FaultKind::Recoverable) } if error.contains("protective stop")),
                "{outcome:?}"
            );
            assert!(runner.finish(job));

            // Locked at once; confirm never clears a fault, even once the robot is fine again.
            assert!(runner.blocked().unwrap().contains("recoverable fault"));
            assert!(runner.start(runner.epoch(), reach_left()).is_err());
            assert!(runner.confirm().await.is_err());
            sim.set_faults(Faults::default());
            assert!(runner.confirm().await.is_err());
            assert!(runner.recoverable().unwrap().contains("protective stop"));

            // A recover the driver refuses keeps the lock.
            sim.set_faults(Faults {
                protective_stop: true,
                refuse_recover: true,
                ..Default::default()
            });
            assert!(runner.recover().await.is_err());
            assert!(runner.blocked().is_some());
            assert!(runner.start(runner.epoch(), reach_left()).is_err());
            // An emergency stop meanwhile makes the lock fatal for good.
            sim.set_faults(Faults {
                estop: true,
                ..Default::default()
            });
            assert!(runner.recover().await.is_err());
            assert!(runner.blocked().unwrap().contains("fatal"), "escalated");
            sim.set_faults(Faults::default());
            assert!(runner.recover().await.is_err(), "fatal stays");
            assert_eq!(sent(&sim, "move_ee"), 1, "nothing was retried: {:?}", sim.commands());
        })
        .await
        .expect("timed out");
    }

    #[tokio::test]
    async fn an_approved_recover_unlocks_and_the_next_motion_runs() {
        within_10s(async {
            let sim = manual_sim();
            let (tx, mut rx) = mpsc::unbounded_channel();
            let runner = Runner::new(sim.clone(), tx);
            // A protective stop while idle is found when the next motion is refused.
            sim.set_faults(Faults {
                protective_stop: true,
                ..Default::default()
            });
            let job = runner.start(runner.epoch(), reach_left()).unwrap();
            let outcome = until_end(&sim, &mut rx, job).await;
            assert!(
                matches!(
                    outcome,
                    Outcome::Aborted {
                        fault: Some(FaultKind::Recoverable),
                        ..
                    }
                ),
                "{outcome:?}"
            );
            runner.finish(job);
            assert_eq!(sent(&sim, "move_ee while stopped"), 1);
            assert_eq!(sent(&sim, "move_ee sim-"), 0, "nothing moved");

            runner.recover().await.unwrap();
            assert_eq!(sent(&sim, "recover"), 1);
            assert!(runner.blocked().is_none());
            assert!(runner.recoverable().is_err(), "nothing left to recover");
            let job = runner.start(runner.epoch(), reach_left()).unwrap();
            let outcome = until_end(&sim, &mut rx, job).await;
            assert!(matches!(outcome, Outcome::Done { .. }), "{outcome:?}");
        })
        .await
        .expect("timed out");
    }

    #[tokio::test]
    async fn an_emergency_stop_locks_motion_for_the_rest_of_the_session() {
        within_10s(async {
            let sim = manual_sim();
            let (tx, mut rx) = mpsc::unbounded_channel();
            let runner = Runner::new(sim.clone(), tx);
            let job = runner.start(runner.epoch(), reach_left()).unwrap();
            until_moving(&sim).await;
            sim.set_faults(Faults {
                estop: true,
                ..Default::default()
            });
            let outcome = until_end(&sim, &mut rx, job).await;
            assert!(
                matches!(&outcome, Outcome::Aborted { error, fault: Some(FaultKind::Fatal) } if error.contains("emergency stop")),
                "{outcome:?}"
            );
            runner.finish(job);
            assert!(runner.recoverable().unwrap_err().to_string().contains("fatal"));

            // Released at the robot: still nothing clears it, and the driver is never asked.
            sim.set_faults(Faults::default());
            assert!(runner.recover().await.is_err());
            assert!(runner.confirm().await.is_err());
            assert!(runner.start(runner.epoch(), reach_left()).is_err());
            assert_eq!(sent(&sim, "recover"), 0);
            assert_eq!(sent(&sim, "cancel_goal"), 0, "nothing more was sent");
            assert_eq!(sent(&sim, "move_ee"), 1);
        })
        .await
        .expect("timed out");
    }

    #[tokio::test]
    async fn recover_never_clears_an_unconfirmed_stop() {
        within_10s(async {
            let sim = manual_sim();
            let (tx, _rx) = mpsc::unbounded_channel();
            let runner = Runner::new(sim.clone(), tx);
            runner.start(runner.epoch(), reach_left()).unwrap();
            until_moving(&sim).await;
            sim.set_faults(Faults {
                refuse_cancel: true,
                ..Default::default()
            });
            let stopped = runner.stop().await.unwrap();
            assert!(!stopped.confirmed);
            assert!(runner.recover().await.is_err(), "not a fault");

            // The controller then protective-stops: the lock becomes a fault, and keeps the goal.
            sim.set_faults(Faults {
                refuse_cancel: true,
                protective_stop: true,
                ..Default::default()
            });
            assert!(runner.confirm().await.is_err());
            let why = runner.recoverable().unwrap_err().to_string();
            assert!(why.contains("never confirmed stopped"), "{why}");

            sim.set_faults(Faults::default());
            assert!(runner.recover().await.is_err());
            assert!(runner.confirm().await.is_err());
            assert!(runner.start(runner.epoch(), reach_left()).is_err());
            assert_eq!(sent(&sim, "recover"), 0);
        })
        .await
        .expect("timed out");
    }

    #[tokio::test]
    async fn faults_stop_the_ur_scene_too_and_only_a_protective_stop_recovers() {
        within_10s(async {
            let sim = Arc::new(SimRobot::with_scene(Clock::manual(), SimScene::ur5e()));
            let down = || {
                crate::pack::ur_arm::skills::move_ee(
                    "move_ee",
                    [-0.4, -0.2, 0.25],
                    [0.0, 1.0, 0.0, 0.0],
                )
                .unwrap()
            };
            let (tx, mut rx) = mpsc::unbounded_channel();
            let runner = Runner::new(sim.clone(), tx);

            let job = runner.start(runner.epoch(), down()).unwrap();
            while sent(&sim, "move_ee sim-") == 0 {
                sim.advance(Duration::from_millis(20));
                tokio::task::yield_now().await;
            }
            sim.set_faults(Faults {
                protective_stop: true,
                ..Default::default()
            });
            let outcome = until_end(&sim, &mut rx, job).await;
            assert!(
                matches!(
                    outcome,
                    Outcome::Aborted {
                        fault: Some(FaultKind::Recoverable),
                        ..
                    }
                ),
                "{outcome:?}"
            );
            runner.finish(job);
            let held = sim.state().await.unwrap()["tcp"]["pos"].clone();
            sim.advance(Duration::from_secs(1));
            assert_eq!(
                sim.state().await.unwrap()["tcp"]["pos"],
                held,
                "the arm holds"
            );
            assert!(runner.start(runner.epoch(), down()).is_err());
            runner.recover().await.unwrap();
            let job = runner.start(runner.epoch(), down()).unwrap();
            assert!(matches!(
                until_end(&sim, &mut rx, job).await,
                Outcome::Done { .. }
            ));
            runner.finish(job);

            sim.set_faults(Faults {
                estop: true,
                ..Default::default()
            });
            let job = runner.start(runner.epoch(), down()).unwrap();
            let outcome = until_end(&sim, &mut rx, job).await;
            assert!(
                matches!(
                    outcome,
                    Outcome::Aborted {
                        fault: Some(FaultKind::Fatal),
                        ..
                    }
                ),
                "{outcome:?}"
            );
            sim.set_faults(Faults::default());
            assert!(runner.recover().await.is_err());
            assert_eq!(sent(&sim, "move_ee while stopped"), 1);
            assert_eq!(sent(&sim, "move_ee sim-"), 2, "nothing was retried");
        })
        .await
        .expect("timed out");
    }

    #[tokio::test]
    async fn drawer_scene_pulls_clamps_carries_red_block_and_resets() {
        let sim = SimRobot::with_scene(Clock::manual(), SimScene::g1d_drawer());
        let before = sim.state().await.unwrap();
        assert_eq!(before["drawer"]["name"], "drawer_bottom");
        assert_eq!(before["drawer"]["open_m"], 0.0);
        assert_eq!(before["drawer"]["handle_pos"], json!([0.54, 0.12, 0.72]));
        let block0 = sim.find("red_block").await.unwrap();
        assert_eq!(block0.len(), 1);
        assert_eq!(block0[0].pos_base, [0.46, -0.15, 0.73]);

        // Move left arm to handle, close to grip handle, pull beyond max_open_m -> clamped at 0.22 m.
        let id = sim
            .move_ee(Arm::Left, [0.54, 0.12, 0.72], [0.0, 0.0, 0.0, 1.0])
            .await
            .unwrap();
        sim.advance(Duration::from_secs(12));
        assert_eq!(
            sim.goal(&id, Duration::ZERO).await.unwrap().status,
            "succeeded"
        );
        let id = sim.grip(Arm::Left, true).await.unwrap();
        sim.advance(Duration::from_secs(3));
        let g = sim.goal(&id, Duration::ZERO).await.unwrap();
        assert_eq!(g.status, "succeeded");
        assert_eq!(g.result["holding"], true);
        assert_eq!(sim.state().await.unwrap()["drawer"]["gripped_by"], "left");

        // Attempt pulling past max_open_m (0.22 m -> x = 0.32): clamped to 0.22 m.
        let id = sim
            .move_ee(Arm::Left, [0.25, 0.12, 0.72], [0.0, 0.0, 0.0, 1.0])
            .await
            .unwrap();
        sim.advance(Duration::from_secs(12));
        assert_eq!(
            sim.goal(&id, Duration::ZERO).await.unwrap().status,
            "succeeded"
        );
        let st = sim.state().await.unwrap();
        assert_eq!(st["drawer"]["open_m"], 0.22);
        assert_eq!(st["drawer"]["handle_pos"], json!([0.32, 0.12, 0.72]));

        // Release handle and reset restores drawer and red block.
        let id = sim.grip(Arm::Left, false).await.unwrap();
        sim.advance(Duration::from_secs(3));
        assert_eq!(
            sim.goal(&id, Duration::ZERO).await.unwrap().status,
            "succeeded"
        );
        assert!(sim.state().await.unwrap()["drawer"]["gripped_by"].is_null());

        sim.reset_scene();
        assert_eq!(sim.state().await.unwrap(), before);
        assert_eq!(
            sim.find("red_block").await.unwrap()[0].pos_base,
            block0[0].pos_base
        );
    }

    #[tokio::test]
    async fn supermarket_state_omits_drawer_and_grippers_keys() {
        let super_sim = SimRobot::with_scene(Clock::manual(), SimScene::supermarket());
        let st = super_sim.state().await.unwrap();
        assert!(
            st.get("drawer").is_none(),
            "supermarket state must not include `drawer`: {st}"
        );
        assert!(
            st.get("grippers").is_none(),
            "supermarket state must not include `grippers`: {st}"
        );

        let drawer_sim = SimRobot::with_scene(Clock::manual(), SimScene::g1d_drawer());
        let dst = drawer_sim.state().await.unwrap();
        assert!(dst.get("drawer").is_some());
        assert!(dst.get("grippers").is_some());
    }

    #[test]
    fn invalid_drawer_scenes_fail_closed() {
        for bad in [
            json!({"profile": "g1d", "drawer": {"name": "", "handle_closed_pos": [0.54, 0.12, 0.72], "max_open_m": 0.22, "interior_offset_x": 0.1, "interior_z": 0.7, "interior_half_xy": [0.08, 0.09]}}),
            json!({"profile": "g1d", "drawer": {"name": "d", "handle_closed_pos": [0.54, 0.12, 0.72], "max_open_m": 0.0, "interior_offset_x": 0.1, "interior_z": 0.7, "interior_half_xy": [0.08, 0.09]}}),
            json!({"profile": "g1d", "drawer": {"name": "d", "handle_closed_pos": [0.54, 0.12, 0.72], "max_open_m": 0.22, "initial_open_m": 0.3, "interior_offset_x": 0.1, "interior_z": 0.7, "interior_half_xy": [0.08, 0.09]}}),
            json!({"profile": "g1d", "drawer": {"name": "d", "handle_closed_pos": [0.54, 0.12, 0.72], "max_open_m": 0.50, "interior_offset_x": 0.1, "interior_z": 0.7, "interior_half_xy": [0.08, 0.09]}}),
        ] {
            assert!(
                serde_json::from_value::<SimScene>(bad.clone()).is_err(),
                "{bad}"
            );
        }
    }
}
