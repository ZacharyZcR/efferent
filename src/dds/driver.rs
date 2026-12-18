//! `DdsRobot`: arm motion over Unitree's low-level DDS interface (rt/lowcmd, rt/lowstate), the same messages
//! the real robot takes. A fast loop on its own thread sends one command per robot state; motion goals are
//! joint trajectories in robot time (the state's tick), so a simulator slower than real time does not speed
//! them up.
//!
//! Hold means the fast loop keeps sending the current setpoint, never that it stops sending. A cancelled goal
//! freezes its arm at the setpoint of that instant, velocity target zero. An aborted goal (follow error, timeout)
//! holds the measured pose; lost robot state aborts every goal and freezes the setpoints. Another program
//! writing rt/lowcmd refuses the start, or stops the driver.
//!
//! There is no collision avoidance: the TCP moves on a straight line, but nothing checks what the arm or the
//! gripper sweeps through.
//!
//! The base: base velocity (rt/cmd_vel_no_limit) is published only while a drive runs, closed loop on the
//! odometry; every end of a drive sends 0.5 s of zero velocity, then nothing. No obstacle detection.

use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use serde_json::{Value, json};

use super::g1d::{Body, Posture, side};
use super::msg::{
    self, DEX1, DEX1_FULL_WIDTH, DEX1_OPEN_Q, LEFT_ARM, LowCmd, MOTORS, RIGHT_ARM, Targets,
    WAIST_YAW,
};
use super::rig::{Rig, moved};
use crate::Error;
use crate::base::{self, Cmd, Leg, Odom, Stall};
use crate::driver::{Capabilities, Observation, parse_field};
use crate::kin::Pose;
use crate::log::Log;
use crate::pack::g1d_supermarket::skills::WORKSPACE;
use crate::robot::{Arm, Camera, GoalState, IsaacLauncher, SceneObject, g1d_capabilities};
use crate::teleimager::Teleimager;
use crate::vision::Snapshot;

/// The robot's state as the driver needs it.
#[derive(Clone, Copy, Debug)]
pub struct BodyState {
    pub q: [f32; MOTORS],
    pub dq: [f32; MOTORS],
    /// Robot time [ms] (the simulator: simulated time).
    pub tick: u32,
    pub mode_machine: u8,
    /// Lift height [m] (rt/hispeed_state).
    pub lift: f64,
    /// Waist pitch [rad] (rt/waistpitchstate).
    pub waist_pitch: f64,
    /// Base odometry (rt/slamware_ros_sdk_server_node/odom), when a fresh one is there.
    pub odom: Option<Odom>,
}

/// The DDS link to the robot.
pub trait Bus: Send + 'static {
    /// The newest state, waiting up to `timeout` for one newer than the last returned.
    fn recv(&mut self, timeout: Duration) -> Option<BodyState>;
    fn send(&mut self, cmd: &LowCmd) -> Result<(), Error>;
    /// rt/lowcmd messages from other programs since the last call.
    fn foreign_commands(&mut self) -> u32;
    /// Publish a base velocity on rt/cmd_vel_no_limit [m/s, rad/s].
    fn send_base(&mut self, lin: f64, ang: f64) -> Result<(), Error>;
    /// rt/cmd_vel_no_limit messages from other programs since the last call.
    fn foreign_base(&mut self) -> u32;
}

/// Without hardware mode, only the simulator: domain 1 on the loopback interface, as unitree_sim_isaaclab runs it.
pub fn check_simulator(domain: u32, iface: &str) -> Result<(), Error> {
    if domain == 1 && iface == "lo" {
        Ok(())
    } else {
        Err(Error::new(
            "the DDS driver only drives the simulator (domain 1 on lo) unless hardware mode is acknowledged (--hardware-ack)",
        ))
    }
}

/// The driver's configuration for DDS `domain` on `iface`: the simulator lock with the default configuration, or,
/// only in hardware mode, any domain and interface under `hardware`'s limits.
pub fn configure(
    domain: u32,
    iface: &str,
    hardware: Option<&HardwareGuardrails>,
) -> Result<Config, Error> {
    match hardware {
        None => check_simulator(domain, iface).map(|()| Config::default()),
        Some(limits) => limits.apply(Config::default()),
    }
}

/// Hardware mode (`--hardware-ack`): the limits the driver runs under. Every speed and acceleration must be
/// positive and at most [`HardwareGuardrails::CEILING`]'s, the workspace inside the ceiling's; anything else is
/// refused, never clamped.
#[derive(Clone, Debug, PartialEq, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HardwareGuardrails {
    /// Peak joint speed [rad/s] and acceleration [rad/s²].
    pub max_speed: f64,
    pub max_accel: f64,
    /// Peak TCP speed [m/s] and acceleration [m/s²], and TCP rotation rate [rad/s] along a line.
    pub lin_speed: f64,
    pub lin_accel: f64,
    pub ang_speed: f64,
    /// Every `move_ee` target must lie in this box, base frame [m]: `[[x_min, x_max], [y_min, y_max], [z_min, z_max]]`.
    pub workspace: [(f64, f64); 3],
}

impl HardwareGuardrails {
    /// The most hardware mode allows; the workspace is the G1-D skills' box.
    pub const CEILING: Self = Self {
        max_speed: 0.5,
        max_accel: 1.0,
        lin_speed: 0.1,
        lin_accel: 0.25,
        ang_speed: 0.5,
        workspace: WORKSPACE,
    };

    /// The default in hardware mode.
    pub const CONSERVATIVE: Self = Self {
        max_speed: 0.3,
        max_accel: 0.5,
        lin_speed: 0.05,
        lin_accel: 0.1,
        ang_speed: 0.3,
        workspace: WORKSPACE,
    };

    /// Every limit positive and within the ceiling; every workspace range non-empty and inside the ceiling's.
    pub fn check(&self) -> Result<(), Error> {
        let c = Self::CEILING;
        for (name, v, max) in [
            ("max_speed", self.max_speed, c.max_speed),
            ("max_accel", self.max_accel, c.max_accel),
            ("lin_speed", self.lin_speed, c.lin_speed),
            ("lin_accel", self.lin_accel, c.lin_accel),
            ("ang_speed", self.ang_speed, c.ang_speed),
        ] {
            if !(v > 0.0 && v <= max) {
                return Err(Error::new(format!(
                    "hardware limit {name}={v} is outside (0, {max}]"
                )));
            }
        }
        for (axis, ((lo, hi), (min, max))) in
            self.workspace.into_iter().zip(c.workspace).enumerate()
        {
            if !(min <= lo && lo < hi && hi <= max) {
                return Err(Error::new(format!(
                    "hardware workspace {}=[{lo}, {hi}] is not a range inside [{min}, {max}]",
                    ["x", "y", "z"][axis]
                )));
            }
        }
        Ok(())
    }

    /// `cfg` under these limits: no speed or acceleration above them, every target inside the workspace.
    pub fn apply(&self, cfg: Config) -> Result<Config, Error> {
        self.check()?;
        Ok(Config {
            max_speed: cfg.max_speed.min(self.max_speed),
            max_accel: cfg.max_accel.min(self.max_accel),
            lin_speed: cfg.lin_speed.min(self.lin_speed),
            lin_accel: cfg.lin_accel.min(self.lin_accel),
            ang_speed: cfg.ang_speed.min(self.ang_speed),
            workspace: Some(self.workspace),
            ..cfg
        })
    }
}

#[derive(Clone, Debug)]
pub struct Config {
    /// No new state for this long: the state is lost.
    pub stale: Duration,
    /// Peak joint speed of a trajectory [rad/s].
    pub max_speed: f64,
    /// Peak joint acceleration of a trajectory [rad/s²] (the simulator: unbounded).
    pub max_accel: f64,
    /// Peak TCP speed [m/s] and rotation rate [rad/s] along a line.
    pub lin_speed: f64,
    pub ang_speed: f64,
    /// Peak TCP acceleration along a line [m/s²] (the simulator: unbounded).
    pub lin_accel: f64,
    /// Every `move_ee` target must lie in this box, base frame [m] (the simulator: no box).
    pub workspace: Option<[(f64, f64); 3]>,
    /// IK keeps every joint this far inside its limits [rad].
    pub limit_margin: f64,
    pub tol_mm: f64,
    pub tol_deg: f64,
    /// Within tolerance this long [ms robot time]: succeeded.
    pub settle_ms: u32,
    /// After the trajectory ends, at most this long to settle [ms robot time].
    pub timeout_ms: u32,
    /// Measured arm joint this far from its setpoint [rad]: aborted.
    pub max_follow: f64,
    /// Gripper motion: ramp, then still (motor speed below 0.05/s) this long, at most `grip_timeout_ms`.
    pub grip_ramp_ms: u32,
    pub grip_still_ms: u32,
    pub grip_timeout_ms: u32,
    /// Look for other rt/lowcmd writers this long before taking over.
    pub conflict_window: Duration,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            stale: Duration::from_secs(3),
            max_speed: 0.6,
            max_accel: f64::INFINITY,
            lin_speed: 0.1,
            ang_speed: 0.6,
            lin_accel: f64::INFINITY,
            workspace: None,
            limit_margin: 0.05,
            tol_mm: 5.0,
            tol_deg: 2.0,
            settle_ms: 300,
            timeout_ms: 5_000,
            max_follow: 0.5,
            grip_ramp_ms: 1000,
            grip_still_ms: 300,
            grip_timeout_ms: 8000,
            conflict_window: Duration::from_secs(1),
        }
    }
}

const ARMS: [Arm; 2] = [Arm::Left, Arm::Right];
const SLOTS: [[usize; 7]; 2] = [LEFT_ARM, RIGHT_ARM];
/// Below this joint speed [rad/s] an arm counts as still.
const STILL: f32 = 0.05;
const KEPT_GOALS: usize = 50;
/// Integral gain of the settling correction [1/s] and its limit [rad].
const BIAS_GAIN: f64 = 2.0;
const MAX_BIAS: f64 = 0.15;
/// `Goal::arm` of a drive goal.
const BASE: usize = 2;
/// Zero velocity after every drive [ms robot time], at most `BRAKE_WALL` of wall time.
const BRAKE_MS: u32 = 500;
const BRAKE_WALL: Duration = Duration::from_secs(2);
/// Stall check: what was commanded against what the odometry moved, per stretch of this much robot time [ms].
const STALL_STRETCH_MS: u32 = 500;
/// Another program commanded the base this recently: no drive starts.
const BASE_QUIET: Duration = Duration::from_secs(2);

struct Goal {
    arm: usize,
    status: &'static str,
    message: String,
    target: Option<Pose>,
    err: Option<(f64, f64)>,
    result: Value,
}

/// A straight TCP line as joint waypoints (IK at evenly spaced poses), timed by a quintic (minimum-jerk) profile
/// in robot time.
#[derive(Clone)]
struct Motion {
    goal: u64,
    /// At least two: the start, then one per step along the line.
    path: Vec<[f64; 7]>,
    /// When each point of `path` is reached, as a fraction of the motion (0 .. 1, rising).
    time: Vec<f64>,
    t0: u32,
    duration_ms: f64,
    settled_since: Option<u32>,
}

impl Motion {
    fn at(&self, tick: u32) -> [f64; 7] {
        let s = (f64::from(tick.wrapping_sub(self.t0)) / self.duration_ms).clamp(0.0, 1.0);
        let x = s * s * s * (10.0 - 15.0 * s + 6.0 * s * s);
        let i = self
            .time
            .partition_point(|&t| t <= x)
            .clamp(1, self.path.len() - 1)
            - 1;
        let f = ((x - self.time[i]) / (self.time[i + 1] - self.time[i])).clamp(0.0, 1.0);
        let (a, b) = (self.path[i], self.path[i + 1]);
        std::array::from_fn(|j| a[j] + f * (b[j] - a[j]))
    }

    fn end(&self) -> [f64; 7] {
        self.path[self.path.len() - 1]
    }
}

/// Steps along a straight TCP line: at most this far [m] or this much rotation [rad] apart.
const PATH_STEP: (f64, f64) = (0.005, 0.035);
/// A joint moving more than this [rad] between two steps: the step is solved again in parts ([`continuous`]).
const MAX_JOINT_STEP: f64 = 0.2;
/// A steep step is solved again in this many parts.
const REFINE: usize = 8;

#[derive(Clone, Copy)]
struct Grip {
    goal: u64,
    from: f64,
    to: f64,
    t0: u32,
    still_since: Option<u32>,
}

/// The base driving one `drive` goal: its legs are planned from the odometry when it starts (after any brake).
struct Drive {
    goal: u64,
    forward_m: f64,
    turn_rad: f64,
    start: Option<Odom>,
    legs: Vec<Leg>,
    leg: usize,
    stall: Stall,
    /// The current stall stretch: robot time and odometry when it began, and what was commanded since.
    stretch: Option<(u32, Odom)>,
    commanded: f64,
    tick: u32,
}

/// Zero base velocity since this tick / instant.
struct Brake {
    tick: u32,
    since: Instant,
}

/// After a cancel: when did the arm stop moving?
struct Watch {
    arm: usize,
    goal: u64,
    since: Instant,
    tick: u32,
}

/// The driver's state, advanced once per fast-loop cycle by `step`.
struct Core {
    body: Arc<Body>,
    cfg: Config,
    state: BodyState,
    fresh: Instant,
    /// What is sent: the plan plus `bias`.
    setpoint: [[f64; 7]; 2],
    /// Integrated joint error while settling on a goal [rad].
    bias: [[f64; 7]; 2],
    last_tick: u32,
    motion: [Option<Motion>; 2],
    waist_yaw: f64,
    grip_q: [f64; 2],
    grip: [Option<Grip>; 2],
    goals: BTreeMap<u64, Goal>,
    next_goal: u64,
    fault: Option<String>,
    stepped: u64,
    sent: u64,
    base_stepped: u64,
    base_sent: u64,
    watch: Option<Watch>,
    events: Vec<(&'static str, Value)>,
    drive: Option<Drive>,
    brake: Option<Brake>,
    /// The base velocity to publish this cycle; nothing when `None`.
    twist: Option<(f64, f64)>,
    foreign_base: Option<Instant>,
}

fn arm_q(st: &BodyState, arm: usize) -> [f64; 7] {
    SLOTS[arm].map(|s| f64::from(st.q[s]))
}

fn posture(st: &BodyState) -> Posture {
    Posture {
        lift: st.lift,
        waist_pitch: st.waist_pitch,
        waist_yaw: f64::from(st.q[WAIST_YAW]),
    }
}

fn goal_id(n: u64) -> String {
    format!("dds-{n}")
}

fn parse_id(id: &str) -> Result<u64, Error> {
    id.strip_prefix("dds-")
        .and_then(|n| n.parse().ok())
        .ok_or_else(|| Error::new(format!("unknown goal {id}")))
}

impl Core {
    fn new(body: Arc<Body>, cfg: Config, st: BodyState) -> Self {
        Core {
            body,
            cfg,
            fresh: Instant::now(),
            setpoint: [arm_q(&st, 0), arm_q(&st, 1)],
            bias: [[0.0; 7]; 2],
            last_tick: st.tick,
            motion: [None, None],
            waist_yaw: f64::from(st.q[WAIST_YAW]),
            grip_q: DEX1.map(|s| f64::from(st.q[s])),
            grip: [None, None],
            goals: BTreeMap::new(),
            next_goal: 1,
            fault: None,
            stepped: 0,
            sent: 0,
            base_stepped: 0,
            base_sent: 0,
            watch: None,
            events: Vec::new(),
            drive: None,
            brake: None,
            twist: None,
            foreign_base: None,
            state: st,
        }
    }

    fn finish(&mut self, id: u64, status: &'static str, message: String) {
        if let Some(g) = self.goals.get_mut(&id) {
            g.status = status;
            g.message = message;
        }
    }

    fn prune_goals(&mut self) {
        while self.goals.len() > KEPT_GOALS {
            let Some(&id) = self
                .goals
                .iter()
                .find(|(_, g)| g.status != "executing")
                .map(|(k, _)| k)
            else {
                break;
            };
            self.goals.remove(&id);
        }
    }

    fn tcp_error(&self, arm: usize, target: &Pose) -> (f64, f64) {
        let q = self.body.q(
            &posture(&self.state),
            &[arm_q(&self.state, 0), arm_q(&self.state, 1)],
        );
        let (pos, rot) = self.body.tcp(&q, ARMS[arm]).error_to(target);
        (pos * 1e3, rot.to_degrees())
    }

    /// End an arm's motion: aborted, holding the measured pose.
    fn abort(&mut self, arm: usize, message: String) {
        if let Some(m) = self.motion[arm].take() {
            self.finish(m.goal, "aborted", message);
        }
        self.setpoint[arm] = arm_q(&self.state, arm);
        self.bias[arm] = [0.0; 7];
    }

    /// Another program writes rt/lowcmd: stop commanding, end every goal.
    fn conflict(&mut self) {
        if self.fault.is_some() {
            return;
        }
        let why = "another program publishes rt/lowcmd: the DDS driver stopped commanding";
        for arm in 0..2 {
            if let Some(m) = self.motion[arm].take() {
                self.finish(m.goal, "aborted", why.into());
            }
            if let Some(g) = self.grip[arm].take() {
                self.finish(g.goal, "aborted", why.into());
            }
        }
        self.end_drive("aborted", why.into());
        self.fault = Some(why.into());
        self.events
            .push(("dds_conflict", json!({"tick": self.state.tick})));
    }

    /// End the drive, if any, and brake.
    fn end_drive(&mut self, status: &'static str, message: String) {
        let Some(d) = self.drive.take() else {
            return;
        };
        let at = self.state.odom.or(d.start);
        if let Some(g) = self.goals.get_mut(&d.goal) {
            g.status = status;
            g.message = message;
            if let (Some(start), Some(at)) = (d.start, at) {
                g.result = base::report(start, at);
            }
        }
        self.brake = Some(Brake {
            tick: self.state.tick,
            since: Instant::now(),
        });
        self.events.push((
            "dds_base_end",
            json!({"goal": goal_id(d.goal), "status": status, "tick": self.state.tick}),
        ));
    }

    /// Another program commands the base: end the drive without braking (never fight another sender).
    fn base_conflict(&mut self, now: Instant) {
        self.foreign_base = Some(now);
        if self.drive.is_some() {
            self.end_drive(
                "aborted",
                "another program publishes rt/cmd_vel_no_limit: the drive stopped".into(),
            );
        }
        self.brake = None;
    }

    /// The base part of a cycle: brake, or drive, or publish nothing.
    fn base_step(&mut self, now: Instant) {
        self.twist = None;
        if let Some(b) = &self.brake {
            if self.state.tick.wrapping_sub(b.tick) < BRAKE_MS
                && now.duration_since(b.since) < BRAKE_WALL
            {
                self.twist = Some((0.0, 0.0));
                return;
            }
            self.brake = None;
        }
        let Some(mut d) = self.drive.take() else {
            return;
        };
        let next = self.drive_cmd(&mut d, now);
        self.drive = Some(d);
        match next {
            Ok(twist) => self.twist = Some(twist),
            Err((status, why)) => {
                self.end_drive(status, why);
                self.twist = Some((0.0, 0.0));
            }
        }
    }

    /// The velocity for this cycle, or how the drive ended.
    fn drive_cmd(&self, d: &mut Drive, now: Instant) -> Result<(f64, f64), (&'static str, String)> {
        let at = match self.state.odom {
            Some(at) if now.duration_since(self.fresh) <= self.cfg.stale => at,
            _ => return Err(("aborted", "base odometry lost".into())),
        };
        let tick = self.state.tick;
        if d.start.is_none() {
            d.start = Some(at);
            d.legs = Leg::plan(at, d.forward_m, d.turn_rad);
            d.tick = tick;
        }
        loop {
            let Some(&leg) = d.legs.get(d.leg) else {
                return Err(("succeeded", "arrived".into()));
            };
            let (t0, from) = *d.stretch.get_or_insert((tick, at));
            if tick.wrapping_sub(t0) >= STALL_STRETCH_MS {
                d.stall.push(d.commanded, from);
                (d.stretch, d.commanded) = (Some((tick, at)), 0.0);
                if let Some(why) = d.stall.blocked(leg, at) {
                    return Err(("aborted", why));
                }
                if d.stall.count() >= base::MAX_SEGMENTS {
                    let why = format!("{} did not arrive in time", leg.name());
                    return Err(("aborted", why));
                }
            }
            match leg.command(at) {
                Cmd::Arrived => {
                    d.leg += 1;
                    (d.stall, d.stretch, d.commanded, d.tick) = (Stall::default(), None, 0.0, tick);
                    if let Some(next) = d.legs.get_mut(d.leg) {
                        *next = next.restart(at);
                    }
                }
                Cmd::Wait => {
                    d.tick = tick;
                    return Ok((0.0, 0.0));
                }
                Cmd::Go { lin, ang, .. } => {
                    let dt = f64::from(tick.wrapping_sub(d.tick)) / 1e3;
                    d.tick = tick;
                    d.commanded += (lin.abs() + ang.abs()) * dt;
                    return Ok((lin, ang));
                }
            }
        }
    }

    fn start_drive(
        &mut self,
        forward_m: f64,
        turn_rad: f64,
        now: Instant,
    ) -> Result<String, Error> {
        base::check(forward_m, turn_rad).map_err(|why| Error::new(format!("drive: {why}")))?;
        self.ready()?;
        if self.motion.iter().any(Option::is_some) || self.grip.iter().any(Option::is_some) {
            return Err(Error::new(
                "drive: an arm or gripper is moving; wait for it or stop it first",
            ));
        }
        if self.state.odom.is_none() {
            return Err(Error::new(
                "drive: no base odometry (rt/slamware_ros_sdk_server_node/odom)",
            ));
        }
        // A running drive is preempted (it brakes, then the new one starts); a braking base refuses a new one.
        if self.drive.is_none() && self.brake.is_some() {
            return Err(Error::new(
                "drive: the base is braking; wait for it to stop first",
            ));
        }
        if self
            .foreign_base
            .is_some_and(|t| now.duration_since(t) < BASE_QUIET)
        {
            return Err(Error::new(
                "drive: another program publishes rt/cmd_vel_no_limit",
            ));
        }
        self.end_drive("preempted", "preempted by a newer drive".into());
        let id = self.next_goal;
        self.next_goal += 1;
        self.drive = Some(Drive {
            goal: id,
            forward_m,
            turn_rad,
            start: None,
            legs: Vec::new(),
            leg: 0,
            stall: Stall::default(),
            stretch: None,
            commanded: 0.0,
            tick: self.state.tick,
        });
        self.goals.insert(
            id,
            Goal {
                arm: BASE,
                status: "executing",
                message: String::new(),
                target: None,
                err: None,
                result: Value::Null,
            },
        );
        self.prune_goals();
        Ok(goal_id(id))
    }

    /// Arm and gripper goals wait for the base.
    /// Arm and gripper goals are refused while the base drives or brakes.
    fn base_idle(&self, what: &str) -> Result<(), Error> {
        if self.drive.is_some() {
            return Err(Error::new(format!(
                "{what}: the base is driving; wait for it or stop it first"
            )));
        }
        if self.brake.is_some() {
            return Err(Error::new(format!(
                "{what}: the base is braking; wait for it to stop first"
            )));
        }
        Ok(())
    }

    /// One fast-loop cycle: take the new state (if any), advance goals and grippers, build the command.
    fn step(&mut self, new: Option<BodyState>, now: Instant) -> Option<LowCmd> {
        if self.fault.is_some() {
            if let Some(st) = new {
                self.state = st;
                self.fresh = now;
            }
            self.base_step(now);
            return None;
        }
        match new {
            Some(st) => {
                self.state = st;
                self.fresh = now;
            }
            None if now.duration_since(self.fresh) > self.cfg.stale => {
                // keep the setpoints frozen where they are; nothing new can be measured
                for arm in 0..2 {
                    if let Some(m) = self.motion[arm].take() {
                        self.finish(
                            m.goal,
                            "aborted",
                            "robot state lost: holding the last setpoint".into(),
                        );
                        self.events
                            .push(("dds_stale", json!({"goal": goal_id(m.goal)})));
                    }
                    if let Some(g) = self.grip[arm].take() {
                        self.finish(
                            g.goal,
                            "aborted",
                            "robot state lost: holding the last setpoint".into(),
                        );
                        self.events
                            .push(("dds_stale", json!({"goal": goal_id(g.goal)})));
                    }
                }
            }
            None => {}
        }
        let tick = self.state.tick;
        self.base_step(now);
        for arm in 0..2 {
            self.advance(arm, tick);
        }
        self.advance_grips(tick);
        self.last_tick = tick;
        self.check_still(now);

        let q = self.body.q(
            &posture(&self.state),
            &[arm_q(&self.state, 0), arm_q(&self.state, 1)],
        );
        let targets = Targets {
            arm: self.setpoint,
            arm_tau: self.body.gravity(&q),
            waist_yaw: self.waist_yaw,
            grip_q: self.grip_q,
        };
        Some(msg::lowcmd(
            &self.state.q,
            self.state.mode_machine,
            &targets,
        ))
    }

    fn advance(&mut self, arm: usize, tick: u32) {
        let Some(mut m) = self.motion[arm].clone() else {
            return;
        };
        let plan = m.at(tick);
        let measured = arm_q(&self.state, arm);
        let elapsed = f64::from(tick.wrapping_sub(m.t0));
        if elapsed >= m.duration_ms {
            // Settling: integrate the joint error into the bias (friction and bias torques the feed-forward
            // does not know about would otherwise leave the arm short of the goal).
            let dt = f64::from(tick.wrapping_sub(self.last_tick)) / 1e3;
            for (b, (goal, now)) in self.bias[arm].iter_mut().zip(m.end().iter().zip(&measured)) {
                *b = (*b + BIAS_GAIN * dt * (goal - now)).clamp(-MAX_BIAS, MAX_BIAS);
            }
        }
        self.setpoint[arm] = std::array::from_fn(|j| plan[j] + self.bias[arm][j]);
        let (j, follow) = (0..7)
            .map(|j| (j, (measured[j] - plan[j]).abs()))
            .fold((0, 0.0), |a, b| if b.1 > a.1 { b } else { a });
        if follow > self.cfg.max_follow {
            return self.abort(
                arm,
                format!("follow error {follow:.2} rad at arm joint {j}: holding"),
            );
        }
        if elapsed < m.duration_ms {
            return;
        }
        let target = self.goals[&m.goal].target.unwrap();
        let (pos, rot) = self.tcp_error(arm, &target);
        if let Some(g) = self.goals.get_mut(&m.goal) {
            g.err = Some((pos, rot));
        }
        if pos <= self.cfg.tol_mm && rot <= self.cfg.tol_deg {
            let since = *m.settled_since.get_or_insert(tick);
            if tick.wrapping_sub(since) >= self.cfg.settle_ms {
                self.motion[arm] = None; // the setpoint (goal + bias) stays
                return self.finish(m.goal, "succeeded", "reached: holding".into());
            }
        } else {
            m.settled_since = None;
        }
        if elapsed > m.duration_ms + f64::from(self.cfg.timeout_ms) {
            return self.abort(
                arm,
                format!("did not settle: {pos:.1} mm / {rot:.1} deg off, holding"),
            );
        }
        self.motion[arm] = Some(m);
    }

    fn advance_grips(&mut self, tick: u32) {
        for (g, slot) in DEX1.into_iter().enumerate() {
            let Some(mut grip) = self.grip[g] else {
                continue;
            };
            let t = tick.wrapping_sub(grip.t0);
            let s = (f64::from(t) / f64::from(self.cfg.grip_ramp_ms)).min(1.0);
            self.grip_q[g] = grip.from + s * (grip.to - grip.from);
            let mut done = false;
            if s >= 1.0 && self.state.dq[slot].abs() < STILL {
                let since = *grip.still_since.get_or_insert(tick);
                done = tick.wrapping_sub(since) >= self.cfg.grip_still_ms;
            } else {
                grip.still_since = None;
            }
            done |= t > self.cfg.grip_ramp_ms + self.cfg.grip_timeout_ms;
            if done {
                let width = |q: f64| (q / DEX1_OPEN_Q * DEX1_FULL_WIDTH * 1e4).round() / 1e4;
                let measured = width(f64::from(self.state.q[slot]));
                let commanded = width(grip.to);
                let result = json!({
                    "commanded_m": commanded,
                    "measured_m": measured,
                    "holding": measured - commanded > 0.003,
                });
                if let Some(goal) = self.goals.get_mut(&grip.goal) {
                    goal.result = result;
                }
                self.finish(
                    grip.goal,
                    "succeeded",
                    format!("gripper at {measured:.4} m"),
                );
                self.grip[g] = None;
            } else {
                self.grip[g] = Some(grip);
            }
        }
    }

    fn check_still(&mut self, now: Instant) {
        let Some(w) = &self.watch else { return };
        let speed = SLOTS[w.arm]
            .iter()
            .map(|&s| self.state.dq[s].abs())
            .fold(0.0, f32::max);
        if speed < STILL {
            self.events.push((
                "dds_still",
                json!({"goal": goal_id(w.goal), "after_cancel_ms": now.duration_since(w.since).as_secs_f64() * 1e3,
                       "robot_ms": self.state.tick.wrapping_sub(w.tick)}),
            ));
            self.watch = None;
        }
    }

    fn ready(&self) -> Result<(), Error> {
        if let Some(f) = &self.fault {
            return Err(Error::new(f.clone()));
        }
        if self.fresh.elapsed() > self.cfg.stale {
            return Err(Error::new("no fresh robot state"));
        }
        Ok(())
    }

    /// IK for the pose at step `k` of `steps` along a line, near the arm's values in `q`; `q` takes the solution.
    fn reach_on_line(
        &self,
        arm: Arm,
        q: &mut [f64],
        pose: &Pose,
        k: usize,
        steps: usize,
    ) -> Result<[f64; 7], Error> {
        let sol = self
            .body
            .ik_near(arm, q, pose, self.cfg.limit_margin)
            .map_err(|e| {
                Error::new(format!(
                    "pose out of reach along a straight line ({:.0}% of the way: {:.0} mm / {:.0} deg off): nothing moved",
                    100.0 * k as f64 / steps as f64, e.pos_mm, e.rot_deg
                ))
            })?;
        self.body.set_arm(q, arm, &sol);
        Ok(sol)
    }

    fn move_to(&mut self, arm: Arm, target: Pose) -> Result<String, Error> {
        inside(self.cfg.workspace, target.p)?;
        self.ready()?;
        self.base_idle("move_ee")?;
        let a = side(arm);
        // The new line starts where the old plan is now; the bias carries over, so the command is continuous.
        let q0: [f64; 7] = std::array::from_fn(|j| self.setpoint[a][j] - self.bias[a][j]);
        let mut arms = self.setpoint;
        arms[a] = q0;
        let mut q = self.body.q(&posture(&self.state), &arms);
        let start = self.body.tcp(&q, arm);
        let (dist, angle) = start.error_to(&target);
        let steps = ((dist / PATH_STEP.0).max(angle / PATH_STEP.1).ceil() as usize).clamp(1, 400);
        let mut path = vec![q0];
        let mut along = vec![0.0]; // where each point is on the line [steps]
        let at = |f: f64| start.interpolate(&target, f / steps as f64);
        for k in 1..=steps {
            let prev = path[path.len() - 1];
            let sol = self.reach_on_line(arm, &mut q, &at(k as f64), k, steps)?;
            if joint_step(&prev, &sol) <= MAX_JOINT_STEP {
                path.push(sol);
                along.push(k as f64);
                continue;
            }
            // A steep but continuous stretch (a joint just reached its margin) shrinks when cut finer; a jump to
            // another branch, or a singularity, does not.
            self.body.set_arm(&mut q, arm, &prev);
            let mut fine = Vec::with_capacity(REFINE);
            for i in 1..=REFINE {
                let f = (k - 1) as f64 + i as f64 / REFINE as f64;
                fine.push(self.reach_on_line(arm, &mut q, &at(f), k, steps)?);
                along.push(f);
            }
            if !continuous(&prev, &fine) {
                return Err(Error::new(format!(
                    "the straight line jumps to another arm configuration ({:.2} rad in one step, near a singularity): nothing moved",
                    joint_step(&prev, &sol)
                )));
            }
            path.extend(fine);
        }
        if let Some(old) = self.motion[a].take() {
            self.finish(old.goal, "preempted", "preempted by a newer goal".into());
        }
        // Each step takes as long as its slowest limit needs: joint speed, TCP speed, TCP rotation rate.
        let cfg = &self.cfg;
        let line_ms = 1e3 * (dist / cfg.lin_speed).max(angle / cfg.ang_speed) / steps as f64;
        let mut time = vec![0.0];
        for (w, f) in path.windows(2).zip(along.windows(2)) {
            let ms = (1e3 * joint_step(&w[0], &w[1]) / cfg.max_speed).max((f[1] - f[0]) * line_ms);
            time.push(time[time.len() - 1] + ms.max(1e-6));
        }
        let total = time[time.len() - 1];
        time.iter_mut().for_each(|t| *t /= total);
        let duration_ms = profile_ms(total, cfg);
        let q1 = path[path.len() - 1];
        let id = self.next_goal;
        self.next_goal += 1;
        self.events.push((
            "dds_goal",
            json!({"goal": goal_id(id), "arm": arm.name(), "q0": q0.map(|v| (v * 1e3).round() / 1e3),
                   "q1": q1.map(|v| (v * 1e3).round() / 1e3), "duration_ms": duration_ms.round()}),
        ));
        self.motion[a] = Some(Motion {
            goal: id,
            path,
            time,
            t0: self.state.tick,
            duration_ms,
            settled_since: None,
        });
        self.goals.insert(
            id,
            Goal {
                arm: a,
                status: "executing",
                message: String::new(),
                target: Some(target),
                err: None,
                result: Value::Null,
            },
        );
        self.prune_goals();
        Ok(goal_id(id))
    }

    /// Freeze the goal's arm or gripper at its current setpoint. Returns the final status, whether it is a base
    /// goal, and the confirmed-sent frame sequence to wait for when an active goal was stopped.
    fn cancel(
        &mut self,
        id: u64,
        now: Instant,
    ) -> Result<(&'static str, bool, Option<u64>), Error> {
        let g = self
            .goals
            .get(&id)
            .ok_or_else(|| Error::new(format!("unknown goal {}", goal_id(id))))?;
        let arm = g.arm;
        if arm == BASE {
            let wait = if self.drive.as_ref().is_some_and(|d| d.goal == id) {
                self.end_drive("canceled", "canceled: the base brakes".into());
                Some(self.base_stepped + 1)
            } else {
                None
            };
            return Ok((self.goals[&id].status, true, wait));
        }
        let mut wait = None;
        if self.motion[arm].as_ref().is_some_and(|m| m.goal == id) {
            self.motion[arm] = None; // the setpoint stays where the last frame put it
            self.finish(id, "canceled", "canceled: the arm holds where it is".into());
            self.watch = Some(Watch {
                arm,
                goal: id,
                since: now,
                tick: self.state.tick,
            });
            self.events.push((
                "dds_freeze",
                json!({"goal": goal_id(id), "tick": self.state.tick}),
            ));
            wait = Some(self.stepped + 1);
        } else if self.grip[arm].as_ref().is_some_and(|gr| gr.goal == id) {
            self.grip[arm] = None; // grip_q stays where the last frame put it
            self.finish(
                id,
                "canceled",
                "canceled: the gripper holds where it is".into(),
            );
            self.events.push((
                "dds_freeze",
                json!({"goal": goal_id(id), "tick": self.state.tick, "grip_q": (self.grip_q[arm] * 1e3).round() / 1e3}),
            ));
            wait = Some(self.stepped + 1);
        }
        Ok((self.goals[&id].status, false, wait))
    }

    fn goal_state(&self, id: u64) -> Result<GoalState, Error> {
        let g = self
            .goals
            .get(&id)
            .ok_or_else(|| Error::new(format!("unknown goal {}", goal_id(id))))?;
        Ok(GoalState {
            status: g.status.to_string(),
            message: g.message.clone(),
            pos_err_mm: g.err.map_or(
                Value::Null,
                |(mm, _)| json!({ARMS[g.arm].name(): (mm * 100.0).round() / 100.0}),
            ),
            result: g.result.clone(),
        })
    }

    fn start_grip(&mut self, arm: Arm, close: bool) -> Result<String, Error> {
        self.ready()?;
        self.base_idle("grip")?;
        let g = side(arm);
        if let Some(old) = self.grip[g].take() {
            self.finish(
                old.goal,
                "preempted",
                "preempted by a newer grip goal".into(),
            );
        }
        let id = self.next_goal;
        self.next_goal += 1;
        let to = if close { 0.0 } else { DEX1_OPEN_Q };
        self.grip[g] = Some(Grip {
            goal: id,
            from: self.grip_q[g],
            to,
            t0: self.state.tick,
            still_since: None,
        });
        self.goals.insert(
            id,
            Goal {
                arm: g,
                status: "executing",
                message: String::new(),
                target: None,
                err: None,
                result: Value::Null,
            },
        );
        self.prune_goals();
        Ok(goal_id(id))
    }

    /// The measured joint values (all URDF joints) and the state's tick, if the state is fresh.
    fn measured(&self) -> Result<(Arc<Body>, Vec<f64>, u32), Error> {
        self.ready()?;
        let q = self.body.q(
            &posture(&self.state),
            &[arm_q(&self.state, 0), arm_q(&self.state, 1)],
        );
        Ok((self.body.clone(), q, self.state.tick))
    }

    fn pose_state(&self) -> Value {
        let p = posture(&self.state);
        let q = self
            .body
            .q(&p, &[arm_q(&self.state, 0), arm_q(&self.state, 1)]);
        let pose = |arm| {
            let t = self.body.tcp(&q, arm);
            json!({"pos": t.p.map(|v| (v * 1e5).round() / 1e5), "quat_xyzw": t.quat_xyzw().map(|v| (v * 1e5).round() / 1e5)})
        };
        json!({"left": pose(Arm::Left), "right": pose(Arm::Right), "lift": p.lift,
               "waist_pitch": p.waist_pitch, "waist_yaw": p.waist_yaw, "tick": self.state.tick})
    }
}

pub struct DdsRobot {
    core: Arc<Mutex<Core>>,
    caps: Capabilities,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
    perception: Option<IsaacLauncher>,
    camera: Option<Teleimager>,
    rig: Option<Rig>,
    /// Driving the simulator (no hardware-mode workspace), not a real robot.
    simulator: bool,
}

/// A frame counts as taken from one camera pose when the camera moved less than this between the joint states read
/// before and after it (optical centre [m], optical axis [rad]); the launcher's check uses the same 2 mm.
const SNAP_SHIFT: f64 = 0.002;
const SNAP_TURN: f64 = 0.005;

impl DdsRobot {
    /// Take over the arms: wait for the robot's state, make sure nobody else writes rt/lowcmd, hold the measured
    /// pose. In simulation, release the launcher's arm control first (`IsaacLauncher::perception` + `release`).
    pub fn start(
        mut bus: Box<dyn Bus>,
        body: Body,
        cfg: Config,
        perception: Option<IsaacLauncher>,
        trace: Option<Arc<Log>>,
    ) -> Result<Self, Error> {
        let simulator = cfg.workspace.is_none();
        let t0 = Instant::now();
        let mut state = None;
        while state.is_none() {
            if t0.elapsed() > Duration::from_secs(5) {
                return Err(Error::new(
                    "no rt/lowstate (with lift and waist pitch) within 5 s",
                ));
            }
            state = bus.recv(Duration::from_millis(50));
        }
        let t1 = Instant::now();
        let mut foreign = bus.foreign_commands();
        while t1.elapsed() < cfg.conflict_window {
            if let Some(st) = bus.recv(Duration::from_millis(20)) {
                state = Some(st);
            }
            foreign += bus.foreign_commands();
        }
        if foreign > 0 {
            return Err(Error::new(
                "another program publishes rt/lowcmd (the launcher's move_ee, teleoperation?): not taking over",
            ));
        }
        let core = Arc::new(Mutex::new(Core::new(
            Arc::new(body),
            cfg,
            state.unwrap_or_else(|| unreachable!()),
        )));
        let stop = Arc::new(AtomicBool::new(false));
        let thread = {
            let (core, stop) = (core.clone(), stop.clone());
            std::thread::Builder::new()
                .name("dds-fast-loop".into())
                .spawn(move || fast_loop(bus, core, stop, trace))
                .map_err(|e| Error::new(format!("cannot start the fast loop: {e}")))?
        };
        let mut robot = Self {
            core,
            caps: g1d_capabilities("dds", vec!["state".into()], true),
            stop,
            thread: Some(thread),
            perception,
            camera: None,
            rig: None,
            simulator,
        };
        robot.refresh_caps();
        Ok(robot)
    }

    fn refresh_caps(&mut self) {
        let mut obs = vec!["state".to_string()];
        if self.perception.is_some() {
            obs.push("find".into());
            obs.push("image".into());
            obs.push("snap".into());
        }
        if self.camera.is_some() && !obs.iter().any(|o| o == "image") {
            obs.push("image".into());
        }
        if self.camera.is_some() && self.rig.is_some() && !obs.iter().any(|o| o == "snap") {
            obs.push("snap".into());
        }
        self.caps = g1d_capabilities("dds", obs, true);
        // The simulated Dex1 has two separately driven fingers (docs/eval.md); the real one moves both with one motor.
        self.caps.one_hand_contact_at_a_time = self.simulator;
    }

    /// Read camera frames from teleimager instead of the launcher (`None`: from the launcher).
    pub fn with_camera(mut self, camera: Option<Teleimager>) -> Self {
        self.camera = camera;
        self.refresh_caps();
        self
    }

    /// Compute each frame's camera geometry from this rig and the measured joints (with teleimager frames)
    /// instead of asking the launcher.
    pub fn with_rig(mut self, rig: Option<Rig>) -> Self {
        self.rig = rig;
        self.refresh_caps();
        self
    }

    /// A teleimager frame with its geometry from the rig at the joints measured just before and just after it.
    async fn own_snapshot(
        &self,
        rig: &Rig,
        teleimager: &Teleimager,
        camera: Camera,
    ) -> Result<Snapshot, Error> {
        let (body, before, t0) = self.core().measured()?;
        let jpeg = teleimager.frame(camera).await?;
        let (_, after, t1) = self.core().measured()?;
        let views = rig.views(&body, &after, camera);
        let (shift, turn) = moved(&rig.views(&body, &before, camera), &views);
        self.core().events.push((
            "snap",
            json!({"camera": camera.name(), "tick_before": t0, "tick_after": t1,
                   "shift_mm": (shift * 1e4).round() / 10.0, "turn_deg": (turn.to_degrees() * 100.0).round() / 100.0}),
        ));
        if shift > SNAP_SHIFT || turn > SNAP_TURN {
            return Err(Error::new(
                "camera: the camera moved while the frame was taken",
            ));
        }
        Ok(Snapshot { jpeg, views })
    }

    fn core(&self) -> std::sync::MutexGuard<'_, Core> {
        self.core.lock().unwrap_or_else(|e| e.into_inner())
    }

    fn perception(&self) -> Result<&IsaacLauncher, Error> {
        self.perception
            .as_ref()
            .ok_or_else(|| Error::new("no perception source for the DDS driver"))
    }
}

impl Drop for DdsRobot {
    fn drop(&mut self) {
        // The last frame held the setpoints; the simulator keeps applying it.
        self.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

fn fast_loop(
    mut bus: Box<dyn Bus>,
    core: Arc<Mutex<Core>>,
    stop: Arc<AtomicBool>,
    trace: Option<Arc<Log>>,
) {
    while !stop.load(Ordering::Relaxed) {
        let st = bus.recv(Duration::from_millis(10));
        let foreign = bus.foreign_commands();
        let foreign_base = bus.foreign_base();
        let (cmd, cmd_seq, twist, base_seq, events) = {
            let mut c = core.lock().unwrap_or_else(|e| e.into_inner());
            if foreign > 0 {
                c.conflict();
            }
            if foreign_base > 0 {
                c.base_conflict(Instant::now());
            }
            let cmd = c.step(st, Instant::now());
            let twist = c.twist.take();
            if twist.is_some() {
                c.base_stepped += 1;
            }
            if cmd.is_some() {
                c.stepped += 1;
            }
            (
                cmd,
                c.stepped,
                twist,
                c.base_stepped,
                std::mem::take(&mut c.events),
            )
        };
        if let Some((lin, ang)) = twist {
            match bus.send_base(lin, ang) {
                Ok(()) => core.lock().unwrap_or_else(|e| e.into_inner()).base_sent = base_seq,
                Err(e) => {
                    let mut c = core.lock().unwrap_or_else(|e| e.into_inner());
                    c.end_drive("aborted", format!("cannot send rt/cmd_vel_no_limit: {e}"));
                }
            }
        }
        if let Some(cmd) = cmd {
            match bus.send(&cmd) {
                Ok(()) => core.lock().unwrap_or_else(|e| e.into_inner()).sent = cmd_seq,
                Err(e) => {
                    let mut c = core.lock().unwrap_or_else(|e| e.into_inner());
                    c.fault = Some(format!("cannot send rt/lowcmd: {e}"));
                }
            }
        }
        if let Some(log) = &trace {
            for (kind, data) in events {
                log.event(kind, data);
            }
        }
        if cmd.is_none() {
            std::thread::sleep(Duration::from_millis(10));
        }
    }
}

const POLL: Duration = Duration::from_millis(5);

impl DdsRobot {
    async fn move_ee(&self, arm: Arm, pos: [f64; 3], quat_xyzw: [f64; 4]) -> Result<String, Error> {
        // IK takes well under a millisecond for a reachable pose (G1-D URDF), so it runs under the lock.
        self.core().move_to(arm, Pose::from_xyzw(pos, quat_xyzw))
    }

    async fn goal(&self, id: &str, wait: Duration) -> Result<GoalState, Error> {
        let n = parse_id(id)?;
        let end = Instant::now() + wait;
        loop {
            let g = self.core().goal_state(n)?;
            if g.is_final() || Instant::now() >= end {
                return Ok(g);
            }
            tokio::time::sleep(POLL).await;
        }
    }

    async fn cancel_goal(&self, id: &str) -> Result<String, Error> {
        let (status, is_base, wait_seq) = self.core().cancel(parse_id(id)?, Instant::now())?;
        // Return once a post-cancel frozen/brake frame has actually been written to the bus.
        if let Some(target) = wait_seq {
            let end = Instant::now() + Duration::from_millis(200);
            loop {
                {
                    let c = self.core();
                    if !is_base && let Some(f) = &c.fault {
                        return Err(Error::new(f.clone()));
                    }
                    let sent = if is_base { c.base_sent } else { c.sent };
                    if sent >= target {
                        break;
                    }
                }
                if Instant::now() >= end {
                    return Err(Error::new(
                        "cancel not confirmed: no hold frame sent within 200 ms",
                    ));
                }
                tokio::time::sleep(Duration::from_millis(1)).await;
            }
        } else if !is_base && let Some(f) = &self.core().fault {
            return Err(Error::new(f.clone()));
        }
        Ok(status.to_string())
    }

    async fn grip(&self, arm: Arm, close: bool) -> Result<String, Error> {
        self.core().start_grip(arm, close)
    }

    async fn drive(&self, forward_m: f64, turn_rad: f64) -> Result<String, Error> {
        self.core().start_drive(forward_m, turn_rad, Instant::now())
    }

    async fn find(&self, query: &str) -> Result<Vec<SceneObject>, Error> {
        self.perception()?.find(query).await
    }

    async fn state(&self) -> Result<Value, Error> {
        let c = self.core();
        c.ready()?;
        Ok(c.pose_state())
    }

    async fn snap(&self, camera: Camera) -> Result<Snapshot, Error> {
        match (&self.rig, &self.camera) {
            (Some(rig), Some(teleimager)) => self.own_snapshot(rig, teleimager, camera).await,
            _ => self.perception()?.snapshot(camera).await,
        }
    }

    async fn image(&self, camera: Camera) -> Result<Vec<u8>, Error> {
        match &self.camera {
            Some(teleimager) => teleimager.frame(camera).await,
            None => self.perception()?.image(camera).await,
        }
    }

    /// Fresh robot state and no fault: the same check the driver makes before it commands anything.
    async fn alive(&self) -> Result<(), Error> {
        self.core().ready()
    }
}

impl crate::driver::Driver for DdsRobot {
    fn capabilities(&self) -> &Capabilities {
        &self.caps
    }

    async fn start(&self, command: &str, args: Value) -> Result<String, Error> {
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
            "find" => {
                let query: String = parse_field(&args, "find", "query")?;
                let objs = self.find(&query).await?;
                Ok(Observation::Json(serde_json::to_value(objs).map_err(
                    |e| Error::new(format!("find: serialize objects: {e}")),
                )?))
            }
            "image" => {
                let camera: Camera = parse_field(&args, "image", "camera")?;
                Ok(Observation::Bytes(self.image(camera).await?))
            }
            "snap" => {
                let camera: Camera = parse_field(&args, "snap", "camera")?;
                Ok(Observation::Snapshot(self.snap(camera).await?))
            }
            other => Err(Error::new(format!("dds: unsupported observation: {other}"))),
        }
    }

    async fn alive(&self) -> Result<(), Error> {
        self.alive().await
    }
}

impl IsaacLauncher {
    /// Stop the launcher's own arm control (its move_ee session), so that the DDS driver can take over.
    pub async fn release(&self) -> Result<(), Error> {
        self.call("release_arms", json!({}), Duration::from_secs(10))
            .await
            .map(|_| ())
    }
}

/// A `move_ee` target outside the workspace box (if any) is refused before anything moves.
fn inside(workspace: Option<[(f64, f64); 3]>, p: [f64; 3]) -> Result<(), Error> {
    for (axis, (v, (lo, hi))) in p
        .into_iter()
        .zip(workspace.into_iter().flatten())
        .enumerate()
    {
        if !(lo..=hi).contains(&v) {
            return Err(Error::new(format!(
                "move_ee: {}={v} is outside the hardware workspace [{lo}, {hi}]: nothing moved",
                ["x", "y", "z"][axis]
            )));
        }
    }
    Ok(())
}

/// Peak acceleration of the minimum-jerk profile x(s) = 10s³ - 15s⁴ + 6s⁵ over its duration T: 10/√3 / T².
const QUINTIC_ACCEL: f64 = 5.773_502_691_896_258;

/// The duration [ms] of a motion that takes `total` ms at the speed limits' rates. On the minimum-jerk profile
/// the peak rate is 1.875 x the mean rate; the peak acceleration of a path stretch that runs at a speed limit v
/// at the mean rate is v * total * 10/√3 / T², kept within the matching acceleration limit.
fn profile_ms(total: f64, cfg: &Config) -> f64 {
    let ratio = (cfg.max_speed / cfg.max_accel).max(cfg.lin_speed / cfg.lin_accel);
    let accel_ms = 1e3 * (QUINTIC_ACCEL * ratio * total / 1e3).sqrt();
    (1.875 * total).max(accel_ms).max(300.0)
}

fn joint_step(a: &[f64; 7], b: &[f64; 7]) -> f64 {
    a.iter()
        .zip(b)
        .map(|(x, y)| (x - y).abs())
        .fold(0.0, f64::max)
}

/// A step from `prev`, solved again in parts (`fine`), is continuous when no part keeps half the whole step.
fn continuous(prev: &[f64; 7], fine: &[[f64; 7]]) -> bool {
    let whole = joint_step(prev, &fine[fine.len() - 1]);
    std::iter::once(prev)
        .chain(fine)
        .zip(fine)
        .all(|(a, b)| joint_step(a, b) <= (whole / 2.0).min(MAX_JOINT_STEP))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dds::g1d::tests::test_body;

    /// A robot whose joints follow the last command (first order), 10 ms of robot time per state.
    #[derive(Default)]
    struct World {
        q: Vec<f32>,
        dq: Vec<f32>,
        tick: u32,
        sent: Vec<LowCmd>,
        foreign: u32,
        dead: bool,
        stuck: Vec<usize>,
        /// (slot, offset): the joint settles this far short of its command (friction)
        lag: Vec<(usize, f32)>,
        lift: f64,
        waist_pitch: f64,
        /// The base follows the last velocity at once while it is fresh (30 ms robot time), like the
        /// simulator's deadman; `base_stuck`: it does not move.
        odom: Odom,
        base_sent: Vec<(u32, f64, f64)>,
        base_stuck: bool,
        foreign_base: u32,
        fail_send: bool,
    }

    #[derive(Clone)]
    struct FakeBus(Arc<Mutex<World>>);

    /// Both arms start here, elbows bent (a straight arm is singular).
    const START: [f64; 7] = [-0.3, 0.2, 0.0, 0.8, 0.0, 0.0, 0.0];

    impl FakeBus {
        fn new() -> Self {
            Self::with_arms(START)
        }

        fn with_arms(arm: [f64; 7]) -> Self {
            let mut q = vec![0.0f32; MOTORS];
            for (j, (&l, &r)) in LEFT_ARM.iter().zip(&RIGHT_ARM).enumerate() {
                (q[l], q[r]) = (arm[j] as f32, arm[j] as f32);
            }
            q[DEX1[0]] = 5.4;
            q[DEX1[1]] = 5.4;
            Self(Arc::new(Mutex::new(World {
                q,
                dq: vec![0.0; MOTORS],
                lift: 0.1,
                ..Default::default()
            })))
        }
        fn w(&self) -> std::sync::MutexGuard<'_, World> {
            self.0.lock().unwrap()
        }
    }

    impl Bus for FakeBus {
        fn recv(&mut self, timeout: Duration) -> Option<BodyState> {
            std::thread::sleep(Duration::from_millis(1));
            let mut w = self.w();
            if w.dead {
                drop(w);
                std::thread::sleep(timeout);
                return None;
            }
            w.tick += 10;
            let (lin, ang) = match w.base_sent.last() {
                Some(&(t, lin, ang)) if w.tick - t <= 30 && !w.base_stuck => (lin, ang),
                _ => (0.0, 0.0),
            };
            let o = &mut w.odom;
            (o.x, o.y, o.yaw) = (
                o.x + lin * o.yaw.cos() * 0.01,
                o.y + lin * o.yaw.sin() * 0.01,
                o.yaw + ang * 0.01,
            );
            (o.lin, o.ang) = (lin, ang);
            if let Some(cmd) = w.sent.last().copied() {
                for s in 0..MOTORS {
                    let m = cmd.motor_cmd[s];
                    if m.mode == 1 && !w.stuck.contains(&s) {
                        let lag = w.lag.iter().find(|l| l.0 == s).map_or(0.0, |l| l.1);
                        let next = w.q[s] + 0.3 * (m.q - lag - w.q[s]);
                        w.dq[s] = (next - w.q[s]) / 0.01;
                        w.q[s] = next;
                    } else {
                        w.dq[s] = 0.0;
                    }
                }
            }
            Some(BodyState {
                q: std::array::from_fn(|i| w.q[i]),
                dq: std::array::from_fn(|i| w.dq[i]),
                tick: w.tick,
                mode_machine: 0,
                lift: w.lift,
                waist_pitch: w.waist_pitch,
                odom: Some(w.odom),
            })
        }
        fn send(&mut self, cmd: &LowCmd) -> Result<(), Error> {
            assert_eq!(cmd.crc, msg::lowcmd_crc(cmd));
            let mut w = self.w();
            if w.fail_send {
                return Err(Error::new("bus write failed"));
            }
            w.sent.push(*cmd);
            Ok(())
        }
        fn foreign_commands(&mut self) -> u32 {
            std::mem::take(&mut self.w().foreign)
        }
        fn send_base(&mut self, lin: f64, ang: f64) -> Result<(), Error> {
            let mut w = self.w();
            let tick = w.tick;
            w.base_sent.push((tick, lin, ang));
            Ok(())
        }
        fn foreign_base(&mut self) -> u32 {
            std::mem::take(&mut self.w().foreign_base)
        }
    }

    fn cfg() -> Config {
        Config {
            stale: Duration::from_millis(150),
            conflict_window: Duration::from_millis(30),
            max_speed: 3.0,
            ..Config::default()
        }
    }

    fn start(bus: &FakeBus) -> DdsRobot {
        DdsRobot::start(Box::new(bus.clone()), test_body(), cfg(), None, None).unwrap()
    }

    /// A pose of the left TCP for known arm joint values.
    fn left_pose(arm: [f64; 7]) -> ([f64; 3], [f64; 4]) {
        let body = test_body();
        let q = body.q(
            &Posture {
                lift: 0.1,
                waist_pitch: 0.0,
                waist_yaw: 0.0,
            },
            &[arm, [0.0; 7]],
        );
        let t = body.tcp(&q, Arm::Left);
        (t.p, t.quat_xyzw())
    }

    const REACH: [f64; 7] = [-0.8, 0.3, 0.2, 1.2, 0.1, -0.3, 0.2];

    async fn wait_final(robot: &DdsRobot, id: &str) -> GoalState {
        let g = robot.goal(id, Duration::from_secs(10)).await.unwrap();
        assert!(g.is_final(), "{g:?}");
        g
    }

    #[test]
    fn only_the_simulator() {
        assert!(check_simulator(1, "lo").is_ok());
        for (d, i) in [(0, "lo"), (0, "eth0"), (1, "eth0"), (2, "lo")] {
            assert!(check_simulator(d, i).is_err(), "{d} {i}");
        }
    }

    #[test]
    fn hardware_mode_lifts_the_simulator_lock_only_within_the_ceiling() {
        let sim = configure(1, "lo", None).unwrap();
        assert_eq!(sim.max_speed, Config::default().max_speed);
        assert_eq!(sim.workspace, None);
        let hw = HardwareGuardrails::CONSERVATIVE;
        for (d, i) in [(0, "lo"), (0, "eth0"), (1, "eth0"), (2, "lo")] {
            assert!(configure(d, i, None).is_err(), "{d} {i}");
            let cfg = configure(d, i, Some(&hw)).unwrap();
            assert_eq!(
                [
                    cfg.max_speed,
                    cfg.max_accel,
                    cfg.lin_speed,
                    cfg.lin_accel,
                    cfg.ang_speed
                ],
                [0.3, 0.5, 0.05, 0.1, 0.3]
            );
            assert_eq!(cfg.workspace, Some(WORKSPACE));
        }
        let narrow = HardwareGuardrails {
            max_speed: 0.1,
            workspace: [(0.3, 0.5), (0.0, 0.3), (0.7, 0.9)],
            ..hw.clone()
        };
        assert_eq!(configure(0, "eth0", Some(&narrow)).unwrap().max_speed, 0.1);
        assert!(HardwareGuardrails::CEILING.check().is_ok());

        let refused: [fn(&mut HardwareGuardrails); 14] = [
            |g| g.max_speed = 0.51,
            |g| g.max_accel = 1.5,
            |g| g.lin_speed = 0.2,
            |g| g.lin_accel = 0.3,
            |g| g.ang_speed = 0.6,
            |g| g.max_speed = 0.0,
            |g| g.lin_speed = -0.05,
            |g| g.max_accel = f64::NAN,
            |g| g.lin_accel = f64::INFINITY,
            |g| g.workspace[0] = (0.1, 0.5),
            |g| g.workspace[2] = (0.7, 1.2),
            |g| g.workspace[1] = (0.2, 0.2),
            |g| g.workspace[1] = (0.3, -0.3),
            |g| g.workspace[0] = (f64::NAN, 0.5),
        ];
        for (n, f) in refused.into_iter().enumerate() {
            let mut g = hw.clone();
            f(&mut g);
            assert!(g.check().is_err(), "{n}: {g:?}");
            assert!(configure(0, "eth0", Some(&g)).is_err(), "{n}");
            assert!(configure(1, "lo", Some(&g)).is_err(), "{n}");
        }
    }

    #[test]
    fn hardware_profiles_stay_within_the_speed_and_acceleration_limits() {
        let x = |s: f64| s * s * s * (10.0 - 15.0 * s + 6.0 * s * s);
        for cfg in [
            HardwareGuardrails::CONSERVATIVE
                .apply(Config::default())
                .unwrap(),
            HardwareGuardrails::CEILING
                .apply(Config::default())
                .unwrap(),
        ] {
            for total in [10.0, 100.0, 1000.0, 5000.0] {
                let t = profile_ms(total, &cfg) / 1e3;
                let n = 20_000;
                let (ds, dt) = (1.0 / n as f64, t / n as f64);
                let (mut rate, mut accel) = (0.0f64, 0.0f64);
                for i in 1..n {
                    let s = i as f64 * ds;
                    rate = rate.max((x(s + ds) - x(s - ds)) / (2.0 * dt));
                    accel = accel.max((x(s + ds) - 2.0 * x(s) + x(s - ds)).abs() / (dt * dt));
                }
                // a stretch at a speed limit v covers v * total of its measure per unit of x
                for (v, a) in [
                    (cfg.max_speed, cfg.max_accel),
                    (cfg.lin_speed, cfg.lin_accel),
                ] {
                    let slope = v * total / 1e3;
                    assert!(slope * rate <= v * 1.0001, "{total}: speed");
                    assert!(
                        slope * accel <= a * 1.001,
                        "{total}: {} > {a}",
                        slope * accel
                    );
                }
            }
        }
        // the simulator's profile is unchanged
        assert_eq!(profile_ms(1000.0, &Config::default()), 1875.0);
        assert_eq!(profile_ms(10.0, &Config::default()), 300.0);
    }

    #[tokio::test]
    async fn hardware_mode_refuses_targets_outside_the_workspace_and_passes_preflight() {
        let bus = FakeBus::new();
        let cfg = HardwareGuardrails::CONSERVATIVE.apply(cfg()).unwrap();
        let mut robot =
            DdsRobot::start(Box::new(bus.clone()), test_body(), cfg, None, None).unwrap();
        let quat = [0.0, 0.5736, 0.0, 0.8192];
        for pos in [
            [0.1, 0.15, 0.8],
            [0.4, 0.5, 0.8],
            [0.4, 0.15, 1.2],
            [0.4, 0.15, 0.6],
        ] {
            let e = robot.move_ee(Arm::Left, pos, quat).await.unwrap_err();
            assert!(
                e.to_string().contains("outside the hardware workspace"),
                "{e}"
            );
        }
        assert!(robot.core().goals.is_empty(), "nothing started");

        // The G1-D probe pose is out of the test arm's reach: the pre-flight fails and nothing moves.
        let e = crate::conformance::run_preflight(&robot, std::thread::sleep)
            .await
            .unwrap_err();
        assert!(e.to_string().contains("cancel_confirms_hold failed"), "{e}");
        assert!(robot.core().goals.is_empty(), "nothing started");

        // A reachable probe inside the workspace passes, and the arm keeps working afterwards.
        let (p, q) = ([0.30, 0.15, 0.78], quat);
        let probe = &mut robot.caps.probe.as_mut().unwrap().start;
        probe.args = json!({"arm": "left", "pos": p, "quat_xyzw": q});
        let report = crate::conformance::run_preflight(&robot, std::thread::sleep)
            .await
            .unwrap();
        assert_eq!(report.passed().len(), 7, "{report:?}");
        let id = robot.move_ee(Arm::Left, p, q).await.unwrap();
        assert_eq!(wait_final(&robot, &id).await.status, "succeeded");
    }

    #[test]
    fn only_the_simulator_limits_contact_to_one_hand() {
        assert!(start(&FakeBus::new()).caps.one_hand_contact_at_a_time);
        let hardware = HardwareGuardrails::CONSERVATIVE.apply(cfg()).unwrap();
        let robot =
            DdsRobot::start(Box::new(FakeBus::new()), test_body(), hardware, None, None).unwrap();
        assert!(!robot.caps.one_hand_contact_at_a_time);
        // refreshing the capabilities (here for a camera) keeps it
        assert!(!robot.with_camera(None).caps.one_hand_contact_at_a_time);
    }

    #[tokio::test]
    async fn a_goal_is_reached_and_held_with_gravity_feed_forward() {
        let bus = FakeBus::new();
        let robot = start(&bus);
        let (p, q) = left_pose(REACH);
        let id = robot.move_ee(Arm::Left, p, q).await.unwrap();
        let g = wait_final(&robot, &id).await;
        assert_eq!(g.status, "succeeded", "{g:?}");
        assert!(g.pos_err_mm["left"].as_f64().unwrap() <= 5.0);
        tokio::time::sleep(Duration::from_millis(30)).await;
        let last = *bus.w().sent.last().unwrap();
        let left: Vec<f32> = LEFT_ARM.iter().map(|&s| last.motor_cmd[s].q).collect();
        // held: the arm stays commanded at the goal, with a feed-forward against gravity
        let pose = robot.state().await.unwrap();
        let pos: Vec<f64> = pose["left"]["pos"]
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v.as_f64().unwrap())
            .collect();
        assert!(
            (0..3).all(|i| (pos[i] - p[i]).abs() < 0.005),
            "{pos:?} vs {p:?}"
        );
        assert!(last.motor_cmd[LEFT_ARM[0]].tau.abs() > 0.1, "{left:?}");
        assert!(last.motor_cmd.iter().all(|m| m.dq == 0.0));
    }

    #[tokio::test]
    async fn cancel_freezes_the_setpoint_with_zero_velocity() {
        let bus = FakeBus::new();
        let robot = DdsRobot::start(
            Box::new(bus.clone()),
            test_body(),
            Config {
                max_speed: 0.3,
                ..cfg()
            },
            None,
            None,
        )
        .unwrap();
        let (p, q) = left_pose(REACH);
        let id = robot.move_ee(Arm::Left, p, q).await.unwrap();
        tokio::time::sleep(Duration::from_millis(60)).await;
        assert_eq!(robot.cancel_goal(&id).await.unwrap(), "canceled");
        let n = bus.w().sent.len();
        let frozen = bus.w().sent[n - 1];
        tokio::time::sleep(Duration::from_millis(50)).await;
        let sent = bus.w().sent.clone();
        assert!(
            sent.len() > n + 5,
            "the driver keeps sending while it holds"
        );
        for cmd in &sent[n..] {
            for &s in &LEFT_ARM {
                assert_eq!(cmd.motor_cmd[s].q, frozen.motor_cmd[s].q);
                assert_eq!(cmd.motor_cmd[s].dq, 0.0);
            }
        }
        // frozen on the way, short of the goal
        assert!((f64::from(frozen.motor_cmd[LEFT_ARM[0]].q) - REACH[0]).abs() > 0.05);
        assert_eq!(
            robot.goal(&id, Duration::ZERO).await.unwrap().status,
            "canceled"
        );
        assert_eq!(robot.cancel_goal(&id).await.unwrap(), "canceled");
    }

    #[tokio::test]
    async fn settling_integrates_away_a_joint_that_stops_short() {
        let bus = FakeBus::new();
        // 0.03 rad short at the shoulder and the elbow: ~1 cm at the TCP, beyond the 5 mm tolerance
        bus.w().lag = vec![(LEFT_ARM[0], 0.03), (LEFT_ARM[3], -0.03)];
        let robot = start(&bus);
        let (p, q) = left_pose(REACH);
        let id = robot.move_ee(Arm::Left, p, q).await.unwrap();
        let g = wait_final(&robot, &id).await;
        assert_eq!(g.status, "succeeded", "{g:?}");
        tokio::time::sleep(Duration::from_millis(20)).await; // the frame of the success cycle is out
        let held = bus.w().sent.last().unwrap().motor_cmd[LEFT_ARM[0]].q;
        // commanded beyond the goal by about the lag
        assert!(held > -0.8 + 0.01, "{held}");
        // the bias stays put while the arm holds
        tokio::time::sleep(Duration::from_millis(40)).await;
        assert_eq!(bus.w().sent.last().unwrap().motor_cmd[LEFT_ARM[0]].q, held);
    }

    #[tokio::test]
    async fn the_tcp_moves_on_a_straight_line() {
        let bus = FakeBus::new();
        let robot = start(&bus);
        let body = test_body();
        let posture = Posture {
            lift: 0.1,
            waist_pitch: 0.0,
            waist_yaw: 0.0,
        };
        let (p0, q0) = left_pose(START);
        let (p, q) = left_pose(REACH);
        let id = robot.move_ee(Arm::Left, p, q).await.unwrap();
        assert_eq!(wait_final(&robot, &id).await.status, "succeeded");
        let (a, b) = (Pose::from_xyzw(p0, q0), Pose::from_xyzw(p, q));
        let mut worst = 0.0f64;
        for cmd in bus.w().sent.iter() {
            let arm = LEFT_ARM.map(|s| f64::from(cmd.motor_cmd[s].q));
            let tcp = body.tcp(&body.q(&posture, &[arm, [0.0; 7]]), Arm::Left).p;
            // distance from the segment a-b
            let ab = [0, 1, 2].map(|i| b.p[i] - a.p[i]);
            let ap = [0, 1, 2].map(|i| tcp[i] - a.p[i]);
            let t = ((0..3).map(|i| ab[i] * ap[i]).sum::<f64>()
                / (0..3).map(|i| ab[i] * ab[i]).sum::<f64>())
            .clamp(0.0, 1.0);
            let d = (0..3)
                .map(|i| (ap[i] - t * ab[i]).powi(2))
                .sum::<f64>()
                .sqrt();
            worst = worst.max(d);
        }
        assert!(worst < 0.002, "{worst} m off the line");
    }

    #[tokio::test]
    async fn a_line_out_of_a_straight_arm_is_planned() {
        let bus = FakeBus::with_arms([0.0; 7]); // arm straight down: the first step is steep
        let robot = start(&bus);
        let (p, q) = left_pose(REACH);
        let id = robot.move_ee(Arm::Left, p, q).await.unwrap();
        assert_eq!(wait_final(&robot, &id).await.status, "succeeded");
    }

    #[test]
    fn a_jump_is_not_continuous_a_steep_stretch_is() {
        let prev = [0.0; 7];
        let parts = |f: &dyn Fn(f64) -> f64| -> Vec<[f64; 7]> {
            (1..=REFINE)
                .map(|i| {
                    let mut q = [0.0; 7];
                    q[4] = f(i as f64 / REFINE as f64);
                    q
                })
                .collect()
        };
        assert!(continuous(&prev, &parts(&|t| 0.3 * t)));
        assert!(continuous(&prev, &parts(&|t| 0.3 * t.sqrt()))); // a joint meeting its limit
        assert!(!continuous(
            &prev,
            &parts(&|t| if t > 0.5 { 0.3 } else { 0.0 })
        )); // another branch
        assert!(!continuous(&prev, &parts(&|t| 3.0 * t))); // too fast even in parts
    }

    /// Needs the G1-D URDF (`EFFERENT_G1D_URDF`). The simulator's left arm at home, reaching for the apple's
    /// pregrasp pose (instance 0, 2026-12-17): the wrist pitch reaches its margin a third of the way down, and the
    /// wrist roll then turns 0.27 rad in one step.
    #[tokio::test]
    async fn a_steep_stretch_is_planned_finer_instead_of_refused() {
        let Ok(path) = std::env::var("EFFERENT_G1D_URDF") else {
            eprintln!("skipped: EFFERENT_G1D_URDF is not set");
            return;
        };
        let body = Body::g1d(&std::fs::read_to_string(path).unwrap(), 0.008).unwrap();
        let bus = FakeBus::with_arms([0.249, 0.154, -0.125, -0.468, -0.088, -0.07, 0.145]);
        {
            let mut w = bus.w();
            (w.lift, w.waist_pitch, w.q[WAIST_YAW]) = (0.11, 0.341, -0.027);
        }
        let robot = DdsRobot::start(Box::new(bus.clone()), body, cfg(), None, None).unwrap();
        let id = robot
            .move_ee(Arm::Left, [0.396, 0.152, 0.781], [0.0, 0.5736, 0.0, 0.8192])
            .await
            .unwrap();
        assert_eq!(wait_final(&robot, &id).await.status, "succeeded");
    }

    #[tokio::test]
    async fn a_new_goal_preempts_the_old_one() {
        let bus = FakeBus::new();
        let robot = start(&bus);
        let (p, q) = left_pose(REACH);
        let first = robot.move_ee(Arm::Left, p, q).await.unwrap();
        let (p2, q2) = left_pose([-0.4, 0.2, 0.0, 0.8, 0.0, 0.0, 0.0]);
        let second = robot.move_ee(Arm::Left, p2, q2).await.unwrap();
        assert_eq!(
            robot.goal(&first, Duration::ZERO).await.unwrap().status,
            "preempted"
        );
        assert_eq!(wait_final(&robot, &second).await.status, "succeeded");
    }

    #[tokio::test]
    async fn an_unreachable_pose_moves_nothing() {
        let bus = FakeBus::new();
        let robot = start(&bus);
        tokio::time::sleep(Duration::from_millis(20)).await;
        let before = bus.w().sent.last().unwrap().motor_cmd;
        let err = robot
            .move_ee(Arm::Left, [1.5, 0.15, 0.9], [0.0, 0.0, 0.0, 1.0])
            .await
            .unwrap_err();
        assert!(err.to_string().contains("out of reach"), "{err}");
        tokio::time::sleep(Duration::from_millis(20)).await;
        let after = bus.w().sent.last().unwrap().motor_cmd;
        for &s in LEFT_ARM.iter().chain(&RIGHT_ARM) {
            assert_eq!(before[s].q, after[s].q);
        }
    }

    #[tokio::test]
    async fn a_follow_error_aborts_and_holds_the_measured_pose() {
        let bus = FakeBus::new();
        bus.w().stuck.push(LEFT_ARM[3]); // the elbow does not move
        let robot = DdsRobot::start(
            Box::new(bus.clone()),
            test_body(),
            Config {
                max_follow: 0.2,
                ..cfg()
            },
            None,
            None,
        )
        .unwrap();
        let (p, q) = left_pose(REACH);
        let id = robot.move_ee(Arm::Left, p, q).await.unwrap();
        let g = wait_final(&robot, &id).await;
        assert_eq!(g.status, "aborted");
        assert!(g.message.contains("follow error"), "{}", g.message);
        tokio::time::sleep(Duration::from_millis(20)).await;
        let last = *bus.w().sent.last().unwrap();
        assert_eq!(last.motor_cmd[LEFT_ARM[3]].q, 0.8); // the measured elbow
    }

    #[tokio::test]
    async fn lost_state_aborts_and_keeps_holding() {
        let bus = FakeBus::new();
        let robot = DdsRobot::start(
            Box::new(bus.clone()),
            test_body(),
            Config {
                max_speed: 0.3,
                ..cfg()
            },
            None,
            None,
        )
        .unwrap();
        let (p, q) = left_pose(REACH);
        let id = robot.move_ee(Arm::Left, p, q).await.unwrap();
        tokio::time::sleep(Duration::from_millis(30)).await;
        bus.w().dead = true;
        let g = wait_final(&robot, &id).await;
        assert_eq!(g.status, "aborted");
        assert!(g.message.contains("state lost"), "{}", g.message);
        let n = bus.w().sent.len();
        tokio::time::sleep(Duration::from_millis(80)).await;
        assert!(bus.w().sent.len() > n, "still sending the frozen setpoint");
        assert!(robot.move_ee(Arm::Left, p, q).await.is_err());
    }

    #[test]
    fn another_writer_refuses_the_start() {
        let bus = FakeBus::new();
        bus.w().foreign = 1;
        let err = DdsRobot::start(Box::new(bus.clone()), test_body(), cfg(), None, None)
            .err()
            .unwrap();
        assert!(err.to_string().contains("not taking over"), "{err}");
        assert!(bus.w().sent.is_empty());
    }

    #[tokio::test]
    async fn another_writer_while_running_stops_the_driver() {
        let bus = FakeBus::new();
        let robot = DdsRobot::start(
            Box::new(bus.clone()),
            test_body(),
            Config {
                max_speed: 0.3,
                ..cfg()
            },
            None,
            None,
        )
        .unwrap();
        let (p, q) = left_pose(REACH);
        let id = robot.move_ee(Arm::Left, p, q).await.unwrap();
        tokio::time::sleep(Duration::from_millis(20)).await;
        bus.w().foreign = 3;
        let g = wait_final(&robot, &id).await;
        assert_eq!(g.status, "aborted");
        assert!(g.message.contains("another program"), "{}", g.message);
        let n = bus.w().sent.len();
        tokio::time::sleep(Duration::from_millis(40)).await;
        assert_eq!(bus.w().sent.len(), n, "no command after a conflict");
        assert!(robot.move_ee(Arm::Left, p, q).await.is_err());
    }

    #[tokio::test]
    async fn grippers_report_the_measured_opening() {
        let bus = FakeBus::new();
        let robot = start(&bus);
        let id = robot.grip(Arm::Right, true).await.unwrap();
        let g = wait_final(&robot, &id).await;
        assert_eq!(g.status, "succeeded");
        assert_eq!(
            g.result,
            json!({"commanded_m": 0.0, "measured_m": 0.0, "holding": false})
        );
        bus.w().stuck.push(DEX1[0]); // something between the left fingers
        bus.w().q[DEX1[0]] = 2.7;
        let id = robot.grip(Arm::Left, true).await.unwrap();
        let g = wait_final(&robot, &id).await;
        assert_eq!(g.status, "succeeded");
        assert_eq!(g.result["holding"], true, "{}", g.result);
        assert_eq!(g.result["measured_m"], 0.041);
        let id = robot.grip(Arm::Right, false).await.unwrap();
        let g = wait_final(&robot, &id).await;
        assert_eq!(g.status, "succeeded");
        assert_eq!(g.result["commanded_m"], 0.082);
    }

    fn base_sent(bus: &FakeBus) -> Vec<(u32, f64, f64)> {
        bus.w().base_sent.clone()
    }

    /// After the last velocity: 0.5 s of zeros, then nothing for a while.
    async fn brakes_then_goes_quiet(bus: &FakeBus, from: usize) {
        tokio::time::sleep(Duration::from_millis(300)).await;
        let sent = base_sent(bus);
        let zeros = &sent[from..];
        assert!(zeros.iter().all(|s| s.1 == 0.0 && s.2 == 0.0), "{zeros:?}");
        let span = zeros.last().unwrap().0 - zeros[0].0;
        assert!((BRAKE_MS - 20..=BRAKE_MS + 20).contains(&span), "{span}");
        tokio::time::sleep(Duration::from_millis(100)).await;
        assert_eq!(base_sent(bus).len(), sent.len(), "nothing after the brake");
    }

    fn first_zero_after(sent: &[(u32, f64, f64)], from: usize) -> usize {
        from + sent[from..]
            .iter()
            .position(|s| s.1 == 0.0 && s.2 == 0.0)
            .unwrap()
    }

    #[tokio::test]
    async fn a_drive_publishes_only_while_driving_and_ends_with_a_brake() {
        let bus = FakeBus::new();
        let robot = start(&bus);
        tokio::time::sleep(Duration::from_millis(50)).await;
        assert!(base_sent(&bus).is_empty(), "nothing before a drive");
        let id = robot.drive(-0.2, 0.3).await.unwrap();
        let g = wait_final(&robot, &id).await;
        assert_eq!(g.status, "succeeded", "{}", g.message);
        assert!(
            (g.result["moved_m"].as_f64().unwrap() - 0.2).abs() < base::POS_TOL,
            "{}",
            g.result
        );
        assert!(
            (g.result["turned_rad"].as_f64().unwrap() - 0.3).abs() < base::YAW_TOL,
            "{}",
            g.result
        );
        let sent = base_sent(&bus);
        assert!(
            sent.iter()
                .all(|s| s.1.abs() <= base::MAX_LIN && s.2.abs() <= base::MAX_ANG)
        );
        assert!(sent.iter().any(|s| s.1 < 0.0) && sent.iter().any(|s| s.2 > 0.0));
        let last_go = sent.iter().rposition(|s| s.1 != 0.0 || s.2 != 0.0).unwrap();
        brakes_then_goes_quiet(&bus, last_go + 1).await;
    }

    #[tokio::test]
    async fn cancelling_a_drive_brakes_and_then_sends_nothing() {
        let bus = FakeBus::new();
        let robot = start(&bus);
        let id = robot.drive(-0.4, 0.0).await.unwrap();
        tokio::time::sleep(Duration::from_millis(20)).await;
        let n = base_sent(&bus).len();
        assert!(n > 0);
        assert_eq!(robot.cancel_goal(&id).await.unwrap(), "canceled");
        let first = first_zero_after(&base_sent(&bus), n - 1);
        assert!(
            base_sent(&bus)[first..].iter().all(|s| s.1 == 0.0),
            "after the cancel only zeros"
        );
        brakes_then_goes_quiet(&bus, first).await;
        assert_eq!(
            robot.goal(&id, Duration::ZERO).await.unwrap().status,
            "canceled"
        );
    }

    #[tokio::test]
    async fn a_new_drive_brakes_the_old_one_first() {
        let bus = FakeBus::new();
        let robot = start(&bus);
        let old = robot.drive(-0.4, 0.0).await.unwrap();
        tokio::time::sleep(Duration::from_millis(20)).await;
        let n = base_sent(&bus).len();
        let new = robot.drive(0.0, -0.5).await.unwrap();
        assert_eq!(
            robot.goal(&old, Duration::ZERO).await.unwrap().status,
            "preempted"
        );
        let g = wait_final(&robot, &new).await;
        assert_eq!(g.status, "succeeded", "{}", g.message);
        let sent = base_sent(&bus);
        let first = first_zero_after(&sent, n - 1);
        let turn = first + sent[first..].iter().position(|s| s.2 != 0.0).unwrap();
        assert!(
            sent[turn].0 - sent[first].0 >= BRAKE_MS - 10,
            "the brake comes first"
        );
        assert!(sent[first..turn].iter().all(|s| s.1 == 0.0 && s.2 == 0.0));
    }

    #[tokio::test]
    async fn arms_grippers_and_the_base_wait_for_each_other() {
        let bus = FakeBus::new();
        let robot = start(&bus);
        let (p, q) = left_pose(START);
        let id = robot.drive(-0.4, 0.0).await.unwrap();
        let e = robot.move_ee(Arm::Left, p, q).await.unwrap_err();
        assert!(e.to_string().contains("base is driving"), "{e}");
        let e = robot.grip(Arm::Left, true).await.unwrap_err();
        assert!(e.to_string().contains("base is driving"), "{e}");
        robot.cancel_goal(&id).await.unwrap();
        brake_ends(&robot).await;
        let grip = robot.grip(Arm::Left, true).await.unwrap();
        let e = robot.drive(-0.1, 0.0).await.unwrap_err();
        assert!(e.to_string().contains("arm or gripper is moving"), "{e}");
        wait_final(&robot, &grip).await;
        robot.drive(-0.1, 0.0).await.unwrap();
    }

    #[tokio::test]
    async fn a_base_that_does_not_move_is_reported_blocked() {
        let bus = FakeBus::new();
        bus.w().base_stuck = true;
        let robot = start(&bus);
        let id = robot.drive(-0.4, 0.0).await.unwrap();
        let g = wait_final(&robot, &id).await;
        assert_eq!(g.status, "aborted");
        assert!(g.message.starts_with("blocked"), "{}", g.message);
        let sent = base_sent(&bus);
        let first = first_zero_after(&sent, 0);
        brakes_then_goes_quiet(&bus, first).await;
    }

    #[tokio::test]
    async fn another_base_sender_stops_the_drive_without_a_fight() {
        let bus = FakeBus::new();
        let robot = start(&bus);
        let id = robot.drive(-0.4, 0.0).await.unwrap();
        tokio::time::sleep(Duration::from_millis(20)).await;
        bus.w().foreign_base = 1;
        let g = wait_final(&robot, &id).await;
        assert_eq!(g.status, "aborted");
        assert!(g.message.contains("another program"), "{}", g.message);
        let n = base_sent(&bus).len();
        tokio::time::sleep(Duration::from_millis(100)).await;
        assert_eq!(base_sent(&bus).len(), n, "no brake against another sender");
        let e = robot.drive(-0.1, 0.0).await.unwrap_err();
        assert!(e.to_string().contains("another program"), "{e}");
    }

    #[tokio::test]
    async fn cancel_grip_freezes_at_current_opening() {
        let bus = FakeBus::new();
        let robot = start(&bus);
        let id = robot.grip(Arm::Right, true).await.unwrap();
        // Wait until the right gripper has ramped partway from DEX1_OPEN_Q (5.4) toward 0.0.
        for _ in 0..200 {
            if f64::from(bus.w().q[DEX1[1]]) < 4.0 {
                break;
            }
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        assert_eq!(robot.cancel_goal(&id).await.unwrap(), "canceled");
        let frozen = bus.w().sent.last().unwrap().motor_cmd[DEX1[1]].q;
        assert!(
            frozen > 0.5 && frozen < 5.0,
            "expected mid-stroke freeze, got q={frozen}"
        );
        let before = bus.w().sent.len();
        tokio::time::sleep(Duration::from_millis(40)).await;
        let later = bus.w().sent[before..].to_vec();
        assert!(!later.is_empty());
        for cmd in &later {
            assert!(
                (cmd.motor_cmd[DEX1[1]].q - frozen).abs() < 1e-4,
                "gripper kept closing after cancel: {} vs {frozen}",
                cmd.motor_cmd[DEX1[1]].q
            );
        }
        assert_eq!(
            robot.goal(&id, Duration::ZERO).await.unwrap().status,
            "canceled"
        );
    }

    #[tokio::test]
    async fn cancel_fails_when_hold_frame_cannot_be_sent() {
        let bus = FakeBus::new();
        let robot = DdsRobot::start(
            Box::new(bus.clone()),
            test_body(),
            Config {
                max_speed: 0.3,
                ..cfg()
            },
            None,
            None,
        )
        .unwrap();
        let (p, q) = left_pose(REACH);
        let id = robot.move_ee(Arm::Left, p, q).await.unwrap();
        tokio::time::sleep(Duration::from_millis(20)).await;
        bus.w().fail_send = true;
        tokio::time::sleep(Duration::from_millis(20)).await;
        assert!(
            robot.cancel_goal(&id).await.is_err(),
            "cancel_goal must fail when the bus faults and cannot send a hold frame"
        );
    }

    #[tokio::test]
    async fn starts_are_refused_while_the_base_brakes() {
        let bus = FakeBus::new();
        let robot = start(&bus);
        let drive_id = robot.drive(-0.4, 0.0).await.unwrap();
        tokio::time::sleep(Duration::from_millis(20)).await;
        assert_eq!(robot.cancel_goal(&drive_id).await.unwrap(), "canceled");
        let (p, q) = left_pose(REACH);
        for e in [
            robot.move_ee(Arm::Left, p, q).await.unwrap_err(),
            robot.grip(Arm::Left, true).await.unwrap_err(),
            robot.drive(-0.1, 0.0).await.unwrap_err(),
        ] {
            assert!(e.to_string().contains("braking"), "{e}");
        }
        brake_ends(&robot).await;
        robot.move_ee(Arm::Left, p, q).await.unwrap();
    }

    async fn brake_ends(robot: &DdsRobot) {
        let t = Instant::now();
        while robot.core().brake.is_some() {
            assert!(
                t.elapsed() < Duration::from_secs(3),
                "the brake never ended"
            );
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    }

    #[tokio::test]
    async fn foreign_base_command_during_brake_stops_publishing_zero_twist() {
        let bus = FakeBus::new();
        let robot = start(&bus);
        let id = robot.drive(-0.4, 0.0).await.unwrap();
        tokio::time::sleep(Duration::from_millis(20)).await;
        assert_eq!(robot.cancel_goal(&id).await.unwrap(), "canceled");
        // Now drive is None, brake is active (~500 ms robot time = ~50 ms here).
        bus.w().foreign_base = 1;
        tokio::time::sleep(Duration::from_millis(10)).await;
        let after_conflict = base_sent(&bus).len();
        tokio::time::sleep(Duration::from_millis(30)).await;
        assert_eq!(
            base_sent(&bus).len(),
            after_conflict,
            "driver kept publishing zero twist during brake after foreign_base"
        );
    }

    #[test]
    fn wait_and_leg_transition_do_not_inflate_commanded_distance() {
        let mut st = BodyState {
            q: [0.0; MOTORS],
            dq: [0.0; MOTORS],
            tick: 1000,
            mode_machine: 0,
            lift: 0.1,
            waist_pitch: 0.0,
            odom: Some(Odom::default()),
        };
        let now = Instant::now();
        let mut core = Core::new(Arc::new(test_body()), cfg(), st);
        core.start_drive(0.2, 0.3, now).unwrap();

        // Step 1: Turn starts with Cmd::Go.
        st.tick = 1010;
        core.step(Some(st), now);
        assert!(core.twist.unwrap().1 > 0.0);

        // Steps over 400 ms robot time: coasting near turn target triggers Cmd::Wait (0, 0).
        st.odom = Some(Odom {
            yaw: 0.27,
            ang: 0.2,
            ..Odom::default()
        });
        for k in 1..=40 {
            st.tick = 1010 + k * 10;
            core.step(Some(st), now);
            assert_eq!(core.twist, Some((0.0, 0.0)));
        }

        // Turn settles (Cmd::Arrived) and immediately switches to Line (Cmd::Go at 0.1 m/s).
        st.tick = 1420;
        st.odom = Some(Odom {
            yaw: 0.3,
            ang: 0.0,
            ..Odom::default()
        });
        core.step(Some(st), now);
        assert!(core.twist.unwrap().0 > 0.0);
        let commanded = core.drive.as_ref().unwrap().commanded;
        assert!(
            commanded <= 0.002,
            "coasting wait time inflated commanded distance to {commanded:.4} m"
        );
    }

    #[tokio::test]
    async fn pruning_old_goals_keeps_active_motion_alive() {
        let bus = FakeBus::new();
        let robot = DdsRobot::start(
            Box::new(bus.clone()),
            test_body(),
            Config {
                max_speed: 0.5,
                ..cfg()
            },
            None,
            None,
        )
        .unwrap();
        let (p, q) = left_pose(REACH);
        let left_id = robot.move_ee(Arm::Left, p, q).await.unwrap();
        // Trigger > KEPT_GOALS newer goals on the right gripper while the left arm is still moving.
        for i in 0..(KEPT_GOALS + 5) {
            let _ = robot.grip(Arm::Right, i % 2 == 0).await.unwrap();
        }
        let g = wait_final(&robot, &left_id).await;
        assert_eq!(g.status, "succeeded", "{g:?}");
    }

    #[test]
    fn trajectories_are_minimum_jerk_in_robot_time() {
        let m = Motion {
            goal: 1,
            path: vec![[0.0; 7], [0.5; 7], [1.0; 7]],
            time: vec![0.0, 0.5, 1.0],
            t0: u32::MAX - 100,
            duration_ms: 1000.0,
            settled_since: None,
        };
        assert_eq!(m.at(u32::MAX - 100)[0], 0.0);
        assert!((m.at(399)[0] - 0.5).abs() < 1e-9); // wraps: 500 ms after t0
        assert_eq!(m.at(5000)[0], 1.0);
        // no step at either end
        assert!(m.at(u32::MAX - 90)[0] < 1e-4);
        // a point reached early in time: halfway in time is past it
        let m = Motion {
            time: vec![0.0, 0.25, 1.0],
            ..m
        };
        assert!((m.at(399)[0] - (0.5 + 0.5 * 0.25 / 0.75)).abs() < 1e-9);
    }
}
