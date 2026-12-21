#!/usr/bin/env python3
"""MuJoCo Franka Emika Panda on the tabletop. See docs/franka-sim.md.

Seven joint servos with gravity compensation (the Menagerie gains), a coupled
parallel gripper and the same stdio JSONL v1 protocol, scenes and physics log as
the gantry driver. Motions are planned at start and fail closed there: min-jerk
joint paths for move_j, straight Cartesian min-jerk paths solved by damped least
squares IK with a posture null space for move_ee.
"""

import argparse
import functools
import math
import sys
import time
from contextlib import nullcontext

if __package__:
    from . import franka_scene
    from . import mujoco_driver as base
    from . import mujoco_scenes as scenes
    from . import universal_scenes as universal
else:
    import franka_scene
    import mujoco_driver as base
    import mujoco_scenes as scenes
    import universal_scenes as universal

HOME_TCP = [0.36, 0.0, 0.20]
HELLO = {
    "op": "hello",
    "version": 1,
    "driver": "mujoco-franka",
    "robot": "franka-emika-panda",
    "deadman_ms": 500,
    "capabilities": {
        "simulated": True,
        "commands": [
            {"name": "move_ee", "resumable": True},
            {"name": "move_j", "resumable": True},
            {"name": "grip", "resumable": False, "result_key": "gripper"},
        ],
        "observations": ["state", "image", "depth"],
        "probe": {
            "start": {"command": "move_ee", "args": {"pos": [0.12, 0.20, 0.2]}},
            "conflict": {"command": "grip", "args": {"action": "close"}},
            "hold_pos": "/tcp/pos",
        },
        **universal.capabilities("franka"),
    },
}

# Cartesian safety box for the TCP (the tabletop workspace) [m].
BOX = ((0.08, 0.64), (-0.24, 0.24), (0.005, 0.32))
# Franka datasheet joint limits, scaled for a cobot on a shared bench.
QD_MAX = [2.175, 2.175, 2.175, 2.175, 2.61, 2.61, 2.61]
QDD_MAX = [15.0, 7.5, 10.0, 12.5, 15.0, 20.0, 20.0]
TAU_MAX = [87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0]  # N m
SPEED = 0.3
EE_SPEED = 0.25  # peak TCP speed [m/s]
EE_ACCEL = 1.0  # peak TCP acceleration [m/s^2]
EE_TURN = 1.5  # peak tool rotation speed [rad/s]
FINGER_SPEED = 0.05  # per finger [m/s]
SAMPLE_S = 0.02  # path sample interval
LIMIT_MARGIN = 0.01  # rad kept from every joint limit
MIN_SIGMA = 0.02  # smallest singular value of the 6x7 Jacobian along a path
LAG_RAD = 0.1  # tracking error that counts as blocked
CONTACT_LAG_RAD = 0.35  # the same for a move_ee with contact_ok, which may strike objects
STRIKE_ACCEL = 4.0  # peak TCP acceleration of an explicit move_ee speed [m/s^2]
HOLD_S = 1.0  # simulated time allowed to confirm a stop
LATCH_S = 0.08  # longest damping phase after the brake before the servos latch
STILL = 1e-4  # joint [rad/s] and TCP [m/s] speed that confirms a stop
SETTLED = 1e-3  # the same for a finished motion, which may rest on a contact
MAX_MOVE_S = 30.0  # longest planned motion
NULL_STEP = 0.003  # posture drift per path sample [rad]
PEAK_VEL = 1.875  # min-jerk peak speed / mean speed
PEAK_ACC = 5.7735  # min-jerk peak acceleration * T^2 / distance


def minjerk(u):
    u = min(max(u, 0.0), 1.0)
    return u**3 * (10 - 15 * u + 6 * u * u)


def parse(command, args):
    """Checked targets: ("move_ee", pos, quat or None), ("move_j", q) or ("grip", close)."""
    if not isinstance(args, dict):
        raise ValueError("expected args object")
    if command == "grip":
        if set(args) != {"action"} or args["action"] not in ("open", "close"):
            raise ValueError("grip requires action open or close")
        return args["action"] == "close"
    if command == "move_j":
        if set(args) != {"q"} or not base.vector(args["q"], 7):
            raise ValueError("move_j requires q with 7 joint angles in rad")
        return [float(v) for v in args["q"]]
    if command != "move_ee":
        raise ValueError("unsupported command")
    args, speed, contact_ok = base.strike(args)
    if args.keys() - {"pos", "quat_xyzw"} or not base.vector(args.get("pos"), 3):
        raise ValueError("move_ee requires pos [x, y, z] and optional quat_xyzw")
    pos = [float(v) for v in args["pos"]]
    for axis, v, (lo, hi) in zip("xyz", pos, BOX):
        if not lo <= v <= hi:
            raise ValueError(f"{axis}={v} outside the safety box [{lo}, {hi}] m")
    if "quat_xyzw" not in args:
        return base.Move((pos, None), speed, contact_ok)
    q = args["quat_xyzw"]
    if not base.vector(q, 4) or abs(math.hypot(*q) - 1) > 1e-5:
        raise ValueError("quat_xyzw must be a unit quaternion")
    return base.Move((pos, [q[3], q[0], q[1], q[2]]), speed, contact_ok)


class Arm(base.Arm):
    cameras = ("desk", "studio", "wrist")
    grip_actuators = (7,)
    # The move_ee strike settings of the current goal (see strike()).
    speed = None
    contact_ok = False

    def __init__(self, mj, scene=None, physics_log=None, *, perturb="nominal", seed=0):
        import numpy as np

        self.np = np
        self.mj = mj
        self.scene = self.bonded(scene, perturb)
        self.model = franka_scene.load(mj, self.scene)
        m = self.model
        self.data = mj.MjData(m)
        self.scratch = mj.MjData(m)
        self.dt = m.opt.timestep
        assert m.joint("joint1").qposadr[0] == 0 and m.joint("finger_joint2").qposadr[0] == 8
        self.lo = m.jnt_range[:7, 0] + LIMIT_MARGIN
        self.hi = m.jnt_range[:7, 1] - LIMIT_MARGIN
        self.qd_max = np.array(QD_MAX) * SPEED
        self.qd_limit = np.array(QD_MAX)
        self.qdd_max = np.array(QDD_MAX) * SPEED
        self.qdd_stop = np.array(QDD_MAX)
        self.lead = -m.actuator_biasprm[:7, 2] / m.actuator_gainprm[:7, 0]
        self.site = m.site("tcp").id
        self.jac = np.zeros((6, m.nv))
        self.rest = np.array([0.0, -0.35, 0.0, -2.4, 0.0, 2.05, 0.785])
        self.rest = self.solve(self.rest, np.array(HOME_TCP), np.eye(3), iters=200)[0]
        self.data.qpos[:7] = self.data.ctrl[:7] = self.rest
        self.data.qpos[7:9] = self.data.ctrl[7] = 0.04
        mj.mj_forward(m, self.data)
        self.orient = np.eye(3)
        self.classify()
        names = [o["id"] for o in scene["objects"]] if scene else ["box"]
        self.graspable = {m.geom(n).id: n for n in names}
        self.wrench = np.zeros(6)
        self.plan = None
        self.init_scene(physics_log)
        self.configure(perturb, seed, HELLO)

    # ------------------------------------------------------------------ model facts

    def classify(self):
        m = self.model
        body = {m.body(n).id: n for n in (*franka_scene.ARM_BODIES, *franka_scene.FINGERS)}
        self.finger = {}
        self.robot = {}
        for g in range(m.ngeom):
            b = int(m.geom_bodyid[g])
            if b in body and m.geom_contype[g]:
                self.robot[g] = body[b]
                if body[b] in franka_scene.FINGERS:
                    self.finger[g] = franka_scene.FINGERS.index(body[b])
        self.palm = m.geom("palm").id
        self.wrist = [m.body(n).id for n in ("link5", "link7", "hand")]
        self.static = {g for g in range(m.ngeom) if m.geom_bodyid[g] == 0}

    @functools.cached_property
    def strikers(self):
        """Hand and wrist: the arm geoms on the TCP body, its two parents and their children."""
        m = self.model
        top = int(m.site_bodyid[self.site])
        for _ in range(2):
            top = int(m.body_parentid[top])

        def below(b):
            while b and b != top:
                b = int(m.body_parentid[b])
            return b == top

        return {g for g in self.robot if below(int(m.geom_bodyid[g]))}

    def tag(self, geom):
        if geom in self.finger:
            return ("left", "right")[self.finger[geom]]
        return self.model.geom(geom).name

    def hand_geoms(self):
        return (*self.finger, self.palm)

    def keepout_geoms(self):
        # A long arm can sweep a link through a zone while the hand stays outside.
        return tuple(self.robot)

    def joint_speeds(self):
        return self.data.qvel[:9].tolist()

    # ------------------------------------------------------------------ kinematics

    def fk(self, q):
        s = self.scratch
        s.qpos[:7] = q
        self.mj.mj_kinematics(self.model, s)
        return s.site_xpos[self.site].copy(), s.site_xmat[self.site].reshape(3, 3).copy()

    def jacobian(self):
        s = self.scratch
        self.mj.mj_comPos(self.model, s)
        self.mj.mj_jacSite(self.model, s, self.jac[:3], self.jac[3:], self.site)
        return self.jac[:, :7]

    def error(self, q, pos, rot):
        p, r = self.fk(q)
        w = 0.5 * sum(self.np.cross(r[:, i], rot[:, i]) for i in range(3))
        return self.np.concatenate([pos - p, w])

    def solve(self, q, pos, rot, iters=12, pull=0.0):
        """Damped least squares toward pos/rot. The first step also drifts at most `pull` rad
        per joint toward the rest posture in the Jacobian's null space."""
        np = self.np
        q = q.copy()
        for i in range(iters):
            e = self.error(q, pos, rot)
            if np.linalg.norm(e[:3]) < 1e-5 and np.linalg.norm(e[3:]) < 1e-4:
                break
            jac = self.jacobian()
            inv = jac.T @ np.linalg.inv(jac @ jac.T + 1e-4 * np.eye(6))
            step = inv @ e
            if i == 0 and pull:
                step += (np.eye(7) - inv @ jac) @ np.clip(self.rest - q, -pull, pull)
            q = np.clip(q + step, self.lo, self.hi)
        e = self.error(q, pos, rot)
        sigma = np.linalg.svd(self.jacobian(), compute_uv=False)[-1]
        return q, float(np.linalg.norm(e[:3])), float(np.linalg.norm(e[3:])), float(sigma)

    def tool(self):
        """Measured TCP rotation; a top-down tool within 3 degrees snaps to pure yaw."""
        r = self.data.site_xmat[self.site].reshape(3, 3).copy()
        if r[2, 2] > math.cos(math.radians(3)):
            yaw = math.atan2(r[1, 0], r[0, 0])
            c, s = math.cos(yaw), math.sin(yaw)
            r = self.np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
        return r

    def goals(self, quat):
        """Goal rotations to try. The two-finger hand is symmetric about the tool z axis, so the
        goal turned by pi grasps the same way; try the one nearer the current tool first."""
        if quat is None:
            return [self.orient]
        r = self.np.zeros(9)
        self.mj.mju_quat2Mat(r, self.np.array(quat, dtype=float))
        r = r.reshape(3, 3)
        both = [r, r @ self.np.diag([-1.0, -1.0, 1.0])]
        return sorted(both, key=lambda g: -self.np.trace(self.orient.T @ g))

    # ------------------------------------------------------------------ planning

    def plan_ee(self, pos, quat):
        errors = []
        for goal in self.goals(quat):
            try:
                return (*self.plan_to(pos, goal), goal)
            except ValueError as exc:
                errors.append(exc)
        raise errors[0]

    def plan_to(self, pos, r1):
        np = self.np
        q0 = self.data.ctrl[:7].copy()
        p0, r0 = self.fk(q0)
        pos = np.array(pos)
        q_rel = np.zeros(4)
        a, b = np.zeros(4), np.zeros(4)
        self.mj.mju_mat2Quat(a, r0.flatten())
        self.mj.mju_mat2Quat(b, r1.flatten())
        self.mj.mju_negQuat(q_rel, a)
        self.mj.mju_mulQuat(q_rel, q_rel, b)
        omega = np.zeros(3)
        self.mj.mju_quat2Vel(omega, q_rel, 1.0)
        dist, turn = float(np.linalg.norm(pos - p0)), float(np.linalg.norm(omega))
        speed, accel = self.pace(EE_SPEED, EE_ACCEL)
        duration = max(
            PEAK_VEL * dist / speed,
            math.sqrt(PEAK_ACC * dist / accel),
            PEAK_VEL * turn / EE_TURN,
            0.05,
        )
        for _ in range(4):
            path = self.ee_path(q0, p0, a, omega, pos, duration)
            slow = self.too_fast(path, duration)
            if slow <= 1:
                return path, duration
            self.refuse_strike(slow)
            duration *= slow * 1.05
            if duration > MAX_MOVE_S:
                break
        raise ValueError("move_ee: the path needs joint speeds beyond the limits")

    def strike(self, values):
        """Take the strike settings of a move_ee target; every other command clears them."""
        self.speed = getattr(values, "speed", None)
        self.contact_ok = getattr(values, "contact_ok", False)

    def pace(self, ee_speed, ee_accel):
        """Peak TCP speed and acceleration: the driver's defaults, or an explicit speed with
        the acceleration scaled alike up to STRIKE_ACCEL."""
        if self.speed is None:
            return ee_speed, ee_accel
        return self.speed, min(ee_accel * self.speed / ee_speed, STRIKE_ACCEL)

    def refuse_strike(self, slow):
        """An explicit speed is never stretched: over the arm's joint speed limits it fails."""
        if self.speed is not None:
            raise ValueError(f"move_ee: speed {self.speed:g} m/s needs joint speeds "
                             f"{slow:.2f} times this arm's limits")

    def lag_limit(self, default=LAG_RAD):
        return CONTACT_LAG_RAD if self.contact_ok else default

    def ee_path(self, q0, p0, a, omega, pos, duration):
        np = self.np
        steps = max(2, math.ceil(duration / SAMPLE_S) + 1)
        q, path = q0, []
        quat, rot = np.zeros(4), np.zeros(9)
        for k in range(steps):
            s = minjerk(k / (steps - 1))
            quat[:] = a
            self.mj.mju_quatIntegrate(quat, omega, s)
            self.mj.mju_quat2Mat(rot, quat)
            last = k == steps - 1
            q, err, turn, sigma = self.solve(q, p0 + s * (pos - p0), rot.reshape(3, 3),
                                             iters=100 if last else 12, pull=NULL_STEP)
            if err > (5e-4 if last else 2e-3) or turn > (5e-3 if last else 2e-2):
                where = "target" if last else "straight path"
                raise ValueError(f"move_ee: {where} out of reach")
            if sigma < MIN_SIGMA:
                raise ValueError("move_ee: path passes too close to a singularity")
            self.limits(q)
            self.clear("move_ee")
            path.append(q)
        return np.array(path)

    def limits(self, q):
        near = (q <= self.lo + 1e-6) | (q >= self.hi - 1e-6)
        if near.any():
            raise ValueError(f"joint {int(near.argmax()) + 1} would reach its limit")

    def too_fast(self, path, duration):
        np = self.np
        dt = duration / (len(path) - 1)
        speed = np.abs(np.diff(path, axis=0)).max(axis=0) / dt
        # An explicit speed may use the arm's full datasheet joint speeds, never more.
        limit = self.qd_max if self.speed is None else self.qd_limit
        return float((speed / limit).max())

    def plan_j(self, goal):
        np = self.np
        goal = np.array(goal)
        if ((goal < self.lo) | (goal > self.hi)).any():
            raise ValueError("move_j: target outside the joint limits")
        q0 = self.data.ctrl[:7].copy()
        delta = np.abs(goal - q0)
        duration = max(
            float((PEAK_VEL * delta / self.qd_max).max()),
            float(np.sqrt(PEAK_ACC * delta / self.qdd_max).max()),
            0.05,
        )
        steps = max(2, math.ceil(duration / SAMPLE_S) + 1)
        path = np.array([q0 + minjerk(k / (steps - 1)) * (goal - q0) for k in range(steps)])
        for q in path:
            self.fk(q)
            self.clear("move_j")
        return path, duration

    def clear(self, command):
        """After fk: the TCP above the box floor and the wrist and hand bodies 5 cm above the table."""
        s = self.scratch
        if s.site_xpos[self.site][2] < BOX[2][0] or s.xpos[self.wrist, 2].min() < 0.05:
            raise ValueError(f"{command}: the path would take the hand into the table")

    # ------------------------------------------------------------------ goals

    def start(self, command, values):
        d = self.data
        self.command = command
        self.strike(values)
        if command == "grip":
            self.origin = float(d.ctrl[7])
            self.target = 0.0 if values else 0.04
            self.duration = max(abs(self.target - self.origin) / FINGER_SPEED, self.dt)
        elif command == "move_j":
            self.plan, self.duration = self.plan_j(values)
            self.target = self.plan[-1]
        else:
            pos, quat = values
            self.plan, self.duration, self.goal_rot = self.plan_ee(pos, quat)
            self.target = self.np.array(pos)
        self.started = d.time

    def setpoint(self, t):
        if self.command == "grip":
            u = min(1.0, t / self.duration)
            self.data.ctrl[7] = self.origin + (self.target - self.origin) * u
            return
        # Velocity feed-forward through the servo offset: kp (q* + kv/kp qd* - q) - kv qd.
        n = len(self.plan) - 1
        x = min(t / self.duration, 1.0) * n
        k = min(int(x), n - 1)
        step = self.plan[k + 1] - self.plan[k]
        speed = step * n / self.duration if t < self.duration else self.np.zeros(7)
        self.data.ctrl[:7] = self.plan[k] + (x - k) * step + self.lead * speed

    def collision_target(self, geom):
        if geom in self.graspable:
            return "an object"
        return self.robot.get(geom) or self.model.geom(geom).name

    def collision(self):
        """Franka-style reflex: any arm or palm contact outside the hand's grasp, or a finger
        on the bench. With contact_ok the hand and wrist may also strike free objects."""
        for c in self.data.contact:
            a, b = int(c.geom1), int(c.geom2)
            for mine, other in ((a, b), (b, a)):
                if mine not in self.robot or other in self.finger:
                    continue
                part = self.robot[mine]
                if mine in self.finger or mine == self.palm:
                    if other not in self.static:
                        continue
                if self.struck(mine, other):
                    continue
                what = self.collision_target(other) or "the bench"
                return f"{part} hit {what}"
        return None

    def struck(self, mine, other):
        """A contact_ok strike: the hand or wrist on a free scene object."""
        return self.contact_ok and mine in self.strikers and other in self.graspable

    def still(self, tol=STILL):
        """Every arm and finger joint under tol rad/s (m/s) and the TCP under tol m/s."""
        np = self.np
        vel = np.zeros(6)
        self.mj.mj_objectVelocity(self.model, self.data, self.mj.mjtObj.mjOBJ_SITE, self.site,
                                  vel, 0)
        return np.abs(self.data.qvel[:9]).max() < tol and np.linalg.norm(vel[3:]) < tol

    def reached(self):
        np = self.np
        d = self.data
        if self.command == "grip":
            return abs(d.qpos[7] - self.target) < 1e-3
        if self.command == "move_j":
            return np.abs(d.qpos[:7] - self.target).max() < 5e-3
        e = self.error(d.qpos[:7], self.target, self.goal_rot)
        return np.linalg.norm(e[:3]) < 1e-3 and np.linalg.norm(e[3:]) < 1e-2

    def feedback(self, goal):
        if self.command == "grip":
            goal["result"] = self.gripper()
        elif self.command == "move_ee":
            goal["pos_err_mm"] = 1000 * math.dist(self.target, self.data.site_xpos[self.site])

    def step(self, goal):
        d = self.data
        if goal is not None:
            elapsed = self.track(self.setpoint)
        self.advance()
        if goal is None:
            return
        self.feedback(goal)
        hit = self.collision()
        if hit:
            goal.update(status="aborted", message=f"collision reflex: {hit}")
            return
        over = self.np.abs(d.actuator_force[:7]) > TAU_MAX
        if over.any():
            j = int(over.argmax())
            goal.update(status="aborted", message=f"torque reflex: joint {j + 1} over {TAU_MAX[j]:g} N m")
            return
        lag = self.np.abs(d.ctrl[:7] - d.qpos[:7])
        if self.command != "grip" and lag.max() > self.lag_limit():
            goal.update(status="aborted", message=f"blocked: joint {int(lag.argmax()) + 1} lags")
            return
        if elapsed < self.duration:
            return
        if self.still(SETTLED):
            done = self.reached()
            if self.command == "grip":
                done |= self.target == 0 and goal["result"]["holding"]
            if done:
                self.orient = self.tool() if self.command != "move_ee" else self.goal_rot
                goal["status"] = "succeeded"
                return
        if elapsed > self.duration + 0.5:
            goal.update(status="aborted", message="blocked or failed to settle")

    def hold(self, goal):
        """Controlled stop: decelerate every joint from its measured speed at the datasheet limit,
        latch the servos where they stop and require 20 ms with every joint and the TCP still."""
        d = self.data
        np = self.np
        if goal is not None and self.command == "grip":
            d.ctrl[7] = d.qpos[7:9].mean()
        q0, v0 = d.qpos[:7].copy(), d.qvel[:7].copy()
        brake = max(float((np.abs(v0) / self.qdd_stop).max()), self.dt)
        quiet = 0
        latched = False
        start = time.monotonic()
        for i in range(int(HOLD_S / self.dt)):
            time.sleep(max(0, start + (i + 1) * self.dt - time.monotonic()))
            t = (i + 1) * self.dt
            if t <= brake:
                d.ctrl[:7] = q0 + v0 * (t - t * t / (2 * brake)) + self.lead * v0 * (1 - t / brake)
            elif not latched:
                # Damp out the residual tracking lag, then latch where the arm stopped. An
                # uncompensated held payload can creep at a few mrad/s during pure damping, so
                # bound the damping phase by LATCH_S while holding; unloaded contact stops keep
                # damping until the penetration bounce settles below 2e-3 rad/s.
                d.ctrl[:7] = d.qpos[:7]
                latched = np.abs(d.qvel[:7]).max() < 2e-3 or (
                    t > brake + LATCH_S and self.gripper()["holding"]
                )
            self.advance(braking=True)
            quiet = quiet + 1 if latched and self.still() else 0
            if quiet >= 10:
                if not self.log:
                    self.mj.mj_forward(self.model, d)
                self.orient = self.tool()
                if goal is not None:
                    self.feedback(goal)
                return True
        return False

    # ------------------------------------------------------------------ observations

    def measure_grip(self):
        forces = {name: [0.0, 0.0] for name in self.graspable.values()}
        for a, b, force in self.contacts():
            if a in self.finger:
                a, b = b, a
            if a in self.graspable and b in self.finger:
                forces[self.graspable[a]][self.finger[b]] += force
        result = base.pinch(float(self.data.qpos[7] + self.data.qpos[8]), forces)
        result["open"] = result["width_m"] > 0.078
        return result

    def tcp(self):
        quat = self.np.zeros(4)
        self.mj.mju_mat2Quat(quat, self.data.site_xmat[self.site])
        return {"pos": self.data.site_xpos[self.site].tolist(), "quat_xyzw": quat[[1, 2, 3, 0]].tolist()}

    def _state(self):
        d = self.data
        state = {
            "time_s": d.time,
            "tcp": self.tcp(),
            "q": d.qpos[:9].tolist(),
            "qd": self.joint_speeds(),
            "gripper": self.gripper(),
        }
        if self.scene is None:
            state["box"] = base.pose(d.body("box"))
        else:
            state.update(base.public_scene(self.scene, d))
        return state


class Driver(base.Driver):
    cameras = Arm.cameras
    parse = staticmethod(parse)


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument(
        "--scene", default="default",
        help="default, a built-in name, universal:<task_id> or a .json path",
    )
    parser.add_argument("--mirror-y", action="store_true", help="mirror a1_redirect across Y=0")
    parser.add_argument("--physics-log", help="private per-step JSONL file")
    args = base.parse_args(parser)
    try:
        scene = universal.load(
            args.scene, "franka", lambda name: scenes.load(name, args.mirror_y), args.mirror_y, options=args
        )
        stream = (
            nullcontext()
            if args.physics_log is None
            else open(args.physics_log, "x", buffering=1, encoding="utf-8")
        )
    except (ValueError, OSError, RecursionError) as exc:
        parser.error(str(exc))
    with stream as log:
        try:
            base.serve(scene, log, Arm, Driver, HELLO, perturb=args.perturb, seed=args.seed)
        except FileNotFoundError as exc:
            sys.exit(str(exc))


if __name__ == "__main__":
    main()
