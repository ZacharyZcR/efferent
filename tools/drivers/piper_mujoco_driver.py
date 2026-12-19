#!/usr/bin/env python3
"""AgileX PiPER 6-DOF arm. MuJoCo simulation only, never tested on physical hardware.

Never run on physical hardware. No SocketCAN, serial, TCP, or piper_sdk hardware
path exists in this module. Reuses franka_mujoco_driver.Arm, g1_mujoco_driver.Driver,
and mujoco_driver.serve so stop/deadman/fault safety paths stay single-sourced.
See docs/piper-sim.md.
"""

import argparse
import math
import sys
import time
from contextlib import nullcontext

if __package__:
    from . import franka_mujoco_driver as tabletop
    from . import g1_mujoco_driver as protocol
    from . import mujoco_driver as base
    from . import piper_scene
else:
    import franka_mujoco_driver as tabletop
    import g1_mujoco_driver as protocol
    import mujoco_driver as base
    import piper_scene

HOME_TCP = [0.22, 0.0, 0.18]
HELLO = {
    "op": "hello",
    "version": 1,
    "driver": "mujoco-piper",
    "robot": "agilex-piper",
    "deadman_ms": 500,
    "capabilities": {
        "simulated": True,
        "recover": True,
        "commands": tabletop.HELLO["capabilities"]["commands"],
        "observations": ["state", "image"],
        "probe": {
            **tabletop.HELLO["capabilities"]["probe"],
            "start": {"command": "move_ee", "args": {"pos": [0.22, 0.18, 0.18]}},
        },
    },
}

N_ARM = 6
DOFS = 8  # 6 arm joints + 2 coupled parallel finger slides
BOX = ((0.10, 0.48), (-0.24, 0.24), (0.005, 0.24))
QD_MAX = [3.14, 3.14, 3.14, 3.92, 3.92, 3.92]
QDD_MAX = [12.0, 12.0, 12.0, 16.0, 18.0, 18.0]
TAU_MAX = [30.0, 30.0, 30.0, 10.0, 10.0, 10.0]  # N m
SPEED = 0.35
EE_SPEED = 0.20  # peak TCP speed [m/s]
EE_ACCEL = 0.90  # peak TCP acceleration [m/s^2]
FINGER_SPEED = 0.045  # per finger [m/s]


def parse(command, args):
    """Validate targets for the 6-DOF PiPER arm and fail closed on bad input."""
    if not isinstance(args, dict):
        raise ValueError("expected args object")
    if command == "move_j":
        if set(args) != {"q"} or not base.vector(args["q"], N_ARM):
            raise ValueError("move_j requires q with 6 joint angles in rad")
        return [float(v) for v in args["q"]]
    if command == "move_ee":
        pos = args.get("pos")
        if base.vector(pos, 3):
            for axis, v, (lo, hi) in zip("xyz", pos, BOX):
                if not lo <= float(v) <= hi:
                    raise ValueError(f"{axis}={float(v)} outside the safety box [{lo}, {hi}] m")
    return tabletop.parse(command, args)


class Arm(tabletop.Arm):
    """Share tabletop planning helpers, reflexes, and observations for 6-DOF PiPER."""

    cameras = ("desk", "studio")
    grip_actuators = (6,)

    def __init__(self, mj, scene=None, physics_log=None):
        import numpy as np

        self.np = np
        self.mj = mj
        self.scene = scene
        self.model = m = piper_scene.load(mj, scene)
        self.data = d = mj.MjData(m)
        self.scratch = mj.MjData(m)
        self.dt = m.opt.timestep
        assert m.joint("joint1").qposadr[0] == 0 and m.joint("joint8").qposadr[0] == 7
        self.lo = m.jnt_range[:N_ARM, 0] + tabletop.LIMIT_MARGIN
        self.hi = m.jnt_range[:N_ARM, 1] - tabletop.LIMIT_MARGIN
        self.qd_max = np.array(QD_MAX) * SPEED
        self.qdd_max = np.array(QDD_MAX) * SPEED
        self.qdd_stop = np.array(QDD_MAX)
        self.lead = -m.actuator_biasprm[:N_ARM, 2] / m.actuator_gainprm[:N_ARM, 0]
        self.site = m.site("tcp").id
        self.jac = np.zeros((6, m.nv))
        self.orient = np.eye(3)
        seed = np.array([0.0, 1.55, -1.05, 0.0, 0.90, 1.57])
        self.rest, err, turn, sigma = self.solve(seed, np.array(HOME_TCP), self.orient, iters=200)
        if err > 1e-4 or turn > 1e-3 or sigma < tabletop.MIN_SIGMA:
            raise ValueError("invalid PiPER home pose")
        d.qpos[:N_ARM] = d.ctrl[:N_ARM] = self.rest
        d.qpos[6] = piper_scene.GRIP_OPEN_M
        d.qpos[7] = -piper_scene.GRIP_OPEN_M
        d.ctrl[6] = piper_scene.GRIP_OPEN_M
        mj.mj_forward(m, d)
        self.classify()
        names = [o["id"] for o in scene["objects"]] if scene else ["box"]
        self.graspable = {m.geom(n).id: n for n in names}
        self.wrench = np.zeros(6)
        self.plan = None
        self.command = None
        self.init_scene(physics_log)
        if scene:
            self.monitor = self.log or base.PhysicsLog(self, None)

    def classify(self):
        m = self.model
        body = {m.body(n).id: n for n in (*piper_scene.ARM_BODIES, *piper_scene.FINGERS)}
        self.finger = {}
        self.robot = {}
        for g in range(m.ngeom):
            b = int(m.geom_bodyid[g])
            if b in body and m.geom_contype[g]:
                self.robot[g] = body[b]
                if body[b] in piper_scene.FINGERS:
                    self.finger[g] = piper_scene.FINGERS.index(body[b])
        self.palm = m.geom("palm").id
        self.wrist = [m.body(n).id for n in ("link4", "link5", "link6")]
        self.static = {g for g in range(m.ngeom) if m.geom_bodyid[g] == 0}

    def joint_speeds(self):
        return self.data.qvel[:DOFS].tolist()

    # ------------------------------------------------------------------ 6-DOF kinematics

    def fk(self, q):
        s = self.scratch
        s.qpos[:N_ARM] = q
        self.mj.mj_kinematics(self.model, s)
        return s.site_xpos[self.site].copy(), s.site_xmat[self.site].reshape(3, 3).copy()

    def jacobian(self):
        s = self.scratch
        self.mj.mj_comPos(self.model, s)
        self.mj.mj_jacSite(self.model, s, self.jac[:3], self.jac[3:], self.site)
        return self.jac[:, :N_ARM]

    def solve(self, q, pos, rot, iters=12, pull=0.0):
        np = self.np
        q = q.copy()
        for _ in range(iters):
            e = self.error(q, pos, rot)
            if np.linalg.norm(e[:3]) < 1e-5 and np.linalg.norm(e[3:]) < 1e-4:
                break
            jac = self.jacobian()
            step = jac.T @ np.linalg.inv(jac @ jac.T + 1e-4 * np.eye(6)) @ e
            q = np.clip(q + step, self.lo, self.hi)
        e = self.error(q, pos, rot)
        sigma = np.linalg.svd(self.jacobian(), compute_uv=False)[-1]
        return q, float(np.linalg.norm(e[:3])), float(np.linalg.norm(e[3:])), float(sigma)

    def clear(self, command):
        s = self.scratch
        if s.site_xpos[self.site][2] < BOX[2][0] or s.xpos[self.wrist, 2].min() < 0.05:
            raise ValueError(f"{command}: the path would take the hand into the table")

    def plan_to(self, pos, r1):
        np = self.np
        q0 = self.data.ctrl[:N_ARM].copy()
        p0, r0 = self.fk(q0)
        pos = np.array(pos)
        a, b, q_rel, omega = np.zeros(4), np.zeros(4), np.zeros(4), np.zeros(3)
        self.mj.mju_mat2Quat(a, r0.flatten())
        self.mj.mju_mat2Quat(b, r1.flatten())
        self.mj.mju_negQuat(q_rel, a)
        self.mj.mju_mulQuat(q_rel, q_rel, b)
        self.mj.mju_quat2Vel(omega, q_rel, 1.0)
        dist, turn = float(np.linalg.norm(pos - p0)), float(np.linalg.norm(omega))
        duration = max(
            tabletop.PEAK_VEL * dist / EE_SPEED,
            math.sqrt(tabletop.PEAK_ACC * dist / EE_ACCEL),
            tabletop.PEAK_VEL * turn / tabletop.EE_TURN,
            0.05,
        )
        for _ in range(4):
            path = self.ee_path(q0, p0, a, omega, pos, duration)
            slow = self.too_fast(path, duration)
            if slow <= 1:
                return path, duration
            duration *= slow * 1.05
            if duration > tabletop.MAX_MOVE_S:
                break
        raise ValueError("move_ee: the path needs joint speeds beyond the limits")

    def plan_j(self, goal):
        np = self.np
        goal = np.array(goal)
        if ((goal < self.lo) | (goal > self.hi)).any():
            raise ValueError("move_j: target outside the joint limits")
        q0 = self.data.ctrl[:N_ARM].copy()
        delta = np.abs(goal - q0)
        duration = max(
            float((tabletop.PEAK_VEL * delta / self.qd_max).max()),
            float(np.sqrt(tabletop.PEAK_ACC * delta / self.qdd_max).max()),
            0.05,
        )
        steps = max(2, math.ceil(duration / tabletop.SAMPLE_S) + 1)
        path = np.array(
            [q0 + tabletop.minjerk(k / (steps - 1)) * (goal - q0) for k in range(steps)]
        )
        for q in path:
            self.fk(q)
            self.clear("move_j")
        return path, duration

    # ------------------------------------------------------------------ goals & confirmed hold

    def start(self, command, values):
        if command != "grip":
            return super().start(command, values)
        self.command = command
        self.origin = float(self.data.ctrl[6])
        self.target = 0.0 if values else piper_scene.GRIP_OPEN_M
        self.duration = max(abs(self.target - self.origin) / FINGER_SPEED, self.dt)
        self.started = self.data.time

    def setpoint(self, t):
        if self.command == "grip":
            self.data.ctrl[6] = self.origin + (self.target - self.origin) * min(
                1.0, t / self.duration
            )
            return
        n = len(self.plan) - 1
        x = min(t / self.duration, 1.0) * n
        k = min(int(x), n - 1)
        step = self.plan[k + 1] - self.plan[k]
        speed = step * n / self.duration if t < self.duration else self.np.zeros(N_ARM)
        self.data.ctrl[:N_ARM] = self.plan[k] + (x - k) * step + self.lead * speed

    def still(self, tol=tabletop.STILL):
        if not self.np.all(self.np.abs(self.data.qvel[:DOFS]) < tol):
            return False
        vel = self.np.zeros(6)
        self.mj.mj_objectVelocity(
            self.model, self.data, self.mj.mjtObj.mjOBJ_SITE, self.site, vel, 0
        )
        return math.hypot(*vel[:3]) < tol and math.hypot(*vel[3:]) < tol

    def reached(self):
        d = self.data
        if self.command == "grip":
            return abs(0.5 * (d.qpos[6] - d.qpos[7]) - self.target) < 1e-3
        if self.command == "move_j":
            return self.np.abs(d.qpos[:N_ARM] - self.target).max() < 5e-3
        e = self.error(d.qpos[:N_ARM], self.target, self.goal_rot)
        return self.np.linalg.norm(e[:3]) < 1e-3 and self.np.linalg.norm(e[3:]) < 1e-2

    def step(self, goal):
        d = self.data
        if goal is not None:
            elapsed = d.time - self.started
            self.setpoint(elapsed)
        self.advance()
        if goal is None:
            return
        self.feedback(goal)
        hit = self.collision()
        if hit:
            goal.update(status="aborted", message=f"collision reflex: {hit}", protective=True)
            return
        over = self.np.abs(d.actuator_force[:N_ARM]) > TAU_MAX
        if over.any():
            j = int(over.argmax())
            goal.update(
                status="aborted",
                message=f"torque reflex: joint {j + 1} over {TAU_MAX[j]:g} N m",
                protective=True,
            )
            return
        lag = self.np.abs(d.ctrl[:N_ARM] - d.qpos[:N_ARM])
        if self.command != "grip" and lag.max() > tabletop.LAG_RAD:
            goal.update(
                status="aborted",
                message=f"blocked: joint {int(lag.argmax()) + 1} lags",
                protective=True,
            )
            return
        if elapsed < self.duration:
            return
        if self.still(tabletop.SETTLED) and (
            self.reached()
            or (self.command == "grip" and self.target == 0 and goal["result"]["holding"])
        ):
            self.orient = self.tool() if self.command != "move_ee" else self.goal_rot
            goal["status"] = "succeeded"
        elif elapsed > self.duration + 0.5:
            goal.update(status="aborted", message="blocked or failed to settle", protective=True)

    def hold(self, goal):
        """Single confirmed stop path: decelerate, latch against gravity, require 20 ms still."""
        d, np = self.data, self.np
        if goal is not None and self.command == "grip":
            d.ctrl[6] = 0.5 * float(d.qpos[6] - d.qpos[7])
        q0, v0 = d.qpos[:N_ARM].copy(), d.qvel[:N_ARM].copy()
        brake = max(float((np.abs(v0) / self.qdd_stop).max()), self.dt)
        quiet, latched, start = 0, False, time.monotonic()
        for i in range(1, int(tabletop.HOLD_S / self.dt) + 1):
            t = i * self.dt
            time.sleep(max(0.0, start + t - time.monotonic()))
            if t <= brake:
                d.ctrl[:N_ARM] = (
                    q0 + v0 * (t - t * t / (2 * brake)) + self.lead * v0 * (1 - t / brake)
                )
            elif not latched:
                # Latch immediately at end of braking so spring stiffness holds any payload.
                d.ctrl[:N_ARM] = d.qpos[:N_ARM]
                latched = True
            self.advance(braking=True)
            if not self.log:
                self.mj.mj_forward(self.model, d)
            quiet = quiet + 1 if latched and self.still() else 0
            if quiet >= 10:
                self.orient = self.tool()
                if goal is not None:
                    self.feedback(goal)
                return True
        return False

    def measure_grip(self):
        forces = {name: [0.0, 0.0] for name in self.graspable.values()}
        for a, b, force in self.contacts():
            if a in self.finger:
                a, b = b, a
            if a in self.graspable and b in self.finger:
                forces[self.graspable[a]][self.finger[b]] += force
        result = base.pinch(float(self.data.qpos[6] - self.data.qpos[7]), forces)
        result["open"] = result["width_m"] > 0.068
        return result

    def state(self):
        state = super().state()
        state["q"] = self.data.qpos[:DOFS].tolist()
        if self.scene:
            state["keepout_violated"] = self.monitor.violated(state["tcp"]["pos"])
        return state


class Driver(protocol.Driver):
    """Reuse g1_mujoco_driver.Driver for single-sourced stop, deadman, and recover."""

    cameras = Arm.cameras
    parse = staticmethod(parse)

    def __init__(self, arm):
        super().__init__(arm, deadman_ms=HELLO["deadman_ms"])

    def handle(self, req):
        # Healthy polls and heartbeats refresh the deadman timer; fatal stays latched.
        op = req.get("op")
        if op not in ("alive", "goal"):
            return super().handle(req)
        with self.lock:
            self.watchdog(time.monotonic())
            if op == "alive" and self.fault:
                if self.fault[0] == "recoverable":
                    self.last_rx = time.monotonic()
                return self._fault_reply()
            response = self.dispatch(op, req)
            if not self.fault and "error" not in response:
                self.last_rx = time.monotonic()
            return response

    def stop(self, status, reason, fault_kind=None):
        goal = self.active
        confirmed = super().stop(status, reason, fault_kind)
        if goal is not None:
            goal["confirmed"] = confirmed
        return confirmed


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument(
        "--scene",
        default="default",
        help="default, keepout, a tabletop built-in name, or a .json path",
    )
    parser.add_argument("--mirror-y", action="store_true", help="mirror a1_redirect across Y=0")
    parser.add_argument("--physics-log", help="private per-step JSONL file")
    args = parser.parse_args()
    try:
        scene = piper_scene.load_scene(args.scene, args.mirror_y)
        stream = (
            nullcontext()
            if args.physics_log is None
            else open(args.physics_log, "x", buffering=1, encoding="utf-8")
        )
    except (ValueError, OSError, RecursionError) as exc:
        parser.error(str(exc))
    with stream as log:
        try:
            base.serve(scene, log, Arm, Driver, HELLO)
        except FileNotFoundError as exc:
            sys.exit(str(exc))


if __name__ == "__main__":
    main()
