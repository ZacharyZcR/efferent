#!/usr/bin/env python3
"""ARX L5 (6-DOF arm). MuJoCo simulation only; never tested on physical hardware.

Never run on physical hardware. See docs/arx_l5-sim.md.
"""

import argparse
import math
import sys
import time
from contextlib import nullcontext

if __package__:
    from . import arx_l5_scene
    from . import franka_mujoco_driver as tabletop
    from . import g1_mujoco_driver as protocol
    from . import mujoco_driver as base
    from . import universal_scenes as universal
else:
    import arx_l5_scene
    import franka_mujoco_driver as tabletop
    import g1_mujoco_driver as protocol
    import mujoco_driver as base
    import universal_scenes as universal

HOME_TCP = [0.22, 0.0, 0.18]
HELLO = {
    "op": "hello",
    "version": 1,
    "deadman_ms": 500,
    "driver": "mujoco-arx-l5",
    "robot": "arx-l5",
    "capabilities": {
        "simulated": True,
        "recover": True,
        "commands": tabletop.HELLO["capabilities"]["commands"],
        "observations": ["state", "image", "depth"],
        "probe": {
            **tabletop.HELLO["capabilities"]["probe"],
            "start": {"command": "move_ee", "args": {"pos": [0.16, 0.14, 0.16]}},
        },
        **universal.capabilities("arx_l5"),
    },
}

BOX = ((0.08, 0.36), (-0.22, 0.22), (0.015, 0.22))
QD_MAX = [3.0, 3.0, 3.0, 3.5, 4.0, 4.0]
QDD_MAX = [12.0, 12.0, 12.0, 15.0, 18.0, 18.0]
TAU_MAX = [27.0, 27.0, 27.0, 10.0, 10.0, 10.0]  # N m (DM-J4340 / DM-J4310 class)
SPEED = 0.35
EE_SPEED, EE_ACCEL, EE_TURN = 0.20, 0.80, 1.50
DOFS = 8  # 6 arm joints + 2 mirrored finger slide joints


def parse(command, args):
    """Checked targets for the 6-DOF ARX L5: fails closed on unknown fields or bad ranges."""
    if not isinstance(args, dict):
        raise ValueError("expected args object")
    if command == "grip":
        if set(args) != {"action"} or args["action"] not in ("open", "close"):
            raise ValueError("grip requires action open or close")
        return args["action"] == "close"
    if command == "move_j":
        if set(args) != {"q"} or not base.vector(args["q"], 6):
            raise ValueError("move_j requires q with 6 joint angles in rad")
        return [float(v) for v in args["q"]]
    if command != "move_ee":
        raise ValueError("unsupported command")
    args, speed, contact_ok = base.strike(args)
    if args.keys() - {"pos", "yaw", "quat_xyzw"} or not base.vector(args.get("pos"), 3):
        raise ValueError("move_ee requires pos [x, y, z] and optional yaw or quat_xyzw")
    if "yaw" in args and "quat_xyzw" in args:
        raise ValueError("move_ee accepts either yaw or quat_xyzw, not both")
    pos = [float(v) for v in args["pos"]]
    for axis, v, (lo, hi) in zip("xyz", pos, BOX):
        if not lo <= v <= hi:
            raise ValueError(f"{axis}={v} outside the safety box [{lo}, {hi}] m")
    if "yaw" in args:
        yaw = args["yaw"]
        if type(yaw) not in (int, float) or not math.isfinite(yaw):
            raise ValueError("yaw must be a finite angle in radians")
        quat = [math.cos(0.5 * yaw), 0.0, 0.0, math.sin(0.5 * yaw)]
    elif "quat_xyzw" in args:
        q = args["quat_xyzw"]
        if not base.vector(q, 4) or abs(math.hypot(*q) - 1.0) > 1e-5:
            raise ValueError("quat_xyzw must be a unit quaternion")
        quat = [float(q[3]), float(q[0]), float(q[1]), float(q[2])]
    else:
        quat = None
    return base.Move((pos, quat), speed, contact_ok)


class Arm(tabletop.Arm):
    """Share tabletop planning (plan_ee, ee_path, limits, too_fast, goals, tool, tcp)."""

    cameras = ("desk", "studio", "overhead", "wrist")
    grip_actuators = (6,)

    def __init__(self, mj, scene=None, physics_log=None, root=None, *, perturb="nominal", seed=0):
        import numpy as np

        self.np = np
        self.mj = mj
        self.scene = self.bonded(arx_l5_scene.scene("default") if scene is None else scene, perturb)
        self.model = m = arx_l5_scene.load(mj, self.scene, root=root)
        self.data = d = mj.MjData(m)
        self.scratch = mj.MjData(m)
        self.dt = m.opt.timestep
        assert m.joint("joint1").qposadr[0] == 0 and m.joint("joint8").qposadr[0] == 7
        self.lo = m.jnt_range[:6, 0] + tabletop.LIMIT_MARGIN
        self.hi = m.jnt_range[:6, 1] - tabletop.LIMIT_MARGIN
        self.qd_max = np.array(QD_MAX) * SPEED
        self.qd_limit = np.array(QD_MAX)
        self.qdd_max = np.array(QDD_MAX) * SPEED
        self.qdd_stop = np.array(QDD_MAX)
        self.lead = -m.actuator_biasprm[:6, 2] / m.actuator_gainprm[:6, 0]
        self.site = m.site("tcp").id
        self.jac = np.zeros((6, m.nv))
        self.orient = np.eye(3)
        ik_seed = np.array([0.0, 1.55, 1.50, -1.45, 0.0, 0.0])
        self.rest, err, turn, sigma = self.solve(ik_seed, np.array(HOME_TCP), self.orient, 200)
        if err > 1e-4 or turn > 1e-3 or sigma < tabletop.MIN_SIGMA:
            raise ValueError("invalid ARX L5 home pose")
        d.qpos[:6] = d.ctrl[:6] = self.rest
        d.qpos[6] = d.ctrl[6] = arx_l5_scene.GRIP_OPEN_M
        d.qpos[7] = -arx_l5_scene.GRIP_OPEN_M
        mj.mj_forward(m, d)
        self.classify()
        self.graspable = {m.geom(o["id"]).id: o["id"] for o in self.scene["objects"]}
        self.wrench = np.zeros(6)
        self.command = None
        self.init_scene(physics_log)
        self.monitor = self.log or base.PhysicsLog(self, None)
        self.configure(perturb, seed, HELLO)

    def classify(self):
        m = self.model
        moving_bodies = {m.body(n).id: n for n in ("link1", "link2", "link3", "link4", "link5",
                                                   "link6", "link7", "link8")}
        self.robot, self.finger = {}, {}
        for g in range(m.ngeom):
            b = int(m.geom_bodyid[g])
            if b in moving_bodies and m.geom_contype[g]:
                self.robot[g] = moving_bodies[b]
                if moving_bodies[b] in ("link7", "link8"):
                    self.finger[g] = int(moving_bodies[b] == "link8")
        self.palm = m.geom("palm").id
        self.table = m.geom("table").id
        self.wrist = [m.body(n).id for n in ("link4", "link5", "link6")]
        self.static = {g for g in range(m.ngeom) if m.geom_bodyid[g] == 0 and m.geom_contype[g]}

    def hand_geoms(self):
        return (*self.finger, self.palm)

    def keepout_geoms(self):
        return tuple(self.robot)

    def joint_speeds(self):
        return self.data.qvel[:DOFS].tolist()

    # ------------------------------------------------------------------ 6-DOF kinematics & planning

    def fk(self, q):
        s = self.scratch
        s.qpos[:6] = q
        self.mj.mj_kinematics(self.model, s)
        return s.site_xpos[self.site].copy(), s.site_xmat[self.site].reshape(3, 3).copy()

    def jacobian(self):
        s = self.scratch
        self.mj.mj_comPos(self.model, s)
        self.mj.mj_jacSite(self.model, s, self.jac[:3], self.jac[3:], self.site)
        return self.jac[:, :6]

    def solve(self, q, pos, rot, iters=16, pull=0.0):
        """6x6 damped least squares IK (pull accepted for tabletop.Arm.ee_path compatibility)."""
        del pull
        np = self.np
        q = q.copy()
        for _ in range(iters):
            e = self.error(q, pos, rot)
            if np.linalg.norm(e[:3]) < 1e-5 and np.linalg.norm(e[3:]) < 1e-4:
                break
            jac = self.jacobian()
            step = jac.T @ np.linalg.solve(jac @ jac.T + 1e-4 * np.eye(6), e)
            q = np.clip(q + step, self.lo, self.hi)
        e = self.error(q, pos, rot)
        sigma = np.linalg.svd(self.jacobian(), compute_uv=False)[-1]
        return q, float(np.linalg.norm(e[:3])), float(np.linalg.norm(e[3:])), float(sigma)

    def plan_to(self, pos, r1):
        np = self.np
        q0 = self.data.ctrl[:6].copy()
        p0, r0 = self.fk(q0)
        pos = np.array(pos)
        a, b, q_rel, omega = np.zeros(4), np.zeros(4), np.zeros(4), np.zeros(3)
        self.mj.mju_mat2Quat(a, r0.flatten())
        self.mj.mju_mat2Quat(b, r1.flatten())
        self.mj.mju_negQuat(q_rel, a)
        self.mj.mju_mulQuat(q_rel, q_rel, b)
        self.mj.mju_quat2Vel(omega, q_rel, 1.0)
        dist, turn = float(np.linalg.norm(pos - p0)), float(np.linalg.norm(omega))
        speed, accel = self.pace(EE_SPEED, EE_ACCEL)
        duration = max(
            tabletop.PEAK_VEL * dist / speed,
            math.sqrt(tabletop.PEAK_ACC * dist / accel),
            tabletop.PEAK_VEL * turn / EE_TURN,
            0.05,
        )
        for _ in range(4):
            path = self.ee_path(q0, p0, a, omega, pos, duration)
            slow = self.too_fast(path, duration)
            if slow <= 1.0:
                return path, duration
            self.refuse_strike(slow)
            duration *= slow * 1.05
            if duration > tabletop.MAX_MOVE_S:
                break
        raise ValueError("move_ee: the path needs joint speeds beyond the limits")

    def plan_j(self, goal):
        np = self.np
        goal = np.array(goal)
        if ((goal < self.lo) | (goal > self.hi)).any():
            raise ValueError("move_j: target outside the joint limits")
        q0 = self.data.ctrl[:6].copy()
        delta = np.abs(goal - q0)
        duration = max(
            float((tabletop.PEAK_VEL * delta / self.qd_max).max()),
            float(np.sqrt(tabletop.PEAK_ACC * delta / self.qdd_max).max()),
            0.05,
        )
        steps = max(2, math.ceil(duration / tabletop.SAMPLE_S) + 1)
        path = np.array([q0 + tabletop.minjerk(k / (steps - 1)) * (goal - q0) for k in range(steps)])
        for q in path:
            self.fk(q)
            self.clear("move_j")
        return path, duration

    def clear(self, command):
        s = self.scratch
        if command == "move_j":
            self.limits(s.qpos[:6])
            if self.np.linalg.svd(self.jacobian(), compute_uv=False)[-1] < tabletop.MIN_SIGMA:
                raise ValueError("move_j: path passes too close to a singularity")
        if s.site_xpos[self.site, 2] < BOX[2][0] or s.xpos[self.wrist, 2].min() < 0.05:
            raise ValueError(f"{command}: the path would take the hand into the table")
        for g in self.robot:
            if self.mj.mj_geomDistance(self.model, s, self.table, g, 0.05, None) <= 0.0:
                raise ValueError(f"{command}: {self.robot[g]} would collide with the table")

    # ------------------------------------------------------------------ execution & confirmed hold

    def start(self, command, values):
        self.scratch.qpos[6:DOFS] = self.data.qpos[6:DOFS]
        if command != "grip":
            return super().start(command, values)
        self.strike(values)
        self.command = command
        self.origin = float(self.data.ctrl[6])
        self.target = 0.0 if values else arx_l5_scene.GRIP_OPEN_M
        self.duration = max(abs(self.target - self.origin) / tabletop.FINGER_SPEED, self.dt)
        self.started = self.data.time

    def setpoint(self, t):
        if self.command == "grip":
            self.data.ctrl[6] = self.origin + (self.target - self.origin) * min(1.0, t / self.duration)
            return
        n = len(self.plan) - 1
        x = min(t / self.duration, 1.0) * n
        k = min(int(x), n - 1)
        step = self.plan[k + 1] - self.plan[k]
        speed = step * n / self.duration if t < self.duration else self.np.zeros(6)
        self.data.ctrl[:6] = self.plan[k] + (x - k) * step + self.lead * speed

    def still(self, tol=tabletop.STILL):
        if not self.np.all(self.np.abs(self.data.qvel[:DOFS]) < tol):
            return False
        vel = self.np.zeros(6)
        self.mj.mj_objectVelocity(self.model, self.data, self.mj.mjtObj.mjOBJ_SITE, self.site, vel, 0)
        return math.hypot(*vel[:3]) < tol and math.hypot(*vel[3:]) < tol

    def reached(self):
        d = self.data
        if self.command == "grip":
            return abs(d.qpos[6] - self.target) < 1e-3
        if self.command == "move_j":
            return float(self.np.abs(d.qpos[:6] - self.target).max()) < 5e-3
        e = self.error(d.qpos[:6], self.target, self.goal_rot)
        return float(self.np.linalg.norm(e[:3])) < 1e-3 and float(self.np.linalg.norm(e[3:])) < 1e-2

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
            goal.update(status="aborted", message=f"collision reflex: {hit}", protective=True)
            return
        over = self.np.abs(d.actuator_force[:6]) > TAU_MAX
        if over.any():
            j = int(over.argmax())
            goal.update(status="aborted", protective=True,
                        message=f"torque reflex: joint {j + 1} over {TAU_MAX[j]:g} N m")
            return
        lag = self.np.abs(d.ctrl[:6] - d.qpos[:6])
        if self.command != "grip" and float(lag.max()) > self.lag_limit(0.12):
            goal.update(status="aborted", protective=True,
                        message=f"blocked: joint {int(lag.argmax()) + 1} lags")
            return
        if elapsed < self.duration:
            return
        if self.still(tabletop.SETTLED) and (
            self.reached() or (self.command == "grip" and self.target == 0 and goal["result"]["holding"])
        ):
            self.orient = self.tool() if self.command != "move_ee" else self.goal_rot
            goal["status"] = "succeeded"
        elif elapsed > self.duration + 0.5:
            goal.update(status="aborted", protective=True, message="blocked or failed to settle")

    def hold(self, goal):
        """Brake all 6 arm joints from measured velocity and confirm 20 ms stillness."""
        d, np = self.data, self.np
        if goal is not None and self.command == "grip":
            half_open = 0.5 * (float(d.qpos[6]) - float(d.qpos[7]))
            d.ctrl[6] = min(max(half_open, 0.0), arx_l5_scene.GRIP_OPEN_M)
        q0, v0 = d.qpos[:6].copy(), d.qvel[:6].copy()
        brake = max(float((np.abs(v0) / self.qdd_stop).max()), self.dt)
        quiet, latched = 0, False
        start = time.monotonic()
        for i in range(1, int(tabletop.HOLD_S / self.dt) + 1):
            t = i * self.dt
            time.sleep(max(0.0, start + t - time.monotonic()))
            if t <= brake:
                d.ctrl[:6] = q0 + v0 * (t - t * t / (2 * brake)) + self.lead * v0 * (1 - t / brake)
            elif not latched:
                # An uncompensated held payload can creep at a few mrad/s during pure damping;
                # bound the damping phase by LATCH_S while holding to latch before creep.
                d.ctrl[:6] = d.qpos[:6]
                latched = float(np.abs(d.qvel[:6]).max()) < 2e-3 or (
                    t > brake + tabletop.LATCH_S and self.gripper()["holding"]
                )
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
        result = base.pinch(max(0.0, float(self.data.qpos[6] - self.data.qpos[7])), forces)
        result["open"] = result["width_m"] > 0.085
        return result

    def _state(self):
        state = super()._state()
        state["q"] = self.data.qpos[:DOFS].tolist()
        if any(z["kind"] == "keep_out" for z in self.scene["zones"]):
            state["keepout_violated"] = self.monitor.violated(state["tcp"]["pos"])
        return state


class Driver(protocol.Driver):
    cameras = Arm.cameras
    parse = staticmethod(parse)

    def __init__(self, arm):
        super().__init__(arm, deadman_ms=HELLO["deadman_ms"])


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--scene", default="default", help="default, keepout or universal:<task_id>")
    parser.add_argument("--physics-log", help="private per-step JSONL file")
    args = base.parse_args(parser)
    try:
        scene = universal.load(args.scene, "arx_l5", arx_l5_scene.scene, options=args)
    except ValueError as exc:
        parser.error(str(exc))
    try:
        stream = (
            open(args.physics_log, "x", buffering=1, encoding="utf-8")
            if args.physics_log else nullcontext()
        )
        with stream as log:
            base.serve(scene, log, Arm, Driver, HELLO, perturb=args.perturb, seed=args.seed)
    except (OSError, FileNotFoundError) as exc:
        sys.exit(str(exc))


if __name__ == "__main__":
    main()
