#!/usr/bin/env python3
"""UFACTORY xArm 7. MuJoCo simulation only, never tested on physical hardware.

Never run on physical hardware. See docs/xarm7-sim.md.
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
    from . import xarm7_scene
else:
    import franka_mujoco_driver as tabletop
    import g1_mujoco_driver as protocol
    import mujoco_driver as base
    import xarm7_scene

HELLO = {
    "op": "hello",
    "version": 1,
    "deadman_ms": 500,
    "driver": "mujoco-xarm7",
    "robot": "ufactory-xarm7",
    "capabilities": {
        "simulated": True,
        "commands": tabletop.HELLO["capabilities"]["commands"],
        "observations": ["state", "image"],
        "recover": True,
        "probe": {
            **tabletop.HELLO["capabilities"]["probe"],
            "start": {"command": "move_ee", "args": {"pos": [0.36, 0.18, 0.2]}},
        },
    },
}

DOFS = 13  # seven arm joints and two three-joint finger linkages
CLOSED = 0.84  # split tendon angle in radians


class Arm(tabletop.Arm):
    """Share the tabletop DLS solver, minimum-jerk paths and servo interpolation."""

    def __init__(self, mj, scene=None, physics_log=None):
        import numpy as np

        self.np = np
        self.mj = mj
        self.scene = scene
        self.model = m = xarm7_scene.load(mj, scene)
        self.data = d = mj.MjData(m)
        self.scratch = mj.MjData(m)
        self.dt = m.opt.timestep
        self.lo = m.jnt_range[:7, 0] + tabletop.LIMIT_MARGIN
        self.hi = m.jnt_range[:7, 1] - tabletop.LIMIT_MARGIN
        self.qd_max = np.full(7, 0.8)
        self.qdd_max = np.full(7, 3.0)
        self.lead = (m.dof_damping[:7] - m.actuator_biasprm[:7, 2]) / m.actuator_gainprm[:7, 0]
        self.site = m.site("tcp").id
        self.jac = np.zeros((6, m.nv))
        self.orient = np.eye(3)
        seed = np.array([0, -0.247, 0, 0.909, 0, 1.15644, 0])
        self.rest, err, turn, sigma = self.solve(seed, np.array(tabletop.HOME_TCP), self.orient, 200)
        if err > 1e-4 or turn > 1e-3 or sigma < tabletop.MIN_SIGMA:
            raise ValueError("invalid xArm home pose")
        d.qpos[:7] = d.ctrl[:7] = self.rest
        mj.mj_forward(m, d)
        self.classify()
        name = "part" if scene else "box"
        self.graspable = {m.geom(name).id: name}
        self.wrench = np.zeros(6)
        self.init_scene(physics_log)
        if scene:
            self.monitor = self.log or base.PhysicsLog(self, None)

    def classify(self):
        m = self.model
        self.robot = {}
        self.finger = {}
        self.table = m.geom("table").id
        root = m.body("link_base").id
        for g in range(m.ngeom):
            b = m.body(m.geom_bodyid[g])
            if b.rootid[0] != root:
                continue
            if not (m.geom_contype[g] or m.geom_conaffinity[g]):
                continue
            self.robot[g] = b.name
            if b.name.endswith("_finger"):
                self.finger[g] = int(b.name == "right_finger")
        self.moving = [g for g, name in self.robot.items() if name != "link_base"]

    def hand_geoms(self):
        return tuple(g for g, name in self.robot.items() if not name.startswith("link"))

    def keepout_geoms(self):
        return tuple(self.robot)

    def clear(self, command):
        s = self.scratch
        if command == "move_j":
            self.limits(s.qpos[:7])
            if self.np.linalg.svd(self.jacobian(), compute_uv=False)[-1] < tabletop.MIN_SIGMA:
                raise ValueError("move_j: near singularity")
        if s.site_xpos[self.site, 2] < tabletop.BOX[2][0] or any(
            self.mj.mj_geomDistance(self.model, s, self.table, g, 0.01, None) <= 0
            for g in self.moving
        ):
            raise ValueError(f"{command}: path intersects the table")

    def start(self, command, values):
        self.scratch.qpos[7:DOFS] = self.data.qpos[7:DOFS]
        if command != "grip":
            return super().start(command, values)
        self.command = command
        self.started = self.data.time
        self.origin = float(self.data.ctrl[7])
        self.target = CLOSED if values else 0.0
        self.duration = max(abs(self.target - self.origin), self.dt)

    def setpoint(self, t):
        if self.command != "grip":
            return super().setpoint(t)
        u = tabletop.minjerk(t / self.duration)
        self.data.ctrl[7] = self.origin + (self.target - self.origin) * u

    def measure_grip(self):
        forces = {name: [0.0, 0.0] for name in self.graspable.values()}
        for a, b, force in self.contacts():
            if a in self.finger:
                a, b = b, a
            if a in self.graspable and b in self.finger:
                forces[self.graspable[a]][self.finger[b]] += force
        # Measure the narrower opposing pad pair, excluding both 2 mm half-thicknesses.
        gap = min(math.dist(self.data.geom(f"left_finger_pad_{i}").xpos,
                            self.data.geom(f"right_finger_pad_{i}").xpos) for i in (1, 2))
        grip = base.pinch(max(0, gap - 0.004), forces)
        grip["open"] = grip["width_m"] > 0.087
        return grip

    def joint_speeds(self):
        return self.data.qvel[:DOFS].tolist()

    def state(self):
        state = super().state()
        state["q"] = self.data.qpos[:DOFS].tolist()
        if self.scene:
            state["keepout_violated"] = self.monitor.violated(state["tcp"]["pos"])
        return state

    def still(self, tol=tabletop.STILL):
        if not self.np.all(self.np.abs(self.data.qvel[:DOFS]) < tol):
            return False
        velocity = self.np.zeros(6)
        self.mj.mj_objectVelocity(self.model, self.data, self.mj.mjtObj.mjOBJ_SITE,
                                  self.site, velocity, 0)
        return math.hypot(*velocity[:3]) < tol and math.hypot(*velocity[3:]) < tol

    def collision(self):
        for contact in self.data.contact:
            a, b = contact.geom
            if a not in self.robot:
                a, b = b, a
            if a in self.robot and not (a in self.finger and b in self.graspable):
                other = self.robot.get(b) or self.model.geom(b).name
                return f"{self.robot[a]} hit {other}"
        return None

    def step(self, goal):
        if goal is None:
            self.advance()
            return
        elapsed = self.data.time - self.started
        self.setpoint(elapsed)
        self.advance()
        self.feedback(goal)
        hit = self.collision()
        lag = self.np.abs(self.data.ctrl[:7] - self.data.qpos[:7])
        if hit or lag.max() > 0.15:
            goal.update(status="aborted", protective=True, message=hit or "tracking error")
            return
        if elapsed < self.duration:
            return
        if self.still(tabletop.SETTLED) and (
            self.reached() or (self.command == "grip" and self.target and goal["result"]["holding"])
        ):
            self.orient = self.goal_rot if self.command == "move_ee" else self.tool()
            goal["status"] = "succeeded"
        elif elapsed > self.duration + 1:
            goal.update(status="aborted", protective=True, message="blocked or failed to settle")

    def hold(self, goal):
        """Brake from measured velocity, then require ten consecutive quiet steps."""
        d = self.data
        if goal is not None and self.command == "grip":
            d.ctrl[7] = d.ten_length[0]
        q, v = d.qpos[:7].copy(), d.qvel[:7].copy()
        brake = max(self.np.abs(v).max() / 10, self.dt)
        start = time.monotonic()
        latched = False
        quiet = 0
        for i in range(1, int(tabletop.HOLD_S / self.dt) + 1):
            t = i * self.dt
            time.sleep(max(0, start + t - time.monotonic()))
            if t <= brake:
                u = t / brake
                d.ctrl[:7] = q + v * (brake * u * (1 - u / 2) + self.lead * (1 - u))
            elif not latched:
                d.ctrl[:7] = d.qpos[:7]
                latched = self.np.abs(d.qvel[:7]).max() < 2e-3 or t > brake + 0.08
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


class Driver(protocol.Driver):
    cameras = Arm.cameras
    parse = staticmethod(tabletop.parse)

    def __init__(self, arm):
        super().__init__(arm, deadman_ms=HELLO["deadman_ms"])

    def handle(self, req):
        # A valid poll or heartbeat keeps a protective stop recoverable.
        op = req.get("op")
        if op not in ("alive", "goal"):
            return super().handle(req)
        with self.lock:
            self.watchdog(time.monotonic())
            if op == "alive" and self.fault:
                self.last_rx = time.monotonic()
                return self._fault_reply()
            response = self.dispatch(op, req)
            if "error" not in response:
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
    parser.add_argument("--scene", default="default", choices=("default", "keepout"))
    parser.add_argument("--physics-log", help="private per-step JSONL file")
    args = parser.parse_args()
    try:
        stream = (
            open(args.physics_log, "x", encoding="utf-8", buffering=1)
            if args.physics_log else nullcontext()
        )
        with stream as log:
            base.serve(xarm7_scene.scene(args.scene), log, Arm, Driver, HELLO)
    except OSError as exc:
        sys.exit(str(exc))


if __name__ == "__main__":
    main()
