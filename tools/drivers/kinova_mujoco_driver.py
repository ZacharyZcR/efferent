#!/usr/bin/env python3
"""MuJoCo Kinova Gen3 on the tabletop. See docs/kinova-sim.md.

MuJoCo simulation only, never tested on physical hardware. This module contains no Kortex
client and opens no TCP, UDP, serial or CAN connection; it declares "simulated": true.

Seven joint servos with gravity compensation (the Menagerie gains), a coupled two-finger
parallel gripper and the same stdio JSONL v1 protocol, scenes and physics log as the
gantry and Franka drivers, plus `recover` for protective stops. Planning, inverse
kinematics and the controlled stop are the Franka driver's: min-jerk joint paths for
move_j, straight Cartesian min-jerk paths solved by damped least squares IK with a
posture null space for move_ee, all refused at start when they leave reach, come near a
singularity or a joint limit, or take the wrist into the table.
"""

import argparse
import sys
import time
from contextlib import nullcontext

if __package__:
    from . import franka_mujoco_driver as franka
    from . import g1_mujoco_driver as g1
    from . import kinova_scene
    from . import mujoco_driver as base
else:
    import franka_mujoco_driver as franka
    import g1_mujoco_driver as g1
    import kinova_scene
    import mujoco_driver as base

HOME_TCP = [0.36, 0.0, 0.20]
HELLO = {
    "op": "hello",
    "version": 1,
    "driver": "mujoco-kinova",
    "robot": "kinova-gen3-7dof",
    "deadman_ms": 500,
    "capabilities": {
        "simulated": True,
        "recover": True,
        "commands": [
            {"name": "move_ee", "resumable": True},
            {"name": "move_j", "resumable": True},
            {"name": "grip", "resumable": False, "result_key": "gripper"},
        ],
        "observations": ["state", "image"],
        "probe": {
            "start": {"command": "move_ee", "args": {"pos": [0.12, 0.20, 0.2]}},
            "conflict": {"command": "grip", "args": {"action": "close"}},
            "hold_pos": "/tcp/pos",
        },
    },
}

# Sim limits, not calibrated against Kortex. Joints 1-4 are the large actuators, 5-7 the small.
QD_MAX = [1.39, 1.39, 1.39, 1.39, 1.22, 1.22, 1.22]  # rad/s
QDD_MAX = [5.0, 5.0, 5.0, 5.0, 10.0, 10.0, 10.0]  # rad/s^2
TAU_MAX = [105.0, 105.0, 105.0, 105.0, 52.0, 52.0, 52.0]  # N m, Menagerie's servo forcerange
SPEED = 0.6  # fraction of QD_MAX and QDD_MAX for planned motions
CONTINUOUS = 6.283  # joints 1, 3, 5 and 7 turn endlessly; the planner keeps them within one turn
LATCH_S = 0.08  # longest damping phase after the brake before the servos latch
# Seed for the rest posture over the bench: elbow up, tool down, joints 1, 5 and 7 centred.
REST = [0.0, 0.40, 3.14159, -1.79, 0.0, -0.94, 0.0]

parse = franka.parse


class Arm(franka.Arm):
    """The Franka arm's planner, reflexes and controlled stop on the Kinova model."""

    def __init__(self, mj, scene=None, physics_log=None):
        import numpy as np

        self.np = np
        self.mj = mj
        self.scene = scene
        self.model = kinova_scene.load(mj, scene)
        m = self.model
        self.data = mj.MjData(m)
        self.scratch = mj.MjData(m)
        self.dt = m.opt.timestep
        assert m.joint("joint_1").qposadr[0] == 0 and m.joint("right_slide").qposadr[0] == 8
        limited = m.jnt_limited[:7].astype(bool)
        self.lo = np.where(limited, m.jnt_range[:7, 0], -CONTINUOUS) + franka.LIMIT_MARGIN
        self.hi = np.where(limited, m.jnt_range[:7, 1], CONTINUOUS) - franka.LIMIT_MARGIN
        self.qd_max = np.array(QD_MAX) * SPEED
        self.qdd_max = np.array(QDD_MAX) * SPEED
        self.qdd_stop = np.array(QDD_MAX)
        self.lead = -m.actuator_biasprm[:7, 2] / m.actuator_gainprm[:7, 0]
        self.site = m.site("tcp").id
        self.jac = np.zeros((6, m.nv))
        self.rest = np.array(REST)
        self.rest = self.solve(self.rest, np.array(HOME_TCP), np.eye(3), iters=200)[0]
        self.data.qpos[:7] = self.data.ctrl[:7] = self.rest
        self.data.qpos[7:9] = self.data.ctrl[7] = kinova_scene.FINGER_TRAVEL_M
        mj.mj_forward(m, self.data)
        self.orient = np.eye(3)
        self.classify()
        names = [o["id"] for o in scene["objects"]] if scene else ["box"]
        self.graspable = {m.geom(n).id: n for n in names}
        self.wrench = np.zeros(6)
        self.plan = None
        self.resting = set()
        self.init_scene(physics_log)

    def classify(self):
        m = self.model
        body = {m.body(n).id: n for n in (*kinova_scene.ARM_BODIES, *kinova_scene.FINGERS)}
        self.finger = {}
        self.robot = {}
        for g in range(m.ngeom):
            b = int(m.geom_bodyid[g])
            if b in body and m.geom_contype[g]:
                self.robot[g] = body[b]
                if body[b] in kinova_scene.FINGERS:
                    self.finger[g] = kinova_scene.FINGERS.index(body[b])
        self.palm = m.geom("palm").id
        self.wrist = [m.body(n).id for n in ("spherical_wrist_2_link", "bracelet_link", "gripper")]
        # The bench and the arm's own base, which is welded to the world.
        self.static = {g for g in range(m.ngeom) if m.body_weldid[m.geom_bodyid[g]] == 0}

    def start(self, command, values):
        super().start(command, values)
        if command == "grip" and not values:
            self.target = kinova_scene.FINGER_TRAVEL_M
            self.duration = max(abs(self.target - self.origin) / franka.FINGER_SPEED, self.dt)
        # Contacts the arm already rests in (after a protective stop, say) do not trip the
        # reflex, so a motion can back out of them; any new contact still does.
        self.resting = set(self.hits())

    def hits(self):
        """(arm geom, other geom) for each contact the Franka collision rule counts."""
        for c in self.data.contact:
            a, b = int(c.geom1), int(c.geom2)
            for mine, other in ((a, b), (b, a)):
                if mine not in self.robot or other in self.finger:
                    continue
                if (mine in self.finger or mine == self.palm) and other not in self.static:
                    continue
                yield mine, other

    def collision(self):
        for mine, other in self.hits():
            if (mine, other) not in self.resting:
                what = self.robot.get(other) or self.model.geom(other).name or "the bench"
                return f"{self.robot[mine]} hit {what}"
        return None

    def step(self, goal):
        """The Franka reflexes with the Gen3 torque limits. Every reflex is a protective stop
        that `recover` may clear once the arm holds."""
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
        over = self.np.abs(d.actuator_force[:7]) > TAU_MAX
        if over.any():
            j = int(over.argmax())
            goal.update(status="aborted", protective=True,
                        message=f"torque reflex: joint {j + 1} over {TAU_MAX[j]:g} N m")
            return
        lag = self.np.abs(d.ctrl[:7] - d.qpos[:7])
        if self.command != "grip" and lag.max() > franka.LAG_RAD:
            goal.update(status="aborted", protective=True,
                        message=f"blocked: joint {int(lag.argmax()) + 1} lags")
            return
        if elapsed < self.duration:
            return
        if self.still(franka.SETTLED):
            done = self.reached()
            if self.command == "grip":
                done |= self.target == 0 and goal["result"]["holding"]
            if done:
                self.orient = self.tool() if self.command != "move_ee" else self.goal_rot
                goal["status"] = "succeeded"
                return
        if elapsed > self.duration + 0.5:
            goal.update(status="aborted", message="blocked or failed to settle", protective=True)

    def hold(self, goal):
        """The Franka controlled stop, latched at most 80 ms after the brake ends. A held
        payload is not gravity compensated; under the Gen3 servo damping alone it creeps at
        about 2 mrad/s, which the Franka latch threshold would wait out until the hold fails."""
        d = self.data
        np = self.np
        if goal is not None and self.command == "grip":
            d.ctrl[7] = d.qpos[7:9].mean()
        q0, v0 = d.qpos[:7].copy(), d.qvel[:7].copy()
        brake = max(float((np.abs(v0) / self.qdd_stop).max()), self.dt)
        quiet = 0
        latched = False
        start = time.monotonic()
        for i in range(int(franka.HOLD_S / self.dt)):
            time.sleep(max(0, start + (i + 1) * self.dt - time.monotonic()))
            t = (i + 1) * self.dt
            if t <= brake:
                d.ctrl[:7] = q0 + v0 * (t - t * t / (2 * brake)) + self.lead * v0 * (1 - t / brake)
            elif not latched:
                d.ctrl[:7] = d.qpos[:7]
                latched = np.abs(d.qvel[:7]).max() < 2e-3 or t > brake + LATCH_S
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

    def measure_grip(self):
        result = super().measure_grip()
        result["open"] = result["width_m"] > 2 * kinova_scene.FINGER_TRAVEL_M - 0.002
        return result


class Driver(g1.Driver):
    """The G1 driver's confirmed stop, deadman and recover on one arm, with the deadman fed
    through a protective stop so that a person has time to approve `recover`."""

    cameras = Arm.cameras
    parse = staticmethod(parse)

    def stop(self, status, reason, fault_kind=None):
        goal = self.active
        confirmed = super().stop(status, reason, fault_kind)
        if goal is not None:
            goal["confirmed"] = confirmed
        # Requests wait while the stop holds the lock; count the deadman from its end.
        self.last_rx = max(self.last_rx, time.monotonic())
        return confirmed

    def handle(self, req):
        reply = super().handle(req)
        if reply.get("fault") == "recoverable":
            # The runtime keeps beating through an error reply; the heartbeat still proves it
            # is alive, so a fault a person may clear does not turn fatal under the deadman.
            with self.lock:
                if self.fault and self.fault[0] == "recoverable":
                    self.last_rx = time.monotonic()
        return reply


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument(
        "--scene", default="default", help="default, keepout, a tabletop scene name or a .json path"
    )
    parser.add_argument("--physics-log", help="private per-step JSONL file")
    args = parser.parse_args()
    try:
        scene = kinova_scene.load_scene(args.scene)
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
