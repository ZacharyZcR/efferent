#!/usr/bin/env python3
"""Flexiv Rizon 4. MuJoCo simulation only, never tested on physical hardware.

Never run on physical hardware. This module opens no network, CAN or serial connection and
imports no Flexiv SDK; docs/flexiv-sim.md maps its commands to the Flexiv RDK as
documentation only.

The arm reuses the Franka tabletop arm (DLS IK, min-jerk planning, servo interpolation and
the confirmed hold) and the xArm 7 protocol driver (G1 faults, `recover`, deadman). Only the
model, the joint limits, the planning clearance check and the reflex thresholds are Flexiv's.
"""

import argparse
import sys
from contextlib import nullcontext

if __package__:
    from . import flexiv_scene
    from . import franka_mujoco_driver as tabletop
    from . import mujoco_driver as base
    from . import universal_scenes as universal
    from . import xarm7_mujoco_driver as recoverable
else:
    import flexiv_scene
    import franka_mujoco_driver as tabletop
    import mujoco_driver as base
    import universal_scenes as universal
    import xarm7_mujoco_driver as recoverable

HELLO = {
    "op": "hello",
    "version": 1,
    "driver": "mujoco-flexiv",
    "robot": "flexiv-rizon4",
    "deadman_ms": 500,
    "capabilities": {
        "simulated": True,
        "recover": True,
        "commands": tabletop.HELLO["capabilities"]["commands"],
        "observations": ["state", "image", "depth"],
        "probe": tabletop.HELLO["capabilities"]["probe"],
        **universal.capabilities("flexiv"),
    },
}

# flexiv_description config/Rizon4/joint_limits.yaml: speed [rad/s] and torque [N m].
QD_MAX = [2.0944, 2.0944, 2.4435, 2.4435, 4.8869, 4.8869, 4.8869]
TAU_MAX = [123.0, 123.0, 64.0, 64.0, 39.0, 39.0, 39.0]
# flexiv_description gives no joint acceleration limits; these are this simulator's choice.
QDD_MAX = [10.0, 10.0, 12.0, 12.0, 20.0, 20.0, 20.0]
LIMIT_MARGIN = 0.0873  # rad kept from every joint limit: the flexiv_description soft limits
# flexiv_description config/Rizon4/initial_positions.yaml
INITIAL_Q = [0.0, -0.69813, 0.0, 1.570796, 0.0, 0.69813, 0.0]


class Arm(tabletop.Arm):
    """The Franka tabletop arm with the Rizon 4 model, limits and reflex thresholds."""

    def __init__(self, mj, scene=None, physics_log=None, *, perturb="nominal", seed=0):
        import numpy as np

        self.np = np
        self.mj = mj
        self.scene = self.bonded(scene, perturb)
        self.model = flexiv_scene.load(mj, self.scene)
        m = self.model
        self.data = mj.MjData(m)
        self.scratch = mj.MjData(m)
        self.dt = m.opt.timestep
        assert m.joint("joint1").qposadr[0] == 0 and m.joint("right_finger_joint").qposadr[0] == 8
        self.lo = m.jnt_range[:7, 0] + LIMIT_MARGIN
        self.hi = m.jnt_range[:7, 1] - LIMIT_MARGIN
        self.qd_max = np.array(QD_MAX) * tabletop.SPEED
        self.qd_limit = np.array(QD_MAX)
        self.qdd_max = np.array(QDD_MAX) * tabletop.SPEED
        self.qdd_stop = np.array(QDD_MAX)
        self.lead = -m.actuator_biasprm[:7, 2] / m.actuator_gainprm[:7, 0]
        self.site = m.site("tcp").id
        self.jac = np.zeros((6, m.nv))
        self.classify()
        self.rest = np.array(INITIAL_Q)
        self.rest = self.solve(self.rest, np.array(tabletop.HOME_TCP), np.eye(3), iters=200)[0]
        self.data.qpos[:7] = self.data.ctrl[:7] = self.rest
        self.data.qpos[7:9] = self.data.ctrl[7] = flexiv_scene.GRIP_OPEN_M
        mj.mj_forward(m, self.data)
        self.orient = np.eye(3)
        names = [o["id"] for o in scene["objects"]] if scene else ["box"]
        self.graspable = {m.geom(n).id: n for n in names}
        self.wrench = np.zeros(6)
        self.plan = None
        self.init_scene(physics_log)
        self.configure(perturb, seed, HELLO)

    def classify(self):
        m = self.model
        body = {m.body(n).id: n for n in (*flexiv_scene.ARM_BODIES, *flexiv_scene.FINGERS)}
        self.finger = {}
        self.robot = {}
        for g in range(m.ngeom):
            b = int(m.geom_bodyid[g])
            if b in body and m.geom_contype[g]:
                self.robot[g] = body[b]
                if body[b] in flexiv_scene.FINGERS:
                    self.finger[g] = flexiv_scene.FINGERS.index(body[b])
        self.palm = m.geom("palm").id
        base_id = m.body("link1").parentid[0]
        self.static = {g for g in range(m.ngeom) if m.geom_bodyid[g] in (0, base_id)}

    def clear(self, command):
        """After fk: the TCP above the box floor, no arm or hand geom touching the bench or the
        base, no two non-adjacent arm parts touching. Fingers may touch objects."""
        s = self.scratch
        if s.site_xpos[self.site][2] < tabletop.BOX[2][0]:
            raise ValueError(f"{command}: the path would take the hand into the table")
        self.mj.mj_collision(self.model, s)
        for c in s.contact[: s.ncon]:
            a, b = int(c.geom1), int(c.geom2)
            for mine, other in ((a, b), (b, a)):
                if mine in self.robot and other in self.static:
                    raise ValueError(f"{command}: the path would take the {self.robot[mine]} "
                                     "into the table")
            if a in self.robot and b in self.robot:
                raise ValueError(f"{command}: the path would make {self.robot[a]} touch "
                                 f"{self.robot[b]}")

    def step(self, goal):
        """The Franka reflexes with Rizon 4 torque limits. Every abort is a protective stop."""
        d = self.data
        if goal is None:
            self.advance()
            return
        elapsed = self.track(self.setpoint)
        self.advance()
        self.feedback(goal)
        over = self.np.abs(d.actuator_force[:7]) > TAU_MAX
        lag = self.np.abs(d.ctrl[:7] - d.qpos[:7])
        hit = self.collision()
        if hit:
            message = f"collision reflex: {hit}"
        elif over.any():
            message = f"torque reflex: joint {int(over.argmax()) + 1} over {TAU_MAX[over.argmax()]:g} N m"
        elif self.command != "grip" and lag.max() > self.lag_limit():
            message = f"blocked: joint {int(lag.argmax()) + 1} lags"
        elif elapsed < self.duration:
            return
        elif self.still(tabletop.SETTLED) and (
            self.reached() or (self.command == "grip" and self.target == 0 and goal["result"]["holding"])
        ):
            self.orient = self.goal_rot if self.command == "move_ee" else self.tool()
            goal["status"] = "succeeded"
            return
        elif elapsed > self.duration + 0.5:
            message = "blocked or failed to settle"
        else:
            return
        goal.update(status="aborted", protective=True, message=message)


# The single protocol driver for recoverable arms: xArm 7's, built on the G1 driver.
Driver = recoverable.Driver


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument(
        "--scene", default="default",
        help="default, keepout, a built-in gantry scene name, universal:<task_id> or a .json path",
    )
    parser.add_argument("--mirror-y", action="store_true", help="mirror a1_redirect across Y=0")
    parser.add_argument("--physics-log", help="private per-step JSONL file")
    args = base.parse_args(parser)
    try:
        scene = universal.load(
            args.scene, "flexiv", lambda name: flexiv_scene.load_scene(name, args.mirror_y),
            args.mirror_y, options=args,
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
