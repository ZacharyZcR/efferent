#!/usr/bin/env python3
"""ALOHA 2 bimanual workcell. MuJoCo simulation only, never tested on physical hardware.

Never run on physical hardware. No Interbotix, Trossen or LeRobot SDK is imported
and no CAN, serial, USB or network connection to a robot is ever opened: the only
I/O is stdio JSONL v1 and an optional private physics log. See docs/aloha-sim.md.

Two ViperX 300 6DOF follower arms with ALOHA 2 grippers (Menagerie model,
system-identified servos) reuse the G1 bimanual stack: its protocol driver
(stop, deadman, faults, recover), confirmed hold(), Cartesian planner and
physics log. This module only adds the 6-DOF arm model, servo friction
compensation and the ALOHA workcell clearance checks.
"""

import argparse
import math
import sys
from contextlib import nullcontext

if __package__:
    from . import aloha_scene
    from . import g1_mujoco_driver as bimanual
    from . import mujoco_driver as base
    from . import universal_scenes as universal
else:
    import aloha_scene
    import g1_mujoco_driver as bimanual
    import mujoco_driver as base
    import universal_scenes as universal

ARMS = bimanual.ARMS
DOF = 6
HOME_TCP = {
    "left": [-0.20, 0.0, 0.18],
    "right": [0.20, 0.0, 0.18],
}

HELLO = {
    "op": "hello",
    "version": 1,
    "driver": "mujoco-aloha",
    "robot": "aloha-2-vx300s-bimanual",
    "deadman_ms": 500,
    "capabilities": {
        **bimanual.HELLO["capabilities"],
        "probe": {
            **bimanual.HELLO["capabilities"]["probe"],
            "start": {"command": "move_ee", "args": {"arm": "left", "pos": [-0.06, 0.12, 0.16]}},
        },
        **universal.capabilities("aloha"),
    },
}

# Cartesian safety box for both TCPs between the arms [m]; the table top is z = 0.
BOX = ((-0.36, 0.36), (-0.20, 0.30), (0.015, 0.30))
# ViperX 300 6DOF: XM540-W270 (waist, shoulder, elbow) and XM430-W350 (wrist)
# no-load speeds, conservatively scaled for tabletop manipulation.
QD_MAX = [3.0, 3.0, 3.0, 4.5, 4.5, 4.5]
QDD_MAX = [12.0, 12.0, 12.0, 18.0, 18.0, 18.0]
SPEED = 0.5
TAU_FRACTION = 0.95  # saturation reflex at this fraction of the system-identified force range
FINGER_SPEED = 0.04  # per finger [m/s]
CLEAR_M = 0.002  # minimum planned clearance to the other arm, own base and the workcell
FRICTION_EPS = 0.002  # rad over which the Coulomb friction feed-forward fades in
KI = 40.0  # integral gain of the servo position loop [1/s], clamped to twice the friction


def parse(command, args):
    """Validate and normalize command args. Fails closed on unknown fields or bad ranges."""
    if command == "grip":
        return bimanual.parse(command, args)
    if not isinstance(args, dict):
        raise ValueError("expected args object")
    if command == "move_j":
        sizes = {"left": DOF, "right": DOF, "both": 2 * DOF}
        if set(args) != {"arm", "q"} or args["arm"] not in sizes:
            raise ValueError("move_j requires arm ('left'|'right'|'both') and q")
        if not base.vector(args["q"], sizes[args["arm"]]):
            raise ValueError("move_j requires 6 finite joint angles in rad per arm (12 for both)")
        return args["arm"], [float(v) for v in args["q"]]
    if command != "move_ee":
        raise ValueError("unsupported command")
    if args.keys() - {"arm", "pos", "yaw", "quat_xyzw"} or not base.vector(args.get("pos"), 3):
        raise ValueError(
            "move_ee requires arm ('left'|'right'), pos [x, y, z], and optional yaw or quat_xyzw"
        )
    if args.get("arm") not in ARMS:
        raise ValueError("move_ee arm must be 'left' or 'right'")
    if "yaw" in args and "quat_xyzw" in args:
        raise ValueError("move_ee accepts either yaw or quat_xyzw, not both")
    pos = [float(v) for v in args["pos"]]
    for axis, v, (lo, hi) in zip("xyz", pos, BOX):
        if not lo <= v <= hi:
            raise ValueError(f"{axis}={v} outside the safety box [{lo}, {hi}] m")
    if "yaw" in args:
        if not bimanual._finite_number(args["yaw"]):
            raise ValueError("yaw must be a finite angle in radians")
        return args["arm"], pos, bimanual.yaw_to_quat_wxyz(float(args["yaw"]))
    if "quat_xyzw" in args:
        q = args["quat_xyzw"]
        if not base.vector(q, 4) or abs(math.hypot(*q) - 1.0) > 1e-5:
            raise ValueError("quat_xyzw must be a unit quaternion")
        return args["arm"], pos, [float(q[3]), float(q[0]), float(q[1]), float(q[2])]
    return args["arm"], pos, None


class AlohaRobot(bimanual.G1Robot):
    """Two 6-DOF ViperX arms on the G1 bimanual planner, stop path and observations."""

    cameras = ("desk", "studio", *aloha_scene.HARDWARE_CAMERAS, "left_wrist", "right_wrist")

    def __init__(self, mj, scene=None, physics_log=None, *, perturb="nominal", seed=0):
        import numpy as np

        self.np = np
        self.mj = mj
        self.scene = self.bonded(aloha_scene.load_scene("default") if scene is None else scene, perturb)
        self.model = m = aloha_scene.load(mj, self.scene)
        self.data = d = mj.MjData(m)
        self.scratch = mj.MjData(m)
        self.dt = m.opt.timestep
        self.qd_max = np.array(QD_MAX) * SPEED
        self.qdd_max = np.array(QDD_MAX) * SPEED
        self.jac = np.zeros((6, m.nv))

        self.arms = {}
        for side in ARMS:
            jnames = aloha_scene.joint_names(side)
            jids = [int(m.joint(n).id) for n in jnames]
            dadr = [int(m.joint(n).dofadr[0]) for n in jnames]
            act = [int(m.actuator(n).id) for n in jnames]
            kp = m.actuator_gainprm[act, 0]
            fingers = (f"{side}/left_finger", f"{side}/right_finger")
            self.arms[side] = {
                "qadr": [int(m.joint(n).qposadr[0]) for n in jnames],
                "dadr": dadr,
                "act": act,
                "kp": kp,
                "fqadr": [int(m.joint(n).qposadr[0]) for n in fingers],
                "fdadr": [int(m.joint(n).dofadr[0]) for n in fingers],
                "gact": int(m.actuator(f"{side}/gripper").id),
                "lo": m.jnt_range[jids, 0] + bimanual.LIMIT_MARGIN,
                "hi": m.jnt_range[jids, 1] - bimanual.LIMIT_MARGIN,
                "tau_max": TAU_FRACTION * m.jnt_actfrcrange[jids, 1],
                # kp (ctrl - q) = (joint damping + kv) qd  =>  ctrl = q + lead qd.
                "lead": (m.dof_damping[dadr] - m.actuator_biasprm[act, 2]) / kp,
                # Coulomb friction feed-forward plus a clamped integral stand in for the
                # Dynamixel position loop, so the sysID frictionloss leaves no deadband.
                "friction": m.dof_frictionloss[dadr] / kp,
                "site": int(m.site(f"{side}/tcp").id),
                # Top-down gripper with the wrist unrotated: the right arm faces -x, so its
                # resting tool frame is the left one turned half way about z.
                "orient": np.diag([1.0, 1.0, 1.0] if side == "left" else [-1.0, -1.0, 1.0]),
            }

        def both(key):
            return np.concatenate([self.arms[s][key] for s in ARMS])

        self.all_arm_qadr = self.arms["left"]["qadr"] + self.arms["right"]["qadr"]
        self.all_arm_dadr = self.arms["left"]["dadr"] + self.arms["right"]["dadr"]
        self.all_arm_act = self.arms["left"]["act"] + self.arms["right"]["act"]
        self.all_arm_lead = both("lead")
        self.all_arm_kp = both("kp")
        self.all_arm_friction = both("friction")
        self.all_arm_tau_max = both("tau_max")
        self.all_arm_qdd_stop = np.concatenate([QDD_MAX, QDD_MAX])
        self.robot_qadr = self.all_arm_qadr + self.arms["left"]["fqadr"] + self.arms["right"]["fqadr"]
        self.robot_dadr = self.all_arm_dadr + self.arms["left"]["fdadr"] + self.arms["right"]["fdadr"]

        ik_seed = np.array([0.0, -0.5, 0.8, 0.0, 1.2, 0.0])
        for side in ARMS:
            arm = self.arms[side]
            arm["rest"], err, turn, sigma = self.solve(
                side, ik_seed, np.array(HOME_TCP[side]), arm["orient"], iters=200
            )
            if err > 1e-4 or turn > 1e-3 or sigma < bimanual.MIN_SIGMA:
                raise ValueError(f"invalid ALOHA {side} home pose")
            d.qpos[arm["qadr"]] = d.ctrl[arm["act"]] = arm["rest"]
            d.qpos[arm["fqadr"]] = d.ctrl[arm["gact"]] = aloha_scene.GRIP_OPEN_Q
        mj.mj_forward(m, d)

        self._classify_geoms()
        self.graspable = {int(m.geom(o["id"]).id): o["id"] for o in self.scene["objects"]}
        self.handles = {
            int(m.geom(f["handle_geom"]).id): f["id"]
            for f in self.scene["fixtures"]
            if "handle_geom" in f
        }
        self.dynamics = universal.dynamics(m, d, self.scene)
        self.slip = bimanual.slip(self)
        self.wrench = np.zeros(6)
        self.command = None
        self.active_arm = None
        self.plan = None
        self.log = bimanual.G1PhysicsLog(self, physics_log) if physics_log is not None else None
        self.configure(perturb, seed, HELLO)

    def _classify_geoms(self):
        m = self.model
        self.bimanual_geoms = {}  # every collision geom on either arm -> (side, link)
        self.finger_geoms = {}  # -> (side, finger index)
        self.palm_geoms = {}  # gripper_base geoms -> side
        self.arm_geom_sets = {}
        self.static_geoms = [g for g in range(m.ngeom) if m.geom_bodyid[g] == 0 and m.geom_contype[g]]
        for side in ARMS:
            fingers = aloha_scene.finger_names(side)
            names = {int(m.body(n).id): n for n in (*aloha_scene.link_names(side), *fingers)}
            geoms = [g for g in range(m.ngeom) if m.geom_contype[g] and int(m.geom_bodyid[g]) in names]
            arm = self.arms[side]
            arm["finger_geoms"], arm["mount"], arm["distal"], arm["tool"] = {}, [], [], []
            for g in geoms:
                name = names[int(m.geom_bodyid[g])]
                link = name.split("/", 1)[1]
                self.bimanual_geoms[g] = (side, link)
                if name in fingers:
                    arm["finger_geoms"][g] = fingers.index(name)
                    self.finger_geoms[g] = (side, fingers.index(name))
                elif link == "gripper_base":
                    self.palm_geoms[g] = side
                # The base and shoulder sit on the table rails: they are checked against the
                # gripper only. Everything from the upper arm outward must clear the workcell.
                arm["mount" if link in ("base_link", "shoulder_link") else "distal"].append(g)
                if name in fingers or link in ("lower_forearm_link", "wrist_link", "gripper_base"):
                    arm["tool"].append(g)
            self.arm_geom_sets[side] = geoms

    def solve(self, side, q, pos, rot, iters=12, pull=0.0):
        """Damped least squares on one 6-DOF arm; the square Jacobian has no null space."""
        np = self.np
        arm = self.arms[side]
        for _ in range(iters):
            e = self.error(side, q, pos, rot)
            if np.linalg.norm(e[:3]) < 1e-5 and np.linalg.norm(e[3:]) < 1e-4:
                break
            jac = self.jacobian(side)
            step = jac.T @ np.linalg.solve(jac @ jac.T + 1e-4 * np.eye(6), e)
            q = np.clip(q + np.clip(step, -0.25, 0.25), arm["lo"], arm["hi"])
        e = self.error(side, q, pos, rot)
        sigma = np.linalg.svd(self.jacobian(side), compute_uv=False)[-1]
        return q, float(np.linalg.norm(e[:3])), float(np.linalg.norm(e[3:])), float(sigma)

    def _close(self, geoms_a, geoms_b):
        """True if any pair is within CLEAR_M on self.scratch (bounding spheres first)."""
        np = self.np
        m, s = self.model, self.scratch
        a, b = np.array(geoms_a), np.array(geoms_b)
        gap = np.linalg.norm(s.geom_xpos[a][:, None] - s.geom_xpos[b][None], axis=2)
        gap -= m.geom_rbound[a][:, None] + m.geom_rbound[b][None]
        return any(
            self.mj.mj_geomDistance(m, s, int(a[i]), int(b[j]), 0.05, None) <= CLEAR_M
            for i, j in zip(*np.nonzero(gap <= CLEAR_M))
        )

    def _check_clear(self, command, sides):
        """Table/frame clearance, own-base and bimanual self-collision on self.scratch."""
        for side in sides:
            arm = self.arms[side]
            if self.scratch.site_xpos[arm["site"]][2] < BOX[2][0]:
                raise ValueError(f"{command}: {side} TCP would dip below the table safety floor")
            if self._close(arm["distal"], self.static_geoms):
                raise ValueError(f"{command}: {side} arm would hit the table or ALOHA frame")
            if self._close(arm["tool"], arm["mount"]):
                raise ValueError(f"{command}: {side} gripper would hit its own base")
        if self._close(self.arm_geom_sets["left"], self.arm_geom_sets["right"]):
            raise ValueError(f"{command}: bimanual self-collision along planned path")

    def plan_j(self, arm_spec, goal):
        if arm_spec in ARMS:
            return super().plan_j(arm_spec, goal)
        np = self.np
        self._sync_scratch()
        goal = np.array(goal, dtype=float)
        lo = np.concatenate([self.arms[s]["lo"] for s in ARMS])
        hi = np.concatenate([self.arms[s]["hi"] for s in ARMS])
        if ((goal < lo) | (goal > hi)).any():
            raise ValueError("move_j: bimanual target outside joint limits")
        q0 = self.data.ctrl[self.all_arm_act].copy()
        delta = np.abs(goal - q0)
        qd, qdd = np.tile(self.qd_max, 2), np.tile(self.qdd_max, 2)
        duration = max(
            float((bimanual.PEAK_VEL * delta / qd).max()),
            float(np.sqrt(bimanual.PEAK_ACC * delta / qdd).max()),
            0.05,
        )
        steps = max(2, math.ceil(duration / bimanual.SAMPLE_S) + 1)
        path = np.array([q0 + bimanual.minjerk(k / (steps - 1)) * (goal - q0) for k in range(steps)])
        for q in path:
            self.scratch.qpos[self.all_arm_qadr] = q
            self.mj.mj_kinematics(self.model, self.scratch)
            self._check_clear("move_j", ARMS)
        return path, duration

    def start(self, command, values):
        if command == "grip":
            side, close = values
            self.command, self.active_arm = command, side
            self.origin = float(self.data.ctrl[self.arms[side]["gact"]])
            self.target = aloha_scene.GRIP_CLOSED_Q if close else aloha_scene.GRIP_OPEN_Q
            self.duration = max(abs(self.target - self.origin) / FINGER_SPEED, self.dt)
            self.started = self.data.time
        else:
            super().start(command, values)
        self.ref = self.data.ctrl[self.all_arm_act].copy()  # reference positions, both arms
        self.integral = self.np.zeros_like(self.ref[self._servos()])

    def _servos(self):
        """Slice of the active servos in the left + right arm arrays."""
        return {"left": slice(0, DOF), "right": slice(DOF, 2 * DOF)}.get(self.active_arm, slice(None))

    def _setpoint(self, t):
        d = self.data
        if self.command == "grip":
            u = min(1.0, t / self.duration)
            d.ctrl[self.arms[self.active_arm]["gact"]] = self.origin + (self.target - self.origin) * u
            return
        n = len(self.plan) - 1
        x = min(t / self.duration, 1.0) * n
        k = min(int(x), n - 1)
        step = self.plan[k + 1] - self.plan[k]
        speed = step * n / self.duration if t < self.duration else self.np.zeros_like(step)
        sl = self._servos()
        cmd = self.plan[k] + (x - k) * step
        err = cmd - d.qpos[self.all_arm_qadr[sl]]
        friction = self.all_arm_friction[sl]
        self.integral = self.np.clip(self.integral + KI * self.dt * err, -2 * friction, 2 * friction)
        push = friction * self.np.tanh(err / FRICTION_EPS) + self.integral
        self.ref[sl] = cmd
        d.ctrl[self.all_arm_act[sl]] = cmd + self.all_arm_lead[sl] * speed + push

    def step(self, goal):
        """G1 reflexes, with the tracking lag measured from the reference, not the feed-forward."""
        d = self.data
        if goal is None:
            self.advance()
            return
        elapsed = self.track(self._setpoint)
        self.advance()
        self.feedback(goal)
        hit = self.collision()
        if hit:
            goal.update(status="aborted", message=f"collision reflex: {hit}", protective=True)
            return
        np = self.np
        for flag, message in (
            (np.abs(d.actuator_force[self.all_arm_act]) >= self.all_arm_tau_max, "torque reflex: {} joint {} saturated"),
            (np.abs(self.ref - d.qpos[self.all_arm_qadr]) > bimanual.LAG_RAD, "blocked: {} joint {} lags"),
        ):
            if flag.any():
                i = int(flag.argmax())
                goal.update(status="aborted", message=message.format(ARMS[i // DOF], i % DOF + 1), protective=True)
                return
        if elapsed < self.duration:
            return
        if self.still(bimanual.SETTLED):
            done = self._reached()
            if self.command == "grip":
                done |= self.target == aloha_scene.GRIP_CLOSED_Q and goal["result"]["holding"]
            if done:
                if self.command == "move_ee":
                    self.arms[self.active_arm]["orient"] = self.goal_rot
                elif self.command == "move_j":
                    for side in ARMS if self.active_arm == "both" else (self.active_arm,):
                        self.arms[side]["orient"] = self.tool(side)
                goal["status"] = "succeeded"
                return
        if elapsed > self.duration + 0.5:
            goal.update(status="aborted", message="blocked or failed to settle", protective=True)

    def advance(self, braking=False):
        d = self.data
        if braking and self.np.array_equal(d.ctrl[self.all_arm_act], d.qpos[self.all_arm_qadr]):
            # G1Robot.hold() has just latched every servo on its measured position. MuJoCo's
            # frictionloss is a soft constraint, so any load it carries (a grasped payload)
            # makes the joint creep: preload the servos with the static holding torque so
            # friction carries nothing and the arm rests where it was latched.
            friction = self.np.zeros(self.model.nv)
            rows = d.efc_type[: d.nefc] == self.mj.mjtConstraint.mjCNSTR_FRICTION_DOF
            self.np.add.at(friction, d.efc_id[: d.nefc][rows], d.efc_force[: d.nefc][rows])
            need = d.qfrc_bias - d.qfrc_gravcomp - (d.qfrc_constraint - friction)
            d.ctrl[self.all_arm_act] += need[self.all_arm_dadr] / self.all_arm_kp
        super().advance(braking)

    def measure_grip(self, side):
        fmap = self.arms[side]["finger_geoms"]
        forces = {name: [0.0, 0.0] for name in self.graspable.values()}
        for a, b, force in self.contacts():
            if a in fmap:
                a, b = b, a
            if a in self.graspable and b in fmap:
                forces[self.graspable[a]][fmap[b]] += force
        gap = 2.0 * float(self.data.qpos[self.arms[side]["fqadr"][0]]) - aloha_scene.PAD_INSET
        result = base.pinch(gap, forces)
        result["open"] = result["width_m"] > 0.05
        return result


class Driver(bimanual.Driver):
    cameras = AlohaRobot.cameras
    parse = staticmethod(parse)


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument(
        "--scene", default="default",
        help=f"{', '.join(aloha_scene.SCENES)} or universal:<task_id>",
    )
    parser.add_argument("--physics-log", help="private per-step JSONL file")
    args = base.parse_args(parser)
    try:
        scene = universal.load(args.scene, "aloha", aloha_scene.load_scene, options=args)
    except ValueError as exc:
        parser.error(str(exc))
    try:
        stream = (
            open(args.physics_log, "x", encoding="utf-8", buffering=1)
            if args.physics_log
            else nullcontext()
        )
        with stream as log:
            base.serve(scene, log, AlohaRobot, Driver, HELLO, perturb=args.perturb, seed=args.seed)
    except OSError as exc:  # includes missing or modified Menagerie assets
        sys.exit(str(exc))


if __name__ == "__main__":
    main()
