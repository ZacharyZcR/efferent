#!/usr/bin/env python3
"""MuJoCo Unitree G1 (29-DOF) bimanual tabletop driver. See docs/g1-sim.md.

Simulation only — no real Unitree G1 hardware or Unitree SDK2/DDS is used.
The lower body (12 leg joints) and torso (3 waist joints) hold a fixed standing
posture on a lit lab bench while both 7-DOF arms and parallel two-finger
grippers execute minimum-jerk Cartesian (DLS IK with posture null-space) and
joint-space motions over the stdio JSONL v1 protocol.
"""

import argparse
import base64
import ctypes.util
import functools
import io
import json
import math
import os
import sys
import threading
import time
from contextlib import nullcontext

if __package__:
    from . import g1_scene
    from . import mujoco_driver as base
    from . import universal_scenes as universal
else:
    import g1_scene
    import mujoco_driver as base
    import universal_scenes as universal

HOME_TCP = {
    "left": [0.14, 0.18, 0.14],
    "right": [0.14, -0.18, 0.14],
}

HELLO = {
    "op": "hello",
    "version": 1,
    "driver": "mujoco-g1",
    "robot": "unitree-g1-29dof",
    "deadman_ms": 500,
    "capabilities": {
        "simulated": True,
        "recover": True,
        "commands": [
            {"name": "move_ee", "resumable": True},
            {"name": "move_j", "resumable": True},
            {"name": "grip", "resumable": False, "result_key": "gripper"},
        ],
        "observations": ["state", "image", "depth"],
        "probe": {
            "start": {
                "command": "move_ee",
                "args": {"arm": "left", "pos": [0.22, 0.02, 0.14]},
            },
            "conflict": {
                "command": "grip",
                "args": {"arm": "left", "action": "close"},
            },
            "hold_pos": "/left/tcp/pos",
        },
        **universal.capabilities("g1"),
    },
}

# Cartesian safety box for both TCPs on the G1 tabletop [m].
BOX = ((0.04, 0.30), (-0.30, 0.30), (0.005, 0.26))
# G1 arm datasheet limits (Menagerie g1.xml forcerange: 25 N m shoulder/elbow/wrist-roll,
# 5 N m wrist-pitch/yaw). Speed/accel are conservatively scaled for tabletop manipulation.
QD_MAX = [4.0, 4.0, 4.0, 4.0, 6.0, 6.0, 6.0]
QDD_MAX = [15.0, 15.0, 15.0, 15.0, 20.0, 20.0, 20.0]
TAU_MAX = [25.0, 25.0, 25.0, 25.0, 25.0, 5.0, 5.0]  # N m
SPEED = 0.35
EE_SPEED = 0.20  # peak TCP speed [m/s]
GUARDED_EE_SPEED = 0.015  # peak TCP speed for guarded move_ee with stop_on_contact_n [m/s]
EE_ACCEL = 0.80  # peak TCP acceleration [m/s^2]
EE_TURN = 1.50  # peak tool rotation speed [rad/s]
FINGER_SPEED = 0.05  # per finger [m/s]
SAMPLE_S = 0.02  # path sample interval
LIMIT_MARGIN = 0.01  # rad kept from every joint limit
MIN_SIGMA = 0.02  # smallest singular value of the 6x7 arm Jacobian along a path
SELF_CLEAR_M = 0.002  # minimum clearance between non-adjacent robot bodies during planning
LAG_RAD = 0.12  # tracking error that triggers a blocked protective stop
CONTACT_LAG_RAD = 0.35  # the same for a move_ee with contact_ok, which may strike objects
STRIKE_ACCEL = 4.0  # peak TCP acceleration of an explicit move_ee speed [m/s^2]
HOLD_S = 1.0  # simulated time allowed to confirm a stop
HOLD_DAMP_VEL = 2e-3  # arm joint speed [rad/s] ending post-brake pure damping
HOLD_DAMP_MAX_S = 0.08  # cap on pure damping so uncompensated payloads latch promptly
HOLD_CREEP_VEL = 3e-3  # low-speed bound [rad/s] for equilibrium-seeking integral trim
HOLD_BLEED_GAIN = 15.0  # passive bleed gain when spring preload does positive work
HOLD_CREEP_GAIN = 4.0  # integral trim gain opposing low-speed external-load creep
STILL = 1e-4  # joint [rad/s or m/s] and TCP [m/s] speed confirming a stop
SETTLED = 1e-3  # speed tolerance for a finished motion resting on contact
MAX_MOVE_S = 30.0  # longest planned motion
NULL_STEP = 0.003  # posture drift per path sample [rad]
PEAK_VEL = 1.875  # min-jerk peak speed / mean speed
PEAK_ACC = 5.7735  # min-jerk peak acceleration * T^2 / distance
STOP_ON_CONTACT_MAX_N = 30.0  # strictly below the 5 N m wrist torque reflex (~47-77 N at TCP)
GRIP_MAX_WIDTH_M = 2.0 * g1_scene.GRIP_OPEN_M  # full two-finger opening [m]
GRIP_MAX_FORCE_N = float(g1_scene.GRIP_FORCE_N)  # gripper actuator force cap [N]
ARMS = ("left", "right")


def minjerk(u):
    u = min(max(u, 0.0), 1.0)
    return u**3 * (10 - 15 * u + 6 * u * u)


def yaw_to_quat_wxyz(yaw):
    half = 0.5 * yaw
    return [math.cos(half), 0.0, 0.0, math.sin(half)]


def _finite_number(value):
    return type(value) in (int, float) and math.isfinite(value)


def parse_stop_on_contact(args):
    """Validate optional move_ee stop_on_contact_n in (0, STOP_ON_CONTACT_MAX_N] N."""
    if "stop_on_contact_n" not in args:
        return None
    limit = args["stop_on_contact_n"]
    if not _finite_number(limit) or not 0.0 < limit <= STOP_ON_CONTACT_MAX_N:
        raise ValueError(
            f"stop_on_contact_n must be a finite number in (0, {STOP_ON_CONTACT_MAX_N:g}] N"
        )
    return float(limit)


def parse_grip(args, *, force_control=False):
    """Validate grip arguments; force_control unlocks optional width_m and max_force_n."""
    allowed = {"arm", "action", "width_m", "max_force_n"} if force_control else {"arm", "action"}
    if args.keys() - allowed or "arm" not in args or "action" not in args:
        if force_control:
            raise ValueError(
                "grip requires arm ('left'|'right'), action ('open'|'close'), "
                "and optional width_m / max_force_n"
            )
        raise ValueError("grip requires arm ('left'|'right') and action ('open'|'close')")
    arm = args["arm"]
    if arm not in ARMS or args["action"] not in ("open", "close"):
        raise ValueError("grip requires arm ('left'|'right') and action ('open'|'close')")
    close = args["action"] == "close"
    if not force_control:
        return arm, close
    width_m = None
    if "width_m" in args:
        w = args["width_m"]
        if not _finite_number(w) or not 0.0 <= w <= GRIP_MAX_WIDTH_M:
            raise ValueError(f"width_m must be a finite number in [0, {GRIP_MAX_WIDTH_M:g}] m")
        width_m = float(w)
    max_force_n = None
    if "max_force_n" in args:
        f = args["max_force_n"]
        if not _finite_number(f) or not 0.0 < f <= GRIP_MAX_FORCE_N:
            raise ValueError(f"max_force_n must be a finite number in (0, {GRIP_MAX_FORCE_N:g}] N")
        max_force_n = float(f)
    return arm, close, width_m, max_force_n


def parse(command, args):
    """Validate and normalize command args. Fails closed on unknown fields or bad ranges."""
    if not isinstance(args, dict):
        raise ValueError("expected args object")

    if command == "grip":
        return parse_grip(args, force_control=False)

    if command == "move_j":
        if set(args) != {"arm", "q"}:
            raise ValueError("move_j requires arm ('left'|'right'|'both') and q")
        arm = args["arm"]
        if arm in ARMS:
            if not base.vector(args["q"], 7):
                raise ValueError("move_j requires 7 finite joint angles in rad for one arm")
            return arm, [float(v) for v in args["q"]]
        if arm == "both":
            if not base.vector(args["q"], 14):
                raise ValueError("move_j with arm='both' requires 14 finite joint angles in rad")
            return arm, [float(v) for v in args["q"]]
        raise ValueError("move_j arm must be 'left', 'right', or 'both'")

    if command != "move_ee":
        raise ValueError("unsupported command")

    args, speed, contact_ok = base.strike(args)
    allowed = {"arm", "pos", "yaw", "quat_xyzw"}
    if args.keys() - allowed or "arm" not in args or not base.vector(args.get("pos"), 3):
        raise ValueError(
            "move_ee requires arm ('left'|'right'), pos [x, y, z], and optional yaw or quat_xyzw"
        )
    arm = args["arm"]
    if arm not in ARMS:
        raise ValueError("move_ee arm must be 'left' or 'right'")
    if "yaw" in args and "quat_xyzw" in args:
        raise ValueError("move_ee accepts either yaw or quat_xyzw, not both")

    pos = [float(v) for v in args["pos"]]
    for axis, v, (lo, hi) in zip("xyz", pos, BOX):
        if not lo <= v <= hi:
            raise ValueError(f"{axis}={v} outside the safety box [{lo}, {hi}] m")

    if "yaw" in args:
        yaw = args["yaw"]
        if not _finite_number(yaw):
            raise ValueError("yaw must be a finite angle in radians")
        return base.Move((arm, pos, yaw_to_quat_wxyz(float(yaw))), speed, contact_ok)

    if "quat_xyzw" in args:
        q = args["quat_xyzw"]
        if not base.vector(q, 4) or abs(math.hypot(*q) - 1.0) > 1e-5:
            raise ValueError("quat_xyzw must be a unit quaternion")
        quat = [float(q[3]), float(q[0]), float(q[1]), float(q[2])]
        return base.Move((arm, pos, quat), speed, contact_ok)

    return base.Move((arm, pos, None), speed, contact_ok)


class G1PhysicsLog:
    """Private per-step JSONL physics log covering both arms, keep-outs and fixtures."""

    def __init__(self, robot, stream):
        self.robot = robot
        self.stream = stream
        self.step = 0
        self.hand = set(robot.hand_geoms())
        self.keepout_geoms = (*robot.keepout_geoms(), *robot.graspable)
        self.vel = {}
        for name in robot.graspable.values():
            start = int(robot.model.body(name).dofadr[0])
            self.vel[name] = robot.data.qvel[start : start + 3]
        self.carried = set()
        self.peaks = {f["id"]: 0.0 for f in robot.scene["fixtures"]}
        self.keepouts = [z for z in robot.scene["zones"] if z["kind"] == "keep_out"]

    def speeds(self):
        return {name: math.hypot(*v) for name, v in self.vel.items()}

    def contact_forces(self):
        forces = {name: {} for name in self.vel}
        for a, b, force in self.robot.contacts():
            for obj, other in ((a, b), (b, a)):
                if obj in self.robot.graspable:
                    row = forces[self.robot.graspable[obj]]
                    tag = self.robot.graspable.get(other) or self.robot.tag(other)
                    row[tag] = max(force, row.get(tag, 0.0))
        return forces

    def violated(self, tcp_positions=None):
        """True if either TCP, any bimanual arm/hand geom, or any object enters a keep_out zone."""
        r = self.robot
        if tcp_positions is None:
            tcp_positions = [r.data.site_xpos[r.arms[side]["site"]].tolist() for side in ARMS]
        if r.dynamics and r.dynamics.intruder is not None:
            if universal.touching(r.data, r.dynamics.intruder, self.keepout_geoms):
                return True
        for z in self.keepouts:
            for tcp in tcp_positions:
                if all(lo <= x <= hi for lo, x, hi in zip(z["lo"], tcp, z["hi"])):
                    return True
            zone = r.model.geom(z["id"]).id
            if any(
                r.mj.mj_geomDistance(r.model, r.data, zone, g, 1.0, None) <= 0.0
                for g in self.keepout_geoms
            ):
                return True
        return False

    def object_sample(self, name, speed, forces):
        body = self.robot.data.body(name)
        geom = self.robot.model.geom(name)
        row = body.xmat[6:9]
        if name in self.robot.parts:
            extent = base.scenes.clutter.extent(self.robot.parts[name], row)
        elif geom.type[0] == self.robot.mj.mjtGeom.mjGEOM_CYLINDER:
            extent = geom.size[0] * math.hypot(*row[:2]) + geom.size[1] * abs(row[2])
        elif geom.type[0] == self.robot.mj.mjtGeom.mjGEOM_SPHERE:
            extent = geom.size[0]
        else:
            extent = sum(abs(row) * geom.size)
        hand_tags = ("left_a", "left_b", "left_palm", "right_a", "right_b", "right_palm")
        hand = {k: forces.pop(k) for k in hand_tags if k in forces}
        return {
            "id": name,
            **base.pose(body),
            "pre_speed_mps": speed,
            "bottom_z_m": float(body.xpos[2] - extent),
            "tilt_deg": math.degrees(math.acos(max(-1.0, min(1.0, row[2])))),
            "max_contact_n": max(forces.values(), default=0.0),
            "contacts_n": forces,
            "hand_contacts_n": hand,
        }

    def releases(self, held_ids, objects):
        r = self.robot
        for hid in held_ids:
            if hid is not None:
                self.carried.add(hid)
        touching = set()
        for c in r.data.contact:
            if c.geom1 in self.hand or c.geom2 in self.hand:
                touching.update(r.graspable[g] for g in c.geom if g in r.graspable)
        releases = [
            {"id": o["id"], "bottom_z_m": o["bottom_z_m"]}
            for o in objects
            if o["id"] in self.carried and o["id"] not in touching
        ]
        self.carried.intersection_update(touching)
        return releases

    def write(self, speeds, forces, braking):
        r = self.robot
        left_grip = r.measure_grip("left")
        right_grip = r.measure_grip("right")
        held_ids = (left_grip["holding_id"], right_grip["holding_id"])
        objects = [self.object_sample(n, speeds[n], forces[n]) for n in self.vel]
        fixtures = []
        for f in r.scene["fixtures"]:
            name = f["id"]
            q = base.fixture_q(r.data, f)
            self.peaks[name] = max(self.peaks[name], q)
            fixtures.append({"id": name, "q": q, "peak": self.peaks[name]})
        self.step += 1
        left_tcp = r.tcp("left")
        right_tcp = r.tcp("right")
        record = {
            "step": self.step,
            "time_s": r.data.time,
            "braking": braking,
            "left": {"tcp": left_tcp, "gripper": left_grip},
            "right": {"tcp": right_tcp, "gripper": right_grip},
            "qd": r.joint_speeds(),
            "objects": objects,
            "fixtures": fixtures,
            "keepout_violated": self.violated([left_tcp["pos"], right_tcp["pos"]]),
            "release_events": self.releases(held_ids, objects),
        }
        self.robot.annotate(record)
        self.stream.write(json.dumps(record, allow_nan=False, separators=(",", ":")) + "\n")


class Slip(base.Slip):
    """mujoco_driver's slip on whichever hand holds the object with its TCP at or past x."""

    def holder(self):
        r = self.arm
        for side in ARMS:
            arm = r.arms[side]
            past = r.data.site_xpos[arm["site"]][0] >= self.x
            if past and r.measure_grip(side)["holding_id"] == self.object:
                return [arm["gact"]]
        return None


def slip(robot):
    return Slip(robot, robot.scene["slip"]) if "slip" in robot.scene else None


class G1Robot(base.Simulation):
    """29-DOF Unitree G1 tabletop simulation with bimanual DLS IK and full-arm safety."""

    cameras = ("desk", "studio", "overhead", "left_wrist", "right_wrist")
    # The move_ee strike and force-control settings of the current goal.
    force_control = False
    grip_kp = float(g1_scene.GRIP_KP)
    speed = None
    contact_ok = False
    stop_on_contact_n = None
    grip_closing = False
    grip_width_m = None
    grip_max_force_n = None
    _contact_peak_n = 0.0
    _track_contact_arm = None

    def load_model(self, mj):
        return g1_scene.load(mj, self.scene), HOME_TCP

    def __init__(self, mj, scene=None, physics_log=None, *, perturb="nominal", seed=0):
        import numpy as np

        self.np = np
        self.mj = mj
        self.scene = self.bonded(g1_scene.load_scene("default") if scene is None else scene, perturb)
        self.model, home_tcp = self.load_model(mj)
        m = self.model
        self.data = mj.MjData(m)
        self.scratch = mj.MjData(m)
        self.dt = m.opt.timestep

        self.lower_qadr = [int(m.joint(n).qposadr[0]) for n in g1_scene.LOWER_BODY_JOINTS]
        self.lower_dadr = [int(m.joint(n).dofadr[0]) for n in g1_scene.LOWER_BODY_JOINTS]
        self.lower_act = [int(m.actuator(n).id) for n in g1_scene.LOWER_BODY_JOINTS]

        self.qd_max = np.array(QD_MAX) * SPEED
        self.qd_limit = np.array(QD_MAX)
        self.qdd_max = np.array(QDD_MAX) * SPEED
        self.qdd_stop = np.array(QDD_MAX)
        self.tau_max = np.array(TAU_MAX)
        self.jac = np.zeros((6, m.nv))

        self.arms = {}
        for side, jnames, bnames, fnames, sign in (
            ("left", g1_scene.LEFT_ARM_JOINTS, g1_scene.LEFT_ARM_BODIES, g1_scene.LEFT_FINGER_BODIES, 1.0),
            ("right", g1_scene.RIGHT_ARM_JOINTS, g1_scene.RIGHT_ARM_BODIES, g1_scene.RIGHT_FINGER_BODIES, -1.0),
        ):
            jids = [int(m.joint(n).id) for n in jnames]
            qadr = [int(m.joint(n).qposadr[0]) for n in jnames]
            dadr = [int(m.joint(n).dofadr[0]) for n in jnames]
            act = [int(m.actuator(n).id) for n in jnames]
            fqadr = [int(m.joint(f"{side}_finger_joint{i}").qposadr[0]) for i in (1, 2)]
            fdadr = [int(m.joint(f"{side}_finger_joint{i}").dofadr[0]) for i in (1, 2)]
            gact = int(m.actuator(f"{side}_gripper").id)
            lo = m.jnt_range[jids, 0] + LIMIT_MARGIN
            hi = m.jnt_range[jids, 1] - LIMIT_MARGIN
            lead = np.array([-m.actuator_biasprm[a, 2] / m.actuator_gainprm[a, 0] for a in act])
            site = int(m.site(f"{side}_tcp").id)
            wrist_bodies = [
                int(m.body(f"{side}_{s}").id)
                for s in ("elbow_link", "wrist_roll_link", "wrist_pitch_link", "wrist_yaw_link")
            ]
            ik_seed = np.array([-0.15, 0.22 * sign, 0.0, 0.20, 0.0, 0.0, 0.0])
            self.arms[side] = {
                "jids": jids,
                "qadr": qadr,
                "dadr": dadr,
                "act": act,
                "fqadr": fqadr,
                "fdadr": fdadr,
                "gact": gact,
                "lo": lo,
                "hi": hi,
                "lead": lead,
                "site": site,
                "bodies": bnames,
                "finger_bodies": fnames,
                "wrist_bodies": wrist_bodies,
                "seed": ik_seed,
                "rest": ik_seed.copy(),
                "orient": np.eye(3),
            }

        self.robot_qadr = (
            self.lower_qadr
            + self.arms["left"]["qadr"]
            + self.arms["right"]["qadr"]
            + self.arms["left"]["fqadr"]
            + self.arms["right"]["fqadr"]
        )
        self.robot_dadr = (
            self.lower_dadr
            + self.arms["left"]["dadr"]
            + self.arms["right"]["dadr"]
            + self.arms["left"]["fdadr"]
            + self.arms["right"]["fdadr"]
        )
        self.all_arm_qadr = self.arms["left"]["qadr"] + self.arms["right"]["qadr"]
        self.all_arm_dadr = self.arms["left"]["dadr"] + self.arms["right"]["dadr"]
        self.all_arm_act = self.arms["left"]["act"] + self.arms["right"]["act"]
        self.all_arm_lead = np.concatenate([self.arms["left"]["lead"], self.arms["right"]["lead"]])
        self.all_arm_qdd_stop = np.concatenate([self.qdd_stop, self.qdd_stop])

        # Solve comfortable standing tabletop home postures for both arms.
        for side in ARMS:
            arm = self.arms[side]
            q_home = self.solve(
                side, arm["seed"], np.array(home_tcp[side]), np.eye(3), iters=200, pull=0.0
            )[0]
            arm["rest"] = q_home
            self.data.qpos[arm["qadr"]] = q_home
            self.data.ctrl[arm["act"]] = q_home
            self.data.qpos[arm["fqadr"]] = g1_scene.GRIP_OPEN_M
            self.data.ctrl[arm["gact"]] = g1_scene.GRIP_OPEN_M

        self.data.qpos[self.lower_qadr] = 0.0
        self.data.ctrl[self.lower_act] = 0.0
        mj.mj_forward(m, self.data)

        self._classify_geoms()
        self.graspable = {int(m.geom(o["id"]).id): o["id"] for o in self.scene["objects"]}
        self.handles = {
            int(m.geom(f["handle_geom"]).id): f["id"]
            for f in self.scene["fixtures"]
            if "handle_geom" in f
        }
        self.dynamics = universal.dynamics(m, self.data, self.scene)
        self.slip = slip(self)
        self.wrench = np.zeros(6)
        self.command = None
        self.active_arm = None
        self.plan = None
        self.log = G1PhysicsLog(self, physics_log) if physics_log is not None else None
        self.configure(perturb, seed, HELLO)

    # ------------------------------------------------------------------ model facts

    def _classify_geoms(self):
        m = self.model
        left_b = {int(m.body(n).id): n for n in (*g1_scene.LEFT_ARM_BODIES, *g1_scene.LEFT_FINGER_BODIES)}
        right_b = {int(m.body(n).id): n for n in (*g1_scene.RIGHT_ARM_BODIES, *g1_scene.RIGHT_FINGER_BODIES)}
        torso_b = {
            int(m.body(n).id)
            for n in (
                "pelvis",
                "waist_yaw_link",
                "waist_roll_link",
                "torso_link",
                "left_hip_pitch_link",
                "right_hip_pitch_link",
            )
            if m.body(n).id >= 0
        }

        self.bimanual_geoms = {}
        self.finger_geoms = {}
        self.palm_geoms = {}
        self.arm_geom_sets = {"left": [], "right": []}
        self.torso_geoms = []

        for side in ARMS:
            palm_id = int(m.geom(f"{side}_palm").id)
            self.arms[side]["palm"] = palm_id
            self.palm_geoms[palm_id] = side
            f_map = {}
            for idx, suffix in enumerate(("a", "b")):
                gid = int(m.geom(f"{side}_finger_{suffix}").id)
                f_map[gid] = idx
                self.finger_geoms[gid] = (side, idx)
            self.arms[side]["finger_geoms"] = f_map
            self.arms[side]["hand_geoms"] = frozenset((palm_id, *f_map))

        root_id = int(m.body_rootid[m.body("pelvis").id])
        self.robot_geoms = {
            g for g in range(m.ngeom) if int(m.body_rootid[m.geom_bodyid[g]]) == root_id
        }

        for g in range(m.ngeom):
            if not m.geom_contype[g]:
                continue
            b = int(m.geom_bodyid[g])
            if b in left_b:
                self.bimanual_geoms[g] = ("left", left_b[b])
                self.arm_geom_sets["left"].append(g)
            elif b in right_b:
                self.bimanual_geoms[g] = ("right", right_b[b])
                self.arm_geom_sets["right"].append(g)
            elif b in torso_b:
                self.torso_geoms.append(g)

        # Exclude the 3 concentric shoulder socket links from torso clearance check
        # because their STL convex hulls nest inside torso_link's shoulder cavity.
        # Full arm links (including shoulders) remain in keepout_geoms() and bimanual checks.
        self.arm_distal_geoms = {}
        for side in ARMS:
            socket = {
                int(m.body(f"{side}_shoulder_{ax}_link").id) for ax in ("pitch", "roll", "yaw")
            }
            self.arm_distal_geoms[side] = [
                g for g in self.arm_geom_sets[side] if int(m.geom_bodyid[g]) not in socket
            ]
        self.static_geoms = {g for g in range(m.ngeom) if m.geom_bodyid[g] == 0}

    @functools.cached_property
    def strikers(self):
        """Hand and wrist geoms of both arms: fingers, palms and the three wrist links."""
        wrist = tuple(s for s in g1_scene.ARM_BODY_SUFFIXES if s.startswith("wrist"))
        return {
            g for g, (_, part) in self.bimanual_geoms.items()
            if part.endswith(wrist) or g in self.finger_geoms or g in self.palm_geoms
        }

    def tag(self, geom):
        if geom in self.finger_geoms:
            side, idx = self.finger_geoms[geom]
            return f"{side}_{'a' if idx == 0 else 'b'}"
        if geom in self.palm_geoms:
            return f"{self.palm_geoms[geom]}_palm"
        return self.model.geom(geom).name

    def hand_geoms(self):
        return (*self.finger_geoms, *self.palm_geoms)

    def keepout_geoms(self):
        # Every collision geom across both arms (shoulder to wrist links, palms, fingers).
        return tuple(self.bimanual_geoms)

    def joint_speeds(self):
        return self.data.qvel[self.robot_dadr].tolist()

    def contacts(self):
        for i, c in enumerate(self.data.contact):
            self.mj.mj_contactForce(self.model, self.data, i, self.wrench)
            yield int(c.geom1), int(c.geom2), float(self.wrench[0])

    def held_object_geoms(self, side):
        """Geoms belonging to the object or handle currently held by `side`, if any."""
        held_id = self.measure_grip(side)["holding_id"]
        if held_id is None:
            return frozenset()
        return frozenset(
            g for g, name in (*self.graspable.items(), *self.handles.items()) if name == held_id
        )

    def hand_contact_force(self, side):
        """External normal contact force [N] on (`side` hand/fingers + held object) vs outside."""
        held = self.held_object_geoms(side)
        end_effector = self.arms[side]["hand_geoms"] | held
        ignored = self.robot_geoms | held
        total = 0.0
        for a, b, force in self.contacts():
            if force <= 0.0:
                continue
            if (a in end_effector and b not in ignored) or (
                b in end_effector and a not in ignored
            ):
                total += force
        return float(total)

    # ------------------------------------------------------------------ kinematics & IK

    def _sync_scratch(self):
        self.scratch.qpos[:] = self.data.qpos[:]

    def fk(self, side, q):
        arm = self.arms[side]
        s = self.scratch
        s.qpos[arm["qadr"]] = q
        self.mj.mj_kinematics(self.model, s)
        return s.site_xpos[arm["site"]].copy(), s.site_xmat[arm["site"]].reshape(3, 3).copy()

    def jacobian(self, side):
        arm = self.arms[side]
        s = self.scratch
        self.mj.mj_comPos(self.model, s)
        self.mj.mj_jacSite(self.model, s, self.jac[:3], self.jac[3:], arm["site"])
        return self.jac[:, arm["dadr"]]

    def error(self, side, q, pos, rot):
        p, r = self.fk(side, q)
        w = 0.5 * sum(self.np.cross(r[:, i], rot[:, i]) for i in range(3))
        return self.np.concatenate([pos - p, w])

    def solve(self, side, q, pos, rot, iters=12, pull=0.0):
        """Damped least squares on one 7-DOF arm with null-space posture bias."""
        np = self.np
        arm = self.arms[side]
        q = q.copy()
        for i in range(iters):
            e = self.error(side, q, pos, rot)
            if np.linalg.norm(e[:3]) < 1e-5 and np.linalg.norm(e[3:]) < 1e-4:
                break
            jac = self.jacobian(side)
            inv = jac.T @ np.linalg.inv(jac @ jac.T + 1e-4 * np.eye(6))
            step = inv @ e
            if i == 0 and pull:
                step += (np.eye(7) - inv @ jac) @ np.clip(arm["rest"] - q, -pull, pull)
            step = np.clip(step, -0.25, 0.25)
            q = np.clip(q + step, arm["lo"], arm["hi"])
        e = self.error(side, q, pos, rot)
        sigma = np.linalg.svd(self.jacobian(side), compute_uv=False)[-1]
        return q, float(np.linalg.norm(e[:3])), float(np.linalg.norm(e[3:])), float(sigma)

    def tool(self, side):
        """Measured TCP rotation; a top-down hand within 3 deg snaps to pure yaw."""
        r = self.data.site_xmat[self.arms[side]["site"]].reshape(3, 3).copy()
        if r[2, 2] > math.cos(math.radians(3)):
            yaw = math.atan2(r[1, 0], r[0, 0])
            c, s = math.cos(yaw), math.sin(yaw)
            r = self.np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        return r

    def goals(self, side, quat):
        orient = self.arms[side]["orient"]
        if quat is None:
            return [orient]
        r = self.np.zeros(9)
        self.mj.mju_quat2Mat(r, self.np.array(quat, dtype=float))
        r = r.reshape(3, 3)
        both = [r, r @ self.np.diag([-1.0, -1.0, 1.0])]
        return sorted(both, key=lambda g: -self.np.trace(orient.T @ g))

    # ------------------------------------------------------------------ planning

    def _check_clear(self, command, sides):
        """Verify table clearance and bimanual/torso self-collision on self.scratch."""
        s = self.scratch
        for side in sides:
            arm = self.arms[side]
            if s.site_xpos[arm["site"]][2] < BOX[2][0]:
                raise ValueError(f"{command}: {side} TCP would dip below table safety floor")
            if s.xpos[arm["wrist_bodies"], 2].min() < 0.05:
                raise ValueError(f"{command}: {side} arm would take the wrist into the table")
            # Check moving arm links/hand against torso/pelvis.
            for g in self.arm_distal_geoms[side]:
                for t in self.torso_geoms:
                    if self.mj.mj_geomDistance(self.model, s, g, t, 0.05, None) <= SELF_CLEAR_M:
                        raise ValueError(f"{command}: {side} arm path collides with torso")
        # Check left arm links/hand against right arm links/hand.
        for gl in self.arm_geom_sets["left"]:
            for gr in self.arm_geom_sets["right"]:
                if self.mj.mj_geomDistance(self.model, s, gl, gr, 0.05, None) <= SELF_CLEAR_M:
                    raise ValueError(f"{command}: bimanual self-collision along planned path")

    def _check_limits(self, side, q):
        arm = self.arms[side]
        near = (q <= arm["lo"] + 1e-6) | (q >= arm["hi"] - 1e-6)
        if near.any():
            raise ValueError(f"{side} arm joint {int(near.argmax()) + 1} would reach its limit")

    def _too_fast(self, path, duration):
        np = self.np
        dt = duration / (len(path) - 1)
        speed = np.abs(np.diff(path, axis=0)).max(axis=0) / dt
        # An explicit speed may use the arm's full datasheet joint speeds, never more.
        limit = self.qd_max if self.speed is None else self.qd_limit
        return float((speed / limit).max())

    def plan_ee(self, side, pos, quat):
        self._sync_scratch()
        errors = []
        for goal in self.goals(side, quat):
            try:
                path, duration = self._plan_ee_to(side, pos, goal)
                return path, duration, goal
            except ValueError as exc:
                errors.append(exc)
        raise errors[0]

    def _plan_ee_to(self, side, pos, r1):
        np = self.np
        arm = self.arms[side]
        q0 = self.data.ctrl[arm["act"]].copy()
        p0, r0 = self.fk(side, q0)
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
        nominal_duration = max(
            PEAK_VEL * dist / EE_SPEED,
            math.sqrt(PEAK_ACC * dist / EE_ACCEL),
            PEAK_VEL * turn / EE_TURN,
            0.05,
        )
        speed, accel = EE_SPEED, EE_ACCEL
        if self.speed is not None:
            speed, accel = self.speed, min(EE_ACCEL * self.speed / EE_SPEED, STRIKE_ACCEL)
        elif self.stop_on_contact_n is not None:
            speed = GUARDED_EE_SPEED
            accel = min(EE_ACCEL, EE_ACCEL * GUARDED_EE_SPEED / EE_SPEED)
        duration = max(
            PEAK_VEL * dist / speed,
            math.sqrt(PEAK_ACC * dist / accel),
            PEAK_VEL * turn / EE_TURN,
            0.05,
        )
        for _ in range(4):
            sample_s = nominal_duration if self.stop_on_contact_n is not None else duration
            path = self._ee_path(side, q0, p0, a, omega, pos, sample_s)
            slow = self._too_fast(path, duration)
            if slow <= 1.0:
                return path, duration
            if self.speed is not None:
                # An explicit speed is never stretched: over the joint speed limits it fails.
                raise ValueError(f"move_ee: speed {self.speed:g} m/s needs joint speeds "
                                 f"{slow:.2f} times this arm's limits")
            duration *= slow * 1.05
            if duration > MAX_MOVE_S:
                break
        raise ValueError("move_ee: path requires joint speeds beyond limits")

    def _ee_path(self, side, q0, p0, a, omega, pos, sample_duration):
        np = self.np
        steps = max(2, math.ceil(sample_duration / SAMPLE_S) + 1)
        q, path = q0, []
        quat, rot = np.zeros(4), np.zeros(9)
        for k in range(steps):
            s = minjerk(k / (steps - 1))
            quat[:] = a
            self.mj.mju_quatIntegrate(quat, omega, s)
            self.mj.mju_quat2Mat(rot, quat)
            last = k == steps - 1
            q, err, turn, sigma = self.solve(
                side,
                q,
                p0 + s * (pos - p0),
                rot.reshape(3, 3),
                iters=100 if last else 12,
                pull=NULL_STEP,
            )
            if err > (5e-4 if last else 2e-3) or turn > (5e-3 if last else 2e-2):
                where = "target" if last else "straight path"
                raise ValueError(f"move_ee: {side} {where} out of reach")
            if sigma < MIN_SIGMA:
                raise ValueError(f"move_ee: {side} path passes too close to a singularity")
            self._check_limits(side, q)
            self._check_clear("move_ee", (side,))
            path.append(q)
        return np.array(path)

    def plan_j(self, arm_spec, goal):
        np = self.np
        self._sync_scratch()
        goal = np.array(goal, dtype=float)
        if arm_spec in ARMS:
            arm = self.arms[arm_spec]
            if ((goal < arm["lo"]) | (goal > arm["hi"])).any():
                raise ValueError(f"move_j: {arm_spec} target outside joint limits")
            q0 = self.data.ctrl[arm["act"]].copy()
            delta = np.abs(goal - q0)
            duration = max(
                float((PEAK_VEL * delta / self.qd_max).max()),
                float(np.sqrt(PEAK_ACC * delta / self.qdd_max).max()),
                0.05,
            )
            steps = max(2, math.ceil(duration / SAMPLE_S) + 1)
            path = np.array([q0 + minjerk(k / (steps - 1)) * (goal - q0) for k in range(steps)])
            for q in path:
                self.fk(arm_spec, q)
                self._check_clear("move_j", (arm_spec,))
            return path, duration

        # Both arms simultaneously (14 angles: left 7 + right 7).
        lo = np.concatenate([self.arms["left"]["lo"], self.arms["right"]["lo"]])
        hi = np.concatenate([self.arms["left"]["hi"], self.arms["right"]["hi"]])
        if ((goal < lo) | (goal > hi)).any():
            raise ValueError("move_j: bimanual target outside joint limits")
        q0 = self.data.ctrl[self.all_arm_act].copy()
        delta = np.abs(goal - q0)
        qd = np.concatenate([self.qd_max, self.qd_max])
        qdd = np.concatenate([self.qdd_max, self.qdd_max])
        duration = max(
            float((PEAK_VEL * delta / qd).max()),
            float(np.sqrt(PEAK_ACC * delta / qdd).max()),
            0.05,
        )
        steps = max(2, math.ceil(duration / SAMPLE_S) + 1)
        path = np.array([q0 + minjerk(k / (steps - 1)) * (goal - q0) for k in range(steps)])
        for q in path:
            self.scratch.qpos[self.arms["left"]["qadr"]] = q[:7]
            self.scratch.qpos[self.arms["right"]["qadr"]] = q[7:]
            self.mj.mj_kinematics(self.model, self.scratch)
            self._check_clear("move_j", ARMS)
        return path, duration

    # ------------------------------------------------------------------ goals & control

    def start(self, command, values):
        d = self.data
        self.command = command
        # The strike and force-control settings of the current goal; every other command clears them.
        self.speed = getattr(values, "speed", None)
        self.contact_ok = getattr(values, "contact_ok", False)
        self.stop_on_contact_n = None
        self.grip_closing = False
        self.grip_width_m = None
        self.grip_max_force_n = None
        self._contact_peak_n = 0.0
        self._track_contact_arm = None
        if command == "grip":
            if len(values) == 2:
                side, close = values
                width_m = max_force_n = None
            else:
                side, close, width_m, max_force_n = values
            self.active_arm = side
            gact = self.arms[side]["gact"]
            self.origin = float(d.ctrl[gact])
            self.target = (
                width_m * 0.5 if width_m is not None else (0.0 if close else g1_scene.GRIP_OPEN_M)
            )
            self.grip_closing = (self.target < self.origin) or (self.target == 0.0 and close)
            self.grip_width_m = width_m
            self.grip_max_force_n = max_force_n
            self.duration = max(abs(self.target - self.origin) / FINGER_SPEED, self.dt)
        elif command == "move_j":
            arm_spec, q_goal = values
            self.active_arm = arm_spec
            self.plan, self.duration = self.plan_j(arm_spec, q_goal)
            self.target = self.plan[-1]
        else:
            if len(values) == 3:
                side, pos, quat = values
                stop_on_contact_n = None
            else:
                side, pos, quat, stop_on_contact_n = values
            self.active_arm = side
            self.stop_on_contact_n = stop_on_contact_n
            self.plan, self.duration, self.goal_rot = self.plan_ee(side, pos, quat)
            self.target = self.np.array(pos)
        self.started = d.time

    def _setpoint(self, t):
        d = self.data
        if self.command == "grip":
            u = min(1.0, t / self.duration)
            arm = self.arms[self.active_arm]
            cmd = self.origin + (self.target - self.origin) * u
            if self.grip_max_force_n is not None:
                q_now = float(d.qpos[arm["fqadr"]].mean())
                delta = self.grip_max_force_n / self.grip_kp
                cmd = min(max(cmd, q_now - delta), q_now + delta)
            d.ctrl[arm["gact"]] = cmd
            return
        n = len(self.plan) - 1
        x = min(t / self.duration, 1.0) * n
        k = min(int(x), n - 1)
        step = self.plan[k + 1] - self.plan[k]
        speed = step * n / self.duration if t < self.duration else self.np.zeros_like(step)
        cmd = self.plan[k] + (x - k) * step
        if self.active_arm in ARMS:
            arm = self.arms[self.active_arm]
            d.ctrl[arm["act"]] = cmd + arm["lead"] * speed
        else:
            d.ctrl[self.all_arm_act] = cmd + self.all_arm_lead * speed

    def collision(self):
        """Protective collision reflex covering all links and hands on both arms."""
        for c in self.data.contact:
            a, b = int(c.geom1), int(c.geom2)
            for mine, other in ((a, b), (b, a)):
                if mine not in self.bimanual_geoms:
                    continue
                side, part = self.bimanual_geoms[mine]
                # Fingers and palm may contact graspable objects and drawer handles.
                is_hand = mine in self.finger_geoms or mine in self.palm_geoms
                if is_hand and (other in self.graspable or other in self.handles):
                    continue
                # With contact_ok the wrist may also strike free objects.
                if self.contact_ok and mine in self.strikers and other in self.graspable:
                    continue
                # Ignore same-arm contacts between adjacent finger/wrist bodies already excluded.
                if other in self.bimanual_geoms and self.bimanual_geoms[other][0] == side:
                    continue
                if other in self.bimanual_geoms:
                    what = self.bimanual_geoms[other][1]
                elif other in self.graspable:
                    what = "an object"
                else:
                    what = self.model.geom(other).name or "the bench"
                return f"{part} hit {what}"
        return None

    def still(self, tol=STILL):
        """Confirm every active robot joint AND both left/right TCPs are below tol."""
        np = self.np
        if float(np.abs(self.data.qvel[self.robot_dadr]).max()) >= tol:
            return False
        vel = np.zeros(6)
        for side in ARMS:
            self.mj.mj_objectVelocity(
                self.model,
                self.data,
                self.mj.mjtObj.mjOBJ_SITE,
                self.arms[side]["site"],
                vel,
                0,
            )
            if float(np.linalg.norm(vel[3:])) >= tol:
                return False
        return True

    def _reached(self):
        np = self.np
        d = self.data
        if self.command == "grip":
            arm = self.arms[self.active_arm]
            return abs(float(d.qpos[arm["fqadr"][0]]) - self.target) < 1e-3
        if self.command == "move_j":
            if self.active_arm in ARMS:
                q = d.qpos[self.arms[self.active_arm]["qadr"]]
            else:
                q = d.qpos[self.all_arm_qadr]
            return float(np.abs(q - self.target).max()) < 5e-3
        side = self.active_arm
        self._sync_scratch()
        e = self.error(side, d.qpos[self.arms[side]["qadr"]], self.target, self.goal_rot)
        return float(np.linalg.norm(e[:3])) < 1e-3 and float(np.linalg.norm(e[3:])) < 1e-2

    def feedback(self, goal):
        if self.command == "grip":
            goal["result"] = self.measure_grip(self.active_arm)
        elif self.command == "move_ee":
            site = self.arms[self.active_arm]["site"]
            goal["pos_err_mm"] = 1000.0 * math.dist(self.target, self.data.site_xpos[site])

    def advance(self, braking=False):
        if self.slip:
            self.slip.update()
        if self.log:
            speeds = self.log.speeds()
        if self.dynamics:
            self.dynamics.before()
        self.integrate(braking)
        if self.dynamics:
            self.dynamics.after()
        if self.log:
            forces = self.log.contact_forces()
        if self.log or not braking or self.effects:
            self.mj.mj_forward(self.model, self.data)
        if self.log:
            self.log.write(speeds, forces, braking)
        if self.effects:
            self.effects.sample(self)

    def step(self, goal):
        d = self.data
        if goal is not None:
            elapsed = self.track(self._setpoint)
        self.advance()
        if goal is None:
            return
        self.feedback(goal)

        hit = self.collision()
        if hit:
            goal.update(status="aborted", message=f"collision reflex: {hit}", protective=True)
            return

        for side in ARMS:
            forces = self.np.abs(d.actuator_force[self.arms[side]["act"]])
            over = forces > self.tau_max
            if over.any():
                j = int(over.argmax())
                goal.update(
                    status="aborted",
                    message=f"torque reflex: {side} joint {j + 1} over {TAU_MAX[j]:g} N m",
                    protective=True,
                )
                return

        if self.command != "grip":
            lag = self.np.abs(d.ctrl[self.all_arm_act] - d.qpos[self.all_arm_qadr])
            if float(lag.max()) > (CONTACT_LAG_RAD if self.contact_ok else LAG_RAD):
                idx = int(lag.argmax())
                side = "left" if idx < 7 else "right"
                goal.update(
                    status="aborted",
                    message=f"blocked: {side} joint {(idx % 7) + 1} lags",
                    protective=True,
                )
                return

        if self.command == "move_ee" and self.stop_on_contact_n is not None:
            contact_n = self.hand_contact_force(self.active_arm)
            if contact_n >= self.stop_on_contact_n:
                self._contact_peak_n = contact_n
                self._track_contact_arm = self.active_arm
                try:
                    confirmed = self.hold(goal)
                finally:
                    self._track_contact_arm = None
                if not confirmed:
                    raise RuntimeError("hold not confirmed")
                if getattr(self, "on_hold", None) is not None:
                    self.on_hold()
                hit = self.collision()
                if hit:
                    goal.update(status="aborted", message=f"collision reflex: {hit}", protective=True)
                else:
                    goal["result"] = {
                        "stopped_on_contact": True,
                        "contact_n": self._contact_peak_n,
                    }
                    goal["status"] = "succeeded"
                return

        if elapsed < self.duration:
            return
        if self.force_control and self.command == "move_ee":
            self._contact_peak_n = max(
                self._contact_peak_n, self.hand_contact_force(self.active_arm)
            )
        if self.still(SETTLED):
            done = self._reached()
            if self.command == "grip":
                done |= self.grip_closing and goal["result"]["holding"]
            if done:
                if self.command == "move_ee":
                    self.arms[self.active_arm]["orient"] = self.goal_rot
                    if self.force_control:
                        goal["result"] = {
                            "stopped_on_contact": False,
                            "contact_n": self._contact_peak_n,
                        }
                elif self.command == "move_j":
                    for side in (ARMS if self.active_arm == "both" else (self.active_arm,)):
                        self.arms[side]["orient"] = self.tool(side)
                goal["status"] = "succeeded"
                return
        if elapsed > self.duration + 0.5:
            goal.update(status="aborted", message="blocked or failed to settle", protective=True)

    def hold(self, goal):
        """Single confirmed stop path shared by cancel, deadman, EOF and faults.

        Decelerates every arm joint from measured speed at datasheet acceleration
        limits, latches all arm and active gripper servos, and requires 20 ms
        (10 consecutive steps) with every robot joint AND both TCPs below STILL.
        Returns True only when confirmed; otherwise the driver latches fatal.
        """
        d = self.data
        np = self.np
        if goal is not None and self.command == "grip" and self.active_arm in ARMS:
            arm = self.arms[self.active_arm]
            d.ctrl[arm["gact"]] = float(d.qpos[arm["fqadr"]].mean())
        q0 = d.qpos[self.all_arm_qadr].copy()
        v0 = d.qvel[self.all_arm_dadr].copy()
        ctrl_lo, ctrl_hi = self.model.actuator_ctrlrange[self.all_arm_act].T
        brake = max(float((np.abs(v0) / self.all_arm_qdd_stop).max()), self.dt)
        quiet = 0
        latched = False
        freezing = False
        start = time.monotonic()
        for i in range(int(HOLD_S / self.dt)):
            time.sleep(max(0.0, start + (i + 1) * self.dt - time.monotonic()))
            t = (i + 1) * self.dt
            ctrl_changed = False
            if t <= brake:
                d.ctrl[self.all_arm_act] = (
                    q0
                    + v0 * (t - t * t / (2.0 * brake))
                    + self.all_arm_lead * v0 * (1.0 - t / brake)
                )
                ctrl_changed = True
            elif not latched:
                # Damp post-brake rebound and tracking lag until velocity drops near rest
                # (bounded so an uncompensated grasped payload cannot creep under pure damping).
                d.ctrl[self.all_arm_act] = d.qpos[self.all_arm_qadr]
                ctrl_changed = True
                latched = (
                    float(np.abs(d.qvel[self.all_arm_dadr]).max()) < HOLD_DAMP_VEL
                    or t >= brake + HOLD_DAMP_MAX_S
                )
            elif not freezing:
                # Under sustained unilateral contact, a latched setpoint left inside the
                # contact surface drives quasi-static creep through regularized friction.
                # Passively bleed spring preload wherever it does positive work ((u - q) * v > 0),
                # and integrate low-speed external-load drift toward u* = q* - tau_ext / kp.
                # Setpoints stay strictly frozen for all 10 steps of the still confirmation window.
                q = d.qpos[self.all_arm_qadr]
                v = d.qvel[self.all_arm_dadr]
                u = d.ctrl[self.all_arm_act].copy()
                err = u - q
                pushing = err * v > 0.0
                if pushing.any():
                    bleed = np.minimum(
                        np.abs(err[pushing]), HOLD_BLEED_GAIN * np.abs(v[pushing]) * self.dt
                    )
                    u[pushing] -= np.sign(err[pushing]) * bleed
                creeping = (~pushing) & (np.abs(v) < HOLD_CREEP_VEL)
                if creeping.any():
                    u[creeping] -= HOLD_CREEP_GAIN * v[creeping] * self.dt
                d.ctrl[self.all_arm_act] = np.clip(u, ctrl_lo, ctrl_hi)
                ctrl_changed = True
            self.advance(braking=True)
            if latched and self.still():
                freezing = True
                quiet = 0 if ctrl_changed else quiet + 1
            else:
                freezing = False
                quiet = 0
            if quiet >= 10:
                if not self.log:
                    self.mj.mj_forward(self.model, d)
                for side in ARMS:
                    self.arms[side]["orient"] = self.tool(side)
                if goal is not None:
                    self.feedback(goal)
                return True
        return False

    # ------------------------------------------------------------------ observations

    def camera(self):
        from PIL import Image

        buf = io.BytesIO()
        Image.fromarray(self.renderer.render()).save(buf, format="JPEG", quality=90)
        return {"image_base64": base64.b64encode(buf.getvalue()).decode("ascii")}

    def measure_grip(self, side):
        arm = self.arms[side]
        fmap = arm["finger_geoms"]
        targets = {**self.graspable, **self.handles}
        forces = {name: [0.0, 0.0] for name in targets.values()}
        for a, b, force in self.contacts():
            if a in fmap:
                a, b = b, a
            if a in targets and b in fmap:
                forces[targets[a]][fmap[b]] += force
        gap = float(self.data.qpos[arm["fqadr"]].sum())
        result = base.pinch(gap, forces)
        result["open"] = result["width_m"] > 0.078
        return result

    def tcp(self, side):
        site = self.arms[side]["site"]
        quat = self.np.zeros(4)
        self.mj.mju_mat2Quat(quat, self.data.site_xmat[site])
        return {
            "pos": self.data.site_xpos[site].tolist(),
            "quat_xyzw": quat[[1, 2, 3, 0]].tolist(),
        }

    def arm_state(self, side):
        d = self.data
        arm = self.arms[side]
        q = d.qpos[arm["qadr"] + arm["fqadr"]].tolist()
        qd = d.qvel[arm["dadr"] + arm["fdadr"]].tolist()
        return {
            "tcp": self.tcp(side),
            "q": q,
            "qd": qd,
            "gripper": self.measure_grip(side),
        }

    def _state(self):
        d = self.data
        fixtures = []
        for f in self.scene["fixtures"]:
            if "_q" in f:
                fixtures.append(base.fixture_state(d, f))
                continue
            handle_geom = f.get("handle_geom", f["id"])
            fixtures.append(
                {
                    "id": f["id"],
                    "kind": f["kind"],
                    "axis": f["axis"],
                    "range": f["range"],
                    "q": float(d.joint(f["id"]).qpos[0]),
                    "handle_pos": d.geom(handle_geom).xpos.tolist(),
                    # A hinged drawer body's origin is its hinge axis point.
                    **({"pivot": d.body(f["id"]).xpos.tolist()} if f["kind"] == "hinge_drawer" else {}),
                }
            )
        return {
            "time_s": d.time,
            "scene": self.scene["name"],
            "left": self.arm_state("left"),
            "right": self.arm_state("right"),
            "q": d.qpos[self.robot_qadr].tolist(),
            "qd": self.joint_speeds(),
            "objects": [
                {
                    **{k: obj[k] for k in ("id", "shape", "color", "size_m", "fragile")},
                    **base.pose(d.body(obj["id"])),
                }
                for obj in self.scene["objects"]
            ],
            "zones": [
                {k: zone[k] for k in ("id", "kind", "lo", "hi")} for zone in self.scene["zones"]
            ],
            "fixtures": fixtures,
        }


class Driver:
    """Stdio JSONL v1 driver with shared confirmed stop, deadman, and recover."""

    cameras = G1Robot.cameras
    parse = staticmethod(parse)

    def __init__(self, robot, deadman_ms=HELLO["deadman_ms"]):
        self.arm = robot
        self.deadman_s = deadman_ms / 1000.0
        self.goals = {}
        self.active = None
        # fault is None or ("recoverable" | "fatal", reason)
        self.fault = None
        self.last_rx = time.monotonic()
        self.lock = threading.Lock()

    def _fault_reply(self, prefix=""):
        kind, reason = self.fault
        return {"error": prefix + reason, "fault": kind}

    def _public_goal(self, goal):
        return {k: v for k, v in goal.items() if k != "protective"}

    def stop(self, status, reason, fault_kind=None):
        """Shared confirmed stop path for cancel, protective stop, deadman, EOF and faults."""
        goal = self.active
        confirmed = False
        try:
            confirmed = bool(self.arm.hold(self.active))
        except Exception as exc:
            self.fault = ("fatal", f"hold failed: {exc}")
        # Heartbeats queued behind the lock during our own hold are not host silence.
        self.last_rx = time.monotonic()
        if not confirmed and (self.fault is None or self.fault[0] != "fatal"):
            self.fault = ("fatal", "hold not confirmed")
        elif fault_kind is not None and (self.fault is None or self.fault[0] != "fatal"):
            self.fault = (fault_kind, reason)

        if self.fault and self.fault[0] == "fatal":
            status, reason = "aborted", self.fault[1]
        if goal is not None:
            goal.update(status=status, message=reason, confirmed=confirmed)
            self.active = None
        return confirmed

    def trip(self, reason, kind="fatal"):
        if self.fault is None or (kind == "fatal" and self.fault[0] != "fatal"):
            self.fault = (kind, reason)
            self.stop("aborted", reason, fault_kind=kind)

    def watchdog(self, now):
        if now - self.last_rx >= self.deadman_s:
            self.trip("deadman timeout", kind="fatal")

    def run(self):
        tick = time.monotonic()
        while True:
            with self.lock:
                now = time.monotonic()
                self.watchdog(now)
                if self.fault and self.fault[0] == "fatal":
                    return
                if not self.fault:
                    try:
                        self.arm.step(self.active)
                    except Exception as exc:
                        self.trip(f"physics failed: {exc}", kind="fatal")
                        return
                    if self.active and self.active["status"] == "aborted":
                        protective = bool(self.active.get("protective"))
                        self.stop(
                            "aborted",
                            self.active["message"],
                            fault_kind="recoverable" if protective else None,
                        )
                    elif self.active and self.active["status"] == "succeeded":
                        self.active = None
            tick = max(tick + self.arm.dt, time.monotonic())
            time.sleep(max(0.0, tick - time.monotonic()))

    def recover(self):
        if self.fault is None:
            return {"ok": True}
        if self.fault[0] == "fatal":
            return self._fault_reply("cannot recover: ")
        if not self.stop("aborted", self.fault[1]):
            return self._fault_reply("recover failed: ")
        self.fault = None
        return {"ok": True}

    def handle(self, req):
        with self.lock:
            now = time.monotonic()
            self.watchdog(now)
            op = req.get("op")
            if op == "goal":
                response = self.dispatch(op, req)
                if "error" not in response:
                    self.last_rx = time.monotonic()
                return response
            if op == "recover":
                response = self.recover()
                if "error" not in response:
                    self.last_rx = time.monotonic()
                return response
            if self.fault:
                # A heartbeat still proves the host alive, so a fault a person may clear
                # does not turn fatal under the deadman.
                if self.fault[0] == "recoverable":
                    self.last_rx = now
                return self._fault_reply()
            what = req.get("what")
            if op != "observe" or what not in ("image", "depth"):
                response = self.dispatch(op, req)
                if "error" not in response:
                    self.last_rx = time.monotonic()
                return response
            camera = req.get("args")
            if camera not in [{"camera": c} for c in self.cameras]:
                return {"error": f"{what} requires camera {' or '.join(self.cameras)}"}
            self.last_rx = now
            render = base.camera_snapshot(self.arm, camera["camera"], what)
        return {"data": render()}

    def dispatch(self, op, req):
        if op == "alive":
            return {"ok": True}
        if op == "start":
            if self.active:
                return {"error": "arms or grippers busy"}
            command = req.get("command")
            try:
                self.arm.start(command, self.parse(command, req.get("args")))
            except (ValueError, OverflowError) as exc:
                return {"error": str(exc)}
            gid = str(len(self.goals) + 1)
            self.goals[gid] = self.active = {"status": "executing"}
            return {"goal_id": gid}
        if op in ("goal", "cancel"):
            gid = req.get("goal_id")
            if not isinstance(gid, str) or gid not in self.goals:
                return {"error": "unknown goal"}
            goal = self.goals[gid]
            if op == "cancel" and goal is self.active:
                self.stop("canceled", "holding")
                if self.fault and self.fault[0] == "fatal":
                    return self._fault_reply()
            return self._public_goal(goal)
        if op == "observe" and req.get("what") == "camera_info":
            return base.camera_info(self.arm, self.cameras, req.get("args"))
        if op == "observe" and req.get("what") == "state" and req.get("args") == {}:
            return {"data": self.arm.state()}
        return {"error": "unsupported request"}


def serve(scene, log, deadman_ms=HELLO["deadman_ms"], *, perturb="nominal", seed=0):
    if sys.platform.startswith("linux") and "MUJOCO_GL" not in os.environ:
        os.environ["MUJOCO_GL"] = "osmesa" if ctypes.util.find_library("OSMesa") else "egl"
    import mujoco

    hello = dict(HELLO, deadman_ms=deadman_ms)
    robot = G1Robot(mujoco, scene, log, perturb=perturb, seed=seed)
    with mujoco.Renderer(robot.model, height=480, width=640) as robot.renderer:
        robot.renderer.update_scene(robot.data, camera="desk")
        robot.camera()  # Initialize GL before the first heartbeat deadline.
        driver = Driver(robot, deadman_ms=deadman_ms)
        worker = threading.Thread(target=driver.run, daemon=True)
        worker.start()
        try:
            print(json.dumps(robot.hello(hello)), flush=True)
            for line in sys.stdin.buffer:
                print(json.dumps(base.reply(driver, line), allow_nan=False), flush=True)
        finally:
            with driver.lock:
                driver.trip("EOF", kind="fatal")
            worker.join()


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument(
        "--scene",
        default="default",
        help=f"built-in G1 bimanual scene ({', '.join(g1_scene.SCENES)}) or universal:<task_id>",
    )
    parser.add_argument(
        "--deadman-ms",
        type=int,
        default=HELLO["deadman_ms"],
        help="deadman timeout in milliseconds (100..10000)",
    )
    parser.add_argument("--physics-log", help="private per-step JSONL file")
    args = base.parse_args(parser)
    if not 100 <= args.deadman_ms <= 10000:
        parser.error("--deadman-ms must be in 100..10000")
    try:
        scene = universal.load(args.scene, "g1", g1_scene.load_scene, options=args)
        stream = (
            nullcontext()
            if args.physics_log is None
            else open(args.physics_log, "x", buffering=1, encoding="utf-8")
        )
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    with stream as log:
        try:
            serve(scene, log, deadman_ms=args.deadman_ms, perturb=args.perturb, seed=args.seed)
        except FileNotFoundError as exc:
            sys.exit(str(exc))


if __name__ == "__main__":
    main()
