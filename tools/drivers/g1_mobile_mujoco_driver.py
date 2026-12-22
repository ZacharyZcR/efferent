#!/usr/bin/env python3
"""Mobile G1 room driver. MuJoCo simulation only, never tested on or run on physical hardware."""

import argparse
import copy
import json
import math
import os
import sys
import threading
from contextlib import nullcontext

if __package__:
    from . import g1_mujoco_driver as g1, perturb, room_scenes as room
else:
    import g1_mujoco_driver as g1
    import perturb
    import room_scenes as room

WORKSPACE = dict(
    x=[0.16, 0.46], y=[-0.31, 0.31], z=[0.67, 1.10], arms=2, left_y=[-0.08, 0.31], right_y=[-0.31, 0.08]
)
HELLO = dict(
    g1.HELLO,
    driver="mujoco-g1-mobile",
    capabilities={
        "simulated": True,
        "recover": True,
        "workspace": WORKSPACE,
        "drawer": True,
        "impact": False,
        "force_control": True,
        "observations": ["state", "image", "depth", "camera_info"],
        "commands": [
            dict(name=name, resumable=name != "drive", result_key=key)
            for name, key in (
                ("move_ee", "move_ee"),
                ("move_j", None),
                ("grip", "gripper"),
                ("drive", "base"),
                ("set_torso", "torso"),
                ("look_head", "head"),
            )
        ],
        "probe": dict(
            start=dict(command="drive", args=dict(forward_m=-0.15, turn_rad=0.0)),
            conflict=dict(command="grip", args=dict(arm="left", action="close")),
            hold_pos="/left/tcp/pos",
        ),
    },
)
# Leave tracking margin below the protocol speed ceilings.
LINEAR_SPEED = 0.097
TURN_SPEED = 0.29
LIFT_SPEED = 0.048
LIMITS = {
    "set_torso": {"height_m": (0.0, room.STROKE)},
    "drive": {"forward_m": (-0.5, 0.5), "turn_rad": (-math.pi / 2 - 1e-9, math.pi / 2 + 1e-9)},
    "look_head": {"yaw_rad": (-1.0, 1.0), "pitch_rad": (-0.8, 0.35)},
}


def parse(command, args):
    if not isinstance(args, dict) or not isinstance(command, str):
        raise ValueError("expected command and args")
    if command in LIMITS:
        bounds = LIMITS[command]
        if args.keys() != bounds.keys():
            raise ValueError(f"expected {', '.join(bounds)}")
        for key, (lo, hi) in bounds.items():
            if type(args[key]) not in (int, float) or not lo <= args[key] <= hi:
                raise ValueError(f"invalid {key}")
        return tuple(float(args[k]) for k in bounds)
    if command == "grip":
        return g1.parse_grip(args, force_control=True)
    if command != "move_ee":
        return g1.parse(command, args)
    if (
        args.keys() - {"arm", "pos", "quat_xyzw", "stop_on_contact_n"}
        or args.get("arm") not in g1.ARMS
        or not g1.base.vector(args.get("pos"), 3)
    ):
        raise ValueError("expected arm, world pos, optional quat_xyzw and stop_on_contact_n")
    quat = None
    if "quat_xyzw" in args:
        q = args["quat_xyzw"]
        if not g1.base.vector(q, 4) or abs(math.hypot(*q) - 1) > 1e-5:
            raise ValueError("expected unit quat_xyzw")
        quat = [q[3], *q[:3]]
    return args["arm"], args["pos"], quat, g1.parse_stop_on_contact(args)


class MobileRobot(g1.G1Robot):
    cameras = ("head", "left_wrist", "right_wrist")
    arm_mass_bodies = g1.g1_scene.LEFT_ARM_BODIES + g1.g1_scene.RIGHT_ARM_BODIES
    force_control = True
    on_hold = None
    brake_hit = None
    home = None
    lift = None
    looking = False
    gravity_feedforward = True
    shatter_glass = False
    shattered = ()
    glass_rules = ()

    def load_model(self, mj):
        self.home = self.scene.get("start", room.STATIONS["center"])
        return room.load(mj, self.scene, shatter_glass=self.shatter_glass), dict(
            left=[0.32, 0.18, 1.025], right=[0.32, -0.18, 1.025]
        )

    def solve(self, side, q, pos, rot, **kwargs):
        # G1 initializes IK in a unit frame. Rotate both targets into the spawn frame.
        if self.home is not None:
            x, y, yaw = self.home
            c, s = math.cos(yaw), math.sin(yaw)
            turn = self.np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
            pos = turn @ pos + [x, y, 0]
            rot = turn @ rot
        return super().solve(side, q, pos, rot, **kwargs)

    def __init__(self, mj, scene, physics_log=None, *, perturb="nominal", seed=0, shatter_glass=False):
        self.shatter_glass = bool(shatter_glass)
        self.shattered = set()
        self._glass_held = set()
        super().__init__(mj, scene, perturb=perturb, seed=seed)
        self.fault_once = scene["fault_once"]
        self.log = (
            PhysicsLog(self, physics_log, perturb, seed, kinematic_base=False) if physics_log else None
        )
        self.glass_rules = (
            {
                o["id"]: room.RoomGlassRule(o["id"])
                for o in self.scene["objects"]
                if o.get("fragile")
            }
            if self.shatter_glass
            else {}
        )
        self.shard_specs = {}
        for o in self.scene["objects"]:
            key = o["id"]
            if key not in self.glass_rules:
                continue
            shards = []
            for i in range(room.SHARD_COUNT):
                sname = f"shard_{key}_{i}"
                body = self.model.body(sname)
                qadr = int(self.model.jnt_qposadr[body.jntadr[0]])
                dadr = int(body.dofadr[0])
                gid = int(self.model.geom(sname).id)
                shards.append((qadr, dadr, gid))
            self.shard_specs[key] = (o["size_m"], shards)

    def configure(self, profile, seed, hello):
        self.home = None
        m = self.model
        self.chassis = self.data.body("chassis")
        self.twist = self.data.joint("base").qvel
        self.lift = self.data.joint("lift")
        self.head_q = [int(m.joint(n).qposadr[0]) for n in room.HEAD_JOINT_NAMES]
        self.head_v = [int(m.joint(n).dofadr[0]) for n in room.HEAD_JOINT_NAMES]
        self.head_act = [m.actuator(n).id for n in room.HEAD_JOINT_NAMES]
        self.head_lead = self.np.array(
            [-m.actuator_biasprm[a, 2] / m.actuator_gainprm[a, 0] for a in self.head_act]
        )
        names = ("left_wheel", "right_wheel", "lift")
        self.wheels = [m.actuator(n).id for n in names[:2]]
        self.wheel_q = [int(m.joint(n).qposadr[0]) for n in names[:2]]
        self.wheel_v = [int(m.joint(n).dofadr[0]) for n in names[:2]]
        self.wheel_brake_gain = room.WHEEL_BRAKE_STIFFNESS_NM_RAD / m.actuator_gainprm[self.wheels, 0]
        self.wheel_brake_q = None
        self.supports = {m.geom(n).id for n in (*names[:2], "left_caster", "right_caster")}
        self.floor = m.geom("floor").id
        self.floor_geoms = {m.geom(n).id for n in room.TRAVERSABLE_FLOOR_GEOMS}
        self.robot_qadr.extend([int(m.joint(n).qposadr[0]) for n in names] + self.head_q)
        self.robot_dadr.extend([int(m.joint(n).dofadr[0]) for n in names] + self.head_v)
        self.lift_ctrl = m.actuator("lift").id
        self.servo = self.lower_act + self.all_arm_act + [self.lift_ctrl] + self.head_act
        self.dofs = (
            self.lower_dadr
            + self.all_arm_dadr
            + [int(m.joint("lift").dofadr[0])]
            + self.head_v
        )
        self.kp = m.actuator_gainprm[self.servo, 0]
        self.data.ctrl[self.head_act] = 0.0
        self.data.joint("desk_drawer").qpos[0] = self.scene["drawer_q"]
        self.mj.mj_forward(self.model, self.data)
        self.update_pose()
        for side in g1.ARMS:
            self.arms[side]["orient"] = self.tool(side)
        self.robot_geoms = set(
            self.np.flatnonzero(self.model.body_rootid[self.model.geom_bodyid] == self.chassis.id)
        )
        self.base_collision = self.static_collision = False
        self.driving = self.lifting = self.looking = False
        self.wheel_brake_q = self.data.qpos[self.wheel_q].copy()
        self.carried = set()
        # Snapshot the unperturbed nominal dynamics model before perturb.Effects alters link masses.
        self.nominal_model = copy.copy(m)
        self.nominal_data = self.mj.MjData(self.nominal_model)
        self._nom_tau = self.np.zeros(self.nominal_model.nv)
        # perturb.shift operates in world coordinates, independently of arm reach.
        super().configure(profile, seed, {"capabilities": {"workspace": {"x": [-2, 2], "y": [-2, 2]}}})

    def nominal_gravity_bias(self):
        """Compute gravity torque vector g(q) using the unperturbed nominal robot model."""
        if not self.gravity_feedforward:
            return self.np.zeros(self.nominal_model.nv)
        nd = self.nominal_data
        nd.qpos[:] = self.data.qpos[:]
        nd.qvel[:] = 0.0
        self.mj.mj_kinematics(self.nominal_model, nd)
        self.mj.mj_comPos(self.nominal_model, nd)
        self.mj.mj_rne(self.nominal_model, nd, 0, self._nom_tau)
        return self._nom_tau

    def hello(self, message):
        return perturb.hello(message, self)

    def update_pose(self):
        m = self.chassis.xmat
        self.pose = self.np.array([*self.chassis.xpos[:2], math.atan2(m[3], m[0])])
        if self.effects and self.effects.odom:
            self.effects.odom.update(self.pose)

    def odom(self):
        odom = self.effects.odom if self.effects else None
        x, y, yaw = odom.est_pose if odom is not None else self.pose.tolist()
        true_yaw = float(self.pose[2])
        vx, vy = self.twist[:2]
        return dict(
            x=x,
            y=y,
            yaw=yaw,
            lin=vx * math.cos(true_yaw) + vy * math.sin(true_yaw),
            ang=self.twist[5],
        )

    def reported_camera_extrinsics(self, camera):
        extr = super().reported_camera_extrinsics(camera)
        pos, rot = extr["pos"], extr["rot_world_from_cam"]
        if self.effects:
            if self.effects.odom:
                pos = self.effects.odom.to_est_pos(pos)
                rot = self.effects.odom.to_est_rot(rot)
            if self.effects.handeye:
                pos, rot = self.effects.handeye.apply(camera, pos, rot)
        return dict(pos=pos, rot_world_from_cam=rot)

    def _public_arm_state(self, side):
        state = self.arm_state(side)
        odom = self.effects.odom if self.effects else None
        if odom is not None:
            tcp = state["tcp"]
            state["tcp"] = {
                "pos": odom.to_est_pos(tcp["pos"]),
                "quat_xyzw": odom.to_est_quat_xyzw(tcp["quat_xyzw"]),
            }
        return state

    def torso(self):
        h = room.STROKE + float(self.lift.qpos[0])
        return dict(height_m=max(0.0, min(room.STROKE, h)), min_m=0.0, max_m=room.STROKE)

    def head(self):
        yaw, pitch = self.data.qpos[self.head_q].tolist()
        return dict(yaw_rad=yaw, pitch_rad=pitch)

    def fixture(self):
        d = self.data
        origin = d.body("desk_drawer").xpos.tolist()
        return dict(
            id="desk_drawer",
            kind="drawer",
            axis="x",
            q=float(d.joint("desk_drawer").qpos[0]),
            open_q=room.DRAWER_OPEN_Q,
            closed_q=room.DRAWER_CLOSED_Q,
            handle_pos=d.geom("pull").xpos.tolist(),
            lo=[o + delta for o, delta in zip(origin, room.DRAWER_INTERIOR_LOCAL_LO)],
            hi=[o + delta for o, delta in zip(origin, room.DRAWER_INTERIOR_LOCAL_HI)],
        )

    def _state(self):
        odom = self.effects.odom if self.effects else None
        return dict(
            scene=self.scene["name"],
            time_s=self.data.time,
            base=self.odom(),
            head=self.head(),
            torso=self.torso(),
            furniture=room.OBSTACLES,
            left=self._public_arm_state("left"),
            right=self._public_arm_state("right"),
            q=self.data.qpos[self.robot_qadr].tolist(),
            qd=self.joint_speeds(),
            stations=room.STATIONS,
            zones=room.ZONES,
            fixtures=[self.fixture()],
            objects=[
                {
                    **{k: o[k] for k in ("id", "category", "color", "fragile", "size_m")},
                    "pos": (
                        odom.to_est_pos(self.data.body(o["id"]).xpos.tolist())
                        if odom is not None
                        else self.data.body(o["id"]).xpos.tolist()
                    ),
                    **({"shattered": True} if o["id"] in self.shattered else {}),
                }
                for o in self.scene["objects"]
            ],
        )

    def body_pos(self, pos):
        x, y, yaw = self.pose[:3].tolist()
        dx, dy = pos[0] - x, pos[1] - y
        c, s = math.cos(yaw), math.sin(yaw)
        offset = float(self.lift.qpos[0]) if self.lift is not None else 0.0
        return (c * dx + s * dy, -s * dx + c * dy, pos[2] - offset)

    def check_box(self, side, pos):
        for key, v in zip(("x", side + "_y", "z"), self.body_pos(pos)):
            lo, hi = WORKSPACE[key]
            if not lo - 1e-5 <= v <= hi + 1e-5:
                raise ValueError(f"{side} TCP outside body safety box on {key}")

    def _check_clear(self, command, sides):
        super()._check_clear(command, sides)
        for side in sides:
            self.check_box(side, self.scratch.site_xpos[self.arms[side]["site"]])

    def start(self, command, values):
        if command == "move_ee":
            side, pos, quat = values[:3]
            stop_n = values[3] if len(values) > 3 else None
            odom = self.effects.odom if self.effects else None
            if odom is not None:
                pos = odom.to_true_pos(pos)
                if quat is not None:
                    quat = odom.to_true_quat_wxyz(quat)
            values = (side, pos, quat, stop_n)
            self.check_box(side, pos)
        if command not in LIMITS:
            super().start(command, values)
        else:
            self.stop_on_contact_n = None
            self.grip_width_m = None
            self.grip_max_force_n = None
            self._contact_peak_n = 0.0
            self._track_contact_arm = None
            self.command = command
            self.started = self.data.time
            self.active_arm = None
            self.brake_hit = None
            self.driving = command == "drive"
            self.lifting = command == "set_torso"
            self.looking = command == "look_head"
            if self.driving:
                self.wheel_brake_q = None
                forward, turn = values
                self.heading = self.pose[2] + turn
                self.axis = self.np.array([math.cos(self.heading), math.sin(self.heading)])
                self.target = self.pose[:2] + self.axis * forward
                self.turn_s = abs(turn) / TURN_SPEED + (0.8 if turn else 0)
                self.duration = self.turn_s + abs(forward) / LINEAR_SPEED + (0.8 if forward else 0)
            elif self.lifting:
                self.origin = float(self.lift.qpos[0])
                self.target = values[0] - room.STROKE
                self.duration = abs(self.target - self.origin) / LIFT_SPEED
            else:
                self.origin = self.data.qpos[self.head_q].copy()
                self.target = self.np.array(values, dtype=float)
                self.delta = self.target - self.origin
                max_delta = float(self.np.abs(self.delta).max())
                self.duration = max(g1.PEAK_VEL * max_delta / room.HEAD_QD_MAX, 0.05)
        self.carried = {self.measure_grip(a)["holding_id"] for a in g1.ARMS} - {None}
        self.inject = self.fault_once and (
            (self.driving and self.duration > 0)
            or (command in ("move_ee", "move_j") and bool(self.carried))
        )

    def _motion(self, t):
        if self.driving:
            x, y, yaw = self.pose
            err = math.remainder(self.heading - yaw, math.tau)
            turn = max(-TURN_SPEED, min(TURN_SPEED, 20 * err))
            remaining = (self.target - [x, y]) @ self.axis
            v = max(-LINEAR_SPEED, min(LINEAR_SPEED, 16 * remaining)) if t >= self.turn_s else 0.0
            diff = turn * room.HALF_TRACK
            self.data.ctrl[self.wheels] = [(v - diff) / room.RADIUS, (v + diff) / room.RADIUS]
        elif self.lifting:
            delta = self.target - self.origin
            self.data.ctrl[self.lift_ctrl] = self.origin + math.copysign(
                min(abs(delta), t * LIFT_SPEED), delta
            )
        else:
            u = min(1.0, t / self.duration)
            s = g1.minjerk(u)
            ds_dt = (30.0 * u * u * (1.0 - u) * (1.0 - u)) / self.duration if t < self.duration else 0.0
            pos = self.origin + self.delta * s
            vel = self.delta * ds_dt
            self.data.ctrl[self.head_act] = pos + self.head_lead * vel

    def integrate(self, braking):
        d = self.data
        if braking and self.wheel_brake_q is None:
            if float(self.np.abs(d.qvel[self.wheel_v]).max()) < room.WHEEL_BRAKE_ENGAGE_SPEED_RAD_S:
                self.wheel_brake_q = d.qpos[self.wheel_q].copy()
        if self.wheel_brake_q is not None:
            # Force-limited parking brake derived from shared K / kv, capped by wheel +/-5 N m.
            d.ctrl[self.wheels] = self.wheel_brake_gain * (
                self.wheel_brake_q - d.qpos[self.wheel_q]
            )
        # Apply nominal-model gravity feedforward only at the joint servos. Actual
        # link masses (including non-nominal modeling errors) and payloads remain
        # under real 9.81 m/s^2 gravity and are carried by the floor.
        command = d.ctrl[self.servo].copy()
        d.ctrl[self.servo] = command + self.nominal_gravity_bias()[self.dofs] / self.kp
        super().integrate(braking)
        # Evaluate mj_forward with the active gravity-compensated ctrl so contact
        # and actuator forces reflect the actual step forces, then restore ctrl.
        d.ctrl[self.servo] = command + self.nominal_gravity_bias()[self.dofs] / self.kp
        self.mj.mj_forward(self.model, d)
        d.ctrl[self.servo] = command

    def shatter(self, key):
        """Hide intact fragile visual and release deterministic visual-proxy shards."""
        m, d, np = self.model, self.data, self.np
        body = m.body(key)
        bid = int(body.id)
        dadr = int(body.dofadr[0])
        p = d.body(key).xpos.copy()
        rot = d.body(key).xmat.reshape(3, 3).copy()
        v_lin = d.qvel[dadr : dadr + 3].copy()
        v_ang = d.qvel[dadr + 3 : dadr + 6].copy()
        self.shattered.add(key)
        start = int(m.body_geomadr[bid])
        for gid in range(start, start + int(m.body_geomnum[bid])):
            m.geom_rgba[gid, 3] = 0.0

        size_m, shards = self.shard_specs[key]
        radius = size_m[0] / 2.0
        q_out = np.zeros(4)
        for i, (sqadr, sdadr, sgid) in enumerate(shards):
            theta = math.tau * i / len(shards)
            c, s = math.cos(theta), math.sin(theta)
            local = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
            delta = rot @ (local @ np.array([radius * 0.90, 0.0, 0.0]))
            axes = rot @ local
            shard_pos = p + delta
            min_z = room.floor_z(float(shard_pos[0]), float(shard_pos[1])) + 0.012
            if shard_pos[2] < min_z:
                shard_pos[2] = min_z
            self.mj.mju_mat2Quat(q_out, axes.flatten())
            d.qpos[sqadr : sqadr + 3] = shard_pos
            d.qpos[sqadr + 3 : sqadr + 7] = q_out
            linear = v_lin + np.cross(v_ang, delta)
            linear = linear + axes @ np.array([0.38 + 0.11 * (i % 3), 0.0, 0.32 + 0.14 * (i % 2)])
            spin = v_ang + axes @ np.array([4.0 * (-1) ** i, 7.0 + i, 6.0 * (-1) ** i])
            d.qvel[sdadr : sdadr + 3] = linear
            d.qvel[sdadr + 3 : sdadr + 6] = spin
            m.geom_rgba[sgid, 3] = room.SHARD_RGBA[3]
        self.mj.mj_forward(m, d)

    def _check_glass_shatter(self, sample):
        objects, left, right, high = sample
        for key, rule in self.glass_rules.items():
            if key in objects and rule.update(
                objects[key], held=(left == key or right == key), high_release=high
            ):
                self.shatter(key)

    def still(self, tol=g1.STILL):
        return (
            math.hypot(*self.twist[:3]) < tol
            and math.hypot(*self.twist[3:]) < tol
            and super().still(tol)
        )

    def collision(self):
        for c in self.data.contact:
            a, b = c.geom
            if b in self.robot_geoms:
                a, b = b, a
            if b in self.robot_geoms or (a in self.supports and b in self.floor_geoms):
                continue
            if a not in self.robot_geoms:
                # During transit a carried item is part of the swept volume.
                if not (self.driving or self.lifting):
                    continue
                if self.graspable.get(b) in self.carried:
                    a, b = b, a
                if self.graspable.get(a) not in self.carried:
                    continue
            hand = a in self.finger_geoms or a in self.palm_geoms
            if hand and (b in self.handles or b in self.graspable):
                if not (self.driving or self.lifting) or self.graspable.get(b) in self.carried:
                    continue
            self.base_collision = self.driving or a not in self.bimanual_geoms
            self.static_collision = b not in self.graspable
            return "contact with obstacle"
        return super().collision()

    def advance(self, braking=False):
        self.integrate(braking)
        self.update_pose()
        if self._track_contact_arm is not None:
            self._contact_peak_n = max(
                self._contact_peak_n, self.hand_contact_force(self._track_contact_arm)
            )
        self.base_collision = self.static_collision = False
        stopping = braking and (self.driving or self.lifting)
        if self.log or stopping:
            hit = self.collision()
            if stopping and hit:
                self.brake_hit = hit
                if self.lifting:
                    self.data.ctrl[self.lift_ctrl] = self.lift.qpos[0]
        sample = self.log.write() if self.log else None
        if self.glass_rules:
            if sample is None:
                sample = sample_room_frame(self, self._glass_held)
            self._check_glass_shatter(sample)
        if self.chassis.xmat[8] < math.cos(math.radians(5)):
            raise RuntimeError("chassis tilt exceeds 5 degrees")
        if self.effects:
            self.effects.sample(self)

    def feedback(self, goal):
        if self.command in LIMITS:
            goal["result"] = {"drive": self.odom, "look_head": self.head, "set_torso": self.torso}[
                self.command
            ]()
        else:
            super().feedback(goal)

    def step(self, goal):
        if goal is None or self.command not in LIMITS:
            super().step(goal)
        else:
            elapsed = self.track(self._motion)
            self.advance()
            self.feedback(goal)
            hit = self.collision()
            if hit:
                goal.update(status="aborted", message=f"collision reflex: {hit}", protective=True)
            elif elapsed >= self.duration and not self.inject:
                if not self.hold(None):
                    raise RuntimeError("hold not confirmed")
                if self.on_hold is not None:
                    self.on_hold()
                self.feedback(goal)
                if self.brake_hit:
                    goal.update(
                        status="aborted", message=f"collision reflex: {self.brake_hit}", protective=True
                    )
                elif self.command == "drive" and (
                    math.dist(self.pose[:2], self.target) > 0.02
                    or abs(math.remainder(self.pose[2] - self.heading, math.tau)) > 0.02
                ):
                    goal.update(status="aborted", message="drive outside tolerance", protective=True)
                elif self.command == "set_torso" and abs(self.target - self.lift.qpos[0]) > 0.001:
                    goal.update(status="aborted", message="lift outside tolerance", protective=True)
                elif self.command == "look_head" and max(
                    abs(float(t) - float(q))
                    for t, q in zip(self.target, self.data.qpos[self.head_q])
                ) > room.HEAD_TOL_RAD:
                    goal.update(
                        status="aborted", message="look_head outside tolerance", protective=True
                    )
                else:
                    goal["status"] = "succeeded"
        if goal is not None and self.inject:
            self.fault_once = self.inject = False
            goal.update(status="aborted", message="injected carry fault", protective=True)

    def hold(self, goal):
        self.data.ctrl[self.wheels] = 0
        if self.lifting:
            self.data.ctrl[self.lift_ctrl] = self.lift.qpos[0] if goal is not None else self.target
        if self.looking:
            self.data.ctrl[self.head_act] = (
                self.data.qpos[self.head_q] if goal is not None else self.target
            )
        confirmed = super().hold(goal)
        self.driving = self.lifting = self.looking = False
        return confirmed


def sample_room_frame(r, held_tracker):
    """Sample per-object truth and high-release flag matching PhysicsLog and rules.rs."""
    forces = {k: [0.0, 0.0] for k in r.parts}
    touching = set()
    for a, b, f in r.contacts():
        for obj, other in ((a, b), (b, a)):
            if obj not in r.graspable:
                continue
            name = r.graspable[obj]
            hand = other in r.finger_geoms or other in r.palm_geoms
            if hand:
                touching.add(name)
            index = 0 if hand else 1
            forces[name][index] = max(f, forces[name][index])
    left, right = [r.measure_grip(a)["holding_id"] for a in g1.ARMS]
    held_tracker.update({left, right} - {None, "desk_drawer"})
    objects = {}
    high = False
    for name, (hand, other) in forces.items():
        body = r.data.body(name)
        row = body.xmat[6:9]
        i = int(r.model.body(name).dofadr[0])
        objects[name] = dict(
            pos=body.xpos.tolist(),
            tilt_deg=math.degrees(math.acos(max(-1, min(1, row[2])))),
            speed=math.hypot(*r.data.qvel[i : i + 3]),
            hand_n=hand,
            other_n=other,
        )
        if name in held_tracker - touching:
            bottom = body.xpos[2] - room.clutter.extent(r.parts[name], row)
            high |= bool(bottom - support_z(r, body.xpos) > room.HIGH_RELEASE_CLEARANCE_M)
    held_tracker.intersection_update(touching)
    return objects, left, right, high


class PhysicsLog:
    def __init__(self, robot, stream, profile, seed, *, kinematic_base=True):
        self.r = robot
        self.stream = stream
        self.step = 0
        self.held = set()
        self.emit(
            dict(
                scene=robot.scene["name"],
                seed=seed,
                perturb=profile,
                mobile_base=True,
                kinematic_base=kinematic_base,
            )
        )

    def emit(self, row):
        self.stream.write(json.dumps(row, allow_nan=False, separators=(",", ":")) + "\n")

    def write(self):
        r = self.r
        self.step += 1
        objects, left, right, high = sample_room_frame(r, self.held)
        self.emit(
            dict(
                step=self.step,
                t=r.data.time,
                base=r.pose.tolist(),
                chassis=dict(pos=r.chassis.xpos.tolist(), quat_wxyz=r.chassis.xquat.tolist()),
                torso=r.torso(),
                left_tcp=r.tcp("left")["pos"],
                right_tcp=r.tcp("right")["pos"],
                left_holding=left,
                right_holding=right,
                fixtures={"desk_drawer": r.fixture()["q"]},
                objects=objects,
                base_collision=r.base_collision,
                static_collision=r.static_collision,
                high_release=high,
            )
        )
        return objects, left, right, high


def support_z(r, pos):
    height = room.floor_z(float(pos[0]), float(pos[1]))
    for name in ("desk", "shelf_0", "shelf_1", "coffee_table", "bin", "bottom"):
        g = r.data.geom(name)
        x, y, _ = g.xmat.reshape(3, 3).T @ (pos - g.xpos)
        dx, dy, dz = r.model.geom(name).size
        if abs(x) <= dx and abs(y) <= dy:
            height = max(height, g.xpos[2] + dz)
    return height


class Driver(g1.Driver):
    cameras = MobileRobot.cameras
    parse = staticmethod(parse)

    def __init__(self, arm):
        super().__init__(arm)
        # Heartbeats queued behind the lock during a post-goal hold are not host silence.
        arm.on_hold = self._refresh_rx

    def stop(self, status, reason, fault_kind=None):
        goal = self.active
        confirmed = super().stop(status, reason, fault_kind)
        # A cancel can first hit an obstacle while braking, after the last step() check.
        if (
            confirmed
            and status == "canceled"
            and self.fault is None
            and goal is not None
            and self.arm.command in ("drive", "set_torso")
            and self.arm.brake_hit
        ):
            message = f"collision reflex: {self.arm.brake_hit}"
            goal.update(status="aborted", message=message, protective=True)
            self.fault = ("recoverable", message)
        return confirmed

    def _refresh_rx(self):
        self.last_rx = g1.time.monotonic()


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--scene", default="default")
    parser.add_argument("--physics-log")
    parser.add_argument("--shatter-glass", action="store_true")
    args = perturb.parse_args(parser)
    try:
        scene = room.load_scene(args.scene, args.seed)
        stream = (
            open(args.physics_log, "x", buffering=1, encoding="utf-8")
            if args.physics_log
            else nullcontext()
        )
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    if sys.platform.startswith("linux"):
        os.environ.setdefault("MUJOCO_GL", "osmesa")
    import mujoco

    with stream as log:
        robot = MobileRobot(
            mujoco,
            scene,
            log,
            perturb=args.perturb,
            seed=args.seed,
            shatter_glass=args.shatter_glass,
        )
        with mujoco.Renderer(robot.model, height=480, width=640) as robot.renderer:
            robot.renderer.update_scene(robot.data, camera="head")
            robot.camera()
            driver = Driver(robot)
            worker = threading.Thread(target=driver.run, daemon=True)
            worker.start()
            try:
                print(json.dumps(robot.hello(HELLO)), flush=True)
                for line in sys.stdin.buffer:
                    print(json.dumps(g1.base.reply(driver, line), allow_nan=False), flush=True)
            finally:
                with driver.lock:
                    driver.trip("EOF")
                worker.join()


if __name__ == "__main__":
    main()
