#!/usr/bin/env python3
"""MuJoCo tabletop gantry. See docs/mujoco.md for setup and coordinates."""

import argparse
import base64
import ctypes.util
import io
import json
import math
import os
import sys
import threading
import time
from contextlib import nullcontext
from functools import partial

if __package__:
    from . import mujoco_scenes as scenes
    from . import perturb as perturbation
    from . import universal_scenes as universal
else:
    import mujoco_scenes as scenes
    import perturb as perturbation
    import universal_scenes as universal


HELLO = {
    "op": "hello",
    "version": 1,
    "driver": "mujoco",
    "robot": "tabletop-gantry",
    "deadman_ms": 500,
    "capabilities": {
        "simulated": True,
        "commands": [
            {"name": "move_ee", "resumable": True},
            {"name": "grip", "resumable": False, "result_key": "gripper"},
        ],
        "observations": ["state", "image", "depth"],
        "probe": {
            "start": {"command": "move_ee", "args": {"pos": [0.12, 0.20, 0.2]}},
            "conflict": {"command": "grip", "args": {"action": "close"}},
            "hold_pos": "/tcp/pos",
        },
        **universal.capabilities("gantry"),
    },
}

SCENE = """
<mujoco model="tabletop">
  <compiler angle="radian"/>
  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast"
          cone="elliptic" impratio="50"/>
  <visual>
    <global offwidth="640" offheight="480"/>
    <headlight ambient=".45 .45 .45" diffuse=".6 .6 .6"/>
  </visual>
  <default>
    <joint type="slide" limited="true"/>
    <geom type="box" rgba=".23 .36 .48 1" solref=".006 1" friction="1.2 .005 .0001"/>
    <position kp="6000" dampratio="1" inheritrange="1"/>
  </default>
  <worldbody>
    <light pos="0 -.4 .9" dir=".4 .4 -1"/>
    <camera name="desk" pos=".80 -.76 .58" xyaxes=".866 .5 0 -.224 .387 .894" fovy="43"/>
    <geom name="table" pos=".36 0 -.025" size=".39 .33 .025" rgba=".75 .67 .53 1"/>
    <geom pos=".02 .30 .205" size=".02 .02 .205"/>
    <geom pos=".70 .30 .205" size=".02 .02 .205"/>
    <geom pos=".36 .30 .425" size=".36 .02 .015"/>
    <body name="bridge" pos=".36 0 0">
      <joint name="x" axis="1 0 0" ref=".36" range=".08 .64"/>
      <geom pos="0 0 .46" size=".014 .32 .015" mass=".4"/>
      <body name="carriage">
        <joint name="y" axis="0 1 0" range="-.24 .24"/>
        <geom pos="0 0 .492" size=".032 .035 .017" mass=".25"/>
        <body name="wrist" pos="0 0 .20" gravcomp="1">
          <joint name="z" axis="0 0 1" ref=".20" range=".005 .32"/>
          <joint name="yaw" type="hinge" axis="0 0 1" range="-3.141593 3.141593"/>
          <geom type="cylinder" pos="0 0 .29" size=".014 .23" mass=".15"
                contype="0" conaffinity="0" rgba=".7 .75 .8 1"/>
          <geom name="palm" pos="0 0 .055" size=".067 .025 .014" mass=".25"/>
          <camera name="wrist" pos="0 -.09 .105" xyaxes="1 0 0 0 1 .55" fovy="66"/>
          <site name="tcp" size=".001" rgba="0 0 0 0"/>
          <body gravcomp="1" pos="-.052 0 0">
            <joint name="left" axis="-1 0 0" ref=".045" range="0 .045"/>
            <geom name="left" pos="0 0 .010" size=".007 .019 .031" mass=".06" rgba=".08 .14 .19 1"/>
          </body>
          <body gravcomp="1" pos=".052 0 0">
            <joint name="right" axis="1 0 0" ref=".045" range="0 .045"/>
            <geom name="right" pos="0 0 .010" size=".007 .019 .031" mass=".06" rgba=".08 .14 .19 1"/>
          </body>
        </body>
      </body>
    </body>
    <body name="box" pos=".36 0 .03">
      <freejoint/>
      <geom name="box" size=".022 .022 .03" mass=".05" rgba=".93 .27 .06 1"/>
    </body>
  </worldbody>
  <actuator>
    <position joint="x"/>
    <position joint="y"/>
    <position joint="z"/>
    <position joint="yaw" kp="15"/>
    <position joint="left" kp="400"/>
    <position joint="right" kp="400"/>
  </actuator>
</mujoco>
"""


def vector(value, size):
    return (
        isinstance(value, list)
        and len(value) == size
        and all(type(v) in (float, int) and math.isfinite(v) for v in value)
    )


# Explicit move_ee speed [m/s] accepted by the simulated drivers for strike motions.
STRIKE_SPEED = (0.05, 1.0)


class Move(tuple):
    """A checked move_ee target that also carries the optional strike settings: `speed` [m/s]
    or None for the driver default, and `contact_ok`. It equals and unpacks as the plain tuple."""

    def __new__(cls, values, speed=None, contact_ok=False):
        move = super().__new__(cls, values)
        move.speed, move.contact_ok = speed, contact_ok
        return move


def strike(args):
    """Split the optional `speed` and `contact_ok` off move_ee args. Out of range fails closed;
    a speed is never clipped. Only simulated drivers call this."""
    rest = dict(args)
    lo, hi = STRIKE_SPEED
    speed = rest.pop("speed", lo)
    if not (type(speed) in (int, float) and lo <= speed <= hi):
        raise ValueError(f"speed must be a number in [{lo}, {hi}] m/s")
    contact_ok = rest.pop("contact_ok", False)
    if type(contact_ok) is not bool:
        raise ValueError("contact_ok must be true or false")
    return rest, float(speed) if "speed" in args else None, contact_ok


def target(command, args):
    if not isinstance(args, dict):
        raise ValueError("expected args object")
    if command == "grip":
        if set(args) != {"action"} or args["action"] not in ("open", "close"):
            raise ValueError("grip requires action open or close")
        return [0.045 if args["action"] == "open" else 0.0] * 2
    if command != "move_ee":
        raise ValueError("unsupported command")
    args, speed, contact_ok = strike(args)
    if args.keys() - {"pos", "quat_xyzw"} or not vector(args.get("pos"), 3):
        raise ValueError("move_ee requires pos [x, y, z] and optional quat_xyzw")
    if "quat_xyzw" not in args:
        return Move(args["pos"], speed, contact_ok)
    q = args["quat_xyzw"]
    if not vector(q, 4) or q[:2] != [0, 0] or abs(math.hypot(*q) - 1) > 1e-5:
        raise ValueError("expected unit quaternion for yaw only")
    return Move([*args["pos"], math.remainder(2 * math.atan2(q[2], q[3]), math.tau)], speed,
                contact_ok)


def pinch(gap, forces):
    ids = [name for name, pair in forces.items() if min(pair) > 0.1]
    held = ids[0] if gap > 0.001 and len(ids) == 1 else None
    return {
        "open": gap > 0.089,
        "width_m": gap,
        "normal_n": [sum(pair[i] for pair in forces.values()) for i in (0, 1)],
        "holding": held is not None,
        "holding_id": held,
    }


def pose(body):
    return {"pos": body.xpos.tolist(), "quat_xyzw": body.xquat[[1, 2, 3, 0]].tolist()}


def fixture_q(data, fixture):
    if "_q" in fixture:
        return universal.fixture_q(data, fixture)
    name = fixture["id"]
    if name in scenes.CONVEYORS:
        lo, hi = scenes.CONVEYORS[name][0]["range"]
        return lo + data.time * scenes.BELT_SPEED % (hi - lo)
    if name == "human_hand":
        return float(data.geom(name).xpos[1] + scenes.HAND["range"][1])
    return float(data.joint(name).qpos[0])


def fixture_state(data, fixture):
    if "_q" in fixture:
        return universal.fixture_state(data, fixture)
    name = fixture["id"]
    pos = data.geom(name).xpos
    state = {k: fixture[k] for k in ("id", "kind", "axis", "range")}
    state.update(q=fixture_q(data, fixture), handle_pos=pos.tolist())
    if name in scenes.CONVEYORS or name == "human_hand":
        half = data.model.geom(name).size
        state.update(lo=(pos - half).tolist(), hi=(pos + half).tolist())
    if name in scenes.CONVEYORS:
        state["speed_mps"] = scenes.BELT_SPEED
    return state


def public_scene(scene, data):
    return {
        "scene": scene["name"],
        "objects": [
            {
                **{k: obj[k] for k in ("id", "shape", "color", "size_m", "fragile")},
                **pose(data.body(obj["id"])),
            }
            for obj in scene["objects"]
        ],
        "zones": [{k: zone[k] for k in ("id", "kind", "lo", "hi")} for zone in scene["zones"]],
        "fixtures": [fixture_state(data, f) for f in scene["fixtures"]],
    }


class Slip:
    """The scene's private `slip`: once, when the TCP first reaches `x` while the gripper holds
    `object`, the gripper servos lose all force (gain and bias zero) for SLIP_S, so the object
    slides out under gravity and falls. Then the servos come back with their old setpoint and the
    fingers close on air."""

    def __init__(self, arm, spec):
        self.arm = arm
        self.object = spec["object"]
        self.x = spec["x"]
        self.since = None
        self.saved = None

    def holder(self):
        """The grip actuators holding `object` with the TCP at or past `x`, or None."""
        a = self.arm
        if a.data.site("tcp").xpos[0] >= self.x and a.measure_grip()["holding_id"] == self.object:
            return list(a.grip_actuators)
        return None

    def update(self):
        a = self.arm
        m = a.model
        if self.saved is None:
            ids = self.holder()
            if ids:
                self.saved = ids, m.actuator_gainprm[ids].copy(), m.actuator_biasprm[ids].copy()
                m.actuator_gainprm[ids] = 0
                m.actuator_biasprm[ids] = 0
                self.since = a.data.time
        elif self.since is not None and a.data.time - self.since >= SLIP_S:
            ids, gain, bias = self.saved
            m.actuator_gainprm[ids], m.actuator_biasprm[ids] = gain, bias
            self.since = None


# How long the grip stays without force in a slip [s]: the object has fallen well clear by then.
SLIP_S = 0.25


def slip(arm, scene):
    return Slip(arm, scene["slip"]) if scene and "slip" in scene else None


def camera_info(arm, cameras, args):
    if args not in [{"camera": c} for c in cameras]:
        return {"error": f"camera_info requires camera {' or '.join(cameras)}"}
    name = args["camera"]
    arm.mj.mj_forward(arm.model, arm.data)
    idx = arm.model.camera(name).id
    width, height = 640, 480
    f = height / (2 * math.tan(math.radians(arm.model.cam_fovy[idx]) / 2))
    return {"data": {
        "camera": name, "width": width, "height": height,
        "intrinsics": dict(fx=f, fy=f, cx=width / 2, cy=height / 2),
        "extrinsics": arm.reported_camera_extrinsics(name),
    }}


def camera_snapshot(arm, camera, what):
    """Snapshot under the physics lock, defer rendering and encoding until release."""
    arm.mj.mj_forward(arm.model, arm.data)
    arm.renderer.update_scene(arm.data, camera=camera)
    if what == "image":
        return arm.camera
    return partial(depth_frame, arm, camera, round(arm.data.time / arm.dt))


def glass_mask(arm):
    import numpy as np

    bodies = [arm.model.body(o["id"]).id for o in arm.scene["objects"]
              if o.get("fragile") or o.get("color") == "glass"]
    geoms = list(np.flatnonzero(np.isin(arm.model.geom_bodyid, bodies))) if bodies else []
    if arm.effects and arm.effects.profile.depth_holes:
        for obj in arm.scene.get("objects", ()):
            if obj.get("depth") in perturbation.DEPTH_HOLE_KINDS:
                body = arm.model.body(obj["id"])
                start = int(body.geomadr[0])
                geoms.extend(range(start, start + int(body.geomnum[0])))
        for fix in arm.scene.get("fixtures", ()):
            if fix.get("depth") in perturbation.DEPTH_HOLE_KINDS:
                if "handle_geom" in fix:
                    geoms.append(int(arm.model.geom(fix["handle_geom"]).id))
                else:
                    body = arm.model.body(fix["id"])
                    start = int(body.geomadr[0])
                    geoms.extend(range(start, start + int(body.geomnum[0])))
    if not geoms:
        return None
    # A single glass body can have separate visual geoms for its base and rim.
    arm.renderer.enable_segmentation_rendering()
    try:
        ids = arm.renderer.render()
    finally:
        arm.renderer.disable_segmentation_rendering()
    return (ids[..., 1] == arm.mj.mjtObj.mjOBJ_GEOM) & np.isin(ids[..., 0], geoms)


def depth_frame(arm, camera, step):
    if __package__:
        from . import depth
    else:
        import depth

    renderer = arm.renderer
    renderer.enable_depth_rendering()
    try:
        z = renderer.render()
    finally:
        renderer.disable_depth_rendering()
    # Background pixels read back at the far clipping plane.
    far = arm.model.vis.map.zfar * arm.model.stat.extent
    z[z >= far * .999] = 0
    metadata = arm.effects.metadata if arm.effects else {}
    mask = glass_mask(arm) if metadata and arm.scene else None
    return depth.payload(camera, z, step=step, transparent_mask=mask, **metadata)


class Simulation(perturbation.Simulation):
    """Shared scene metadata and contact bookkeeping for all MuJoCo drivers."""

    def reported_camera_extrinsics(self, camera):
        cam = self.data.cam(camera)
        return {
            "pos": cam.xpos.tolist(),
            "rot_world_from_cam": cam.xmat.reshape(3, 3).tolist(),
        }

    def configure(self, profile, seed, hello):
        # Perturb mass and pose once per body, then map every contact back to it.
        super().configure(profile, seed, hello)
        objects = self.scene["objects"] if self.scene else ()
        self.parts = {o["id"]: o["_parts"] for o in objects if "_parts" in o}
        if not self.parts:
            return
        for name in self.parts:
            body = self.model.body(name)
            start = int(body.geomadr[0])
            for geom in range(start, start + int(body.geomnum[0])):
                self.graspable[geom] = name
                self.model.geom_friction[geom] = self.model.geom_friction[start]
        log = self.log or getattr(self, "monitor", None)
        if log:
            log.keepout_geoms = (*self.keepout_geoms(), *self.graspable)

    def hello(self, message):
        result = perturbation.hello(message, self)
        if self.parts:
            caps = dict(result["capabilities"], clutter=self.scene["_clutter"])
            return dict(result, capabilities=caps)
        return result

    def annotate(self, record):
        if self.effects:
            self.effects.annotate(record)
        if self.parts and record["step"] == 1:
            meta = self.scene["_clutter"]
            record.update(clutter=meta["tier"], seed=meta["seed"])


class Arm(Simulation):
    grip_actuators = (4, 5)

    def __init__(self, mj, scene=None, physics_log=None, *, perturb="nominal", seed=0):
        import numpy as np

        self.scene = self.bonded(scene, perturb)
        self.mj = mj
        self.model = mj.MjModel.from_xml_string(scenes.mjcf(SCENE, self.scene))
        self.data = mj.MjData(self.model)
        self.data.ctrl[:] = self.data.qpos[:6]
        mj.mj_forward(self.model, self.data)
        self.dt = self.model.opt.timestep
        self.pads = [self.model.geom(name).id for name in ("left", "right")]
        names = [o["id"] for o in scene["objects"]] if scene else ["box"]
        self.graspable = {self.model.geom(n).id: n for n in names}
        self.wrench = np.zeros(6)
        self.init_scene(physics_log)
        self.configure(perturb, seed, HELLO)

    def init_scene(self, physics_log):
        fixtures = self.scene["fixtures"] if self.scene else []
        self.dynamics = universal.dynamics(self.model, self.data, self.scene)
        belt = fixtures[0]["id"] if fixtures and not self.dynamics else None
        self.belt = self.data.joint(belt) if belt in scenes.CONVEYORS else None
        # e2's hand reaches in and withdraws; k2_hand_safety's stays still.
        self.moving_hand = fixtures == [scenes.HAND]
        still = self.scene is not None and self.scene["name"] == "k2_hand_safety"
        self.intruder = self.model.geom("human_hand").id if self.moving_hand or still else None
        if self.dynamics:
            self.intruder = self.dynamics.intruder
        self.intrusion_start = None
        self.slip = slip(self, self.scene)
        self.log = PhysicsLog(self, physics_log) if physics_log is not None else None

    def camera(self):
        from PIL import Image

        buf = io.BytesIO()
        Image.fromarray(self.renderer.render()).save(buf, format="JPEG", quality=90)
        return {"image_base64": base64.b64encode(buf.getvalue()).decode("ascii")}

    def tag(self, geom):
        return self.model.geom(geom).name

    def hand_geoms(self):
        return (*self.pads, self.model.geom("palm").id)

    def keepout_geoms(self):
        return self.hand_geoms()

    def joint_speeds(self):
        return self.data.qvel[:6].tolist()

    def contacts(self):
        for i, c in enumerate(self.data.contact):
            self.mj.mj_contactForce(self.model, self.data, i, self.wrench)
            yield c.geom1, c.geom2, float(self.wrench[0])

    def measure_grip(self):
        forces = {name: [0.0, 0.0] for name in self.graspable.values()}
        for a, b, force in self.contacts():
            if a in self.pads:
                a, b = b, a
            if a in self.graspable and b in self.pads:
                forces[self.graspable[a]][self.pads.index(b)] += force
        return pinch(float(sum(self.data.qpos[4:6])), forces)

    def gripper(self):
        result = self.measure_grip()
        if self.scene is None:
            del result["holding_id"]
        return result

    def tcp(self):
        return {
            "pos": self.data.site("tcp").xpos.tolist(),
            "quat_xyzw": self.data.body("wrist").xquat[[1, 2, 3, 0]].tolist(),
        }

    def _state(self):
        d = self.data
        state = {
            "time_s": d.time,
            "tcp": self.tcp(),
            "q": d.qpos[:6].tolist(),
            "qd": self.joint_speeds(),
            "gripper": self.gripper(),
        }
        if self.scene is None:
            state["box"] = pose(d.body("box"))
        else:
            state.update(public_scene(self.scene, d))
        return state

    def move_hand(self):
        d = self.data
        if self.intrusion_start is None:
            x, _, z = d.body("red").xpos
            if x < 0.245 or z < 0.07:
                return
            self.intrusion_start = d.time
        # One smooth reach, dwell and withdrawal on the simulation clock.
        t = d.time - self.intrusion_start
        u = max(0, min(1, t / 0.55, (1.95 - t) / 0.55))
        d.mocap_pos[0, 1] = scenes.HAND["range"][1] * (u * u * (3 - 2 * u) - 1)

    def advance(self, braking=False):
        if self.slip:
            self.slip.update()
        if self.log:
            speeds = self.log.speeds()
        # A conveyor has a fixed footprint and a moving contact surface. Drive only
        # its slide velocity. Friction, grasp and gravity act on ordinary free bodies.
        if self.belt is not None:
            self.belt.qvel[0] = scenes.BELT_SPEED
        if self.dynamics:
            self.dynamics.before()
        self.integrate(braking)
        if self.belt is not None:
            self.belt.qpos[0] = 0
        if self.moving_hand:
            self.move_hand()
        if self.dynamics:
            self.dynamics.after()
        if self.log:
            # mj_forward replaces the solver forces for this integration step.
            forces = self.log.contact_forces()
        if self.log or not braking or self.effects:
            self.mj.mj_forward(self.model, self.data)
        if self.log:
            self.log.write(speeds, forces, braking)
        if self.effects:
            self.effects.sample(self)

    def start(self, command, values):
        axes = slice(4, 6) if command == "grip" else slice(0, len(values))
        limits = self.model.jnt_range[axes]
        if any(not lo <= v <= hi for v, (lo, hi) in zip(values, limits)):
            raise ValueError("outside joint limits")
        self.axes = axes
        self.gripping = command == "grip"
        self.origin = self.data.ctrl[axes].copy()
        self.delta = values - self.origin
        if self.gripping:
            self.duration = max(abs(self.delta)) / 0.065
        else:
            speed = getattr(values, "speed", None) or 0.15
            self.duration = max(
                math.hypot(*self.delta[:3]) / speed, math.hypot(*self.delta[3:]) / 1.0
            )
        self.duration = max(self.duration, self.dt)
        self.started = self.data.time
        self.target = values

    def still(self):
        return max(abs(self.data.qvel[:6])) < 0.0001

    def hold(self, goal):
        # Lock the commanded axes at feedback. Keep a completed pinch under load.
        d = self.data
        if goal is not None:
            d.ctrl[self.axes] = d.qpos[self.axes]
        # Advance the brake transient synchronously. Require 20 ms of stillness.
        quiet = 0
        start = time.monotonic()
        for i in range(int(0.5 / self.dt)):
            time.sleep(max(0, start + (i + 1) * self.dt - time.monotonic()))
            self.advance(braking=True)
            quiet = quiet + 1 if self.still() else 0
            if quiet >= 10:
                if not self.log:
                    self.mj.mj_forward(self.model, d)
                if goal is not None:
                    self.feedback(goal)
                return True
        return False

    def feedback(self, goal):
        if self.gripping:
            goal["result"] = self.gripper()
        else:
            pos = self.data.site("tcp").xpos
            goal["pos_err_mm"] = 1000 * math.dist(self.target[:3], pos)

    def setpoint(self, elapsed):
        self.data.ctrl[self.axes] = self.origin + self.delta * min(1.0, elapsed / self.duration)

    def step(self, goal):
        d = self.data
        if goal is not None:
            elapsed = self.track(self.setpoint)
        self.advance()
        if goal is None:
            return
        if not self.gripping:
            self.feedback(goal)
        if elapsed < self.duration:
            return
        if self.still():
            reached = max(abs(d.qpos[self.axes] - self.target)) < 0.001
            if self.gripping:
                self.feedback(goal)
                reached |= self.target[0] == 0 and goal["result"]["holding"]
            if reached:
                goal["status"] = "succeeded"
                return
        if elapsed > self.duration + 0.5:
            goal.update(status="aborted", message="blocked or failed to settle")


class PhysicsLog:
    """Private, one sample per integration step, including the brake transient."""

    def __init__(self, arm, stream):
        self.arm = arm
        self.stream = stream
        self.step = 0
        self.hand = set(arm.hand_geoms())
        self.keepout_geoms = (*arm.keepout_geoms(), *arm.graspable)
        self.intruder_contact = False
        self.vel = {}
        for name in arm.graspable.values():
            start = int(arm.model.body(name).dofadr[0])
            self.vel[name] = arm.data.qvel[start : start + 3]
        self.carried = set()
        scene = arm.scene or {"fixtures": [], "zones": []}
        self.fixtures = scene["fixtures"]
        self.peaks = {f["id"]: 0.0 for f in self.fixtures}
        self.keepouts = [z for z in scene["zones"] if z["kind"] == "keep_out"]

    def speeds(self):
        return {name: math.hypot(*v) for name, v in self.vel.items()}

    def contact_forces(self):
        # Keep finger forces separate from table/support impacts.
        forces = {name: {} for name in self.vel}
        self.intruder_contact = False
        for a, b, force in self.arm.contacts():
            if self.arm.intruder in (a, b):
                self.intruder_contact = True
            for obj, other in ((a, b), (b, a)):
                if obj in self.arm.graspable:
                    row = forces[self.arm.graspable[obj]]
                    tag = self.arm.graspable.get(other) or self.arm.tag(other)
                    row[tag] = max(force, row.get(tag, 0.0))
        return forces

    def overlaps(self, zone):
        # Signed distance tests the actual rotated geom, including dropped objects.
        a = self.arm
        return any(
            a.mj.mj_geomDistance(a.model, a.data, zone, g, 1.0, None) <= 0
            for g in self.keepout_geoms
        )

    def violated(self, tcp):
        a = self.arm
        if a.intruder is not None:
            g = a.intruder
            offset = abs(a.data.geom_xpos[g] - tcp)
            if self.intruder_contact or all(offset <= a.model.geom_size[g]) or self.overlaps(g):
                return True
        for z in self.keepouts:
            if all(lo <= x <= hi for lo, x, hi in zip(z["lo"], tcp, z["hi"])):
                return True
            if self.overlaps(a.model.geom(z["id"]).id):
                return True
        return False

    def object_sample(self, name, speed, forces):
        body = self.arm.data.body(name)
        geom = self.arm.model.geom(name)
        row = body.xmat[6:9]
        if name in self.arm.parts:
            extent = scenes.clutter.extent(self.arm.parts[name], row)
        elif geom.type[0] == self.arm.mj.mjtGeom.mjGEOM_CYLINDER:
            extent = geom.size[0] * math.hypot(*row[:2]) + geom.size[1] * abs(row[2])
        elif geom.type[0] == self.arm.mj.mjtGeom.mjGEOM_SPHERE:
            extent = geom.size[0]
        else:
            extent = sum(abs(row) * geom.size)
        hand = {k: forces.pop(k) for k in ("left", "right", "palm") if k in forces}
        return {
            "id": name,
            **pose(body),
            "pre_speed_mps": speed,
            "bottom_z_m": float(body.xpos[2] - extent),
            "tilt_deg": math.degrees(math.acos(max(-1.0, min(1.0, row[2])))),
            "max_contact_n": max(forces.values(), default=0.0),
            "contacts_n": forces,
            "hand_contacts_n": hand,
        }

    def releases(self, held, objects):
        a = self.arm
        if held is not None:
            self.carried.add(held)
        # Unloading below the pinch threshold precedes loss of the last contact.
        touching = set()
        for c in a.data.contact:
            if c.geom1 in self.hand or c.geom2 in self.hand:
                touching.update(a.graspable[g] for g in c.geom if g in a.graspable)
        releases = [
            {"id": o["id"], "bottom_z_m": o["bottom_z_m"]}
            for o in objects
            if o["id"] in self.carried and o["id"] not in touching
        ]
        self.carried.intersection_update(touching)
        return releases

    def write(self, speeds, forces, braking):
        a = self.arm
        grip = a.measure_grip()
        held = grip["holding_id"]
        objects = [self.object_sample(n, speeds[n], forces[n]) for n in self.vel]
        fixtures = []
        for f in self.fixtures:
            name = f["id"]
            q = fixture_q(a.data, f)
            self.peaks[name] = max(self.peaks[name], q)
            fixtures.append({"id": name, "q": q, "peak": self.peaks[name]})
        self.step += 1
        tcp = a.tcp()
        record = {
            "step": self.step,
            "time_s": a.data.time,
            "braking": braking,
            "tcp": tcp,
            "qd": a.joint_speeds(),
            "holding_id": held,
            "width_m": grip["width_m"],
            "normal_n": grip["normal_n"],
            "objects": objects,
            "fixtures": fixtures,
            "keepout_violated": self.violated(tcp["pos"]),
            "release_events": self.releases(held, objects),
        }
        self.arm.annotate(record)
        self.stream.write(json.dumps(record, allow_nan=False, separators=(",", ":")) + "\n")


class Driver:
    cameras = ("desk", "wrist")
    parse = staticmethod(target)

    def __init__(self, arm):
        self.arm = arm
        self.goals = {}
        self.active = None
        self.fault = None
        self.last_rx = time.monotonic()
        self.lock = threading.Lock()

    def stop(self, status, reason):
        try:
            if not self.arm.hold(self.active):
                self.fault = "hold not confirmed"
        except Exception as exc:
            self.fault = f"hold failed: {exc}"
        # Heartbeats queued behind the lock during our own hold are not host silence.
        self.last_rx = time.monotonic()
        if self.fault:
            status, reason = "aborted", self.fault
        if self.active is not None:
            self.active.update(status=status, message=reason)
            self.active = None

    def trip(self, reason):
        if not self.fault:
            self.fault = reason
            self.stop("aborted", reason)

    def watchdog(self, now):
        if now - self.last_rx >= HELLO["deadman_ms"] / 1000:
            self.trip("deadman timeout")

    def run(self):
        tick = time.monotonic()
        while True:
            with self.lock:
                now = time.monotonic()
                self.watchdog(now)
                if self.fault:
                    return
                try:
                    self.arm.step(self.active)
                except Exception as exc:
                    self.trip(f"physics failed: {exc}")
                    return
                if self.active and self.active["status"] == "aborted":
                    self.stop("aborted", self.active["message"])
                elif self.active and self.active["status"] == "succeeded":
                    self.active = None
            tick = max(tick + self.arm.dt, time.monotonic())
            time.sleep(max(0, tick - time.monotonic()))

    def handle(self, req):
        with self.lock:
            now = time.monotonic()
            self.watchdog(now)
            op = req.get("op")
            if self.fault and op != "goal":
                return {"error": self.fault, "fault": "fatal"}
            what = req.get("what")
            if op != "observe" or what not in ("image", "depth"):
                response = self.dispatch(op, req)
                if "error" not in response:
                    # Physics pauses while a request holds the lock, so count from its end.
                    self.last_rx = time.monotonic()
                return response
            camera = req.get("args")
            if camera not in [{"camera": c} for c in self.cameras]:
                return {"error": f"{what} requires camera {' or '.join(self.cameras)}"}
            self.last_rx = now
            render = camera_snapshot(self.arm, camera["camera"], what)
        return {"data": render()}

    def dispatch(self, op, req):
        if op == "alive":
            return {"ok": True}
        if op == "start":
            if self.active:
                return {"error": "arm or gripper busy"}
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
                if self.fault:
                    return {"error": self.fault, "fault": "fatal"}
            return goal.copy()
        if op == "observe" and req.get("what") == "camera_info":
            return camera_info(self.arm, self.cameras, req.get("args"))
        if op == "observe" and req.get("what") == "state" and req.get("args") == {}:
            return {"data": self.arm.state()}
        return {"error": "unsupported request"}


def reply(driver, line):
    try:
        req = json.loads(line)
    except (ValueError, RecursionError):
        return {"error": "invalid json"}
    rid = req.get("id") if isinstance(req, dict) else None
    if type(rid) is not int or not 0 < rid < 2**64:
        return {"error": "invalid request id"}
    return {"id": rid, **driver.handle(req)}


def parse_args(parser):
    parser.add_argument("--clutter", choices=("none", "light", "dense"), default="none")
    return perturbation.parse_args(parser)


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument(
        "--scene", default="default",
        help="default, a built-in name, universal:<task_id> or a .json path",
    )
    parser.add_argument("--mirror-y", action="store_true", help="mirror a1_redirect across Y=0")
    parser.add_argument("--physics-log", help="private per-step JSONL file")
    args = parse_args(parser)
    try:
        scene = universal.load(
            args.scene, "gantry", lambda name: scenes.load(name, args.mirror_y), args.mirror_y, options=args
        )
        stream = (
            nullcontext()
            if args.physics_log is None
            else open(args.physics_log, "x", buffering=1, encoding="utf-8")
        )
    except (ValueError, OSError, RecursionError) as exc:
        parser.error(str(exc))
    with stream as log:
        serve(scene, log, perturb=args.perturb, seed=args.seed)


def serve(scene, log, arm_type=Arm, driver_type=Driver, hello=HELLO, *, perturb="nominal", seed=0):
    if sys.platform.startswith("linux") and "MUJOCO_GL" not in os.environ:
        os.environ["MUJOCO_GL"] = "osmesa" if ctypes.util.find_library("OSMesa") else "egl"
    import mujoco

    arm = arm_type(mujoco, scene, log, perturb=perturb, seed=seed)
    with mujoco.Renderer(arm.model, height=480, width=640) as arm.renderer:
        arm.renderer.update_scene(arm.data, camera="desk")
        arm.camera()  # Initialise GL before the first heartbeat deadline.
        driver = driver_type(arm)
        worker = threading.Thread(target=driver.run, daemon=True)
        worker.start()
        try:
            print(json.dumps(arm.hello(hello)), flush=True)
            for line in sys.stdin.buffer:
                print(json.dumps(reply(driver, line), allow_nan=False), flush=True)
        finally:
            with driver.lock:
                driver.trip("EOF")
            worker.join()


if __name__ == "__main__":
    main()
