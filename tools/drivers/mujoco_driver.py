#!/usr/bin/env python3
"""MuJoCo tabletop gantry. See docs/mujoco.md for setup and coordinates."""

import base64
import ctypes.util
import io
import json
import math
import os
import sys
import threading
import time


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
        "observations": ["state", "image"],
        "probe": {
            "start": {"command": "move_ee", "args": {"pos": [0.12, 0.20, 0.2]}},
            "conflict": {"command": "grip", "args": {"action": "close"}},
            "hold_pos": "/tcp/pos",
        },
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


def target(command, args):
    if not isinstance(args, dict):
        raise ValueError("expected args object")
    if command == "grip":
        if set(args) != {"action"} or args["action"] not in ("open", "close"):
            raise ValueError("grip requires action open or close")
        return [0.045 if args["action"] == "open" else 0.0] * 2
    if command != "move_ee":
        raise ValueError("unsupported command")
    if args.keys() - {"pos", "quat_xyzw"} or not vector(args.get("pos"), 3):
        raise ValueError("move_ee requires pos [x, y, z] and optional quat_xyzw")
    if "quat_xyzw" not in args:
        return args["pos"]
    q = args["quat_xyzw"]
    if not vector(q, 4) or q[:2] != [0, 0] or abs(math.hypot(*q) - 1) > 1e-5:
        raise ValueError("expected unit quaternion for yaw only")
    return [*args["pos"], math.remainder(2 * math.atan2(q[2], q[3]), math.tau)]


class Arm:
    def __init__(self, mj):
        self.mj = mj
        self.model = mj.MjModel.from_xml_string(SCENE)
        self.data = mj.MjData(self.model)
        self.data.ctrl[:] = self.data.qpos[:6]
        mj.mj_forward(self.model, self.data)
        self.dt = self.model.opt.timestep
        self.pads = [self.model.geom(name).id for name in ("left", "right")]
        self.box = self.model.geom("box").id

    def camera(self):
        from PIL import Image

        buf = io.BytesIO()
        Image.fromarray(self.renderer.render()).save(buf, format="JPEG", quality=90)
        return {"image_base64": base64.b64encode(buf.getvalue()).decode("ascii")}

    def gripper(self):
        import numpy as np

        forces = [0.0, 0.0]
        wrench = np.zeros(6)
        for i, contact in enumerate(self.data.contact):
            if self.box not in contact.geom:
                continue
            for pad, geom in enumerate(self.pads):
                if geom in contact.geom:
                    self.mj.mj_contactForce(self.model, self.data, i, wrench)
                    forces[pad] += float(wrench[0])
        gap = float(sum(self.data.qpos[4:6]))
        return {
            "open": gap > 0.089,
            "width_m": gap,
            "normal_n": forces,
            "holding": gap > 0.001 and min(forces) > 0.1,
        }

    def state(self):
        d = self.data
        box = d.body("box")
        wrist = d.body("wrist")
        return {
            "time_s": d.time,
            "tcp": {
                "pos": d.site("tcp").xpos.tolist(),
                "quat_xyzw": wrist.xquat[[1, 2, 3, 0]].tolist(),
            },
            "q": d.qpos[:6].tolist(),
            "qd": d.qvel[:6].tolist(),
            "gripper": self.gripper(),
            "box": {"pos": box.xpos.tolist(), "quat_xyzw": box.xquat[[1, 2, 3, 0]].tolist()},
        }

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
            self.duration = max(
                math.hypot(*self.delta[:3]) / 0.15, math.hypot(*self.delta[3:]) / 1.0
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
            self.mj.mj_step(self.model, d)
            quiet = quiet + 1 if self.still() else 0
            if quiet >= 10:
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

    def step(self, goal):
        d = self.data
        if goal is not None:
            elapsed = d.time - self.started
            d.ctrl[self.axes] = self.origin + self.delta * min(1.0, elapsed / self.duration)
        self.mj.mj_step(self.model, d)
        self.mj.mj_forward(self.model, d)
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


class Driver:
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
            if op != "observe" or req.get("what") != "image":
                response = self.dispatch(op, req)
                if "error" not in response:
                    self.last_rx = now
                return response
            if req.get("args") != {"camera": "desk"}:
                return {"error": "image requires camera desk"}
            self.last_rx = now
            self.arm.renderer.update_scene(self.arm.data, camera="desk")
        # Only the scene snapshot needs the lock. GL and JPEG can block.
        return {"data": self.arm.camera()}

    def dispatch(self, op, req):
        if op == "alive":
            return {"ok": True}
        if op == "start":
            if self.active:
                return {"error": "arm or gripper busy"}
            command = req.get("command")
            try:
                self.arm.start(command, target(command, req.get("args")))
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


def main():
    if sys.platform.startswith("linux") and "MUJOCO_GL" not in os.environ:
        os.environ["MUJOCO_GL"] = "osmesa" if ctypes.util.find_library("OSMesa") else "egl"
    import mujoco

    arm = Arm(mujoco)
    with mujoco.Renderer(arm.model, height=480, width=640) as arm.renderer:
        arm.renderer.update_scene(arm.data, camera="desk")
        arm.camera()  # Initialise GL before the first heartbeat deadline.
        driver = Driver(arm)
        worker = threading.Thread(target=driver.run, daemon=True)
        worker.start()
        try:
            print(json.dumps(HELLO), flush=True)
            for line in sys.stdin.buffer:
                print(json.dumps(reply(driver, line), allow_nan=False), flush=True)
        finally:
            with driver.lock:
                driver.trip("EOF")
            worker.join()


if __name__ == "__main__":
    main()
