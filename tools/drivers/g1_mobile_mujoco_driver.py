#!/usr/bin/env python3
"""Mobile G1 room driver. MuJoCo simulation only, never tested on or run on physical hardware."""

import argparse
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
        "observations": ["state", "image", "depth", "camera_info"],
        "commands": [
            dict(name=name, resumable=name != "drive", result_key=key)
            for name, key in (
                ("move_ee", None),
                ("move_j", None),
                ("grip", "gripper"),
                ("drive", "base"),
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
LIMITS = {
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
    if command != "move_ee":
        return g1.parse(command, args)
    if (
        args.keys() - {"arm", "pos", "quat_xyzw"}
        or args.get("arm") not in g1.ARMS
        or not g1.base.vector(args.get("pos"), 3)
    ):
        raise ValueError("expected arm, world pos and optional quat_xyzw")
    quat = None
    if "quat_xyzw" in args:
        q = args["quat_xyzw"]
        if not g1.base.vector(q, 4) or abs(math.hypot(*q) - 1) > 1e-5:
            raise ValueError("expected unit quat_xyzw")
        quat = [q[3], *q[:3]]
    return args["arm"], args["pos"], quat


class MobileRobot(g1.G1Robot):
    cameras = ("head", "left_wrist", "right_wrist")
    on_hold = None

    def load_model(self, mj):
        return room.load(mj, self.scene), dict(left=[0.32, 0.18, 1.025], right=[0.32, -0.18, 1.025])

    def __init__(self, mj, scene, physics_log=None, *, perturb="nominal", seed=0):
        super().__init__(mj, scene, perturb=perturb, seed=seed)
        self.fault_once = scene["fault_once"]
        self.log = PhysicsLog(self, physics_log, perturb, seed) if physics_log else None

    def configure(self, profile, seed, hello):
        names = ("base_x", "base_y", "base_yaw", "head_yaw", "head_pitch")
        self.kin_q = [int(self.model.joint(n).qposadr[0]) for n in names]
        self.kin_v = [int(self.model.joint(n).dofadr[0]) for n in names]
        self.robot_qadr.extend(self.kin_q)
        self.robot_dadr.extend(self.kin_v)
        self.pose = self.np.array([*room.STATIONS["center"], 0.0, 0.0])
        self.velocity = self.np.zeros(5)
        self.data.qpos[self.kin_q] = self.pose
        self.data.joint("desk_drawer").qpos[0] = self.scene["drawer_q"]
        self.mj.mj_forward(self.model, self.data)
        for side in g1.ARMS:
            self.arms[side]["orient"] = self.tool(side)
        self.robot_geoms = set(
            self.np.flatnonzero(
                self.model.body_rootid[self.model.geom_bodyid] == self.model.body("pelvis").id
            )
        )
        self.base_collision = self.static_collision = False
        self.driving = False
        self.carried = set()
        # perturb.shift operates in world coordinates, independently of arm reach.
        super().configure(profile, seed, {"capabilities": {"workspace": {"x": [-2, 2], "y": [-2, 2]}}})

    def hello(self, message):
        return perturb.hello(message, self)

    def odom(self):
        x, y, yaw = self.pose[:3].tolist()
        vx, vy, ang = self.velocity[:3].tolist()
        return dict(x=x, y=y, yaw=yaw, lin=vx * math.cos(yaw) + vy * math.sin(yaw), ang=ang)

    def head(self):
        return dict(yaw_rad=float(self.pose[3]), pitch_rad=float(self.pose[4]))

    def fixture(self):
        d = self.data
        x, y, z = d.body("desk_drawer").xpos.tolist()
        return dict(
            id="desk_drawer",
            kind="drawer",
            axis="x",
            q=float(d.joint("desk_drawer").qpos[0]),
            open_q=0.16,
            closed_q=0.02,
            handle_pos=d.geom("pull").xpos.tolist(),
            lo=[x + 0.008, y - 0.054, z + 0.006],
            hi=[x + 0.18, y + 0.054, z + 0.05],
        )

    def _state(self):
        return dict(
            scene=self.scene["name"],
            time_s=self.data.time,
            base=self.odom(),
            head=self.head(),
            left=self.arm_state("left"),
            right=self.arm_state("right"),
            q=self.data.qpos[self.robot_qadr].tolist(),
            qd=self.joint_speeds(),
            stations=room.STATIONS,
            zones=room.ZONES,
            fixtures=[self.fixture()],
            objects=[
                {
                    **{k: o[k] for k in ("id", "category", "color", "fragile", "size_m")},
                    "pos": self.data.body(o["id"]).xpos.tolist(),
                }
                for o in self.scene["objects"]
            ],
        )

    def body_pos(self, pos):
        x, y, yaw = self.pose[:3].tolist()
        dx, dy = pos[0] - x, pos[1] - y
        c, s = math.cos(yaw), math.sin(yaw)
        return (c * dx + s * dy, -s * dx + c * dy, pos[2])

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
            self.check_box(values[0], values[1])
        if command not in LIMITS:
            super().start(command, values)
        else:
            self.command = command
            self.started = self.data.time
            self.origin = self.pose.copy()
            self.active_arm = None
            if command == "drive":
                forward, turn = values
                self.driving = True
                self.turn_s = abs(turn) / 0.3
                self.duration = self.turn_s + abs(forward) / 0.1
                self.turn = turn
                yaw = self.pose[2] + turn
                self.delta = forward * self.np.array([math.cos(yaw), math.sin(yaw)])
            else:
                self.delta = self.np.array(values) - self.pose[3:]
                self.duration = max(self.dt, max(abs(self.delta)))
        self.carried = {self.measure_grip(a)["holding_id"] for a in g1.ARMS} - {None}
        self.inject = self.fault_once and (
            (self.driving and self.duration > 0)
            or (command in ("move_ee", "move_j") and bool(self.carried))
        )

    def _motion(self, t):
        target = self.origin.copy()
        if self.command == "drive":
            if self.turn_s:
                target[2] += self.turn * min(1, t / self.turn_s)
            if self.duration > self.turn_s:
                target[:2] += self.delta * max(0, min(1, (t - self.turn_s) / (self.duration - self.turn_s)))
        else:
            target[3:] += self.delta * min(1, t / self.duration)
        self.velocity[:] = (target - self.pose) / self.dt

    def integrate(self, braking):
        # Prescribe the planar and camera joints, including their velocities
        # for the contact solver. Discard reaction-induced drift on these DOFs.
        self.data.qvel[self.kin_v] = self.velocity
        super().integrate(braking)
        self.pose += self.dt * self.velocity
        self.data.qpos[self.kin_q] = self.pose
        self.data.qvel[self.kin_v] = self.velocity

    def collision(self):
        for c in self.data.contact:
            a, b = c.geom
            if b in self.robot_geoms:
                a, b = b, a
            if b in self.robot_geoms:
                continue
            if a not in self.robot_geoms:
                # During transit a carried item is part of the swept volume.
                if not self.driving:
                    continue
                if self.graspable.get(b) in self.carried:
                    a, b = b, a
                if self.graspable.get(a) not in self.carried:
                    continue
            hand = a in self.finger_geoms or a in self.palm_geoms
            if hand and (b in self.handles or b in self.graspable):
                if not self.driving or self.graspable.get(b) in self.carried:
                    continue
            self.base_collision = self.driving or a not in self.bimanual_geoms
            self.static_collision = b not in self.graspable
            return f"contact with {self.model.geom(b).name}"
        return super().collision()

    def advance(self, braking=False):
        self.integrate(braking)
        self.mj.mj_forward(self.model, self.data)
        self.base_collision = self.static_collision = False
        if self.log:
            self.collision()
            self.log.write()
        if self.effects:
            self.effects.sample(self)

    def feedback(self, goal):
        if self.command in LIMITS:
            goal["result"] = self.odom() if self.command == "drive" else self.head()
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
            elif elapsed >= self.duration:
                goal["status"] = "succeeded"
        if goal is None:
            return
        if self.inject:
            self.fault_once = self.inject = False
            goal.update(status="aborted", message="injected carry fault", protective=True)
        if goal["status"] == "succeeded":
            if not self.hold(None):
                raise RuntimeError("hold not confirmed")
            if self.on_hold is not None:
                self.on_hold()
            self.feedback(goal)

    def hold(self, goal):
        self.velocity.fill(0.0)
        self.driving = False
        return super().hold(goal)


class PhysicsLog:
    def __init__(self, robot, stream, profile, seed):
        self.r = robot
        self.stream = stream
        self.step = 0
        self.held = set()
        self.emit(
            dict(
                scene=robot.scene["name"], seed=seed, perturb=profile, mobile_base=True, kinematic_base=True
            )
        )

    def emit(self, row):
        self.stream.write(json.dumps(row, allow_nan=False, separators=(",", ":")) + "\n")

    def write(self):
        r = self.r
        self.step += 1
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
        self.held.update({left, right} - {None, "desk_drawer"})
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
            if name in self.held - touching:
                bottom = body.xpos[2] - room.clutter.extent(r.parts[name], row)
                high |= bool(bottom - support_z(r, body.xpos) > 0.05)
        self.held.intersection_update(touching)
        self.emit(
            dict(
                step=self.step,
                t=r.data.time,
                base=r.pose[:3].tolist(),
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


def support_z(r, pos):
    height = 0.0
    for name in ("desk", "shelf_0", "shelf_1", "coffee_table", "bin", "walkway", "bottom"):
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

    def _refresh_rx(self):
        self.last_rx = g1.time.monotonic()


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--scene", default="default")
    parser.add_argument("--physics-log")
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
        robot = MobileRobot(mujoco, scene, log, perturb=args.perturb, seed=args.seed)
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
