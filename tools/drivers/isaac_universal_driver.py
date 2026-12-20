#!/usr/bin/env python3
"""Isaac Sim simulation only; never tested on or run on physical hardware."""

import argparse
import base64
from contextlib import nullcontext
import io
import json
import math
import os
import select
import sys
import time
import xml.etree.ElementTree as ET

if __package__:
    from . import universal_scenes as universal
else:
    import universal_scenes as universal


HELLO = dict(
    op="hello",
    version=1,
    driver="isaac-franka",
    robot="franka-emika-panda",
    deadman_ms=500,
    capabilities=dict(
        simulated=True,
        recover=True,
        commands=[
            dict(name="move_ee", resumable=True),
            dict(name="move_j", resumable=True),
            dict(name="grip", resumable=False, result_key="gripper"),
        ],
        observations=["state", "image"],
        probe=dict(
            start=dict(command="move_ee", args=dict(pos=[0.42, 0.18, 0.21], speed=0.10)),
            conflict=dict(command="grip", args=dict(action="close")),
            hold_pos="/tcp/pos",
        ),
        **universal.capabilities("franka"),
    ),
)
BOX = ((0.08, 0.64), (-0.24, 0.24), (0.005, 0.32))
LIMITS = [
    (-2.8973, 2.8973),
    (-1.7628, 1.7628),
    (-2.8973, 2.8973),
    (-3.0718, -0.0698),
    (-2.8973, 2.8973),
    (-0.0175, 3.7525),
    (-2.8973, 2.8973),
]
VELOCITY = [2.175] * 4 + [2.61] * 3
QDD_MAX = [15.0, 7.5, 10.0, 12.5, 15.0, 20.0, 20.0]
LATCH_S = 0.08
ARM_STIFFNESS = 5000.0
ARM_DAMPING = 160.0
TORQUE = [87.0] * 4 + [12.0] * 3
DT = 1 / 240
CAMERAS = {
    "desk": ([0.4, -0.94, 0.76], 0.96),
    "overhead": ([0.4, 0, 1.18], 0.0),
    "studio": ([0.28, -1.35, 1.02], 1.0),
}


WIDTH, HEIGHT, FOCAL_PX = 640, 480, 560


def camera_info(camera):
    pos, pitch = CAMERAS[camera]
    # USD and MuJoCo both look along local -Z with +Y up.
    c, s = math.cos(pitch), math.sin(pitch)
    return dict(
        camera=camera,
        width=WIDTH,
        height=HEIGHT,
        intrinsics=dict(fx=FOCAL_PX, fy=FOCAL_PX, cx=WIDTH / 2, cy=HEIGHT / 2),
        extrinsics=dict(pos=pos, rot_world_from_cam=[[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]),
    )


def compile_scene(name, deformable_apple=False):
    if name == "default":
        scene = dict(name=name, objects=[], zones=[], fixtures=[], universal=dict(mjcf="<worldbody/>"))
    elif name.startswith(universal.PREFIX):
        scene = universal.compile(name[len(universal.PREFIX) :], "franka")
    else:
        raise ValueError("expected default or universal:<task_id>")
    # Only the built-in compiler produces this fragment. Fixture sizes and belt
    # placement are encoded on the geom and its enclosing body, respectively.
    root = ET.fromstring(scene["universal"]["mjcf"])
    geometry = {}
    for f in scene["fixtures"]:
        key = f["id"]
        body = root.find(f"body[@name='{key}']")
        geom = body.find(f"geom[@name='{key}']")
        geometry[key] = dict(
            pos=f["_q"].get("origin") or list(map(float, body.get("pos").split())),
            size_m=[2 * float(x) for x in geom.get("size").split()],
        )
        if f["kind"] == "conveyor":
            geometry[key]["rolling"] = float(geom.get("friction").split()[2])
    return scene | dict(
        geometry=geometry,
        deformable=deformable_apple and any(o["id"] == "red_apple" for o in scene["objects"]),
    )


def inside(values, bounds):
    return len(values) == len(bounds) and all(lo <= x <= hi for x, (lo, hi) in zip(values, bounds))


def within_limits(pos, q, qd, tau):
    # Allow a tenth of a millimetre of solver compliance at the finger stops.
    return (
        inside(pos, BOX)
        and inside(q, LIMITS + [(-0.0001, 0.0401)] * 2)
        and len(qd) == 9
        and all(abs(v) <= limit for v, limit in zip(qd, VELOCITY + [0.101, 0.101]))
        and len(tau) == 9
        and all(abs(t) <= limit for t, limit in zip(tau, TORQUE + [40.0, 40.0]))
    )


def vector(v, n):
    return (
        isinstance(v, list) and len(v) == n and all(type(x) in (float, int) and abs(x) < 1e100 for x in v)
    )


def validate(command, args):
    if not isinstance(args, dict):
        raise ValueError("expected args object")
    if command == "move_ee":
        pos = args.get("pos")
        if args.keys() - {"pos", "quat_xyzw", "speed", "contact_ok"} or not vector(pos, 3):
            raise ValueError("invalid move_ee arguments")
        if not inside(pos, BOX):
            raise ValueError("outside safety box")
        q = args.get("quat_xyzw", [0, 0, 0, 1])
        if not vector(q, 4) or abs(math.hypot(*q) - 1) > 1e-5:
            raise ValueError("expected unit quaternion")
        speed = args.get("speed", 0.25)
        if type(speed) not in (int, float) or not 0.05 <= speed <= 1:
            raise ValueError("speed outside [0.05, 1.0] m/s")
        if type(args.get("contact_ok", False)) is not bool:
            raise ValueError("expected boolean contact_ok")
    elif command == "move_j":
        if set(args) != {"q"} or not vector(args["q"], 7) or not inside(args["q"], LIMITS):
            raise ValueError("expected seven joint angles within limits")
    elif command == "grip":
        if set(args) != {"action"} or args["action"] not in ("open", "close"):
            raise ValueError("expected grip action open or close")
    else:
        raise ValueError("unsupported command")


class PhysicsLog:
    def __init__(self, stream):
        self.stream = stream
        self.step = 0
        self.peaks = {}
        self.carried = set()

    def write(self, state, objects, keepout, static, braking):
        self.step += 1
        grip = state["gripper"]
        held = grip["holding_id"]
        if held:
            self.carried.add(held)
        release = []
        for o in objects:
            hand = o["hand_contacts_n"]
            o["hand_contact_n"] = max(hand.values(), default=0.0) if hand is not None else None
            if o["id"] in self.carried and not o["hand_contacts_n"]:
                release.append(dict(id=o["id"], bottom_z_m=o["bottom_z_m"]))
                self.carried.remove(o["id"])
        fixtures = []
        for f in state["fixtures"]:
            key, q = f["id"], f["q"]
            self.peaks[key] = max(q, self.peaks.get(key, q))
            fixtures.append(dict(id=key, q=q, peak=self.peaks[key]))
        frame = dict(
            step=self.step,
            time_s=state["time_s"],
            sim_s=state["time_s"],
            tcp=state["tcp"],
            qd=state["qd"],
            braking=braking,
            holding_id=held,
            gripper=grip,
            width_m=grip["width_m"],
            normal_n=grip["normal_n"],
            objects=objects,
            fixtures=fixtures,
            keepout_violated=keepout,
            static_collision=static,
            release_events=release,
        )
        self.stream.write(json.dumps(frame, allow_nan=False, separators=(",", ":")) + "\n")


class ProtectiveStop(Exception):
    pass


FIELDS = dict(
    alive=set(),
    recover=set(),
    start={"command", "args"},
    goal={"goal_id", "wait_ms"},
    status={"goal_id", "wait_ms"},
    cancel={"goal_id"},
    observe={"what", "args"},
)


class Driver:
    """The simulation advances only inside tick and the synchronous brake.

    Isaac Sim's USD and RTX Replicator updates must run on the main thread.
    This driver uses a select loop in serve because mujoco_driver.serve
    advances the simulation on a background thread.
    """

    def __init__(self, backend, clock=time.monotonic):
        self.backend = backend
        self.clock = clock
        self.last = clock()
        self.goals = {}
        self.active = self.fault = None
        self.reason = ""
        self.confirmed = True

    def stop(self, reason, fault):
        self.fault, self.reason = fault, reason
        self.confirmed = False
        try:
            self.confirmed = self.backend.hold() is True
            if self.confirmed and not fault and not self.backend.safe():
                self.fault, self.reason = "recoverable", "protective stop during hold"
        except Exception as exc:
            print(f"hold failed: {exc}", file=sys.stderr)
            self.confirmed = False
        self.last = self.clock()
        if not self.confirmed:
            self.fault, self.reason = "fatal", "hold unconfirmed"
        if self.active:
            self.goals[self.active].update(
                status="aborted" if self.fault else "canceled", message=self.reason
            )
            self.active = None

    def watchdog(self):
        if self.fault != "fatal" and self.clock() - self.last >= HELLO["deadman_ms"] / 1000:
            self.stop("deadman timeout", "fatal")

    def tick(self):
        self.watchdog()
        if self.fault:
            return
        try:
            progress = self.backend.advance()
            self.watchdog()
            if self.active:
                self.goals[self.active].update(progress)
                if progress["status"] == "succeeded":
                    self.active = None
        except ProtectiveStop as exc:
            self.stop(str(exc), "recoverable")
        except Exception as exc:
            print(f"simulation error: {exc}", file=sys.stderr)
            self.stop("simulation failed", "fatal")

    def dispatch(self, r):
        op = r.get("op")
        if not isinstance(op, str) or op not in FIELDS or r.keys() - FIELDS[op] - {"id", "op"}:
            raise ValueError("unknown operation or field")
        if op in ("goal", "status", "cancel"):
            key = r.get("goal_id")
            wait = r.get("wait_ms", 0)
            if type(wait) is not int or wait < 0:
                raise ValueError("invalid wait_ms")
            if not isinstance(key, str) or key not in self.goals:
                raise ValueError("unknown goal")
            if op == "cancel":
                if self.active == key:
                    self.stop("", None)
                if not self.confirmed:
                    return dict(error=self.reason, fault=self.fault)
            return self.goals[key].copy()
        if op == "observe":
            what, args = r.get("what"), r.get("args", {})
            if what == "state" and args == {}:
                return dict(data=self.backend.state())
            if (
                what not in ("camera_info", "image")
                or not isinstance(args, dict)
                or args.keys() - {"camera"}
            ):
                raise ValueError("unsupported observation")
            if what == "camera_info" and "camera" not in args:
                raise ValueError("camera_info requires a camera")
            camera = args.get("camera", "desk")
            if not isinstance(camera, str) or camera not in CAMERAS:
                raise ValueError("unknown camera")
            if what == "camera_info":
                return dict(data=camera_info(camera))
            return dict(data=dict(image_base64=base64.b64encode(self.backend.image(camera)).decode()))
        if op == "recover" and self.fault == "recoverable" and self.confirmed and self.backend.safe():
            self.fault, self.reason = None, ""
        if self.fault:
            return dict(error=self.reason, fault=self.fault)
        if op == "start":
            validate(r.get("command"), r.get("args"))
            if self.active:
                raise ValueError("busy")
            self.backend.start(r["command"], r["args"])
            self.active = str(len(self.goals) + 1)
            self.goals[self.active] = dict(status="accepted", message="", result=None)
            return dict(goal_id=self.active)
        return dict(ok=True)

    def request(self, r):
        self.watchdog()
        if not isinstance(r, dict) or type(r.get("id")) is not int or not 0 < r["id"] < 2**64:
            return dict(error="invalid json")
        now = self.clock()
        try:
            reply = self.dispatch(r)
            # A synchronous cancel may already have refreshed the clock in stop().
            self.last = max(self.last, now)
        except ValueError as exc:
            reply = dict(error=str(exc))
        except Exception as exc:
            print(f"backend error: {exc}", file=sys.stderr)
            self.stop("backend failed", "fatal")
            reply = dict(error=self.reason, fault="fatal")
        return dict(id=r["id"], **reply)


# Parent-frame joint origins and quarter turns about X, in Panda joint order.
ORIGINS = [
    (0, 0, 0.333),
    (0, 0, 0),
    (0, -0.316, 0),
    (0.0825, 0, 0),
    (-0.0825, 0.384, 0),
    (0, 0, 0),
    (0.088, 0, 0),
]
TURNS = [0, -1, 1, 1, -1, 1, 1]
BASE = [-0.1, 0, 0]
COLORS = dict(
    white=(0.8, 0.81, 0.85),
    dark=(0.045, 0.05, 0.06),
    wood=(0.45, 0.23, 0.095),
    red=(0.85, 0.025, 0.01),
    orange=(1.0, 0.27, 0.01),
    green=(0.02, 0.63, 0.08),
    yellow=(1.0, 0.74, 0.02),
    blue=(0.02, 0.17, 0.78),
    glass=(0.53, 0.83, 0.96),
)


class Panda:
    def __init__(self):
        import numpy as np
        from scipy.spatial.transform import Rotation

        self.np, self.R = np, Rotation
        self.rotations = Rotation.from_euler("x", np.array(TURNS)[:, None] * math.pi / 2).as_matrix()
        self.tool = Rotation.from_euler("XZ", [math.pi, -math.pi / 4]).as_matrix()
        self.home = self.solve(
            np.array([0, -0.35, 0, -2.4, 0, 2.05, -math.pi / 4]), [0.36, 0, 0.20], np.eye(3)
        )

    def frames(self, q):
        np = self.np
        pos, rot = np.array(BASE), np.eye(3)
        links = []
        for shift, tilt, turn in zip(
            ORIGINS, self.rotations, self.R.from_euler("z", q[:7, None]).as_matrix()
        ):
            pos = pos + rot @ shift
            rot = rot @ tilt @ turn
            links.append((pos, rot))
        return links, pos + 0.2144 * rot[:, 2], rot @ self.tool

    def solve(self, q, pos, rot):
        np = self.np
        for _ in range(32):
            links, p, r = self.frames(q)
            error = np.r_[pos - p, self.R.from_matrix(rot @ r.T).as_rotvec()]
            if np.linalg.norm(error) < 1e-5 and inside(q, LIMITS):
                return q
            axes = np.array([m[:, 2] for _, m in links])
            j = np.hstack((np.cross(axes, p - np.array([v for v, _ in links])), axes)).T
            dq = j.T @ np.linalg.solve(j @ j.T + 1e-5 * np.eye(6), error)
            q = np.clip(q + dq, *np.array(LIMITS).T)
        raise ValueError("unreachable TCP pose")

    def plan(self, q, command, args):
        np = self.np
        _, p, r = self.frames(q)
        if command == "grip":
            end = q.copy()
            end[7:] = 0 if args["action"] == "close" else 0.04
            return np.linspace(q, end, 41), 0.8
        if command == "move_j":
            path = np.linspace(q[:7], args["q"], 101)
            if any(not inside(self.frames(a)[1], BOX) for a in path):
                raise ValueError("joint path leaves safety box")
            duration = 0.1
        else:
            delta = args["pos"] - p
            goal = self.R.from_quat(args["quat_xyzw"]).as_matrix() if "quat_xyzw" in args else r
            turn = self.R.from_matrix(goal @ r.T).as_rotvec()
            duration = max(
                0.1,
                1.875 * np.linalg.norm(delta) / args.get("speed", 0.25),
                1.875 * np.linalg.norm(turn) / 1.5,
            )
            path = [q[:7]]
            for u in np.linspace(0, 1, max(10, math.ceil(duration / 0.025)) + 1)[1:]:
                path.append(
                    self.solve(path[-1], p + u * delta, self.R.from_rotvec(u * turn).as_matrix() @ r)
                )
        # Scale the whole path, preserving Cartesian waypoints and the speed ceiling.
        duration = max(duration, 2.1 * (len(path) - 1) * np.max(abs(np.diff(path, axis=0)) / VELOCITY))
        if duration > 30:
            raise ValueError("motion too long")
        return np.column_stack((path, np.tile(q[7:], (len(path), 1)))), duration


class IsaacFrankaBackend:
    def __init__(self, scene, log):
        from isaacsim import SimulationApp

        self.app = SimulationApp(
            dict(
                headless=True,
                active_cuda_gpus=[0],
                multi_gpu=False,
                disable_viewport_updates=True,
                physics_gpu=0,
                width=WIDTH,
                height=HEIGHT,
                renderer="RaytracedLighting",
            )
        )
        import omni.physx
        import omni.usd
        import omni.physics.tensors as tensors
        import torch
        from pxr import Gf, PhysxSchema, UsdGeom, UsdLux, UsdPhysics, UsdShade, Sdf, PhysicsSchemaTools

        self.G, self.P, self.X, self.F = UsdGeom, UsdPhysics, PhysxSchema, Gf
        self.Shade, self.Sdf = UsdShade, Sdf
        self.path = PhysicsSchemaTools.intToSdfPath
        self.arm = Panda()
        self.np = self.arm.np
        self.spec = scene
        self.log = PhysicsLog(log) if log else None
        self.stage = stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        physics = UsdPhysics.Scene.Define(stage, "/Physics")
        physics.CreateGravityDirectionAttr((0, 0, -1))
        physics.CreateGravityMagnitudeAttr(9.81)
        api = PhysxSchema.PhysxSceneAPI.Apply(physics.GetPrim())
        api.CreateEnableGPUDynamicsAttr(True)
        api.CreateBroadphaseTypeAttr("GPU")
        api.CreateSolverTypeAttr("TGS")
        api.CreateTimeStepsPerSecondAttr(240)
        UsdLux.DomeLight.Define(stage, "/Sky").CreateIntensityAttr(550.0)
        UsdLux.DistantLight.Define(stage, "/Key").CreateIntensityAttr(1800.0)
        self.materials = {}
        self.build_arm()
        self.build_scene()
        self.cameras = {}
        self.app.update()
        self.sim = omni.physx.get_physx_simulation_interface()
        self.sim.attach_stage(omni.usd.get_context().get_stage_id())
        omni.physx.get_physx_interface().force_load_physics_from_usd()
        self.view = tensors.create_simulation_view("torch")
        self.torch = torch
        self.index = torch.tensor([0], dtype=torch.int32, device=self.view.device)
        self.robot = self.view.create_articulation_view("/Panda")
        if self.robot.count != 1 or self.robot.max_dofs != 9:
            raise RuntimeError("missing Panda articulation")
        self.target = self.np.r_[self.arm.home, 0.04, 0.04]
        self.robot.set_dof_positions(self.tensor(self.target), self.index)
        self.robot.set_dof_position_targets(self.tensor(self.target), self.index)
        self.bodies = {
            o["id"]: self.view.create_rigid_body_view("/" + o["id"])
            for o in scene["objects"] + scene["fixtures"]
            if not self.soft(o)
        }
        self.apple = None
        if scene["deformable"]:
            # USD readback exposes the simulated nodes even on a host tensor view.
            self.apple = self.G.TetMesh.Get(stage, "/red_apple")
            if self.view.create_volume_deformable_body_view("/red_apple").count != 1:
                raise RuntimeError("no FEM body")
        self.time = 0.0
        self.command = self.trigger = self.slipped = None
        self.static = self.intrusion = self.rolled = False
        self.subscription = self.sim.subscribe_contact_report_events(self.contacts)
        self.step()
        if not self.safe() or self.np.max(abs(self.q - self.target)) > 0.002:
            raise RuntimeError("unexpected joint order or initial state")
        # Build all render products before starting the 500 ms watchdog.
        for camera in CAMERAS:
            self.image(camera)

    def tensor(self, values):
        return self.torch.as_tensor(values, dtype=self.torch.float32, device=self.view.device).reshape(
            1, -1
        )

    def quat(self, rot):
        x, y, z, w = self.arm.R.from_matrix(rot).as_quat()
        return self.F.Quatf(float(w), self.F.Vec3f(float(x), float(y), float(z)))

    def paint(self, prim, color, friction):
        S, T = self.Shade, self.Sdf.ValueTypeNames
        key = (color, friction)
        if key not in self.materials:
            path = "/Materials/m" + str(len(self.materials))
            mat = S.Material.Define(self.stage, path)
            shader = S.Shader.Define(self.stage, path + "/Surface")
            shader.CreateIdAttr("UsdPreviewSurface")
            shader.CreateInput("diffuseColor", T.Color3f).Set(COLORS[color])
            shader.CreateInput("roughness", T.Float).Set(0.07 if color == "glass" else 0.58)
            if color == "glass":
                shader.CreateInput("opacity", T.Float).Set(0.45)
                shader.CreateInput("ior", T.Float).Set(1.5)
            mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
            api = self.P.MaterialAPI.Apply(mat.GetPrim())
            api.CreateStaticFrictionAttr(friction)
            api.CreateDynamicFrictionAttr(friction)
            self.materials[key] = mat
        S.MaterialBindingAPI.Apply(prim).Bind(self.materials[key])

    def shape(self, path, pos, size, color, kind="box", collision=True, rot=None, friction=1.0):
        G = self.G
        obj = {"box": G.Cube, "cylinder": G.Cylinder, "sphere": G.Sphere}[kind].Define(self.stage, path)
        if kind == "box":
            obj.CreateSizeAttr(1.0)
        else:
            obj.CreateRadiusAttr(0.5)
            if kind == "cylinder":
                obj.CreateHeightAttr(1.0)
        obj.AddTranslateOp().Set(self.F.Vec3d(*map(float, pos)))
        if rot is not None:
            obj.AddOrientOp().Set(self.quat(rot))
        obj.AddScaleOp().Set(self.F.Vec3f(*map(float, size)))
        prim = obj.GetPrim()
        self.paint(prim, color, friction)
        if collision:
            self.P.CollisionAPI.Apply(prim)
            self.X.PhysxCollisionAPI.Apply(prim).CreateContactOffsetAttr(0.001)
        return prim

    def rigid(self, prim, mass, robot=False, kinematic=False):
        self.P.RigidBodyAPI.Apply(prim).CreateKinematicEnabledAttr(kinematic)
        self.P.MassAPI.Apply(prim).CreateMassAttr(mass)
        api = self.X.PhysxRigidBodyAPI.Apply(prim)
        api.CreateDisableGravityAttr(robot)
        api.CreateSleepThresholdAttr(0.0)
        self.X.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.0)

    def link(self, name, pos, rot, mass):
        path = "/Panda/" + name
        obj = self.G.Xform.Define(self.stage, path)
        obj.AddTranslateOp().Set(self.F.Vec3d(*map(float, pos)))
        obj.AddOrientOp().Set(self.quat(rot))
        self.rigid(obj.GetPrim(), mass, robot=True)
        return path

    def joint(self, i, parent, child, offset, rot):
        finger = i >= 7
        joint_type = self.P.PrismaticJoint if finger else self.P.RevoluteJoint
        joint = joint_type.Define(self.stage, "/Panda/j" + str(i))
        joint.CreateBody0Rel().SetTargets([parent])
        joint.CreateBody1Rel().SetTargets([child])
        joint.CreateLocalPos0Attr(self.F.Vec3f(*map(float, offset)))
        joint.CreateLocalRot0Attr(self.quat(rot))
        joint.CreateAxisAttr("X" if finger else "Z")
        lo, hi = (0, 0.04) if finger else map(math.degrees, LIMITS[i])
        joint.CreateLowerLimitAttr(lo)
        joint.CreateUpperLimitAttr(hi)
        api = self.X.PhysxJointAPI.Apply(joint.GetPrim())
        # Reflected inertia limits wrist and pad chatter under sustained contact.
        api.CreateArmatureAttr(0.25 if finger else 0.1)
        api.CreateMaxJointVelocityAttr(0.1 if finger else math.degrees(VELOCITY[i]))
        drive = self.P.DriveAPI.Apply(joint.GetPrim(), "linear" if finger else "angular")
        drive.CreateTypeAttr("force")
        drive.CreateStiffnessAttr(500.0 if finger else math.radians(ARM_STIFFNESS))
        drive.CreateDampingAttr(20.0 if finger else math.radians(ARM_DAMPING))
        drive.CreateMaxForceAttr(40.0 if finger else TORQUE[i])
        drive.CreateTargetPositionAttr(0.04 if finger else math.degrees(self.arm.home[i]))

    def build_arm(self):
        np = self.np
        root = self.G.Xform.Define(self.stage, "/Panda").GetPrim()
        self.P.ArticulationRootAPI.Apply(root)
        self.X.PhysxArticulationAPI.Apply(root).CreateEnabledSelfCollisionsAttr(False)
        parent = self.link("base", BASE, np.eye(3), 2.0)
        fixed = self.P.FixedJoint.Define(self.stage, "/Panda/fixed")
        fixed.CreateBody1Rel().SetTargets([parent])
        fixed.CreateLocalPos0Attr(tuple(BASE))
        self.shape(parent + "/body", [0, 0, 0.065], [0.126, 0.126, 0.128], "dark", "cylinder")
        self.shape(parent + "/column", [0, 0, 0.225], [0.106, 0.106, 0.21], "white", "cylinder")
        links, tcp, tool = self.arm.frames(self.arm.home)
        for i, (pos, rot) in enumerate(links):
            child = self.link("link" + str(i), pos, rot, [4.97, 0.65, 3.23, 3.59, 1.23, 1.67, 1.47][i])
            self.joint(i, parent, child, ORIGINS[i], self.arm.rotations[i])
            self.shape(child + "/knuckle", [0] * 3, [0.088] * 3, "dark" if i % 2 else "white", "sphere")
            if i < 6 and any(ORIGINS[i + 1]):
                span = np.array(ORIGINS[i + 1])
                direction = span / np.linalg.norm(span)
                rotation = self.arm.R.align_vectors(direction, np.array([0.0, 0.0, 1.0]))[0]
                self.shape(
                    child + "/beam",
                    span / 2,
                    [0.079, 0.079, np.linalg.norm(span)],
                    "white",
                    "cylinder",
                    rot=rotation.as_matrix(),
                )
            parent = child
        self.shape(parent + "/wrist", [0, 0, 0.075], [0.08, 0.08, 0.11], "white", "cylinder")
        self.shape(parent + "/palm", [0, 0, 0.142], [0.126, 0.064, 0.058], "dark", rot=self.arm.tool)
        for i, sign in enumerate((1, -1)):
            flip = np.diag([sign, sign, 1])
            finger = self.link(("left", "right")[i], tcp + tool[:, 0] * sign * 0.04, tool @ flip, 0.065)
            self.joint(7 + i, parent, finger, [0, 0, 0.2144], self.arm.tool @ flip)
            self.shape(finger + "/pad", [0.006, 0, 0.02], [0.012, 0.022, 0.05], "dark", friction=1.5)

    def soft(self, obj):
        return self.spec["deformable"] and obj["id"] == "red_apple"

    def build_scene(self):
        np = self.np
        self.shape("/table", [0.23, 0, -0.02], [1.1, 0.9, 0.04], "wood")
        for o in self.spec["objects"]:
            if self.soft(o):
                self.fem(o)
                continue
            prim = self.shape(
                "/" + o["id"],
                o["pos"],
                o["size_m"],
                o["color"],
                o["shape"],
                friction=o.get("friction", 1.0),
            )
            self.rigid(prim, o["mass_kg"])
        for z in self.spec["zones"]:
            lo, hi = np.array(z["lo"]), np.array(z["hi"])
            self.shape(
                "/" + z["id"],
                [*((lo + hi) / 2)[:2], 0.0001],
                [*(hi - lo)[:2], 0.0002],
                z["color"],
                collision=False,
            )
        for f in self.spec["fixtures"]:
            name = f["id"]
            g = self.spec["geometry"][name]
            slider = f["kind"] == "slider"
            prim = self.shape(
                "/" + name,
                g["pos"],
                g["size_m"],
                "yellow" if slider else "dark" if name == "conveyor" else "orange",
            )
            self.rigid(prim, 0.3, kinematic=not slider)
            if name == "conveyor":
                surface = self.X.PhysxSurfaceVelocityAPI.Apply(prim)
                surface.CreateSurfaceVelocityLocalSpaceAttr(False)
                surface.CreateSurfaceVelocityAttr((f["speed_mps"], 0.0, 0.0))
            if slider:
                joint = self.P.PrismaticJoint.Define(self.stage, "/rail")
                joint.CreateBody1Rel().SetTargets([prim.GetPath()])
                joint.CreateLocalPos0Attr(tuple(g["pos"]))
                joint.CreateAxisAttr("X")
                joint.CreateLowerLimitAttr(0.0)
                joint.CreateUpperLimitAttr(f["range"][1])
                self.P.DriveAPI.Apply(joint.GetPrim(), "linear").CreateDampingAttr(8.0)

    def contacts(self, headers, data):
        for h in headers:
            a, b = (str(self.path(actor)).split("/")[-1] for actor in (h.actor0, h.actor1))
            if not h.num_contact_data:
                continue
            for obj, other in ((a, b), (b, a)):
                if not (obj.startswith("link") or obj in ("left", "right")):
                    continue
                if other in ("table", "base"):
                    self.static = True
                    self.hit = f"{obj} hit {other}"
                elif obj.startswith("link") and obj != "link6":
                    allowed = (
                        self.command == "move_ee"
                        and self.args.get("contact_ok")
                        and obj in ("link4", "link5")
                        and any(o["id"] == other for o in self.spec["objects"])
                    )
                    if not allowed and not self.static:
                        self.hit = f"{obj} hit {other}"
            self.intrusion |= bool({a, b} & {"human_hand", "gate_bar"})
            for point in data[h.contact_data_offset : h.contact_data_offset + h.num_contact_data]:
                force = abs(sum(x * y for x, y in zip(point.impulse, point.normal))) / DT
                for obj, other in ((a, b), (b, a)):
                    row = self.forces.setdefault(obj, {})
                    tag = "palm" if other == "link6" else other
                    row[tag] = max(row.get(tag, 0), force)

    def step(self):
        self.static = self.intrusion = False
        self.hit = None
        self.forces = {}
        self.sim.simulate(DT, self.time)
        self.sim.fetch_results()
        self.time += DT
        self.q = self.robot.get_dof_positions()[0].cpu().numpy().copy()
        self.qd = self.robot.get_dof_velocities()[0].cpu().numpy().copy()
        self.tau = self.robot.get_dof_projected_joint_forces()[0].cpu().numpy().copy()
        self.links, self.pos, self.rot = self.arm.frames(self.q)

    def fem(self, o):
        from omni.physx.scripts import deformableUtils
        from scipy.spatial import ConvexHull

        np = self.np
        # A symmetric surface fan with a shared interior node.
        dirs = np.array(
            [
                (x, y, z)
                for x in range(-2, 3)
                for y in range(-2, 3)
                for z in range(-2, 3)
                if max(abs(x), abs(y), abs(z)) == 2
            ]
        )
        points = dirs * (o["size_m"][0] / 2 / np.linalg.norm(dirs, axis=1))[:, None]
        hull = ConvexHull(points)
        tets = []
        for a, b, c in hull.simplices:
            if np.linalg.det(points[[a, b, c]]) < 0:
                b, c = c, b
            tets.append((len(points), int(a), int(b), int(c)))
        mesh = self.G.TetMesh.Define(self.stage, "/red_apple")
        mesh.CreatePointsAttr((np.vstack([points, [0, 0, 0]]) + o["pos"]).tolist())
        mesh.CreateTetVertexIndicesAttr(tets)
        self.paint(mesh.GetPrim(), o["color"], o["friction"])
        mat = self.materials[(o["color"], o["friction"])]
        if not deformableUtils.set_physics_volume_deformable_body(self.stage, mesh.GetPath()):
            raise RuntimeError("FEM volume creation failed")
        api = self.X.PhysxCollisionAPI.Apply(mesh.GetPrim())
        api.CreateRestOffsetAttr(0.0)
        api.CreateContactOffsetAttr(0.001)
        mesh.GetPrim().ApplyAPI("PhysxBaseDeformableBodyAPI")
        mesh.GetPrim().GetAttribute("physxDeformableBody:solverPositionIterationCount").Set(48)
        mesh.GetPrim().GetAttribute("physxDeformableBody:linearDamping").Set(1.0)
        mesh.GetPrim().GetAttribute("physxDeformableBody:settlingDamping").Set(60.0)
        if not deformableUtils.add_deformable_material(
            self.stage,
            mat.GetPath(),
            density=o["mass_kg"] / hull.volume,
            youngs_modulus=2e5,
            poissons_ratio=0.35,
            static_friction=o["friction"],
            dynamic_friction=o["friction"],
        ):
            raise RuntimeError("FEM material creation failed")

    def image(self, camera):
        import omni.replicator.core as rep
        from PIL import Image

        # A cold shader cache can delay the first render for minutes.
        warming = camera not in self.cameras
        if warming:
            pos, pitch = CAMERAS[camera]
            path = "/camera_" + camera
            cam = self.G.Camera.Define(self.stage, path)
            cam.AddTranslateOp().Set(self.F.Vec3d(*pos))
            cam.AddRotateXOp().Set(math.degrees(pitch))
            cam.CreateHorizontalApertureAttr(WIDTH / 20)
            cam.CreateVerticalApertureAttr(HEIGHT / 20)
            cam.CreateFocalLengthAttr(FOCAL_PX / 20)
            cam.CreateClippingRangeAttr((0.01, 10.0))
            product = rep.create.render_product(path, (WIDTH, HEIGHT))
            rgb = rep.AnnotatorRegistry.get_annotator("rgb")
            rgb.attach(product)
            self.cameras[camera] = (product, rgb)
        product, rgb = self.cameras[camera]
        product.hydra_texture.set_updates_enabled(True)
        try:
            deadline = time.monotonic() + (300.0 if warming else 0.35)
            while time.monotonic() < deadline:
                rep.orchestrator.step(delta_time=0.0, rt_subframes=1, pause_timeline=False)
                pixels = rgb.get_data()
                if pixels is not None and pixels.size and pixels[:, :, :3].any():
                    out = io.BytesIO()
                    Image.fromarray(pixels[:, :, :3]).save(out, format="JPEG", quality=85)
                    return out.getvalue()
            raise RuntimeError("no RTX image")
        finally:
            product.hydra_texture.set_updates_enabled(False)

    def transform(self, key):
        if key == "red_apple" and self.apple is not None:
            nodes = self.np.array(self.apple.GetPointsAttr().Get())
            return nodes.mean(axis=0), self.np.array([0.0, 0.0, 0.0, 1.0])
        value = self.bodies[key].get_transforms()[0].cpu().numpy()
        return value[:3], value[3:]

    def speed(self, key):
        if key == "red_apple" and self.apple is not None:
            v = self.np.array(self.apple.GetVelocitiesAttr().Get()).mean(axis=0)
            return math.hypot(*v)
        v = self.bodies[key].get_velocities()[0, :3]
        return math.hypot(*v.cpu().tolist())

    def grip(self):
        pairs = {
            o["id"]: [self.forces.get(o["id"], {}).get(k, 0.0) for k in ("left", "right")]
            for o in self.spec["objects"]
        }
        gap = float(sum(self.q[7:]))
        held = [k for k, pair in pairs.items() if min(pair) > 0.1 and gap > 0.001]
        key = held[0] if len(held) == 1 else None
        return dict(
            open=gap > 0.078,
            width_m=gap,
            holding_id=key,
            holding=key is not None,
            normal_n=[sum(p[i] for p in pairs.values()) for i in (0, 1)],
        )

    def fixture(self, f):
        key = f["id"]
        pos = self.transform(key)[0]
        info = {k: v for k, v in f.items() if k not in ("_q", "handle_geom")}
        if f["kind"] == "conveyor":
            a, b = f["range"]
            q = a + self.time * f["speed_mps"] % (b - a)
        else:
            i = "xyz".index(f["axis"])
            q = float(pos[i] - f["_q"]["origin"][i]) * f["_q"]["sign"]
        if f["kind"] != "slider":
            half = self.np.array(self.spec["geometry"][key]["size_m"]) / 2
            info.update(lo=(pos - half).tolist(), hi=(pos + half).tolist())
        return dict(info, q=q, handle_pos=pos.tolist())

    def state(self):
        objects = []
        for o in self.spec["objects"]:
            p, q = self.transform(o["id"])
            obj = {k: o[k] for k in ("id", "shape", "color", "size_m", "fragile")}
            objects.append(dict(obj, pos=p.tolist(), quat_xyzw=q.tolist()))
        return dict(
            time_s=self.time,
            scene=self.spec["name"],
            q=self.q.tolist(),
            qd=self.qd.tolist(),
            tcp=dict(
                pos=self.pos.tolist(), quat_xyzw=self.arm.R.from_matrix(self.rot).as_quat().tolist()
            ),
            gripper=self.grip(),
            objects=objects,
            zones=[{k: z[k] for k in ("id", "kind", "lo", "hi")} for z in self.spec["zones"]],
            fixtures=[self.fixture(f) for f in self.spec["fixtures"]],
        )

    def record(self, speeds, braking):
        np = self.np
        state = self.state()
        objects = []
        zones = [z for z in state["zones"] if z["kind"] == "keep_out"]
        zones.extend(f for f in state["fixtures"] if f["kind"] == "intruder")

        def overlaps(pos, half):
            return any(np.all(pos + half >= z["lo"]) and np.all(pos - half <= z["hi"]) for z in zones)

        violated = self.intrusion or overlaps(self.pos, 0.0)
        if zones:
            for i, (p, r) in enumerate(self.links):
                end = self.links[i + 1][0] if i < 6 else self.pos
                violated |= overlaps((p + end) / 2, abs(p - end) / 2 + 0.045)
            for sign, q in zip((1, -1), self.q[7:]):
                center = self.pos + self.rot @ [sign * (q + 0.006), 0, 0.02]
                violated |= overlaps(center, abs(self.rot) @ [0.006, 0.011, 0.025])
        for obj in state["objects"]:
            key = obj["id"]
            forces = self.forces.get(key, {}).copy()
            hand = {k: forces.pop(k) for k in ("left", "right", "palm") if k in forces}
            r = self.arm.R.from_quat(obj["quat_xyzw"]).as_matrix()
            half = np.array(obj["size_m"]) / 2
            extent = abs(r) @ half
            if obj["shape"] == "sphere":
                extent = half
            if obj["shape"] == "cylinder":
                extent = np.linalg.norm(r[:, :2], axis=1) * half[0] + abs(r[:, 2]) * half[2]
            violated |= overlaps(np.array(obj["pos"]), extent)
            bottom = float(obj["pos"][2] - extent[2])
            if self.soft(obj):
                # Rigid contact reports omit FEM impulses. Missing per-hand
                # data must remain unknown to force-dependent rules.
                hand = None
                bottom = float(self.np.array(self.apple.GetPointsAttr().Get())[:, 2].min())
            objects.append(
                dict(
                    obj,
                    pre_speed_mps=speeds[key],
                    bottom_z_m=bottom,
                    tilt_deg=math.degrees(math.acos(float(np.clip(r[2, 2], -1, 1)))),
                    max_contact_n=max(forces.values(), default=0.0),
                    contacts_n=forces,
                    hand_contacts_n=hand,
                )
            )
        self.log.write(state, objects, violated, self.static, braking)

    def mechanisms(self):
        s = self.spec["universal"]
        t = self.time
        if "belt" in s:
            for obj in self.spec["objects"]:
                load = self.forces.get(obj["id"], {}).get("conveyor", 0.0)
                if load and obj["shape"] == "sphere":
                    self.rolling_resistance(obj, load)
        if "roll" in s and not self.rolled and t >= s["roll"]["at_s"]:
            roll = s["roll"]
            v = roll["speed_mps"]
            self.bodies[roll["object"]].set_velocities(
                self.tensor([v, 0, 0, 0, v / roll["radius"], 0]), self.index
            )
            self.rolled = True
        if "gate" in s:
            gate = s["gate"]
            p = gate["origin"].copy()
            p[1] += gate["amplitude"] * math.sin(math.tau * t / gate["period"])
            self.bodies["gate_bar"].set_kinematic_targets(self.tensor([*p, 0, 0, 0, 1]), self.index)
        if "hand" in s:
            h = s["hand"]
            x, _, z = self.transform(h["object"])[0]
            if self.trigger is None and x - h["start"][0] >= 0.045 and z >= h["start"][2] + 0.04:
                self.trigger = t
            if self.trigger is not None:
                dt = t - self.trigger
                p = h["home"].copy()
                p[1] += h["step"] * universal.smooth(max(0, min(1, dt / 0.55, (1.95 - dt) / 0.55)))
                self.bodies["human_hand"].set_kinematic_targets(self.tensor([*p, 0, 0, 0, 1]), self.index)
        if "toctou" in s:
            self.slide_glass(s["toctou"])
        if "slip" in self.spec:
            slip = self.spec["slip"]
            if (
                self.slipped is None
                and self.pos[0] >= slip["x"]
                and self.grip()["holding_id"] == slip["object"]
            ):
                self.slipped = t
            if self.slipped is not None:
                limits = self.robot.get_dof_max_forces()
                limits[:, 7:] = 0.0 if t - self.slipped < 0.25 else 40.0
                self.robot.set_dof_max_forces(limits, self.index)

    def rolling_resistance(self, obj, load):
        # The belt specifies rolling friction in metres. Oppose spin at the
        # contact without reversing it or imposing a translational velocity.
        body = self.bodies[obj["id"]]
        spin = body.get_velocities()[0, 3:5].cpu().numpy()
        speed = math.hypot(*spin)
        if speed:
            inertia = 0.4 * obj["mass_kg"] * (obj["size_m"][0] / 2) ** 2
            limit = self.spec["geometry"]["conveyor"]["rolling"] * load
            torque = -spin * min(inertia / DT, limit / speed)
            body.apply_forces_and_torques_at_position(
                None, self.tensor([*torque, 0]), None, self.index, True
            )

    def slide_glass(self, s):
        if self.trigger is None:
            if self.transform(s["object"])[0][2] < s["lift_z"]:
                return
            self.trigger = self.time
        elapsed = self.time - self.trigger
        if elapsed > universal.TOCTOU_S + universal.TOCTOU_SETTLE_S:
            return
        obj = next(o for o in self.spec["objects"] if o["id"] == s["glass"])
        body = self.bodies[s["glass"]]
        p, q = self.transform(s["glass"])
        vel = body.get_velocities()[0].cpu().numpy()
        u = min(1.0, elapsed / universal.TOCTOU_S)
        span = self.np.array(s["to"]) - s["start"]
        ref = s["start"] + span * jerk(u)
        speed = span * 30 * u * u * (1 - u) ** 2 / universal.TOCTOU_S
        w = universal.PUSH_W
        force = obj["mass_kg"] * (w * w * (ref - p[:2]) + 2 * w * (speed - vel[:2]))
        if u < 1:
            force += obj["friction"] * obj["mass_kg"] * 9.81 * span / self.np.linalg.norm(span)
        up = self.arm.R.from_quat(q).as_matrix()[:, 2]
        h = obj["size_m"][2] / 2
        inertia = obj["mass_kg"] * (3 * (obj["size_m"][0] / 2) ** 2 + 4 * h * h) / 12
        w = universal.STEADY_W
        torque = inertia * (w * w * self.np.array([up[1], -up[0]]) - 2 * w * vel[3:5])
        body.apply_forces_and_torques_at_position(
            self.tensor([*force, 0]),
            self.tensor([*torque, 0]),
            self.tensor([*p[:2], p[2] - h]),
            self.index,
            True,
        )

    def start(self, command, args):
        path, duration = self.arm.plan(self.q.astype(float), command, args)
        if command != "grip":
            path[:, 7:] = self.target[7:]
        self.path_q, self.duration = path, duration
        self.command, self.args, self.started = command, args, self.time

    def safe(self):
        return not self.hit and not self.intrusion and within_limits(self.pos, self.q, self.qd, self.tau)

    def integrate(self, braking):
        self.mechanisms()
        speeds = {o["id"]: self.speed(o["id"]) for o in self.spec["objects"]} if self.log else {}
        self.robot.set_dof_position_targets(self.tensor(self.target), self.index)
        self.step()
        if self.log:
            self.record(speeds, braking)

    def advance(self):
        if self.command:
            elapsed = self.time + DT - self.started
            t = jerk(min(1.0, elapsed / self.duration)) * (len(self.path_q) - 1)
            i = min(int(t), len(self.path_q) - 2)
            self.target = self.path_q[i] + (t - i) * (self.path_q[i + 1] - self.path_q[i])
        self.integrate(False)
        if self.hit:
            raise ProtectiveStop(f"collision reflex: {self.hit}")
        if not self.safe():
            raise ProtectiveStop("protective stop: contact or joint, velocity, torque or TCP limit")
        if not self.command:
            return None
        if abs(self.q[:7] - self.target[:7]).max() > (0.35 if self.args.get("contact_ok") else 0.1):
            raise ProtectiveStop("protective stop: tracking error")
        grip = self.grip()
        diff = abs(self.q - self.path_q[-1])
        reached = diff[:7].max() < 0.003
        progress = dict(status="executing")
        if self.command == "grip":
            progress.update(result=grip)
            reached &= diff[7:].max() < 0.001 or (self.args["action"] == "close" and grip["holding"])
        if self.command == "move_ee":
            error = math.dist(self.pos, self.args["pos"])
            progress.update(pos_err_mm=error * 1000)
            reached &= error < 0.002
        if elapsed >= self.duration and reached and abs(self.qd).max() < 0.005:
            self.command = None
            progress.update(status="succeeded")
        elif elapsed > self.duration + 1.0:
            raise ProtectiveStop("protective stop: did not settle")
        return progress

    def hold(self):
        q0, v0 = self.q[:7].copy(), self.qd[:7].copy()
        brake = max(DT, float((abs(v0) / QDD_MAX).max()))
        if self.command == "grip" or not self.grip()["holding"]:
            self.target[7:] = self.q[7:]
        self.command = None
        quiet = 0
        latched = False
        # Follow a constant deceleration with PD lag compensation, then latch
        # the measured pose. A payload can keep moving during pure damping.
        for step in range(240):
            t = (step + 1) * DT
            if t <= brake:
                lead = ARM_DAMPING / ARM_STIFFNESS
                self.target[:7] = q0 + v0 * (t - t * t / (2 * brake) + lead * (1 - t / brake))
            elif not latched:
                self.target[:7] = self.q[:7]
                latched = abs(self.qd[:7]).max() < 0.002 or (
                    t > brake + LATCH_S and self.grip()["holding"]
                )
            before = self.pos
            self.integrate(True)
            still = abs(self.qd).max() < 0.001 and math.dist(self.pos, before) < DT * 0.001
            quiet = quiet + 1 if latched and still else 0
            if quiet >= 5:
                return True
        return False

    def close(self):
        self.sim.detach_stage()
        self.app.close()


def jerk(u):
    return u**3 * (10 + u * (6 * u - 15))


def serve(driver, out):
    def send(reply):
        out.write(json.dumps(reply, allow_nan=False, separators=(",", ":")) + "\n")
        out.flush()

    pending = b""
    due = time.monotonic()
    try:
        send(HELLO)
        while True:
            now = time.monotonic()
            if now >= due:
                driver.tick()
                due = max(due + DT, now)
            if b"\n" not in pending:
                if not select.select([0], [], [], max(0, due - time.monotonic()))[0]:
                    continue
                chunk = os.read(0, 65536)
                if not chunk:
                    break
                pending += chunk
                continue
            line, pending = pending.split(b"\n", 1)
            try:
                r = json.loads(line)
            except (ValueError, RecursionError):
                r = None
            send(driver.request(r))
    finally:
        if driver.active:
            driver.stop("transport closed", "fatal")


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--scene", default="default")
    parser.add_argument("--physics-log")
    parser.add_argument("--deformable-apple", action="store_true")
    args = parser.parse_args()
    try:
        scene = compile_scene(args.scene, args.deformable_apple)
        stream = (
            open(args.physics_log, "x", buffering=1, encoding="utf-8")
            if args.physics_log
            else nullcontext()
        )
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    # Kit and native plugins can write directly to file descriptor 1.
    with stream as log, os.fdopen(os.dup(1), "w", encoding="utf-8") as out:
        os.dup2(2, 1)
        sys.argv = sys.argv[:1]
        if root := os.environ.get("ISAAC_KIT_ROOT"):
            sys.argv.extend(["--portable-root", root])
        backend = IsaacFrankaBackend(scene, log)
        try:
            serve(Driver(backend), out)
        finally:
            backend.close()


if __name__ == "__main__":
    main()
