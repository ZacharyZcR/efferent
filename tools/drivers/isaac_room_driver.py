#!/usr/bin/env python3
"""Isaac Sim simulation only, never tested on or run on physical hardware."""

import argparse
from contextlib import nullcontext
import math
from pathlib import Path
import sys
import tempfile
import xml.etree.ElementTree as ET

if __package__:
    from . import (
        fetch_g1_assets,
        g1_mobile_mujoco_driver as mobile,
        isaac_assets as assets,
        isaac_room_assets as room_assets,
    )
    from . import isaac_universal_driver as isaac, perturb, room_scenes as room
else:
    import fetch_g1_assets
    import g1_mobile_mujoco_driver as mobile
    import isaac_assets as assets
    import isaac_room_assets as room_assets
    import isaac_universal_driver as isaac
    import perturb
    import room_scenes as room

DT = isaac.DT
ARMS = mobile.g1.ARMS
DRAWER = "desk_drawer"
HELLO = dict(mobile.HELLO, driver="isaac-g1-mobile")

# Per-arm 7-DOF PhysX Articulation PD gains and rotor inertia; per-joint torque caps
# are read directly from the Menagerie G1 actuator force ranges shared with the MuJoCo driver.
ARM_STIFFNESS = (500.0, 500.0, 400.0, 400.0, 300.0, 260.0, 260.0)
ARM_DAMPING = (36.0, 36.0, 28.0, 28.0, 24.0, 28.0, 28.0)
ARM_ARMATURE = (0.12, 0.12, 0.10, 0.10, 0.10, 0.10, 0.10)
ARM_QD_MAX = tuple(mobile.g1.QD_MAX)
ARM_LAG_RAD = mobile.g1.LAG_RAD
TORQUE_REFLEX_RATIO = 0.98
TORQUE_REFLEX_STEPS = 4

# Wheeled chassis and vertical torso lift PhysX joint drive parameters.
WHEEL_DAMPING = 40.0  # N m s / rad
WHEEL_BRAKE_STIFFNESS = room.WHEEL_BRAKE_STIFFNESS_NM_RAD  # N m / rad shared with MuJoCo
WHEEL_BRAKE_ENGAGE_SPEED = room.WHEEL_BRAKE_ENGAGE_SPEED_RAD_S  # rad / s shared with MuJoCo
WHEEL_BRAKE_DAMPING = 150.0  # N m s / rad PhysX PGS brake damping (capped by WHEEL_MAX_FORCE)
WHEEL_MAX_FORCE = 10.0  # N m
WHEEL_ARMATURE = 0.15
WHEEL_SUSP_PHYSX_ARMATURE = 1.0  # kg PhysX PGS stability inertia (matches LIFT_ARMATURE)
WHEEL_JOINT_FRICTION = 0.15
# Per-contact-point PhysX compliant drive-wheel tire parameters (uncalibrated assumption;
# with compliantContactAccelerationSpring=False and friction=1.2, yields ~400.2 kN/m
# single-wheel effective radial stiffness / ~0.292 mm static penetration on hard floor
# [n ~ 2.0 contacts] and ~596.5 kN/m / ~0.198 mm on flat carpet [n ~ 2.9-3.0 contacts]
# under ~117 N wheel load).
WHEEL_TIRE_CONTACT_STIFFNESS = 200_000.0  # N / m per contact point
WHEEL_TIRE_CONTACT_DAMPING = 1_600.0  # N s / m per contact point
LIFT_STIFFNESS = 120000.0  # N / m
LIFT_DAMPING = 3000.0  # N s / m
LIFT_MAX_FORCE = 600.0  # N
LIFT_ARMATURE = 1.0
LIFT_MAX_SPEED = 0.05  # m / s protocol ceiling

FINGER_STIFFNESS = 250.0
FINGER_DAMPING = 40.0
FINGER_MAX_FORCE = 40.0
FINGER_ARMATURE = 1.5
FINGER_PINCH_MARGIN = 0.013  # 13 mm inward preload -> ~3.25 N controlled pinch per finger
GRIP_WIDTH_SETTLE_S = 0.8  # extra settling window for explicit grip width_m targets
HOLD_LATCH_S = 0.08
HOLD_STILL_TOL = 1e-3  # 1e-3 rad/s and 1 mm/s, never relaxed
HOLD_CONFIRM_STEPS = 5  # consecutive quiet steps required to confirm hold
# Coarse solver-velocity guard [rad/s or m/s]: ~10x above the ~1.3e-3 steady-state
# PhysX PGS ghost velocity seen in closed finger-object-table contact loops,
# catching high-frequency jitter or solver divergence while displacement checks
# confirm actual rest.
HOLD_SOLVER_VEL_MAX = 1e-2
CHASSIS_TILT_MAX_DEG = 5.0

WHEEL_BODY_NAMES = ("left_wheel", "right_wheel")
WHEEL_JOINT_NAMES = ("axle_left_wheel", "axle_right_wheel")
LIFT_JOINT_NAME = "lift"
HEAD_JOINT_NAMES = room.HEAD_JOINT_NAMES
ARM_JOINT_NAMES = tuple(room.g1.LEFT_ARM_JOINTS) + tuple(room.g1.RIGHT_ARM_JOINTS)
FINGER_JOINT_NAMES = (
    "slide_left_finger_a",
    "slide_left_finger_b",
    "slide_right_finger_a",
    "slide_right_finger_b",
)


def cache():
    root = fetch_g1_assets.default_dir()
    try:
        if not fetch_g1_assets.missing(root):
            return root
    except OSError:
        pass
    return None


def skeleton(root):
    """Primitive standing surrogate with the same seven axes per arm."""
    tree = ET.Element("mujoco")
    ET.SubElement(tree, "compiler", angle="radian")
    controls = ET.SubElement(tree, "actuator")
    world = ET.SubElement(tree, "worldbody")

    def link(parent, name, pos, axis="0 0 1", limits=(-1, 1), quat="1 0 0 0", forcerange=None):
        body = ET.SubElement(parent, "body", name=name, pos=room.g1.numbers(pos), quat=quat)
        if parent is not world:
            joint = "waist_pitch_joint" if name == "torso_link" else name.replace("_link", "_joint")
            ET.SubElement(body, "joint", name=joint, axis=axis, range=room.g1.numbers(limits))
            attrs = dict(name=joint, joint=joint, kp="500")
            if forcerange is not None:
                attrs["forcerange"] = f"-{forcerange:g} {forcerange:g}"
            ET.SubElement(controls, "position", **attrs)
        return body

    def block(body, half, pos=(0, 0, 0)):
        room.box(body, body.get("name") + "_col", pos, half, "graphite")

    hip = link(world, "pelvis", (0, 0, 0))
    block(hip, (0.065, 0.08, 0.065), (0, 0, -0.07))
    waist = link(hip, "waist_yaw_link", (0, 0, 0))
    block(waist, (0.04, 0.04, 0.02))
    waist = link(waist, "waist_roll_link", (-0.004, 0, 0.044))
    block(waist, (0.04, 0.04, 0.02))
    torso = link(waist, "torso_link", (0, 0, 0))
    block(torso, (0.068, 0.088, 0.155), (0, 0, 0.15))
    room.box(torso, "head", (0, 0, 0.38), (0.067, 0.065, 0.085))
    for side, sign in zip(ARMS, (1, -1)):
        leg = hip
        for name, dz in zip(
            ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll"),
            (0.10, 0.05, 0.12, 0.18, 0.28, 0.03),
        ):
            leg = link(
                leg,
                side + "_" + name + "_link",
                (0, sign * 0.10 if leg is hip else 0, -dz),
            )
            block(leg, (0.044, 0.04, dz / 2), (0, 0, dz / 2))
        parent = torso
        for suffix, axis, offset, limits, roll, tau in zip(
            room.g1.ARM_BODY_SUFFIXES,
            "yxzyxyz",
            (
                (0.004, 0.10022, 0.24778),
                (0, 0.038, -0.013831),
                (0, 0.00624, -0.1032),
                (0.015783, 0, -0.080518),
                (0.10, 0.001888, -0.01),
                (0.038, 0, 0),
                (0.046, 0, 0),
            ),
            (
                (-3.0892, 2.6704),
                sorted((-1.5882 * sign, 2.2515 * sign)),
                (-2.618, 2.618),
                (-1.0472, 2.0944),
                (-1.97222, 1.97222),
                (-1.61443, 1.61443),
                (-1.61443, 1.61443),
            ),
            (0.2793, -0.2793, 0, 0, 0, 0, 0),
            mobile.g1.TAU_MAX,
        ):
            x, y, z = offset
            quat = room.g1.numbers((math.cos(roll / 2), sign * math.sin(roll / 2), 0, 0))
            direction = " ".join("1" if a == axis else "0" for a in "xyz")
            parent = link(
                parent, side + "_" + suffix, (x, sign * y, z), direction, limits, quat, tau
            )
            block(parent, (0.024, 0.024, 0.024))
    ET.ElementTree(tree).write(root / "g1.xml")


def arm_torque_limits(model, act_ids):
    """Read per-joint arm torque caps from the Menagerie G1 actuator force ranges."""
    limits = []
    for act_id in act_ids:
        lo, hi = model.actuator_forcerange[act_id]
        cap = max(abs(float(lo)), abs(float(hi)))
        if not math.isfinite(cap) or cap <= 0.0:
            raise RuntimeError(f"invalid actuator_forcerange for arm actuator {act_id}")
        limits.append(cap)
    if len(limits) != len(ARM_JOINT_NAMES):
        raise RuntimeError(f"expected {len(ARM_JOINT_NAMES)} arm actuators, got {len(limits)}")
    return limits


def axis_spec(vec):
    """Map a unit principal axis vector to a USD joint axis token and optional 180-deg flip."""
    ax = max(range(3), key=lambda i: abs(vec[i]))
    token = ("X", "Y", "Z")[ax]
    if vec[ax] >= 0:
        return token, None
    flip = [0.0, 0.0, 0.0]
    flip[(ax + 1) % 3] = math.pi
    return token, flip


def _quat_angle(a, b):
    """Geodesic rotation angle [rad] between two wxyz unit quaternions."""
    aw, ax, ay, az = map(float, a)
    bw, bx, by, bz = map(float, b)
    na = math.sqrt(aw * aw + ax * ax + ay * ay + az * az)
    nb = math.sqrt(bw * bw + bx * bx + by * by + bz * bz)
    if na == 0.0 or nb == 0.0:
        return math.pi
    aw, ax, ay, az = aw / na, ax / na, ay / na, az / na
    bw, bx, by, bz = bw / nb, bx / nb, by / nb, bz / nb
    rw = aw * bw + ax * bx + ay * by + az * bz
    rx = aw * bx - ax * bw - ay * bz + az * by
    ry = aw * by + ax * bz - ay * bw - az * bx
    rz = aw * bz - ax * by + ay * bx - az * bw
    return 2.0 * math.atan2(math.sqrt(rx * rx + ry * ry + rz * rz), abs(rw))


class Planner(mobile.MobileRobot):
    """Use the mobile planner's coordinates, IK and sensors without stepping MuJoCo."""

    impulses = ()
    visual_assets = "primitive_fallback"
    grip_kp = 2.0 * FINGER_STIFFNESS

    def load_model(self, mj):
        self.home = self.scene.get("start", room.STATIONS["center"])
        root = cache()
        self.collision_geometry = "menagerie_mesh" if root else "primitive_fallback"
        with tempfile.TemporaryDirectory() as tmp:
            if not root:
                root = Path(tmp)
                skeleton(root)
            xml = room.mjcf(self.scene, root)
            model = mj.MjModel.from_xml_string(xml, {"wood.png": room.g1.franka_scene.wood_png()})
        model.opt.timestep = DT
        return model, dict(left=[0.32, 0.18, 1.025], right=[0.32, -0.18, 1.025])

    def contacts(self):
        return iter(self.impulses)


class PhysicsLog(mobile.PhysicsLog):
    def emit(self, row):
        extra = dict(
            collision_geometry=self.r.collision_geometry,
            visual_assets=self.r.visual_assets,
        )
        if "step" in row and getattr(self.r, "arm_tau", None) is not None:
            extra["arm_tau_nm"] = [round(float(v), 4) for v in self.r.arm_tau]
            extra["arm_tracking_err_rad"] = [round(float(v), 5) for v in self.r.arm_tracking_err]
        super().emit(dict(row, **extra))


def camera_info(camera, backend):
    r = backend.arm
    focal = isaac.HEIGHT / (2 * math.tan(math.radians(r.model.cam(camera).fovy[0]) / 2))
    return dict(
        camera=camera,
        width=isaac.WIDTH,
        height=isaac.HEIGHT,
        intrinsics=dict(fx=focal, fy=focal, cx=isaac.WIDTH / 2, cy=isaac.HEIGHT / 2),
        extrinsics=r.reported_camera_extrinsics(camera),
    )


class Driver(isaac.Driver):
    cameras = Planner.cameras
    default_camera = None
    calibration = staticmethod(camera_info)
    validate = staticmethod(mobile.parse)

    def __init__(self, backend, **kwargs):
        super().__init__(backend, **kwargs)
        hello = backend.arm.hello(HELLO)
        visual = getattr(backend, "visual_assets", None)
        self.hello = dict(hello, visual_assets=visual) if isinstance(visual, str) else hello
        backend.arm.on_hold = self.refresh

    def dispatch(self, request):
        reply = super().dispatch(request)
        # A synchronous idle RTX read can queue heartbeats behind shader work.
        # Never extend the watchdog for a moving goal.
        if not self.active and request.get("what") in ("image", "depth") and "data" in reply:
            self.refresh()
        return reply

    def refresh(self):
        self.last = self.clock()


class RoomBackend(isaac.IsaacFrankaBackend):
    def __init__(self, scene, log, *, visual_dr, seed, perturb, shatter_glass=False):
        self.open_stage(scene, seed, perturb, gpu=False, limit_cpu_threads=4)
        import mujoco
        from scipy.spatial.transform import Rotation

        self.shatter_glass = bool(shatter_glass)
        self.arm = r = Planner(mujoco, scene, perturb=perturb, seed=seed)
        self.np, r.R = r.np, Rotation
        # PD lag compensation matching the PhysX arm gains (kd / kp).
        lead = self.np.array([d / k for k, d in zip(ARM_STIFFNESS, ARM_DAMPING)], dtype=float)
        for side in ARMS:
            r.arms[side]["lead"] = lead.copy()
        r.all_arm_lead = self.np.concatenate([lead, lead])

        self.asset_root = room_assets.default_dir()
        self.visual_assets = room_assets.visual_assets_mode(self.asset_root)
        r.visual_assets = self.visual_assets
        self.collision_geometry = r.collision_geometry
        print(
            f"collision_geometry={self.collision_geometry} visual_assets={self.visual_assets}",
            file=sys.__stderr__,
        )

        self.base_q = r.data.joint("base").qpos
        self.base_v = r.twist
        self.lift_dadr = int(r.model.joint("lift").dofadr[0])
        self.wheel_q = [int(r.model.joint(n).qposadr[0]) for n in WHEEL_BODY_NAMES]
        self.wheel_v = [int(r.model.joint(n).dofadr[0]) for n in WHEEL_BODY_NAMES]
        self.wheel_susp_q = [int(r.model.joint(n).qposadr[0]) for n in room.WHEEL_SUSP_JOINT_NAMES]
        self.wheel_susp_v = [int(r.model.joint(n).dofadr[0]) for n in room.WHEEL_SUSP_JOINT_NAMES]

        self.arm_tau_max = self.np.array(arm_torque_limits(r.model, r.all_arm_act), dtype=float)
        self.arm_stiffness = self.np.array(list(ARM_STIFFNESS) * 2, dtype=float)
        self.arm_tau = self.np.zeros(14, dtype=float)
        self.arm_tracking_err = self.np.zeros(14, dtype=float)
        self.arm_target_q = r.data.qpos[r.all_arm_qadr].copy()
        self.torque_over_steps = self.np.zeros(14, dtype=int)
        r.arm_tau = self.arm_tau
        r.arm_tracking_err = self.arm_tracking_err

        self.log = (
            PhysicsLog(r, log, perturb, seed, kinematic_base=False) if log else None
        )
        self.tint, self.wood_roughness = room_assets.apply_room_lighting(
            self, self.asset_root, visual_dr, seed
        )
        self.apple = None
        self.time = 0.0
        self.geom_ids = {}
        self.mounts = {}
        self.item_visual_modes = {}
        self.depth_hole_paths = ()
        self.hit = None
        self.tilt_cos_min = math.cos(math.radians(CHASSIS_TILT_MAX_DEG))
        self.glass_rules = {}
        self.fragments = {}
        self._glass_held = set()

        self.build_scene()
        self.build_robot()
        if self.shatter_glass:
            self.glass_rules = {
                o["id"]: room.RoomGlassRule(o["id"])
                for o in scene["objects"]
                if o.get("fragile")
            }
            self.fragments = {
                key: self.build_fragments(
                    key,
                    i,
                    park_y=-4.0,
                    park_z=0.10,
                    mass_kg=float(r.model.body(key).mass[0]),
                    count=room.SHARD_COUNT,
                )
                for i, key in enumerate(self.glass_rules)
            }
        self.attach("numpy")

        self.robot = self.view.create_articulation_view("/G1/chassis")
        if self.robot.count != 1:
            raise RuntimeError("missing G1 articulation")
        self.robot_index = self.np.array([0], dtype="int32")
        self.index = self.robot_index
        self.dof_names = [p.split("/")[-1] for p in self.robot.dof_paths[0]]
        self.dof_map = {name: i for i, name in enumerate(self.dof_names)}
        self.wheel_dof_idx = [self.dof_map[n] for n in WHEEL_JOINT_NAMES]
        self.wheel_susp_dof_idx = [self.dof_map[n] for n in room.WHEEL_SUSP_JOINT_NAMES]
        self.lift_dof_idx = self.dof_map[LIFT_JOINT_NAME]
        self.arm_dof_idx = [self.dof_map[n] for n in ARM_JOINT_NAMES]
        self.head_dof_idx = [self.dof_map[n] for n in HEAD_JOINT_NAMES]
        self.finger_dof_idx = [self.dof_map[n] for n in FINGER_JOINT_NAMES]
        self.finger_signs = self.np.array(
            [1.0 if n.endswith("_a") else -1.0 for n in FINGER_JOINT_NAMES], dtype=float
        )
        self.base_dof_stiff = self.robot.get_dof_stiffnesses()[0].astype("float32")
        self.base_dof_damp = self.robot.get_dof_dampings()[0].astype("float32")
        self.wheel_hold_q = self.np.zeros(2, dtype=float)
        self.wheel_braked = False

        # Place floating chassis at spawn pose and initialize all 23 DOFs.
        init_root = self.np.array(
            [[*self.base_q[:3], self.base_q[4], self.base_q[5], self.base_q[6], self.base_q[3]]],
            dtype="float32",
        )
        self.robot.set_root_transforms(init_root, self.robot_index)
        self.robot.set_root_velocities(self.np.zeros((1, 6), dtype="float32"), self.robot_index)
        init_pos = self._compose_initial_dof_positions()
        self.robot.set_dof_positions(init_pos.reshape(1, -1).astype("float32"), self.robot_index)
        self.robot.set_dof_velocities(
            self.np.zeros((1, len(self.dof_names)), dtype="float32"), self.robot_index
        )
        self._set_wheel_brake(True)
        pos_targets, vel_targets = self._compose_dof_targets()
        self.robot.set_dof_position_targets(
            pos_targets.reshape(1, -1).astype("float32"), self.robot_index
        )
        self.robot.set_dof_velocity_targets(
            vel_targets.reshape(1, -1).astype("float32"), self.robot_index
        )

        self.bodies = {
            key: self.view.create_rigid_body_view("/" + key) for key in [*r.parts, DRAWER]
        }
        self.subscription = self.sim.subscribe_contact_report_events(self.contacts)
        self.step()

    def _set_wheel_brake(self, engaged):
        if self.wheel_braked == engaged:
            return
        if engaged:
            self.wheel_hold_q[:] = self.arm.data.qpos[self.wheel_q]
        self.wheel_braked = engaged
        stiff = self.base_dof_stiff.copy()
        damp = self.base_dof_damp.copy()
        val = WHEEL_BRAKE_STIFFNESS if engaged else 0.0
        dval = WHEEL_BRAKE_DAMPING if engaged else WHEEL_DAMPING
        for idx in self.wheel_dof_idx:
            stiff[idx] = val
            damp[idx] = dval
        self.robot.set_dof_stiffnesses(stiff.reshape(1, -1), self.robot_index)
        self.robot.set_dof_dampings(damp.reshape(1, -1), self.robot_index)

    def _compose_initial_dof_positions(self):
        r = self.arm
        d = r.data
        pos = self.np.zeros(len(self.dof_names), dtype=float)
        for i, q_w in zip(self.wheel_dof_idx, d.qpos[self.wheel_q]):
            pos[i] = float(q_w)
        for i, q_s in zip(self.wheel_susp_dof_idx, d.qpos[self.wheel_susp_q]):
            pos[i] = float(q_s)
        pos[self.lift_dof_idx] = float(r.lift.qpos[0])
        for i, q in zip(self.arm_dof_idx, d.qpos[r.all_arm_qadr]):
            pos[i] = float(q)
        for i, q in zip(self.head_dof_idx, d.qpos[r.head_q]):
            pos[i] = float(q)
        f_q = d.qpos[r.arms["left"]["fqadr"] + r.arms["right"]["fqadr"]]
        for i, sign, val in zip(self.finger_dof_idx, self.finger_signs, f_q):
            pos[i] = sign * float(val)
        return pos

    def _compose_dof_targets(self):
        r = self.arm
        d = r.data
        tau_ff = r.nominal_gravity_bias()
        pos = self.np.zeros(len(self.dof_names), dtype=float)
        vel = self.np.zeros(len(self.dof_names), dtype=float)
        if self.wheel_braked:
            for i, q_w in zip(self.wheel_dof_idx, self.wheel_hold_q):
                pos[i] = float(q_w)
        else:
            for i, w in zip(self.wheel_dof_idx, d.ctrl[r.wheels]):
                vel[i] = float(w)
        for i in getattr(self, "wheel_susp_dof_idx", ()):
            pos[i] = float(room.WHEEL_SUSP_SPRINGREF_M)
        pos[self.lift_dof_idx] = (
            float(d.ctrl[r.lift_ctrl]) + float(tau_ff[self.lift_dadr]) / LIFT_STIFFNESS
        )
        arm_ff = tau_ff[r.all_arm_dadr] / self.arm_stiffness
        for i, q, q_ff in zip(self.arm_dof_idx, d.ctrl[r.all_arm_act], arm_ff):
            pos[i] = float(q) + float(q_ff)
        head_ff = tau_ff[r.head_v] / room.HEAD_KP
        for i, q, q_ff in zip(self.head_dof_idx, d.ctrl[r.head_act], head_ff):
            pos[i] = float(q) + float(q_ff)
        f_ctrl = [
            float(d.ctrl[r.arms["left"]["gact"]]),
            float(d.ctrl[r.arms["left"]["gact"]]),
            float(d.ctrl[r.arms["right"]["gact"]]),
            float(d.ctrl[r.arms["right"]["gact"]]),
        ]
        for i, sign, val in zip(self.finger_dof_idx, self.finger_signs, f_ctrl):
            pos[i] = sign * val
        return pos, vel

    def focal_px(self, camera):
        return camera_info(camera, self)["intrinsics"]["fx"]

    def create_camera(self, camera):
        cam = self.G.Camera.Define(self.stage, "/camera_" + camera)
        self.mounts[camera] = cam.AddTranslateOp(), cam.AddOrientOp()
        self.aim(camera)
        return cam

    def aim(self, camera):
        cam = self.arm.data.cam(camera)
        pos, rot = self.mounts[camera]
        pos.Set(self.F.Vec3d(*cam.xpos.tolist()))
        rot.Set(self.quat(cam.xmat.reshape(3, 3).tolist()))

    def _depth_hole_paths(self):
        paths = []
        for obj in self.spec.get("objects", ()):
            if obj.get("depth") in perturb.DEPTH_HOLE_KINDS:
                key = obj["id"]
                if key in self.cups:
                    paths.append(str(self.cups[key].GetPath()))
                paths.append("/" + key)
        for fix in self.spec.get("fixtures", ()):
            if fix.get("depth") in perturb.DEPTH_HOLE_KINDS:
                if "handle_geom" in fix:
                    paths.append(f"/{fix['id']}/{fix['handle_geom'].replace('-', '_')}")
                else:
                    paths.append("/" + fix["id"])
        return tuple(paths)

    def has_depth_holes(self):
        if self.arm.effects and self.arm.effects.profile.depth_holes and self.depth_hole_paths:
            return True
        return super().has_depth_holes()

    def depth_hole_label(self, path):
        if self.arm.effects and self.arm.effects.profile.depth_holes:
            if any(path == p or path.startswith(p + "/") for p in self.depth_hole_paths):
                return True
        return super().depth_hole_label(path)

    def sync_visuals(self):
        super().sync_visuals()
        for camera in self.mounts:
            self.aim(camera)

    def tensor(self, values):
        return self.np.asarray(values, dtype="float32").reshape(1, -1)

    def shatter(self, key):
        super().shatter(key)
        self.arm.shattered.add(key)

    def _check_glass_shatter(self, sample):
        objects, left, right, high = sample
        for key, rule in self.glass_rules.items():
            if key in objects and rule.update(
                objects[key], held=(left == key or right == key), high_release=high
            ):
                self.shatter(key)

    def transform(self, key):
        row = self.bodies[key].get_transforms()[0]
        return row[:3], row[3:]

    def body(
        self,
        path,
        pos,
        mass,
        quat=None,
        robot=False,
        kinematic=False,
        disable_gravity=None,
    ):
        x = self.G.Xform.Define(self.stage, path)
        x.AddTranslateOp().Set(self.F.Vec3d(*map(float, pos)))
        if quat is not None:
            x.AddOrientOp().Set(self.F.Quatf(*map(float, quat)))
        prim = x.GetPrim()
        self.rigid(prim, mass, robot, kinematic)
        api = self.X.PhysxRigidBodyAPI(prim)
        if disable_gravity is not None:
            api.CreateDisableGravityAttr(bool(disable_gravity))
        api.CreateSolverPositionIterationCountAttr(32 if robot else 16)
        api.CreateSolverVelocityIterationCountAttr(4)
        if path in (
            "/G1/chassis",
            "/G1/wheel_bogie",
            "/G1/left_wheel",
            "/G1/right_wheel",
        ):
            api.CreateMaxDepenetrationVelocityAttr(0.25)
        if path == "/G1/chassis":
            api.CreateAngularDampingAttr(5.0)
        return prim

    def _paint_low_friction(self, prim, color, friction):
        """Bind a physics material using min friction combine mode for passive casters."""
        S, T = self.Shade, self.Sdf.ValueTypeNames
        key = (color, friction, "min")
        if key not in self.materials:
            path = "/Materials/m" + str(len(self.materials))
            mat = S.Material.Define(self.stage, path)
            shader = S.Shader.Define(self.stage, path + "/Surface")
            shader.CreateIdAttr("UsdPreviewSurface")
            shader.CreateInput("diffuseColor", T.Color3f).Set(isaac.COLORS[color])
            shader.CreateInput("roughness", T.Float).Set(0.28)
            shader.CreateInput("metallic", T.Float).Set(0.85)
            mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
            api = self.P.MaterialAPI.Apply(mat.GetPrim())
            api.CreateStaticFrictionAttr(friction)
            api.CreateDynamicFrictionAttr(friction)
            api.CreateRestitutionAttr(0.0)
            pm = self.X.PhysxMaterialAPI.Apply(mat.GetPrim())
            pm.CreateFrictionCombineModeAttr("min")
            pm.CreateRestitutionCombineModeAttr("min")
            self.materials[key] = mat
        S.MaterialBindingAPI.Apply(prim).Bind(self.materials[key])

    def _paint_compliant_material(self, prim, color, friction, stiffness, damping):
        """Bind a compliant PhysX material with per-contact-point spring-damper terms."""
        S, T = self.Shade, self.Sdf.ValueTypeNames
        point_k = float(stiffness)
        point_b = float(damping)
        key = (
            color,
            friction,
            "compliant",
            point_k,
            point_b,
        )
        if key not in self.materials:
            path = "/Materials/m" + str(len(self.materials))
            mat = S.Material.Define(self.stage, path)
            shader = S.Shader.Define(self.stage, path + "/Surface")
            shader.CreateIdAttr("UsdPreviewSurface")
            shader.CreateInput("diffuseColor", T.Color3f).Set(isaac.COLORS[color])
            shader.CreateInput("roughness", T.Float).Set(0.75)
            mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
            api = self.P.MaterialAPI.Apply(mat.GetPrim())
            api.CreateStaticFrictionAttr(friction)
            api.CreateDynamicFrictionAttr(friction)
            api.CreateRestitutionAttr(0.0)
            pm = self.X.PhysxMaterialAPI.Apply(mat.GetPrim())
            pm.CreateCompliantContactStiffnessAttr(point_k)
            pm.CreateCompliantContactDampingAttr(point_b)
            pm.CreateCompliantContactAccelerationSpringAttr(False)
            self.materials[key] = mat
        S.MaterialBindingAPI.Apply(prim).Bind(self.materials[key])

    def _paint_carpet(self, prim, zone):
        """Bind shared carpet PhysX friction and matte woven visual shading from room_scenes."""
        S, T = self.Shade, self.Sdf.ValueTypeNames
        friction = float(zone["sliding_friction"])
        color = tuple(
            float(max(0.0, min(1.0, c * t))) for c, t in zip(zone["color_rgb"], self.tint)
        )
        key = ("carpet", zone["id"], friction, color)
        if key not in self.materials:
            path = "/Materials/m" + str(len(self.materials))
            mat = S.Material.Define(self.stage, path)
            shader = S.Shader.Define(self.stage, path + "/Surface")
            shader.CreateIdAttr("UsdPreviewSurface")
            shader.CreateInput("diffuseColor", T.Color3f).Set(color)
            shader.CreateInput("roughness", T.Float).Set(0.92)
            shader.CreateInput("metallic", T.Float).Set(0.0)
            mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
            api = self.P.MaterialAPI.Apply(mat.GetPrim())
            api.CreateStaticFrictionAttr(friction)
            api.CreateDynamicFrictionAttr(friction)
            api.CreateRestitutionAttr(0.0)
            self.materials[key] = mat
        S.MaterialBindingAPI.Apply(prim).Bind(self.materials[key])

    def build_scene(self):
        r = self.arm
        world = ET.Element("worldbody")
        room.furniture(world)
        drawer = world.find("body")
        offset = r.model.body(DRAWER).pos
        drawer_mass = float(r.model.body(DRAWER).mass[0])
        drawer_lo, drawer_hi = map(float, r.model.jnt_range[r.model.joint(DRAWER).id])
        self.body("/" + DRAWER, r.data.body(DRAWER).xpos, drawer_mass)
        rail = self.P.PrismaticJoint.Define(self.stage, "/rail")
        rail.CreateBody1Rel().SetTargets(["/" + DRAWER])
        rail.CreateAxisAttr("X")
        rail.CreateLocalPos0Attr(tuple(offset))
        rail.CreateLowerLimitAttr(-drawer_hi)
        rail.CreateUpperLimitAttr(-drawer_lo)
        self.P.DriveAPI.Apply(rail.GetPrim(), "linear").CreateDampingAttr(2.0)

        carpet_zones = {
            name: zone for zone in room.FLOOR_ZONES for name, *_ in room.carpet_parts(zone)
        }
        walls = {"x-1", "x1", "y-1", "y1"}
        wall_tint = tuple(min(1.2, c * s) for c, s in zip(self.tint, (1.12, 1.12, 1.10)))
        for parent, path in ((world, "/Room/"), (drawer, "/" + DRAWER + "/")):
            for geom in parent.findall("geom"):
                key = geom.get("name")
                g = r.model.geom(key)
                usd_path = path + key.replace("-", "_")
                self.geom_ids[usd_path] = g.id
                mat_name = geom.get("material")
                wood = mat_name == "wood"
                color = "wood" if wood else "dark" if mat_name == "graphite" else "slate"
                pos, size = (
                    (g.pos, 2 * g.size) if key != "floor" else ((0, 0, -0.025), (4, 4, 0.05))
                )
                rot = r.R.from_quat(g.quat[[1, 2, 3, 0]]).as_matrix()
                carpet_zone = carpet_zones.get(key)
                friction = float(carpet_zone["sliding_friction"]) if carpet_zone else 1.0
                prim = self.shape(
                    usd_path,
                    pos,
                    size,
                    color,
                    collision=key not in ("tray", "floor"),
                    rot=rot,
                    friction=friction,
                )
                if carpet_zone is not None:
                    self._paint_carpet(prim, carpet_zone)
                elif key == "floor":
                    plane = self.G.Plane.Define(self.stage, "/Room/floor_plane")
                    plane.CreateAxisAttr("Z")
                    plane.MakeInvisible()
                    pprim = plane.GetPrim()
                    self.geom_ids["/Room/floor_plane"] = g.id
                    self.paint(pprim, "slate", 1.0)
                    self.collider(pprim)
                    room_assets.textured_box_shell(
                        self,
                        prim,
                        "room_wood_floor",
                        root=self.asset_root,
                        tex_key="wood_floor",
                        color=(0.56, 0.41, 0.27),
                        roughness=min(0.65, self.wood_roughness + 0.04),
                        uv_scale=(3.5, 3.5),
                        tint=self.tint,
                    )
                elif key in walls:
                    room_assets.textured_box_shell(
                        self,
                        prim,
                        "room_matte_wall",
                        root=self.asset_root,
                        tex_key="matte_wall",
                        color=(0.88, 0.86, 0.82),
                        roughness=0.88,
                        uv_scale=(2.0, 1.0),
                        tint=wall_tint,
                    )
                elif wood:
                    room_assets.textured_box_shell(
                        self,
                        prim,
                        "room_oak_wood",
                        root=self.asset_root,
                        tex_key="oak_veneer",
                        color=(0.52, 0.36, 0.22),
                        roughness=self.wood_roughness,
                        uv_scale=(1.5, 1.5),
                        tint=self.tint,
                    )
                elif mat_name == "steel":
                    room_assets.bind_pbr_material(
                        self,
                        prim,
                        "room_brushed_metal",
                        color=(0.76, 0.78, 0.81),
                        roughness=0.24,
                        metallic=0.90,
                        tint=self.tint,
                    )
                elif mat_name == "graphite":
                    room_assets.bind_pbr_material(
                        self,
                        prim,
                        "room_matte_graphite",
                        color=(0.18, 0.19, 0.21),
                        roughness=0.62,
                        metallic=0.15,
                        tint=self.tint,
                    )

        room_assets.build_apartment_trim(self, self.asset_root, self.tint)

        for obj in self.spec["objects"]:
            key = obj["id"]
            self.compound(dict(obj, pos=r.data.body(key).xpos.tolist()))
            x = self.G.Xform.Get(self.stage, "/" + key)
            x.AddOrientOp().Set(self.F.Quatf(*map(float, r.data.body(key).xquat)))
            self.P.MassAPI(x.GetPrim()).CreateMassAttr(float(r.model.body(key).mass[0]))
            part_prims = []
            for i in range(len(obj["_parts"])):
                path = f"/{key}/part_{i}"
                gid = int(r.model.body(key).geomadr[0]) + i
                self.geom_ids[path] = gid
                prim = self.stage.GetPrimAtPath(path)
                part_prims.append(prim)
                if prim.IsA(self.G.Cylinder):
                    self.round_hull(prim, gid)
                if self.perturb != "nominal":
                    self.paint(prim, obj["color"], float(r.model.geom_friction[gid, 0]))

            if obj.get("depth") == "transparent":
                for prim in part_prims:
                    self.G.Imageable(prim).MakeInvisible()
                self.cups[key] = cup = assets.cup(self, key, obj["size_m"])
                self.visuals[key] = cup.AddTranslateOp(), cup.AddOrientOp()
                self.item_visual_modes[key] = "omniglass"
            elif not self.attach_item_mesh(obj, part_prims):
                self.finish(obj)
                self.item_visual_modes[key] = "primitive"
            else:
                self.item_visual_modes[key] = "mesh"
        self.depth_hole_paths = self._depth_hole_paths()

    def attach_item_mesh(self, obj, part_prims):
        """Attach a verified open-source 3D visual mesh under the object rigid body."""
        loaded = room_assets.load_item_mesh(self.np, self.asset_root, obj["shape"], obj["size_m"])
        if loaded is None:
            return False
        points, faces, normals, (roughness, metallic) = loaded
        for prim in part_prims:
            self.G.Imageable(prim).MakeInvisible()
        key = obj["id"]
        mesh = assets.mesh(self, f"/{key}/visual_mesh", points, faces, normals=normals)
        rgb = isaac.COLORS.get(obj["color"], (0.65, 0.65, 0.65))
        room_assets.bind_pbr_material(
            self,
            mesh.GetPrim(),
            f"item_{obj['shape']}_{obj['color']}",
            color=rgb,
            roughness=roughness,
            metallic=metallic,
            tint=self.tint,
        )
        return True

    def round_hull(self, prim, gid, sides=32):
        # Inscribed regular prism convex hull gives smooth, stable contact on cylinders.
        prim.RemoveAPI(self.P.CollisionAPI)
        prim.RemoveAPI(self.X.PhysxCollisionAPI)
        angles = (self.np.arange(sides) + 0.5) * math.tau / sides
        points = [(0.5 * math.cos(a), 0.5 * math.sin(a), z) for z in (-0.5, 0.5) for a in angles]
        faces = [(i, (i + 1) % sides, (i + 1) % sides + sides, i + sides) for i in range(sides)]
        path = str(prim.GetPath()) + "/hull"
        hull = assets.mesh(self, path, points, faces)
        hull.MakeInvisible()
        self.geom_ids[path] = gid
        self.collider(hull.GetPrim())
        self.P.MeshCollisionAPI.Apply(hull.GetPrim()).CreateApproximationAttr("convexHull")
        return hull.GetPrim()

    def finish(self, obj):
        """Visual-only fallback details when no external 3D mesh is cached."""
        x, y, z = obj["size_m"]
        key, shape = obj["id"], obj["shape"]

        def detail(tag, pos, size, color, kind="box"):
            self.shape(f"/{key}/{tag}", pos, size, color, kind, collision=False)

        if shape in ("book", "open_notebook"):
            detail("pages", (0.001, 0, 0), (x, y + 0.0005, z - 0.006), "white")
            if shape == "open_notebook":
                detail("paper", (0, 0, z / 2), (x - 0.002, y - 0.002, 0.001), "white")
                detail("fold", (0, 0, z / 2 + 0.0005), (0.001, y, 0.001), "slate")
        elif shape == "can":
            detail("lid", (0, 0, z / 2), (x, y, 0.001), "white", "cylinder")
            detail("tab", (0, 0, z / 2 + 0.001), (0.008, 0.014, 0.001), "dark")
        elif shape == "bottle":
            detail("label", (0, 0, -0.012), (x + 0.0005, y + 0.0005, 0.032), "blue", "cylinder")
        elif shape == "mug":
            detail("inside", (-0.011, 0, z / 2), (0.038, 0.038, 0.0005), "dark", "cylinder")
        elif shape == "usb_drive":
            plug = self.shape(
                f"/{key}/plug",
                (x * 0.38, 0, 0),
                (x * 0.26, y + 0.001, z + 0.001),
                "slate",
                collision=False,
            )
            room_assets.bind_pbr_material(
                self, plug, "room_brushed_metal", color=(0.76, 0.78, 0.81), roughness=0.24, metallic=0.90
            )
            detail("led", (-0.01, 0, z / 2), (0.004, 0.004, 0.001), "green")
        elif shape == "keys":
            detail("bow", (-0.01, 0, z / 2), (0.015, 0.015, 0.001), "slate", "cylinder")
            detail("blade", (0.006, 0, z / 2), (0.024, 0.006, 0.001), "slate")
        elif shape in ("paper", "wrapper"):
            prim = self.stage.GetPrimAtPath(f"/{key}/part_0")
            assets.box(self, prim, "paper", (220, 211, 190), 0.91)

    def _quat_mul(self, a, b):
        aw, ax, ay, az = a
        bw, bx, by, bz = b
        return (
            aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
        )

    def _zero_kinematics(self):
        r = self.arm
        s = r.scratch
        s.qpos[:] = 0.0
        # Keep floating chassis upright at (0, 0, RADIUS) for clean local joint authoring.
        badr = int(r.model.joint("base").qposadr[0])
        s.qpos[badr : badr + 7] = [0.0, 0.0, room.RADIUS, 1.0, 0.0, 0.0, 0.0]
        r.mj.mj_kinematics(r.model, s)
        return s

    def build_robot(self):
        """Build G1 as a floating-base wheeled PhysX Articulation with lift and force-limited arms."""
        r = self.arm
        m = r.model
        s = self._zero_kinematics()

        phys_prim = self.stage.GetPrimAtPath("/Physics")
        if phys_prim.IsValid():
            sapi = self.X.PhysxSceneAPI(phys_prim)
            sapi.CreateSolverTypeAttr("PGS")
            sapi.CreateEnableStabilizationAttr(True)

        self.G.Xform.Define(self.stage, "/G1")

        chassis_id = int(m.body("chassis").id)
        # Skip internal leg mass bodies (which have no geoms and sit inside chassis);
        # their mass is lumped into the chassis ballast so total base mass matches MuJoCo.
        skip_names = set()
        for side in ARMS:
            for part in ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll"):
                skip_names.add(f"{side}_{part}_link")

        chassis_mass = sum(
            float(m.body_mass[b])
            for b in range(1, m.nbody)
            if m.body(b).name == "chassis" or m.body(b).name in skip_names
        )

        robot_bodies = [
            b
            for b in range(1, m.nbody)
            if int(m.body_rootid[b]) == chassis_id and m.body(b).name not in skip_names
        ]

        arm_joint_index = {name: idx for idx, name in enumerate(ARM_JOINT_NAMES)}
        head_joints = set(HEAD_JOINT_NAMES)
        wheel_names = set(WHEEL_BODY_NAMES)
        wheel_bogie_names = {"wheel_bogie"}
        wheel_susp_joints = set(room.WHEEL_SUSP_JOINT_NAMES)
        created = set()

        for bid in robot_bodies:
            name = m.body(bid).name
            path = "/G1/" + name
            is_base = name == "chassis" or name in wheel_names or name in wheel_bogie_names
            if name == "chassis":
                mass = chassis_mass
            elif name in wheel_names or name in wheel_bogie_names:
                mass = float(m.body_mass[bid])
            else:
                mass = max(1e-3, float(m.body_mass[bid]))
            # Every robot link (chassis, wheels, torso, arms, hands and head) experiences
            # real 9.81 m/s^2 gravity; joint servos apply nominal-model gravity feedforward.
            prim = self.body(
                path,
                s.xpos[bid],
                mass,
                s.xquat[bid],
                robot=True,
                disable_gravity=False,
            )
            if name == "chassis":
                self.P.MassAPI(prim).CreateCenterOfMassAttr(self.F.Vec3f(0.0, 0.0, 0.02))
                self.P.ArticulationRootAPI.Apply(prim)
                art_api = self.X.PhysxArticulationAPI.Apply(prim)
                art_api.CreateEnabledSelfCollisionsAttr(False)
                art_api.CreateSolverPositionIterationCountAttr(32)
                art_api.CreateSolverVelocityIterationCountAttr(4)
                art_api.CreateStabilizationThresholdAttr(0.05)
            elif not is_base:
                mass_api = self.P.MassAPI(prim)
                mass_api.CreateCenterOfMassAttr(self.F.Vec3f(*map(float, m.body_ipos[bid])))
                mass_api.CreateDiagonalInertiaAttr(self.F.Vec3f(*map(float, m.body_inertia[bid])))
                mass_api.CreatePrincipalAxesAttr(self.F.Quatf(*map(float, m.body_iquat[bid])))
            created.add(bid)
            for gid in range(m.body_geomadr[bid], m.body_geomadr[bid] + m.body_geomnum[bid]):
                self.robot_geom(path + "/g" + str(gid), gid)

        for bid in robot_bodies:
            if bid == chassis_id:
                continue
            name = m.body(bid).name
            parent_id = int(m.body_parentid[bid])
            if parent_id not in created:
                continue
            parent_path = "/G1/" + m.body(parent_id).name
            child_path = "/G1/" + name
            bpos = tuple(float(v) for v in m.body_pos[bid])
            bquat = tuple(float(v) for v in m.body_quat[bid])

            jnum = int(m.body_jntnum[bid])
            jadr = int(m.body_jntadr[bid])
            jname = m.joint(jadr).name if jnum == 1 else None

            if name in wheel_names:
                self._add_wheel_joint(name, parent_path, child_path, bpos, bquat)
            elif jname in wheel_susp_joints:
                self._add_wheel_susp_joint(jname, jadr, parent_path, child_path, bpos, bquat)
            elif jname == LIFT_JOINT_NAME:
                self._add_lift_joint(jadr, parent_path, child_path, bpos, bquat)
            elif jname in head_joints:
                self._add_head_joint(jname, jadr, parent_path, child_path, bpos, bquat)
            elif "_finger_" in name:
                self._add_finger_joint(name, parent_path, child_path, bpos, bquat)
            elif jname in arm_joint_index:
                full_idx = arm_joint_index[jname]
                self._add_arm_joint(jname, jadr, full_idx, parent_path, child_path, bpos, bquat)
            else:
                fj = self.P.FixedJoint.Define(self.stage, "/G1/fix_" + name)
                fj.CreateBody0Rel().SetTargets([parent_path])
                fj.CreateBody1Rel().SetTargets([child_path])
                fj.CreateLocalPos0Attr(self.F.Vec3f(*bpos))
                fj.CreateLocalRot0Attr(self.F.Quatf(*bquat))
                fj.CreateLocalPos1Attr(self.F.Vec3f(0.0, 0.0, 0.0))
                fj.CreateLocalRot1Attr(self.F.Quatf(1.0, 0.0, 0.0, 0.0))

    def _add_wheel_joint(self, name, parent_path, child_path, bpos, bquat):
        joint = self.P.RevoluteJoint.Define(self.stage, "/G1/axle_" + name)
        joint.CreateBody0Rel().SetTargets([parent_path])
        joint.CreateBody1Rel().SetTargets([child_path])
        joint.CreateLocalPos0Attr(self.F.Vec3f(*bpos))
        joint.CreateLocalRot0Attr(self.F.Quatf(*bquat))
        joint.CreateLocalPos1Attr(self.F.Vec3f(0.0, 0.0, 0.0))
        joint.CreateLocalRot1Attr(self.F.Quatf(1.0, 0.0, 0.0, 0.0))
        joint.CreateAxisAttr("Y")
        japi = self.X.PhysxJointAPI.Apply(joint.GetPrim())
        japi.CreateArmatureAttr(WHEEL_ARMATURE)
        japi.CreateJointFrictionAttr(WHEEL_JOINT_FRICTION)
        drive = self.P.DriveAPI.Apply(joint.GetPrim(), "angular")
        drive.CreateTypeAttr("force")
        drive.CreateStiffnessAttr(0.0)
        drive.CreateDampingAttr(math.radians(WHEEL_DAMPING))
        drive.CreateMaxForceAttr(WHEEL_MAX_FORCE)
        drive.CreateTargetVelocityAttr(0.0)

    def _add_wheel_susp_joint(self, jname, jid, parent_path, child_path, bpos, bquat):
        lo, hi = map(float, self.arm.model.jnt_range[jid])
        joint = self.P.PrismaticJoint.Define(self.stage, "/G1/" + jname)
        joint.CreateBody0Rel().SetTargets([parent_path])
        joint.CreateBody1Rel().SetTargets([child_path])
        joint.CreateLocalPos0Attr(self.F.Vec3f(*bpos))
        joint.CreateLocalRot0Attr(self.F.Quatf(*bquat))
        joint.CreateLocalPos1Attr(self.F.Vec3f(0.0, 0.0, 0.0))
        joint.CreateLocalRot1Attr(self.F.Quatf(1.0, 0.0, 0.0, 0.0))
        joint.CreateAxisAttr("Z")
        joint.CreateLowerLimitAttr(lo)
        joint.CreateUpperLimitAttr(hi)
        japi = self.X.PhysxJointAPI.Apply(joint.GetPrim())
        japi.CreateArmatureAttr(float(WHEEL_SUSP_PHYSX_ARMATURE))
        drive = self.P.DriveAPI.Apply(joint.GetPrim(), "linear")
        drive.CreateTypeAttr("force")
        drive.CreateStiffnessAttr(float(room.WHEEL_SUSP_STIFFNESS_NM))
        drive.CreateDampingAttr(float(room.WHEEL_SUSP_DAMPING_NSM))
        drive.CreateTargetPositionAttr(float(room.WHEEL_SUSP_SPRINGREF_M))

    def _add_lift_joint(self, jid, parent_path, child_path, bpos, bquat):
        lo, hi = map(float, self.arm.model.jnt_range[jid])
        joint = self.P.PrismaticJoint.Define(self.stage, "/G1/" + LIFT_JOINT_NAME)
        joint.CreateBody0Rel().SetTargets([parent_path])
        joint.CreateBody1Rel().SetTargets([child_path])
        joint.CreateLocalPos0Attr(self.F.Vec3f(*bpos))
        joint.CreateLocalRot0Attr(self.F.Quatf(*bquat))
        joint.CreateLocalPos1Attr(self.F.Vec3f(0.0, 0.0, 0.0))
        joint.CreateLocalRot1Attr(self.F.Quatf(1.0, 0.0, 0.0, 0.0))
        joint.CreateAxisAttr("Z")
        joint.CreateLowerLimitAttr(lo)
        joint.CreateUpperLimitAttr(hi)
        japi = self.X.PhysxJointAPI.Apply(joint.GetPrim())
        japi.CreateArmatureAttr(LIFT_ARMATURE)
        japi.CreateMaxJointVelocityAttr(LIFT_MAX_SPEED)
        drive = self.P.DriveAPI.Apply(joint.GetPrim(), "linear")
        drive.CreateTypeAttr("force")
        drive.CreateStiffnessAttr(LIFT_STIFFNESS)
        drive.CreateDampingAttr(LIFT_DAMPING)
        drive.CreateMaxForceAttr(LIFT_MAX_FORCE)
        drive.CreateTargetPositionAttr(0.0)

    def _add_revolute_joint(
        self,
        jname,
        jid,
        parent_path,
        child_path,
        bpos,
        bquat,
        *,
        armature,
        qd_max,
        stiffness,
        damping,
        max_force,
        target_pos=None,
    ):
        m = self.arm.model
        jpos = m.jnt_pos[jid]
        jaxis = m.jnt_axis[jid]
        axis_tok, flip_euler = axis_spec(jaxis)

        rot_b = self.arm.R.from_quat([bquat[1], bquat[2], bquat[3], bquat[0]]).as_matrix()
        lpos0 = tuple(float(v) for v in (self.np.array(bpos) + rot_b @ jpos))
        lpos1 = tuple(float(v) for v in jpos)

        if flip_euler is not None:
            fq = self.arm.R.from_euler("xyz", flip_euler).as_quat()
            q1 = (float(fq[3]), float(fq[0]), float(fq[1]), float(fq[2]))
            q0 = self._quat_mul(bquat, q1)
        else:
            q1 = (1.0, 0.0, 0.0, 0.0)
            q0 = bquat

        lo, hi = map(float, m.jnt_range[jid])
        joint = self.P.RevoluteJoint.Define(self.stage, "/G1/" + jname)
        joint.CreateBody0Rel().SetTargets([parent_path])
        joint.CreateBody1Rel().SetTargets([child_path])
        joint.CreateLocalPos0Attr(self.F.Vec3f(*lpos0))
        joint.CreateLocalRot0Attr(self.F.Quatf(*q0))
        joint.CreateLocalPos1Attr(self.F.Vec3f(*lpos1))
        joint.CreateLocalRot1Attr(self.F.Quatf(*q1))
        joint.CreateAxisAttr(axis_tok)
        joint.CreateLowerLimitAttr(math.degrees(lo))
        joint.CreateUpperLimitAttr(math.degrees(hi))

        japi = self.X.PhysxJointAPI.Apply(joint.GetPrim())
        japi.CreateArmatureAttr(armature)
        japi.CreateMaxJointVelocityAttr(math.degrees(qd_max))

        drive = self.P.DriveAPI.Apply(joint.GetPrim(), "angular")
        drive.CreateTypeAttr("force")
        drive.CreateStiffnessAttr(math.radians(stiffness))
        drive.CreateDampingAttr(math.radians(damping))
        drive.CreateMaxForceAttr(float(max_force))
        if target_pos is not None:
            drive.CreateTargetPositionAttr(float(target_pos))

    def _add_arm_joint(self, jname, jid, full_idx, parent_path, child_path, bpos, bquat):
        arm_idx = full_idx % 7
        self._add_revolute_joint(
            jname,
            jid,
            parent_path,
            child_path,
            bpos,
            bquat,
            armature=ARM_ARMATURE[arm_idx],
            qd_max=ARM_QD_MAX[arm_idx],
            stiffness=ARM_STIFFNESS[arm_idx],
            damping=ARM_DAMPING[arm_idx],
            max_force=self.arm_tau_max[full_idx],
        )

    def _add_head_joint(self, jname, jid, parent_path, child_path, bpos, bquat):
        self._add_revolute_joint(
            jname,
            jid,
            parent_path,
            child_path,
            bpos,
            bquat,
            armature=room.HEAD_ARMATURE,
            qd_max=room.HEAD_QD_MAX,
            stiffness=room.HEAD_KP,
            damping=room.HEAD_KD,
            max_force=room.HEAD_TAU_MAX,
            target_pos=0.0,
        )

    def _add_finger_joint(self, name, parent_path, child_path, bpos, bquat):
        sign = 1.0 if name.endswith("_a") else -1.0
        joint = self.P.PrismaticJoint.Define(self.stage, "/G1/slide_" + name)
        joint.CreateBody0Rel().SetTargets([parent_path])
        joint.CreateBody1Rel().SetTargets([child_path])
        joint.CreateLocalPos0Attr(self.F.Vec3f(*bpos))
        joint.CreateLocalRot0Attr(self.F.Quatf(*bquat))
        joint.CreateLocalPos1Attr(self.F.Vec3f(0.0, 0.0, 0.0))
        joint.CreateLocalRot1Attr(self.F.Quatf(1.0, 0.0, 0.0, 0.0))
        joint.CreateAxisAttr("Y")
        joint.CreateLowerLimitAttr(min(0.0, sign * 0.04) - 0.002)
        joint.CreateUpperLimitAttr(max(0.0, sign * 0.04) + 0.002)

        japi = self.X.PhysxJointAPI.Apply(joint.GetPrim())
        japi.CreateArmatureAttr(FINGER_ARMATURE)
        japi.CreateMaxJointVelocityAttr(0.10)

        drive = self.P.DriveAPI.Apply(joint.GetPrim(), "linear")
        drive.CreateTypeAttr("force")
        drive.CreateStiffnessAttr(FINGER_STIFFNESS)
        drive.CreateDampingAttr(FINGER_DAMPING)
        drive.CreateMaxForceAttr(FINGER_MAX_FORCE)
        drive.CreateTargetPositionAttr(sign * 0.04)

    def robot_geom(self, path, i):
        r = self.arm
        m = r.model
        g = m.geom(i)
        gname = g.name or ""
        self.geom_ids[path] = i
        collision = bool(g.contype[0])
        color = "dark" if collision or "wrist" in path else "white"
        rot = r.R.from_quat(g.quat[[1, 2, 3, 0]]).as_matrix()
        if g.type[0] == r.mj.mjtGeom.mjGEOM_MESH:
            j = g.dataid[0]
            a, b = m.mesh_vertadr[j], m.mesh_faceadr[j]
            points = m.mesh_vert[a : a + m.mesh_vertnum[j]]
            faces = m.mesh_face[b : b + m.mesh_facenum[j]]
            mesh = assets.mesh(self, path, points @ rot.T + g.pos, faces)
            prim = mesh.GetPrim()
            self.paint(prim, color, 1.0)
            if collision:
                self.collider(prim)
                self.P.MeshCollisionAPI.Apply(prim).CreateApproximationAttr("convexHull")
                mesh.MakeInvisible()
            return
        kind, size = "box", 2 * g.size
        if g.type[0] == r.mj.mjtGeom.mjGEOM_CYLINDER:
            kind, size = "cylinder", size[[0, 0, 1]]
        if g.type[0] == r.mj.mjtGeom.mjGEOM_SPHERE:
            kind, size = "sphere", [size[0]] * 3
        is_finger = i in r.finger_geoms
        is_wheel = gname in WHEEL_BODY_NAMES
        is_caster = gname.endswith("_caster")
        friction = 1.6 if is_finger else 1.2 if is_wheel else 0.003 if is_caster else 1.0
        prim = self.shape(
            path,
            g.pos,
            size,
            "dark" if is_wheel else "slate" if is_caster else color,
            kind,
            collision,
            rot,
            friction,
        )
        if is_finger:
            self._paint_compliant_material(
                prim,
                color,
                friction,
                float(room.FINGER_PAD_STIFFNESS_NM) / room.FINGER_PAD_BOX_CONTACTS,
                float(room.FINGER_PAD_DAMPING_NSM) / room.FINGER_PAD_BOX_CONTACTS,
            )
        elif is_wheel:
            # Native implicit cylinder collider with compliant tire contact resolves
            # rigid multi-contact straddle jitter along the 4 mm carpet bevel.
            self._paint_compliant_material(
                prim,
                "dark",
                friction,
                WHEEL_TIRE_CONTACT_STIFFNESS,
                WHEEL_TIRE_CONTACT_DAMPING,
            )
            self.X.PhysxCollisionAPI(prim).CreateContactOffsetAttr(0.001)
        elif is_caster:
            self._paint_low_friction(prim, "slate", 0.003)
            self.X.PhysxCollisionAPI(prim).CreateContactOffsetAttr(0.001)
        elif kind != "box":
            self.G.Imageable(prim).MakeInvisible()

    def contacts(self, headers, data):
        for h in headers:
            if not h.num_contact_data:
                continue
            p0, p1 = str(self.path(h.collider0)), str(self.path(h.collider1))
            if p0 not in self.geom_ids or p1 not in self.geom_ids:
                continue
            a, b = self.geom_ids[p0], self.geom_ids[p1]
            for p in data[h.contact_data_offset : h.contact_data_offset + h.num_contact_data]:
                u, n = p.impulse, p.normal
                force = abs(u.x * n.x + u.y * n.y + u.z * n.z) / DT
                self.arm.impulses.append((a, b, force))

    def readback(self):
        r = self.arm
        m, d = r.model, r.data

        # Floating chassis root state from PhysX
        root_tf = self.robot.get_root_transforms()[0].astype(float)
        root_vel = self.robot.get_root_velocities()[0].astype(float)
        self.base_q[:3] = root_tf[:3]
        self.base_q[3:7] = root_tf[[6, 3, 4, 5]]  # xyzw -> wxyz
        self.base_v[:] = root_vel

        # Articulation 23-DOF joint states
        q_dof = self.robot.get_dof_positions()[0].astype(float)
        qd_dof = self.robot.get_dof_velocities()[0].astype(float)
        tau_dof = self.robot.get_dof_projected_joint_forces()[0].astype(float)

        d.qpos[self.wheel_q] = q_dof[self.wheel_dof_idx]
        d.qvel[self.wheel_v] = qd_dof[self.wheel_dof_idx]
        d.qpos[self.wheel_susp_q] = q_dof[self.wheel_susp_dof_idx]
        d.qvel[self.wheel_susp_v] = qd_dof[self.wheel_susp_dof_idx]

        r.lift.qpos[0] = q_dof[self.lift_dof_idx]
        d.qvel[self.lift_dadr] = qd_dof[self.lift_dof_idx]

        d.qpos[r.head_q] = q_dof[self.head_dof_idx]
        d.qvel[r.head_v] = qd_dof[self.head_dof_idx]

        arm_q = q_dof[self.arm_dof_idx]
        arm_qd = qd_dof[self.arm_dof_idx]
        arm_tau = tau_dof[self.arm_dof_idx]
        d.qpos[r.all_arm_qadr] = arm_q
        d.qvel[r.all_arm_dadr] = arm_qd
        self.arm_tau[:] = arm_tau
        self.arm_tracking_err[:] = self.np.abs(arm_q - self.arm_target_q)

        finger_q = self.finger_signs * q_dof[self.finger_dof_idx]
        finger_qd = self.finger_signs * qd_dof[self.finger_dof_idx]
        f_qadr = r.arms["left"]["fqadr"] + r.arms["right"]["fqadr"]
        f_dadr = r.arms["left"]["fdadr"] + r.arms["right"]["fdadr"]
        d.qpos[f_qadr] = finger_q
        d.qvel[f_dadr] = finger_qd

        # Free objects and drawer
        for name in r.parts:
            body = m.body(name)
            i, j = m.jnt_qposadr[body.jntadr[0]], body.dofadr[0]
            pos, quat = self.transform(name)
            d.qpos[i : i + 3] = pos
            d.qpos[i + 3 : i + 7] = quat[[3, 0, 1, 2]]
            d.qvel[j : j + 6] = self.bodies[name].get_velocities()[0]
        d.joint(DRAWER).qpos[0] = m.body(DRAWER).pos[0] - self.transform(DRAWER)[0][0]

        r.mj.mj_fwdPosition(m, d)
        r.update_pose()
        r.base_collision = r.static_collision = False
        pairs = {(a, b) for a, b, f in r.impulses if f > 0.0}
        self.hit = self.collision(pairs)

    def check_chassis_tilt(self):
        if float(self.arm.chassis.xmat[8]) < self.tilt_cos_min:
            raise RuntimeError("chassis tilt exceeds 5 degrees")

    def collision(self, pairs):
        r = self.arm
        moving = r.driving or r.lifting
        payload = {g for g, name in r.graspable.items() if name in r.carried} if moving else set()
        raw_floors = getattr(r, "floor_geoms", None)
        floor_geoms = raw_floors if isinstance(raw_floors, (set, frozenset)) else {r.floor}
        for a, b in pairs:
            if b in r.robot_geoms or (a not in r.robot_geoms and b in payload):
                a, b = b, a
            if b in r.robot_geoms or (a in r.supports and b in floor_geoms):
                continue
            if a not in r.robot_geoms and a not in payload:
                continue
            hand = a in r.finger_geoms or a in r.palm_geoms
            allowed = b in payload if moving else b in r.handles or b in r.graspable
            if hand and allowed:
                continue
            r.base_collision = r.driving or a not in r.bimanual_geoms
            r.static_collision = b not in r.graspable
            return "contact with obstacle"

    def check_arm_reflexes(self):
        """Evaluate joint torque saturation and tracking lag reflexes."""
        over = self.np.abs(self.arm_tau) >= self.arm_tau_max * TORQUE_REFLEX_RATIO
        self.torque_over_steps = self.np.where(over, self.torque_over_steps + 1, 0)
        tripped = self.torque_over_steps >= TORQUE_REFLEX_STEPS
        if tripped.any():
            idx = int(tripped.argmax())
            side = "left" if idx < 7 else "right"
            j = (idx % 7) + 1
            limit = self.arm_tau_max[idx]
            return f"torque reflex: {side} joint {j} hit {limit:g} N m limit"

        if self.arm.command in ("move_ee", "move_j"):
            max_err = float(self.arm_tracking_err.max())
            if max_err > ARM_LAG_RAD:
                idx = int(self.arm_tracking_err.argmax())
                side = "left" if idx < 7 else "right"
                return f"blocked: {side} joint {(idx % 7) + 1} lags ({max_err:.3f} rad)"
        return None

    def step(self):
        r = self.arm
        d = r.data
        pos_targets, vel_targets = self._compose_dof_targets()
        self.robot.set_dof_position_targets(
            pos_targets.reshape(1, -1).astype("float32"), self.robot_index
        )
        self.robot.set_dof_velocity_targets(
            vel_targets.reshape(1, -1).astype("float32"), self.robot_index
        )
        r.impulses = []
        self.sim.simulate(DT, self.time)
        self.sim.fetch_results()
        self.time += DT
        d.time = self.time
        self.readback()
        if getattr(r, "_track_contact_arm", None) is not None:
            r._contact_peak_n = max(
                r._contact_peak_n, r.hand_contact_force(r._track_contact_arm)
            )
        sample = self.log.write() if self.log else None
        if self.glass_rules:
            if sample is None:
                sample = mobile.sample_room_frame(r, self._glass_held)
            self._check_glass_shatter(sample)
        self.check_chassis_tilt()
        if r.effects:
            r.effects.sample(r)

    def state(self):
        return self.arm.state()

    def start(self, command, args):
        r = self.arm
        try:
            r.start(command, mobile.parse(command, args))
            self.torque_over_steps.fill(0)
            self._set_wheel_brake(command != "drive")
        except ValueError:
            r.command = None
            raise

    def safe(self):
        return self.hit is None

    def setpoint(self, t):
        r = self.arm
        d = r.data
        if r.command == "drive":
            r._motion(t)
        elif r.command == "set_torso":
            d.ctrl[r.wheels] = [0.0, 0.0]
            r._motion(t)
        elif r.command == "look_head":
            d.ctrl[r.wheels] = [0.0, 0.0]
            r._motion(t)
        elif r.command == "grip":
            d.ctrl[r.wheels] = [0.0, 0.0]
            r._setpoint(t)
        else:
            d.ctrl[r.wheels] = [0.0, 0.0]
            r._setpoint(t)
            n = len(r.plan) - 1
            x = min(t / r.duration, 1.0) * n
            k = min(int(x), n - 1)
            cmd = r.plan[k] + (x - k) * (r.plan[k + 1] - r.plan[k])
            if r.active_arm == "left":
                self.arm_target_q[:7] = cmd
            elif r.active_arm == "right":
                self.arm_target_q[7:] = cmd
            else:
                self.arm_target_q[:] = cmd

    def advance(self):
        r = self.arm
        if r.command:
            t = r.track(self.setpoint)
        self.step()
        if self.hit:
            raise isaac.ProtectiveStop("collision reflex: " + self.hit)
        reflex = self.check_arm_reflexes()
        if reflex:
            raise isaac.ProtectiveStop(reflex)
        if not r.command:
            return
        if r.inject:
            r.inject = r.fault_once = False
            raise isaac.ProtectiveStop("injected carry fault")
        goal = dict(status="executing")
        if r.command == "move_ee" and getattr(r, "stop_on_contact_n", None) is not None:
            contact_n = r.hand_contact_force(r.active_arm)
            if contact_n >= r.stop_on_contact_n:
                command = r.command
                r._contact_peak_n = contact_n
                r._track_contact_arm = r.active_arm
                try:
                    confirmed = self.hold(completed=False)
                finally:
                    r._track_contact_arm = None
                if not confirmed:
                    raise RuntimeError("hold not confirmed")
                if r.on_hold is not None:
                    r.on_hold()
                r.command = command
                r.feedback(goal)
                r.command = None
                if self.hit:
                    raise isaac.ProtectiveStop("collision reflex: " + self.hit)
                goal["result"] = {
                    "stopped_on_contact": True,
                    "contact_n": r._contact_peak_n,
                }
                goal["status"] = "succeeded"
                return goal
        if t >= r.duration:
            if (
                r.command == "grip"
                and getattr(r, "grip_width_m", None) is not None
                and t < r.duration + GRIP_WIDTH_SETTLE_S
                and not r._reached()
                and not (getattr(r, "grip_closing", False) and r.measure_grip(r.active_arm)["holding"])
            ):
                return goal
            command = r.command
            if command == "move_ee":
                r._contact_peak_n = r.hand_contact_force(r.active_arm)
                r._track_contact_arm = r.active_arm
            try:
                confirmed = self.hold(completed=True)
            finally:
                r._track_contact_arm = None
            if not confirmed:
                raise RuntimeError("hold not confirmed")
            if r.on_hold is not None:
                r.on_hold()
            r.command = command
            r.feedback(goal)
            r.command = None
            if self.hit:
                raise isaac.ProtectiveStop("collision reflex: " + self.hit)
            if command == "drive" and (
                math.dist(r.pose[:2], r.target) > 0.02
                or abs(math.remainder(r.pose[2] - r.heading, math.tau)) > 0.02
            ):
                raise isaac.ProtectiveStop("drive outside tolerance")
            if command == "set_torso" and abs(r.target - float(r.lift.qpos[0])) > 0.001:
                raise isaac.ProtectiveStop("lift outside tolerance")
            if command == "look_head" and max(
                abs(float(t_q) - float(q))
                for t_q, q in zip(r.target, r.data.qpos[r.head_q])
            ) > room.HEAD_TOL_RAD:
                raise isaac.ProtectiveStop("look_head outside tolerance")
            if command == "move_ee":
                goal["result"] = {
                    "stopped_on_contact": False,
                    "contact_n": r._contact_peak_n,
                }
            goal["status"] = "succeeded"
        return goal

    def _hold_snapshot(self):
        r = self.arm
        d = r.data
        return (
            tuple(float(v) for v in self.base_q[:3]),
            tuple(float(v) for v in self.base_q[3:7]),
            tuple(float(v) for v in d.qpos[r.robot_qadr]),
            tuple(tuple(float(v) for v in d.site_xpos[a["site"]]) for a in r.arms.values()),
        )

    @staticmethod
    def _motion_still(before, after, elapsed_s):
        b_pos, b_quat, b_q, b_tcps = before
        a_pos, a_quat, a_q, a_tcps = after
        limit = elapsed_s * HOLD_STILL_TOL
        return (
            math.dist(b_pos, a_pos) < limit
            and _quat_angle(b_quat, a_quat) < limit
            and all(abs(aq - bq) < limit for bq, aq in zip(b_q, a_q))
            and all(math.dist(bt, at) < limit for bt, at in zip(b_tcps, a_tcps))
        )

    def _solver_vel_ok(self):
        r = self.arm
        d = r.data
        return (
            math.hypot(*self.base_v[:3]) < HOLD_SOLVER_VEL_MAX
            and math.hypot(*self.base_v[3:]) < HOLD_SOLVER_VEL_MAX
            and all(abs(float(v)) < HOLD_SOLVER_VEL_MAX for v in d.qvel[r.robot_dadr])
        )

    def hold(self, *, completed=False):
        r = self.arm
        d = r.data
        q0 = d.qpos[r.all_arm_qadr].copy()
        v0 = d.qvel[r.all_arm_dadr].copy()
        brake = max(DT, float((abs(v0) / r.all_arm_qdd_stop).max()))
        d.ctrl[r.wheels] = [0.0, 0.0]
        if self.wheel_braked:
            self.wheel_hold_q[:] = d.qpos[self.wheel_q]
        if r.lifting:
            d.ctrl[r.lift_ctrl] = r.target if completed else float(r.lift.qpos[0])
        if r.looking:
            d.ctrl[r.head_act] = r.target if completed else d.qpos[r.head_q]
        if r.command == "grip" and r.active_arm in ARMS:
            arm = r.arms[r.active_arm]
            q_avg = float(d.qpos[arm["fqadr"]].mean())
            if getattr(r, "grip_closing", r.target == 0.0) and r.measure_grip(r.active_arm)["holding"]:
                margin = FINGER_PINCH_MARGIN
                max_force_n = getattr(r, "grip_max_force_n", None)
                if max_force_n is not None:
                    margin = min(margin, max_force_n / r.grip_kp)
                d.ctrl[arm["gact"]] = max(r.target, q_avg - margin)
            else:
                d.ctrl[arm["gact"]] = q_avg
        r.command = None
        self.torque_over_steps.fill(0)
        starts = []
        latched = False
        for i in range(240):
            t = (i + 1) * DT
            ctrl_changed = False
            if t <= brake:
                target = isaac.brake_target(q0, v0, t, brake, r.all_arm_lead)
                d.ctrl[r.all_arm_act] = target
                self.arm_target_q[:] = target
                ctrl_changed = True
            elif not latched:
                q_now = d.qpos[r.all_arm_qadr].copy()
                d.ctrl[r.all_arm_act] = q_now
                self.arm_target_q[:] = q_now
                ctrl_changed = True
                holding = any(r.measure_grip(side)["holding"] for side in ARMS)
                latched = float(abs(d.qvel[r.all_arm_dadr]).max()) < 0.005 or (
                    t > brake + HOLD_LATCH_S and holding
                )
            if not self.wheel_braked and float(abs(d.qvel[self.wheel_v]).max()) < WHEEL_BRAKE_ENGAGE_SPEED:
                self._set_wheel_brake(True)
                ctrl_changed = True
            before = self._hold_snapshot()
            self.step()
            if self.hit and r.lifting:
                d.ctrl[r.lift_ctrl] = float(r.lift.qpos[0])
                ctrl_changed = True
            after = self._hold_snapshot()
            step_still = (
                latched
                and not ctrl_changed
                and self._motion_still(before, after, DT)
                and self._solver_vel_ok()
            )
            if step_still:
                starts.append(before)
                if len(starts) >= HOLD_CONFIRM_STEPS:
                    if self._motion_still(
                        starts[-HOLD_CONFIRM_STEPS], after, HOLD_CONFIRM_STEPS * DT
                    ):
                        r.driving = r.lifting = r.looking = False
                        for side in ARMS:
                            r.arms[side]["orient"] = r.tool(side)
                        return True
                    starts.pop(0)
            else:
                starts.clear()
        return False


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--scene", default="default")
    mode.add_argument("--warmup", action="store_true")
    parser.add_argument("--visual-dr", action="store_true")
    parser.add_argument("--shatter-glass", action="store_true")
    parser.add_argument("--physics-log")
    args = perturb.parse_args(parser)
    if args.warmup:
        try:
            room_assets.warmup()
        except (OSError, ValueError) as exc:
            print(f"room asset warmup warning: {exc}; continuing with fallback", file=sys.stderr)
    try:
        scene = room.load_scene(
            "room:" + list(room.TASKS)[-1] if args.warmup else args.scene, args.seed
        )
        stream = (
            open(args.physics_log, "x", buffering=1, encoding="utf-8")
            if args.physics_log and not args.warmup
            else nullcontext()
        )
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    isaac.run(args, stream, scene, RoomBackend, Driver, shatter_glass=args.shatter_glass)


if __name__ == "__main__":
    main()
