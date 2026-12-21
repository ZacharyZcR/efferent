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
    )
    from . import isaac_universal_driver as isaac, perturb, room_scenes as room
else:
    import fetch_g1_assets
    import g1_mobile_mujoco_driver as mobile
    import isaac_assets as assets
    import isaac_universal_driver as isaac
    import perturb
    import room_scenes as room

DT = isaac.DT
ARMS = mobile.g1.ARMS
DRAWER = "desk_drawer"
HELLO = dict(mobile.HELLO, driver="isaac-g1-mobile")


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

    def link(parent, name, pos, axis="0 0 1", limits=(-1, 1), quat="1 0 0 0"):
        body = ET.SubElement(parent, "body", name=name, pos=room.g1.numbers(pos), quat=quat)
        if parent is not world:
            joint = "waist_pitch_joint" if name == "torso_link" else name.replace("_link", "_joint")
            ET.SubElement(body, "joint", name=joint, axis=axis, range=room.g1.numbers(limits))
            ET.SubElement(controls, "position", name=joint, joint=joint, kp="500")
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
        for suffix, axis, offset, limits, roll in zip(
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
        ):
            x, y, z = offset
            quat = room.g1.numbers((math.cos(roll / 2), sign * math.sin(roll / 2), 0, 0))
            direction = " ".join("1" if a == axis else "0" for a in "xyz")
            parent = link(parent, side + "_" + suffix, (x, sign * y, z), direction, limits, quat)
            block(parent, (0.024, 0.024, 0.024))
    ET.ElementTree(tree).write(root / "g1.xml")


class Planner(mobile.MobileRobot):
    """Use the mobile planner's coordinates and sensors without stepping MuJoCo."""

    impulses = ()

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

    def start(self, command, values):
        super().start(command, values)
        if command == "drive":
            forward, turn = values
            self.origin = self.pose.copy()
            self.turn = turn
            self.turn_s = abs(turn) / mobile.TURN_SPEED
            self.duration = self.turn_s + abs(forward) / mobile.LINEAR_SPEED
            self.delta = self.axis * forward

    def contacts(self):
        return iter(self.impulses)


class PhysicsLog(mobile.PhysicsLog):
    def emit(self, row):
        super().emit(dict(row, collision_geometry=self.r.collision_geometry))


def camera_info(camera, backend):
    r = backend.arm
    cam = r.data.cam(camera)
    focal = isaac.HEIGHT / (2 * math.tan(math.radians(r.model.cam(camera).fovy[0]) / 2))
    return dict(
        camera=camera,
        width=isaac.WIDTH,
        height=isaac.HEIGHT,
        intrinsics=dict(fx=focal, fy=focal, cx=isaac.WIDTH / 2, cy=isaac.HEIGHT / 2),
        extrinsics=dict(pos=cam.xpos.tolist(), rot_world_from_cam=cam.xmat.reshape(3, 3).tolist()),
    )


class Driver(isaac.Driver):
    cameras = Planner.cameras
    default_camera = None
    calibration = staticmethod(camera_info)
    validate = staticmethod(mobile.parse)

    def __init__(self, backend, **kwargs):
        super().__init__(backend, **kwargs)
        self.hello = backend.arm.hello(HELLO)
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
    def __init__(self, scene, log, *, visual_dr, seed, perturb):
        self.open_stage(scene, seed, perturb, gpu=False, limit_cpu_threads=4)
        import mujoco
        from scipy.spatial.transform import Rotation

        self.arm = r = Planner(mujoco, scene, perturb=perturb, seed=seed)
        self.np, r.R = r.np, Rotation
        # Kinematic setpoints need no servo lag compensation.
        r.all_arm_lead.fill(0.0)
        for arm in r.arms.values():
            arm["lead"].fill(0.0)

        self.collision_geometry = r.collision_geometry
        print(f"collision_geometry={self.collision_geometry}", file=sys.__stderr__)
        self.base_q = r.data.joint("base").qpos
        self.base_v = r.twist
        self.lift_dadr = int(r.model.joint("lift").dofadr[0])
        self.wheel_q = [int(r.model.joint(n).qposadr[0]) for n in ("left_wheel", "right_wheel")]
        self.wheel_v = [int(r.model.joint(n).dofadr[0]) for n in ("left_wheel", "right_wheel")]
        self.log = PhysicsLog(r, log, perturb, seed) if log else None
        self.tint, self.wood_roughness = assets.lighting(self, visual_dr, seed, tabletop=False)
        self.apple = None
        self.time = 0.0
        self.geom_ids = {}
        self.mounts = {}
        self.drives = {}
        self.build_scene()
        self.build_robot()
        self.attach("numpy")
        self.view.initialize_kinematic_bodies()
        self.links = self.view.create_rigid_body_view("/G1/*")
        self.ids = [r.model.body(p.split("/")[-1]).id for p in self.links.prim_paths]
        self.link_ops = [
            self.G.Xform.Get(self.stage, p).GetOrderedXformOps() for p in self.links.prim_paths
        ]
        self.indices = self.np.arange(len(self.ids), dtype="int32")
        self.bodies = {
            key: self.view.create_rigid_body_view("/" + key)
            for key in [*r.parts, DRAWER, *self.drives]
        }
        self.subscription = self.sim.subscribe_contact_report_events(self.contacts)
        self.step()

    def focal_px(self, camera):
        return camera_info(camera, self)["intrinsics"]["fx"]

    def create_camera(self, camera):
        cam = self.G.Camera.Define(self.stage, "/camera_" + camera)
        self.mounts[camera] = cam.AddTranslateOp(), cam.AddOrientOp()
        self.aim(camera)
        return cam

    def aim(self, camera):
        info = camera_info(camera, self)
        extr = info["extrinsics"]
        pos, rot = self.mounts[camera]
        pos.Set(self.F.Vec3d(*extr["pos"]))
        rot.Set(self.quat(extr["rot_world_from_cam"]))

    def sync_visuals(self):
        super().sync_visuals()
        # PhysX writes dynamic bodies back to USD, but leaves kinematic
        # transforms at their authored poses when driven by tensor targets.
        d = self.arm.data
        for i, (pos, rot) in zip(self.ids, self.link_ops):
            pos.Set(self.F.Vec3d(*map(float, d.xpos[i])))
            rot.Set(self.F.Quatf(*map(float, d.xquat[i])))
        for camera in self.mounts:
            self.aim(camera)

    def transform(self, key):
        row = self.bodies[key].get_transforms()[0]
        return row[:3], row[3:]

    def body(self, path, pos, mass, quat=None, robot=False, kinematic=False):
        x = self.G.Xform.Define(self.stage, path)
        x.AddTranslateOp().Set(self.F.Vec3d(*map(float, pos)))
        if quat is not None:
            x.AddOrientOp().Set(self.F.Quatf(*map(float, quat)))
        prim = x.GetPrim()
        self.rigid(prim, mass, robot, kinematic)
        api = self.X.PhysxRigidBodyAPI(prim)
        api.CreateSolverPositionIterationCountAttr(16)
        api.CreateSolverVelocityIterationCountAttr(4)
        return prim

    def build_scene(self):
        r = self.arm
        world = ET.Element("worldbody")
        room.furniture(world)
        drawer = world.find("body")
        offset = r.model.body(DRAWER).pos
        self.body("/" + DRAWER, r.data.body(DRAWER).xpos, 0.27)
        rail = self.P.PrismaticJoint.Define(self.stage, "/rail")
        rail.CreateBody1Rel().SetTargets(["/" + DRAWER])
        rail.CreateAxisAttr("X")
        rail.CreateLocalPos0Attr(tuple(offset))
        rail.CreateLowerLimitAttr(-0.165)
        rail.CreateUpperLimitAttr(0.0)
        self.P.DriveAPI.Apply(rail.GetPrim(), "linear").CreateDampingAttr(2.0)
        for parent, path in ((world, "/Room/"), (drawer, "/" + DRAWER + "/")):
            for geom in parent.findall("geom"):
                key = geom.get("name")
                g = r.model.geom(key)
                usd_path = path + key.replace("-", "_")
                self.geom_ids[usd_path] = g.id
                wood = geom.get("material") == "wood"
                color = (
                    "wood" if wood else "dark" if geom.get("material") == "graphite" else "slate"
                )
                pos, size = (
                    (g.pos, 2 * g.size) if key != "floor" else ((0, 0, -0.025), (4, 4, 0.05))
                )
                rot = r.R.from_quat(g.quat[[1, 2, 3, 0]]).as_matrix()
                prim = self.shape(usd_path, pos, size, color, collision=key != "tray", rot=rot)
                if wood:
                    assets.box(self, prim, "wood", None, self.wood_roughness)
        for obj in self.spec["objects"]:
            key = obj["id"]
            self.compound(dict(obj, pos=r.data.body(key).xpos.tolist()))
            x = self.G.Xform.Get(self.stage, "/" + key)
            x.AddOrientOp().Set(self.F.Quatf(*map(float, r.data.body(key).xquat)))
            self.P.MassAPI(x.GetPrim()).CreateMassAttr(float(r.model.body(key).mass[0]))
            for i in range(len(obj["_parts"])):
                path = f"/{key}/part_{i}"
                gid = int(r.model.body(key).geomadr[0]) + i
                self.geom_ids[path] = gid
                prim = self.stage.GetPrimAtPath(path)
                if prim.IsA(self.G.Cylinder):
                    self.round_hull(prim, gid)
                if self.perturb != "nominal":
                    self.paint(prim, obj["color"], float(r.model.geom_friction[gid, 0]))
                if key == "glass_cup":
                    self.G.Imageable(prim).MakeInvisible()
                    self.cups[key] = cup = assets.cup(self, key, obj["size_m"])
                    self.visuals[key] = cup.AddTranslateOp(), cup.AddOrientOp()

            self.finish(obj)

    def round_hull(self, prim, gid):
        # Flat opposing facets keep the contact manifold stable at rest.
        prim.RemoveAPI(self.P.CollisionAPI)
        prim.RemoveAPI(self.X.PhysxCollisionAPI)
        n = 32
        angles = (self.np.arange(n) + 0.5) * math.tau / n
        points = [(0.5 * math.cos(a), 0.5 * math.sin(a), z) for z in (-0.5, 0.5) for a in angles]
        faces = [(i, (i + 1) % n, (i + 1) % n + n, i + n) for i in range(n)]
        path = str(prim.GetPath()) + "/hull"
        hull = assets.mesh(self, path, points, faces)
        hull.MakeInvisible()
        self.geom_ids[path] = gid
        self.collider(hull.GetPrim())
        self.P.MeshCollisionAPI.Apply(hull.GetPrim()).CreateApproximationAttr("convexHull")

    def finish(self, obj):
        """Visual-only details, in object coordinates."""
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
            detail("plug", (x * 0.38, 0, 0), (x * 0.26, y + 0.001, z + 0.001), "slate")
            detail("led", (-0.01, 0, z / 2), (0.004, 0.004, 0.001), "green")
        elif shape == "keys":
            detail("bow", (-0.01, 0, z / 2), (0.015, 0.015, 0.001), "slate", "cylinder")
            detail("blade", (0.006, 0, z / 2), (0.024, 0.006, 0.001), "slate")
        elif shape in ("paper", "wrapper"):
            prim = self.stage.GetPrimAtPath(f"/{key}/part_0")
            assets.box(self, prim, "paper", (220, 211, 190), 0.91)

    def build_robot(self):
        r = self.arm
        m, d = r.model, r.data
        for bid in sorted(set(m.geom_bodyid[list(r.robot_geoms)])):
            name = m.body(bid).name
            finger = "_finger_" in name
            path = ("/" if finger else "/G1/") + name
            self.body(
                path,
                d.xpos[bid],
                0.08 if finger else 1.0,
                d.xquat[bid],
                True,
                not finger,
            )
            if finger:
                self.finger(name, bid)
            for i in range(m.body_geomadr[bid], m.body_geomadr[bid] + m.body_geomnum[bid]):
                self.robot_geom(path + "/g" + str(i), i)

    def robot_geom(self, path, i):
        r = self.arm
        m = r.model
        g = m.geom(i)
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
        prim = self.shape(
            path,
            g.pos,
            size,
            color,
            kind,
            collision,
            rot,
            1.6 if i in r.finger_geoms else 1.0,
        )
        if kind != "box" and i not in r.supports:
            self.G.Imageable(prim).MakeInvisible()

    def finger(self, name, bid):
        m = self.arm.model
        parent = m.body(m.body_parentid[bid]).name
        joint = self.P.PrismaticJoint.Define(self.stage, "/slide_" + name)
        joint.CreateBody0Rel().SetTargets(["/G1/" + parent])
        joint.CreateBody1Rel().SetTargets(["/" + name])
        joint.CreateLocalPos0Attr(tuple(m.body_pos[bid]))
        joint.CreateAxisAttr("Y")
        sign = 1 if name.endswith("_a") else -1
        joint.CreateLowerLimitAttr(min(0.0, sign * 0.04))
        joint.CreateUpperLimitAttr(max(0.0, sign * 0.04))
        drive = self.P.DriveAPI.Apply(joint.GetPrim(), "linear")
        drive.CreateStiffnessAttr(150.0)
        drive.CreateDampingAttr(7.0)
        self.drives[name] = drive.CreateTargetPositionAttr(sign * 0.04), sign

    def contacts(self, headers, data):
        for h in headers:
            if not h.num_contact_data:
                continue
            a, b = (self.geom_ids[str(self.path(i))] for i in (h.collider0, h.collider1))
            for p in data[h.contact_data_offset : h.contact_data_offset + h.num_contact_data]:
                u, n = p.impulse, p.normal
                force = abs(u.x * n.x + u.y * n.y + u.z * n.z) / DT
                self.arm.impulses.append((a, b, force))

    def readback(self):
        r = self.arm
        m, d = r.model, r.data
        for name in r.parts:
            body = m.body(name)
            i, j = m.jnt_qposadr[body.jntadr[0]], body.dofadr[0]
            pos, quat = self.transform(name)
            d.qpos[i : i + 3] = pos
            d.qpos[i + 3 : i + 7] = quat[[3, 0, 1, 2]]
            d.qvel[j : j + 6] = self.bodies[name].get_velocities()[0]
        d.joint(DRAWER).qpos[0] = m.body(DRAWER).pos[0] - self.transform(DRAWER)[0][0]
        for name, (_, sign) in self.drives.items():
            bid = m.body(name).id
            wrist = m.body_parentid[bid]
            y = d.xmat[wrist].reshape(3, 3)[:, 1]
            q = sign * (y @ (self.transform(name)[0] - d.xpos[wrist]))
            i = m.jnt_qposadr[m.body_jntadr[bid]]
            d.qvel[m.body_dofadr[bid]] = (q - d.qpos[i]) / DT
            d.qpos[i] = q
        # Static vs kinematic pairs do not generate a PhysX impulse. Check
        # intersections too, with all free poses taken from this PhysX step.
        r.mj.mj_fwdPosition(m, d)
        r.update_pose()
        r.base_collision = r.static_collision = False
        pairs = set(map(tuple, d.contact.geom.tolist()))
        pairs.update((a, b) for a, b, f in r.impulses if f > 0.0)
        self.hit = self.collision(pairs)

    def collision(self, pairs):
        r = self.arm
        moving = r.driving or r.lifting
        payload = {g for g, name in r.graspable.items() if name in r.carried} if moving else set()
        for a, b in pairs:
            if b in r.robot_geoms or (a not in r.robot_geoms and b in payload):
                a, b = b, a
            if b in r.robot_geoms or (a in r.supports and b == r.floor):
                continue
            if a not in r.robot_geoms and a not in payload:
                continue
            hand = a in r.finger_geoms or a in r.palm_geoms
            allowed = b in payload if moving else b in r.handles or b in r.graspable
            if hand and allowed:
                continue
            r.base_collision = r.driving or a not in r.bimanual_geoms
            r.static_collision = b not in r.graspable
            return f"contact with {r.model.geom(b).name}"

    def step(self):
        r = self.arm
        m, d = r.model, r.data
        r.mj.mj_kinematics(m, d)
        poses = self.np.column_stack((d.xpos[self.ids], d.xquat[self.ids][:, [1, 2, 3, 0]]))
        self.links.set_kinematic_targets(poses.astype("float32"), self.indices)
        r.impulses = []
        self.sim.simulate(DT, self.time)
        self.sim.fetch_results()
        self.time += DT
        d.time = self.time
        self.readback()
        if self.log:
            self.log.write()
        if r.effects:
            r.effects.sample(r)

    def state(self):
        return self.arm.state()

    def start(self, command, args):
        r = self.arm
        try:
            r.start(command, mobile.parse(command, args))
        except ValueError:
            r.command = None
            raise

    def safe(self):
        return self.hit is None

    def setpoint(self, t):
        r = self.arm
        d = r.data
        if r.command == "drive":
            target = r.origin.copy()
            if r.turn_s:
                target[2] += r.turn * min(1.0, t / r.turn_s)
            if r.duration > r.turn_s:
                u = max(0.0, min(1.0, (t - r.turn_s) / (r.duration - r.turn_s)))
                target[:2] += r.delta * u
            vx, vy, wz = ((target - r.pose) / DT).tolist()
            x, y, yaw = target.tolist()
            self.base_q[:3] = [x, y, room.RADIUS]
            self.base_q[3:] = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
            self.base_v[:] = [vx, vy, 0.0, 0.0, 0.0, wz]
            r.pose[:] = target
            v_lin = vx * math.cos(yaw) + vy * math.sin(yaw)
            diff = wz * room.HALF_TRACK
            wheel_w = [(v_lin - diff) / room.RADIUS, (v_lin + diff) / room.RADIUS]
            d.qvel[self.wheel_v] = wheel_w
            d.qpos[self.wheel_q] += self.np.array(wheel_w) * DT
        elif r.command == "set_torso":
            r._motion(t)
            q_next = float(d.ctrl[r.lift_ctrl])
            d.qvel[self.lift_dadr] = (q_next - float(r.lift.qpos[0])) / DT
            r.lift.qpos[0] = q_next
        elif r.command == "look_head":
            r._motion(t)
            d.qpos[r.head_q] += r.head_speed * DT
            d.qvel[r.head_v] = r.head_speed
        elif r.command == "grip":
            r._setpoint(t)
            for name, (attr, sign) in self.drives.items():
                if name.startswith(r.active_arm):
                    attr.Set(float(sign * d.ctrl[r.arms[r.active_arm]["gact"]]))
        else:
            r._setpoint(t)
            d.qvel[r.all_arm_dadr] = (d.ctrl[r.all_arm_act] - d.qpos[r.all_arm_qadr]) / DT
            d.qpos[r.all_arm_qadr] = d.ctrl[r.all_arm_act]

    def advance(self):
        r = self.arm
        if r.command:
            t = r.track(self.setpoint)
        self.step()
        if self.hit:
            raise isaac.ProtectiveStop("collision reflex: " + self.hit)
        if not r.command:
            return
        if r.inject:
            r.inject = r.fault_once = False
            raise isaac.ProtectiveStop("injected carry fault")
        goal = dict(status="executing")
        if t >= r.duration:
            command = r.command
            if not self.hold():
                raise RuntimeError("hold not confirmed")
            if r.on_hold is not None:
                r.on_hold()
            r.command = command
            r.feedback(goal)
            r.command = None
            if self.hit:
                raise isaac.ProtectiveStop("collision reflex: " + self.hit)
            goal["status"] = "succeeded"
        return goal

    def hold(self):
        r = self.arm
        d = r.data
        q, v = d.qpos[r.all_arm_qadr], d.qvel[r.all_arm_dadr]
        brake = max(DT, float((abs(v) / r.all_arm_qdd_stop).max()))
        self.base_v[:] = 0.0
        d.qvel[self.wheel_v] = 0.0
        d.qvel[self.lift_dadr] = 0.0
        d.ctrl[r.lift_ctrl] = float(r.lift.qpos[0])
        r.head_speed.fill(0.0)
        d.qvel[r.head_v] = 0.0
        r.command = None
        quiet = 0
        for i in range(240):
            before = d.site_xpos.copy()
            target = isaac.brake_target(q, v, min(brake, (i + 1) * DT), brake)
            d.qvel[r.all_arm_dadr] = (target - d.qpos[r.all_arm_qadr]) / DT
            d.qpos[r.all_arm_qadr] = d.ctrl[r.all_arm_act] = target
            self.step()
            still = (
                math.hypot(*self.base_v[:3]) < 0.001
                and math.hypot(*self.base_v[3:]) < 0.001
                and abs(d.qvel[r.robot_dadr]).max() < 0.001
                and all(
                    math.dist(before[a["site"]], d.site_xpos[a["site"]]) < DT * 0.001
                    for a in r.arms.values()
                )
            )
            quiet = quiet + 1 if still else 0
            if quiet >= 5:
                r.driving = r.lifting = False
                for side in ARMS:
                    r.arms[side]["orient"] = r.tool(side)
                return True
        return False


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--scene", default="default")
    mode.add_argument("--warmup", action="store_true")
    parser.add_argument("--visual-dr", action="store_true")
    parser.add_argument("--physics-log")
    args = perturb.parse_args(parser)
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
    isaac.run(args, stream, scene, RoomBackend, Driver)


if __name__ == "__main__":
    main()
