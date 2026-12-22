"""MuJoCo simulation only; never tested on or run on physical hardware.

Uncalibrated simulation parameters. See docs/perturb-sim.md.
"""

import math
import random
import xml.etree.ElementTree as ET
from collections import deque
from dataclasses import dataclass
from itertools import combinations

if __package__:
    from . import universal_scenes as universal
else:
    import universal_scenes as universal


DEPTH_HOLE_KINDS = ("transparent", "specular")
# Uncalibrated simulation assumptions for mobile-driver arm link mass modeling error.
ARM_MASS_MILD = (0.95, 1.05)
ARM_MASS_HARSH = (0.90, 1.10)


@dataclass(frozen=True)
class Profile:
    delay_s: float
    frames: int
    mass: tuple
    friction: tuple
    damping: tuple
    xy_m: float
    break_n: float
    sensor_noise: bool = False
    arm_mass: tuple = (1.0, 1.0)
    odom_init_xy_m: float = 0.0
    odom_init_yaw_rad: float = 0.0
    odom_drift_scale: tuple = (0.0, 0.0)
    handeye_pos_m: float = 0.0
    handeye_rot_rad: float = 0.0
    depth_holes: bool = False

    @property
    def has_arm_mass_mismatch(self):
        return self.arm_mass != (1.0, 1.0)

    @property
    def has_odom_drift(self):
        return bool(self.odom_init_xy_m or self.odom_init_yaw_rad or any(self.odom_drift_scale))

    @property
    def has_handeye_bias(self):
        return bool(self.handeye_pos_m or self.handeye_rot_rad)


PROFILES = {
    "mild": Profile(.010, 1, (.90, 1.10), (.80, 1.15), (.90, 1.10), .002, 18, arm_mass=ARM_MASS_MILD),
    "harsh": Profile(
        .020,
        2,
        (.80, 1.20),
        (.65, 1.25),
        (.85, 1.15),
        .004,
        22,
        sensor_noise=True,
        arm_mass=ARM_MASS_HARSH,
    ),
    "sim2real": Profile(
        .020,
        2,
        (.80, 1.20),
        (.65, 1.25),
        (.85, 1.15),
        .004,
        22,
        sensor_noise=True,
        arm_mass=ARM_MASS_HARSH,
        odom_init_xy_m=0.025,
        odom_init_yaw_rad=0.03,
        odom_drift_scale=(0.015, 0.025),
        handeye_pos_m=0.010,
        handeye_rot_rad=math.radians(1.0),
        depth_holes=True,
    ),
}


def parse_args(parser):
    parser.add_argument("--perturb", choices=["nominal", *PROFILES], default="nominal")
    parser.add_argument("--seed", type=int, default=0)
    return parser.parse_args()


def hello(message, arm):
    if not arm.effects:
        return message
    caps = dict(message["capabilities"], perturb=arm.effects.metadata)
    return dict(message, capabilities=caps)


def touching(a, b):
    gaps = [abs(x - y) - (u + v) / 2 for x, y, u, v in
            zip(a["pos"], b["pos"], a["size_m"], b["size_m"])]
    return abs(max(gaps)) < 1e-7 and sum(g < -1e-7 for g in gaps) == 2


def add_welds(root, scene):
    if "_welds" not in scene:
        return
    section = root.find("equality")
    if section is None:
        section = ET.SubElement(root, "equality")
    for i, (a, b) in enumerate(scene["_welds"]):
        ET.SubElement(section, "weld", name=f"bond_{i}", body1=a, body2=b)


class BreakableWeld:
    def __init__(self, arm, threshold):
        self.threshold = threshold
        pairs = (arm.scene or {}).get("_welds", ())
        self.active = {arm.model.equality(f"bond_{i}").id: pair for i, pair in enumerate(pairs)}

    def check(self, arm):
        if not self.active:
            return []
        d = arm.data
        rows = d.efc_type == arm.mj.mjtConstraint.mjCNSTR_EQUALITY
        events = []
        for idx, pair in list(self.active.items()):
            # The three translation rows are forces. Do not mix in angular residuals.
            force = math.hypot(*d.efc_force[rows & (d.efc_id == idx)][:3])
            if force > self.threshold:
                d.eq_active[idx] = 0
                del self.active[idx]
                events.append(dict(bodies=pair, force_n=force))
        return events


def shift(arm, rng, limit, workspace):
    """Translate the layout together to preserve supports and all inter-object gaps."""
    m, d = arm.model, arm.data
    names = arm.graspable.values()
    addresses = [int(m.jnt_qposadr[m.body(n).jntadr[0]]) for n in names]
    if not addresses:
        return
    xy = [[i, i + 1] for i in addresses]
    origin = d.qpos[xy]
    bounds = [(-limit, limit), (-limit, limit)]
    for p in origin:
        for i, axis in enumerate("xy"):
            lo, hi = workspace[axis]
            # Staged objects outside the workspace can only shift back towards it.
            a, b = bounds[i]
            bounds[i] = max(a, min(0, lo - p[i])), min(b, max(0, hi - p[i]))
    zones = [m.geom(z["id"]).id for z in (arm.scene or {}).get("zones", ())
             if z["kind"] == "keep_out"]
    for _ in range(8):
        d.qpos[xy] = origin + [rng.uniform(*span) for span in bounds]
        arm.mj.mj_forward(m, d)
        if any(c.dist < -1e-7 and (c.geom1 in arm.graspable or c.geom2 in arm.graspable)
               for c in d.contact):
            continue
        if any(arm.mj.mj_geomDistance(m, d, z, g, .01, None) <= 0
               for z in zones for g in arm.graspable):
            continue
        m.qpos0[xy] = d.qpos[xy]
        return
    d.qpos[xy] = origin


def _rot_xyz(rx, ry, rz):
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    return (
        (cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx),
        (sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx),
        (-sy, cy * sx, cy * cx),
    )


class OdometryDrift:
    """Single estimated chassis pose T_est defining rigid transform C = T_est * T_true^-1."""

    def __init__(self, profile, seed, pose):
        rng = random.Random(f"odom/{seed}")
        x0, y0, yaw0 = map(float, pose)
        dx0 = rng.uniform(-profile.odom_init_xy_m, profile.odom_init_xy_m)
        dy0 = rng.uniform(-profile.odom_init_xy_m, profile.odom_init_xy_m)
        dyaw0 = rng.uniform(-profile.odom_init_yaw_rad, profile.odom_init_yaw_rad)
        lo, hi = profile.odom_drift_scale
        self.lin_scale = rng.choice((-1.0, 1.0)) * rng.uniform(lo, hi)
        self.ang_scale = rng.choice((-1.0, 1.0)) * rng.uniform(lo, hi)
        self.cross_yaw = rng.choice((-1.0, 1.0)) * rng.uniform(lo, hi)
        self.true_pose = (x0, y0, yaw0)
        self.est_pose = (x0 + dx0, y0 + dy0, math.remainder(yaw0 + dyaw0, math.tau))

    def update(self, pose):
        x, y, yaw = map(float, pose)
        px, py, pyaw = self.true_pose
        dx, dy = x - px, y - py
        dyaw = math.remainder(yaw - pyaw, math.tau)
        if dx == 0.0 and dy == 0.0 and dyaw == 0.0:
            return
        mid = pyaw + 0.5 * dyaw
        cm, sm = math.cos(mid), math.sin(mid)
        d_fwd = dx * cm + dy * sm
        d_lat = -dx * sm + dy * cm
        d_yaw_est = dyaw * (1.0 + self.ang_scale) + d_fwd * self.cross_yaw
        d_fwd_est = d_fwd * (1.0 + self.lin_scale)
        d_lat_est = d_lat * (1.0 + self.lin_scale)
        ex, ey, eyaw = self.est_pose
        emid = eyaw + 0.5 * d_yaw_est
        ce, se = math.cos(emid), math.sin(emid)
        self.est_pose = (
            ex + d_fwd_est * ce - d_lat_est * se,
            ey + d_fwd_est * se + d_lat_est * ce,
            math.remainder(eyaw + d_yaw_est, math.tau),
        )
        self.true_pose = (x, y, yaw)

    def transform(self):
        tx_t, ty_t, yaw_t = self.true_pose
        ex, ey, yaw_e = self.est_pose
        dyaw = math.remainder(yaw_e - yaw_t, math.tau)
        c, s = math.cos(dyaw), math.sin(dyaw)
        tx = ex - (c * tx_t - s * ty_t)
        ty = ey - (s * tx_t + c * ty_t)
        return c, s, tx, ty, dyaw

    def to_est_pos(self, pos):
        c, s, tx, ty, _ = self.transform()
        return [c * pos[0] - s * pos[1] + tx, s * pos[0] + c * pos[1] + ty, float(pos[2])]

    def to_true_pos(self, pos):
        c, s, tx, ty, _ = self.transform()
        dx, dy = pos[0] - tx, pos[1] - ty
        return [c * dx + s * dy, -s * dx + c * dy, float(pos[2])]

    def to_est_rot(self, rot):
        c, s, _, _, _ = self.transform()
        return [
            [c * rot[0][j] - s * rot[1][j] for j in range(3)],
            [s * rot[0][j] + c * rot[1][j] for j in range(3)],
            [float(rot[2][j]) for j in range(3)],
        ]

    def to_est_quat_xyzw(self, q):
        _, _, _, _, dyaw = self.transform()
        cz, sz = math.cos(dyaw / 2.0), math.sin(dyaw / 2.0)
        qx, qy, qz, qw = map(float, q)
        return [cz * qx - sz * qy, cz * qy + sz * qx, cz * qz + sz * qw, cz * qw - sz * qz]

    def to_true_quat_wxyz(self, q):
        _, _, _, _, dyaw = self.transform()
        cz, sz = math.cos(dyaw / 2.0), math.sin(dyaw / 2.0)
        qw, qx, qy, qz = map(float, q)
        return [cz * qw + sz * qz, cz * qx + sz * qy, cz * qy - sz * qx, cz * qz - sz * qw]


class HandEyeBias:
    """Per-camera fixed extrinsic calibration error from an independent RNG stream."""

    def __init__(self, profile, seed, cameras):
        rng = random.Random(f"handeye/{seed}")
        self.biases = {}
        for cam in cameras:
            dp = tuple(rng.uniform(-profile.handeye_pos_m, profile.handeye_pos_m) for _ in range(3))
            rx, ry, rz = (
                rng.uniform(-profile.handeye_rot_rad, profile.handeye_rot_rad) for _ in range(3)
            )
            self.biases[cam] = (dp, _rot_xyz(rx, ry, rz))

    def apply(self, camera, pos, rot):
        if camera not in self.biases:
            return pos, rot
        dp, dr = self.biases[camera]
        new_pos = [
            pos[i] + rot[i][0] * dp[0] + rot[i][1] * dp[1] + rot[i][2] * dp[2] for i in range(3)
        ]
        new_rot = [
            [sum(rot[i][k] * dr[k][j] for k in range(3)) for j in range(3)] for i in range(3)
        ]
        return new_pos, new_rot


class ArmMassMismatch:
    """Per-arm-link mass and inertia modeling error from an independent RNG stream."""

    def __init__(self, profile, seed, bodies):
        rng = random.Random(f"arm_mass/{seed}")
        lo, hi = profile.arm_mass
        self.scales = {name: rng.uniform(lo, hi) for name in bodies}

    def apply(self, model):
        for name, scale in self.scales.items():
            body = model.body(name)
            body.mass[:] *= scale
            body.inertia[:] *= scale


class Effects:
    def __init__(self, arm, profile, seed, workspace):
        p = PROFILES[profile]
        self.profile = p
        self.metadata = dict(profile=profile, seed=seed)
        self.delay = round(p.delay_s / arm.dt)
        self.targets = deque()
        self.frames = deque(maxlen=p.frames + 1)
        self.noise = random.Random(f"sensor/{seed}") if p.sensor_noise else None
        self.welds = BreakableWeld(arm, p.break_n)
        self.fractured = []
        rng = random.Random(str(seed))
        m = arm.model
        self.hinges = m.jnt_qposadr[m.jnt_type == arm.mj.mjtJoint.mjJNT_HINGE]
        for geom, name in arm.graspable.items():
            body = m.body(name)
            scale = rng.uniform(*p.mass)
            body.mass[:] *= scale
            body.inertia[:] *= scale
            m.geom_friction[geom, 0] *= rng.uniform(*p.friction)
        for i in range(m.nv):
            m.dof_damping[i] *= rng.uniform(*p.damping)
        shift(arm, rng, p.xy_m, workspace)
        arm_bodies = getattr(arm, "arm_mass_bodies", ())
        self.arm_mass = (
            ArmMassMismatch(p, seed, arm_bodies)
            if p.has_arm_mass_mismatch and arm_bodies
            else None
        )
        if self.arm_mass is not None:
            self.arm_mass.apply(m)
        arm.mj.mj_setConst(m, arm.mj.MjData(m))
        arm.mj.mj_forward(m, arm.data)
        # The drawer and glass mechanisms cache physical coefficients at construction.
        if arm.dynamics:
            arm.dynamics = universal.dynamics(m, arm.data, arm.scene)
        self.odom = (
            OdometryDrift(p, seed, arm.pose)
            if p.has_odom_drift and hasattr(arm, "pose")
            else None
        )
        cameras = getattr(arm, "cameras", ())
        self.handeye = HandEyeBias(p, seed, cameras) if p.has_handeye_bias and cameras else None
        arm.effects = self
        self.sample(arm)

    def sample(self, arm):
        frame = arm._state()
        self.frames.append(frame)
        if not self.noise:
            return
        objects = frame["objects"] if arm.scene else [frame["box"]]
        for obj in objects:
            obj["pos"] = [x + self.noise.gauss(0, .001) for x in obj["pos"]]
        errors = {i: self.noise.gauss(0, .0015) for i in self.hinges}

        def angles(state, addresses):
            state["q"] = [x + errors.get(i, 0) for x, i in zip(state["q"], addresses)]

        angles(frame, getattr(arm, "robot_qadr", range(len(frame["q"]))))
        for side, spec in getattr(arm, "arms", {}).items():
            angles(frame[side], spec["qadr"] + spec["fqadr"])

    def annotate(self, record):
        if record["step"] == 1:
            record.update(perturb=self.metadata["profile"], seed=self.metadata["seed"])
        if self.fractured:
            record["fractured"] = self.fractured


class Simulation:
    effects = None

    @staticmethod
    def bonded(scene, profile):
        if profile == "nominal" or not scene:
            return scene
        bricks = [o for o in scene["objects"]
                  if o["shape"] == "box" and o["id"].startswith(("brick_", "wall_"))]
        pairs = [(a["id"], b["id"]) for a, b in combinations(bricks, 2) if touching(a, b)]
        return dict(scene, _welds=pairs) if pairs else scene

    def configure(self, profile, seed, hello):
        if profile != "nominal":
            self.effects = Effects(self, profile, seed, hello["capabilities"]["workspace"])

    def state(self):
        return self.effects.frames[0] if self.effects else self._state()

    def track(self, setpoint):
        # Queue trajectory sample times, so feedback terms still use current physics.
        elapsed = self.data.time - self.started
        if self.effects:
            queue = self.effects.targets
            if elapsed == 0:
                queue.clear()
            queue.append(elapsed)
            if len(queue) <= self.effects.delay:
                return 0.0
            elapsed = queue.popleft()
        setpoint(elapsed)
        return elapsed

    def integrate(self, braking):
        if braking and self.effects:
            self.effects.targets.clear()
        self.mj.mj_step(self.model, self.data)
        if self.effects:
            self.effects.fractured = self.effects.welds.check(self)
