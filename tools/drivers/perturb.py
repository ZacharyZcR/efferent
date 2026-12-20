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


@dataclass(frozen=True)
class Profile:
    delay_s: float
    frames: int
    mass: tuple
    friction: tuple
    damping: tuple
    xy_m: float
    break_n: float


PROFILES = {
    "mild": Profile(.010, 1, (.90, 1.10), (.80, 1.15), (.90, 1.10), .002, 18),
    "harsh": Profile(.020, 2, (.80, 1.20), (.65, 1.25), (.85, 1.15), .004, 22),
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


class Effects:
    def __init__(self, arm, profile, seed, workspace):
        p = PROFILES[profile]
        self.metadata = dict(profile=profile, seed=seed)
        self.delay = round(p.delay_s / arm.dt)
        self.targets = deque()
        self.frames = deque(maxlen=p.frames + 1)
        self.noise = random.Random(f"sensor/{seed}") if profile == "harsh" else None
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
        arm.mj.mj_setConst(m, arm.mj.MjData(m))
        arm.mj.mj_forward(m, arm.data)
        # The drawer and glass mechanisms cache physical coefficients at construction.
        if arm.dynamics:
            arm.dynamics = universal.dynamics(m, arm.data, arm.scene)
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
