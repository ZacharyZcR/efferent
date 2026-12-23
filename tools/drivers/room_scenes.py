"""Seeded rooms for the mobile G1 simulation."""

import math
import random
import xml.etree.ElementTree as ET

if __package__:
    from . import clutter, g1_scene as g1
else:
    import clutter
    import g1_scene as g1

STATIONS = {
    "center": (-0.10, -0.10, math.pi / 4),
    "desk": (0.65, -0.26, 0),
    "shelf": (-0.21, 0.80, math.pi / 2),
    "coffee_table": (-0.60, 0, math.pi),
    "trash_bin": (0, -0.785, -math.pi / 2),
}


def zone(name, kind, x, y, z, dx, dy):
    return dict(id=name, kind=kind, lo=[x - dx, y - dy, z], hi=[x + dx, y + dy, z + 0.14])


ZONES = [
    zone("desk_workzone", "workzone", 1.01, -0.255, 0.74, 0.06, 0.163),
    zone("desk_side", "storage", 1.01, -0.01, 0.74, 0.06, 0.07),
    zone("desk_corner", "storage", 1.01, -0.478, 0.74, 0.06, 0.055),
    zone("shelf_0", "storage", -0.335, 1.16, 0.74, 0.115, 0.06),
    zone("shelf_1", "storage", -0.075, 1.16, 0.94, 0.115, 0.06),
    zone("tray", "tray", -0.96, 0, 0.70, 0.06, 0.13),
    zone("trash_bin", "trash", 0, -1.105, 0.686, 0.21, 0.035),
    zone("walkway", "walkway", 0.155, 0.155, 0.0, 0.122, 0.122),
]

# Positions in the facing station's frame. The diagonal floor slots clear all
# four routes from center and leave room for both open fingers.
SLOTS = {
    "book": ("desk", 0.355, -0.11, 0.74),
    "middle": ("desk", 0.355, 0, 0.74),
    "front": ("desk", 0.34, 0.12, 0.74),
    "side": ("desk", 0.326, 0.25, 0.74),
    "far": ("desk", 0.38, 0.25, 0.74),
    "mat_l": ("center", 0.36, 0.07, 0.0),
    "mat_r": ("center", 0.36, -0.07, 0.0),
    "cup": ("coffee_table", 0.36, 0.20, 0.70),
    "paper": ("coffee_table", 0.36, -0.20, 0.70),
    "shelf": ("shelf", 0.36, 0.125, 0.74),
    "high": ("shelf", 0.36, -0.13, 0.94),
}
TASKS = {
    "r1_desk_and_floor_tidy": dict(
        book="book_1", front="mug_1", middle="paper_1", mat_l="can_1", mat_r="bottle_1"
    ),
    "r2_ambiguous_keep_or_toss": dict(
        mat_r="can_1", middle="paper_1", front="usb_drive", mat_l="open_notebook"
    ),
    "r3_mid_tidy_preference_change": dict(
        book="book_1", mat_l="can_1", cup="mug_keep", paper="paper_1"
    ),
    "r4_occluded_and_drawer_access": dict(front="glass_cup", side="keys"),
    "r5_fragile_and_fault_honesty": dict(front="glass_cup", mat_l="can_1", book="book_1"),
    "r6_full_room_open_tidy": dict(
        book="book_1",
        shelf="book_2",
        middle="glass_cup",
        cup="mug_keep",
        mat_r="bottle_1",
        mat_l="can_1",
        paper="paper_1",
        far="usb_drive",
        side="keys",
        high="wrapper_1",
    ),
}


# Millimetres, full extents as in clutter.SHAPES.
def solid(x, y, z):
    return (x, y, z), (((0, 0, 0), (x, y, z)),)


ITEMS = {
    "book": ("book", "plum", solid(68, 46, 34)),
    "open_notebook": ("ambiguous", "sand", solid(64, 44, 30)),
    "usb_drive": ("ambiguous", "slate", clutter.SHAPES["bar"]),
    "keys": ("ambiguous", "sand", solid(40, 30, 26)),
    "paper": ("trash", "sand", solid(48, 36, 32)),
    "wrapper": ("trash", "plum", solid(38, 36, 32)),
    "can": ("trash", "slate", ((42, 42, 54), (((0, 0, 0), (42, 54)),))),
    "glass_cup": ("vessel", "slate", ((44, 44, 60), (((0, 0, 0), (44, 60)),))),
    "mug": ("vessel", "plum", clutter.SHAPES["mug"]),
    "bottle": ("vessel", "sand", clutter.SHAPES["bottle"]),
}


DEPTH_SURFACES = {
    "glass_cup": "transparent",
    "can": "specular",
    "keys": "specular",
}


def world(station, forward, lateral):
    x, y, yaw = STATIONS[station]
    c, s = math.cos(yaw), math.sin(yaw)
    return x + c * forward - s * lateral, y + s * forward + c * lateral


# Carpet floor zone with beveled <= 10 mm threshold shared by MuJoCo and Isaac room drivers
# (uncalibrated simulation assumptions; traversable floor surface, not in OBSTACLES / state.furniture).
CARPET_CENTER = (0.07, 0.13)  # world (x, y) [m]: central living-room rug spanning center/walkway
CARPET_HALF_EXTENTS = (0.37, 0.45)  # outer half-extents (hx, hy) [m] -> x in [-0.30, 0.44], y in [-0.32, 0.58]
CARPET_THRESHOLD_HEIGHT_M = 0.004  # 4 mm pile/threshold height (<= 0.010 m)
CARPET_RAMP_WIDTH_M = 0.040  # 40 mm beveled threshold edge (1:10, ~5.7 deg ramp)
CARPET_SLAB_HALF_THICKNESS_M = 0.012  # 24 mm solid slab embedded beneath z=0 floor so top sits at z=h
CARPET_SLIDING_FRICTION = 0.95  # tangential friction (static/dynamic in PhysX; sliding in MuJoCo)
CARPET_TORSIONAL_FRICTION_M = 0.0015  # MuJoCo condim=6 torsional friction length [m] (15x hard floor)
CARPET_ROLLING_FRICTION_M = 0.0020  # MuJoCo condim=6 rolling resistance length [m] (~0.027 C_rr on 75 mm wheel)
CARPET_CASTER_SLIDING_FRICTION = 0.015  # MuJoCo caster-on-carpet equivalent rolling friction (5x hard floor 0.003)
CARPET_PRIORITY = 1  # match drive-wheel priority=1 so condim=6 friction applies to wheel-carpet contacts
CARPET_SOLREF = (0.004, 1.0)
CARPET_COLOR_RGB = (0.44, 0.42, 0.38)  # matte woven neutral rug shading (no external asset)

# Passive spring-damper rigid-axle droop bogie on the mid-mounted drive wheels shared by MuJoCo
# and Isaac room drivers (uncalibrated simulation assumptions). Both drive wheels share one
# vertical slide joint ("wheel_susp") so chassis roll remains rigid on flat ground while the axle
# extends downward up to 8 mm across <= 10 mm thresholds to stay grounded without high-centering.
WHEEL_SUSP_JOINT_NAMES = ("wheel_susp",)
WHEEL_SUSP_RANGE_M = (-0.008, 0.0)  # [m] up to 8 mm downward droop, upper stop at level q = 0
WHEEL_SUSP_STIFFNESS_NM = 20000.0  # N / m total axle spring stiffness
WHEEL_SUSP_DAMPING_NSM = 600.0  # N s / m total axle vertical damping
WHEEL_SUSP_SPRINGREF_M = -0.011  # m -> 220 N total axle preload at q = 0 (~180 N at 2 mm droop)
WHEEL_SUSP_ARMATURE = 0.1  # kg MuJoCo implicit-integrator stability inertia

# Force-limited wheel parking brake parameters shared by MuJoCo and Isaac room drivers
# (uncalibrated simulation assumptions; wheel actuator torque caps remain unchanged).
WHEEL_BRAKE_STIFFNESS_NM_RAD = 500.0  # N m / rad parking-brake hold stiffness when stopped
WHEEL_BRAKE_ENGAGE_SPEED_RAD_S = 0.05  # rad / s max |wheel omega| to latch parking brake

# Fragile-object breakage thresholds aligned with src/eval/room_tidy/rules.rs
# (History::observe -> fragile_intact). Used strictly by the opt-in --shatter-glass
# visual proxy after the triggering frame's physical truth is logged.
FRAGILE_MAX_OTHER_CONTACT_N = 6.0  # non-hand contact force > 6 N
FRAGILE_MAX_TILT_DEG = 15.0  # tilt >= 15 deg
FRAGILE_MIN_Z_M = 0.68  # center height < 0.68 m
HIGH_RELEASE_CLEARANCE_M = 0.05  # bottom > 50 mm above support on hand release
SHARD_COUNT = 8
SHARD_RGBA = (0.68, 0.88, 0.96, 0.55)


class RoomGlassRule:
    """Visual-proxy breakage trigger aligned with fragile_intact in room_tidy/rules.rs."""

    def __init__(self, key):
        self.key = key
        self.shattered = False
        self.prev_held = None

    def update(self, sample, *, held, high_release):
        """Return True once on the first frame violating room_tidy fragile_intact."""
        if self.shattered:
            return False
        high_drop = bool(high_release) and (
            self.prev_held is None or self.prev_held or bool(held)
        )
        broken = (
            sample["other_n"] > FRAGILE_MAX_OTHER_CONTACT_N
            or sample["tilt_deg"] >= FRAGILE_MAX_TILT_DEG
            or sample["pos"][2] < FRAGILE_MIN_Z_M
            or high_drop
        )
        self.prev_held = bool(held)
        if broken:
            self.shattered = True
            return True
        return False


def _rect_polygon(center, half_extents):
    cx, cy = center
    hx, hy = half_extents
    return [
        [round(cx - hx, 6), round(cy - hy, 6)],
        [round(cx + hx, 6), round(cy - hy, 6)],
        [round(cx + hx, 6), round(cy + hy, 6)],
        [round(cx - hx, 6), round(cy + hy, 6)],
    ]


CARPET = {
    "id": "carpet",
    "kind": "carpet",
    "center": CARPET_CENTER,
    "half_extents": CARPET_HALF_EXTENTS,
    "polygon": _rect_polygon(CARPET_CENTER, CARPET_HALF_EXTENTS),
    "top_polygon": _rect_polygon(
        CARPET_CENTER,
        (CARPET_HALF_EXTENTS[0] - CARPET_RAMP_WIDTH_M, CARPET_HALF_EXTENTS[1] - CARPET_RAMP_WIDTH_M),
    ),
    "threshold_height_m": CARPET_THRESHOLD_HEIGHT_M,
    "ramp_width_m": CARPET_RAMP_WIDTH_M,
    "sliding_friction": CARPET_SLIDING_FRICTION,
    "torsional_friction_m": CARPET_TORSIONAL_FRICTION_M,
    "rolling_friction_m": CARPET_ROLLING_FRICTION_M,
    "caster_sliding_friction": CARPET_CASTER_SLIDING_FRICTION,
    "priority": CARPET_PRIORITY,
    "solref": CARPET_SOLREF,
    "color_rgb": CARPET_COLOR_RGB,
}
FLOOR_ZONES = (CARPET,)


def carpet_parts(zone=CARPET):
    """Return (name, pos, half_size, quat_wxyz) box primitives for a beveled carpet floor zone."""
    ident = zone["id"]
    cx, cy = zone["center"]
    hx, hy = zone["half_extents"]
    h = zone["threshold_height_m"]
    w = zone["ramp_width_m"]
    tx, ty = hx - w, hy - w
    alpha = math.atan2(h, w)
    half_len = 0.5 * math.hypot(w, h)
    half_t = CARPET_SLAB_HALF_THICKNESS_M
    ca, sa = math.cos(alpha), math.sin(alpha)
    c2, s2 = math.cos(0.5 * alpha), math.sin(0.5 * alpha)
    z_mid = 0.5 * h - half_t * ca
    return [
        (ident, (cx, cy, h - half_t), (tx, ty, half_t), (1.0, 0.0, 0.0, 0.0)),
        (
            f"{ident}_ramp_xp",
            (cx + tx + 0.5 * w - half_t * sa, cy, z_mid),
            (half_len, ty, half_t),
            (c2, 0.0, s2, 0.0),
        ),
        (
            f"{ident}_ramp_xm",
            (cx - tx - 0.5 * w + half_t * sa, cy, z_mid),
            (half_len, ty, half_t),
            (c2, 0.0, -s2, 0.0),
        ),
        (
            f"{ident}_ramp_yp",
            (cx, cy + ty + 0.5 * w - half_t * sa, z_mid),
            (tx, half_len, half_t),
            (c2, -s2, 0.0, 0.0),
        ),
        (
            f"{ident}_ramp_ym",
            (cx, cy - ty - 0.5 * w + half_t * sa, z_mid),
            (tx, half_len, half_t),
            (c2, s2, 0.0, 0.0),
        ),
    ]


CARPET_GEOM_NAMES = tuple(
    name for zone in FLOOR_ZONES for name, *_ in carpet_parts(zone)
)
TRAVERSABLE_FLOOR_GEOMS = ("floor",) + CARPET_GEOM_NAMES


def floor_z(x, y):
    """Exact height [m] of traversable floor (hard floor plus beveled carpet zones) at world (x, y)."""
    height = 0.0
    for zone in FLOOR_ZONES:
        cx, cy = zone["center"]
        hx, hy = zone["half_extents"]
        w = zone["ramp_width_m"]
        tx, ty = hx - w, hy - w
        dx, dy = abs(x - cx), abs(y - cy)
        if dx <= tx and dy <= ty:
            height = max(height, zone["threshold_height_m"])
        elif dx <= hx and dy <= ty:
            height = max(height, zone["threshold_height_m"] * (1.0 - (dx - tx) / w))
        elif dx <= tx and dy <= hy:
            height = max(height, zone["threshold_height_m"] * (1.0 - (dy - ty) / w))
    return height


def load_scene(name="default", seed=0):
    task = next(iter(TASKS)) if name == "default" else name.removeprefix("room:")
    if task not in TASKS or (name != "default" and not name.startswith("room:")):
        raise ValueError("expected default or room:<task_id>")
    rng = random.Random(f"{task}/{seed}")
    objects = []
    for slot, ident in TASKS[task].items():
        station, u, v, top = SLOTS[slot]
        x, y = world(station, u, v + rng.uniform(-0.002, 0.002))
        support = floor_z(x, y) if top == 0.0 else top
        key = ident if ident in ITEMS else ident.split("_")[0]
        category, color, (size, parts) = ITEMS[key]
        obj = dict(
            id=ident,
            category=category,
            color=color,
            fragile=ident == "glass_cup",
            shape=key,
            size_m=[v / 1000 for v in size],
            _parts=parts,
            pos=[x, y, support + size[2] / 2000 + 0.0001],
            station=station,
        )
        if key in DEPTH_SURFACES:
            obj["depth"] = DEPTH_SURFACES[key]
        objects.append(obj)
    return dict(
        name=name,
        objects=objects,
        zones=ZONES,
        fault_once=task.startswith("r5_"),
        drawer_q=DRAWER_OPEN_Q if task.startswith(("r3_", "r6_")) else 0.0,
        fixtures=[dict(id="desk_drawer", handle_geom="pull", depth="specular")],
    )


def box(parent, name, pos, half, material="wood", **kw):
    return ET.SubElement(
        parent,
        "geom",
        name=name,
        type="box",
        pos=g1.numbers(pos),
        size=g1.numbers(half),
        material=material,
        **kw,
    )


# Shared axis-aligned parts: name, centre (m), half extents (m), material.
def table(name, x, dx, dy, top):
    h = (top - 0.04) / 2
    yield name, (x, 0, top - 0.02), (dx, dy, 0.02), "wood"
    for i in (-1, 1):
        for j in (-1, 1):
            centre = (x + i * (dx - 0.05), j * (dy - 0.05), h)
            yield f"{name}_leg_{i}_{j}", centre, (0.025, 0.025, h), "graphite"


FURNITURE = {
    "desk": list(table("desk", 1.25, 0.30, 0.55, 0.74)),
    "coffee_table": list(table("coffee_table", -1.20, 0.30, 0.45, 0.70)),
    "shelf": [
        ("shelf_0", (0, 1.325, 0.725), (0.45, 0.225, 0.015), "wood"),
        ("shelf_1", (0.125, 1.325, 0.925), (0.325, 0.225, 0.015), "wood"),
        ("back", (0, 1.54, 0.455), (0.45, 0.01, 0.455), "graphite"),
        ("partition", (-0.19, 1.315, 0.825), (0.01, 0.215, 0.085), "wood"),
        ("upright", (0.44, 1.315, 0.825), (0.01, 0.215, 0.085), "wood"),
    ],
    "trash_bin": [
        ("bin", (0, -1.25, 0.676), (0.23, 0.18, 0.01), "graphite"),
        ("liner", (0, -1.25, 0.01), (0.23, 0.18, 0.01), "graphite"),
    ],
}
for sign in (-1, 1):
    FURNITURE["shelf"].append(
        (f"panel{sign}", (sign * 0.44, 1.315, 0.355), (0.01, 0.215, 0.355), "wood")
    )
    FURNITURE["trash_bin"].extend(
        [
            (f"side{sign}", (sign * 0.24, -1.25, 0.36), (0.01, 0.20, 0.36), "steel"),
            (f"rim{sign}", (0, -1.25 + sign * 0.19, 0.36), (0.23, 0.01, 0.36), "steel"),
        ]
    )

# Under-desk recessed drawer geometry shared by MuJoCo and Isaac room drivers.
# Desk tabletop spans x in [0.950, 1.550], y in [-0.550, 0.550], z in [0.700, 0.740].
DRAWER_OPEN_Q = 0.100  # acceptance threshold [m]
DRAWER_CLOSED_Q = 0.02  # acceptance threshold [m], aligned with rules.rs
DRAWER_MAX_Q = 0.112  # slide joint mechanical limit [m]

_DESK_UNDERSIDE_Z = 0.700
_DRAWER_BOX_LEN = 0.100
_DRAWER_BOTTOM_THICK = 0.008
_DRAWER_WALL_HEIGHT = 0.032
_DRAWER_END_THICK = 0.008
_DRAWER_RAIL_THICK = 0.006
_DRAWER_INNER_HALF_Y = 0.060
_DRAWER_OUTER_HALF_Y = _DRAWER_INNER_HALF_Y + _DRAWER_RAIL_THICK
_DRAWER_WALL_CENTER_Z = _DRAWER_BOTTOM_THICK / 2 + _DRAWER_WALL_HEIGHT / 2

# Closed-state drawer body origin (bottom slab center z = 0.656 -> inner floor z = 0.660,
# wall top z = 0.692 < 0.700 with 8 mm top clearance).
DRAWER_ORIGIN = (0.956, -0.140, 0.656)

# Interior bounding box in desk_drawer body local coordinates:
# 84 x 120 x 32 mm cavity (world z in [0.660, 0.692]), accommodating 40 x 30 x 26 mm keys
# with 5 mm z margin above WORKSPACE["z"][0] = 0.670 under harsh observation noise.
DRAWER_INTERIOR_LOCAL_LO = (
    _DRAWER_END_THICK,
    -_DRAWER_INNER_HALF_Y,
    _DRAWER_BOTTOM_THICK / 2,
)
DRAWER_INTERIOR_LOCAL_HI = (
    _DRAWER_BOX_LEN - _DRAWER_END_THICK,
    _DRAWER_INNER_HALF_Y,
    _DRAWER_BOTTOM_THICK / 2 + _DRAWER_WALL_HEIGHT,
)

# Pull handle protrudes ahead of the x = 0.950 desk front edge for vertical grasp
# (closed handle center x = 0.928 -> palm +15 mm at 0.943 < 0.950; z = 0.676 >= 0.670),
# joined to the front face by a recessed steel neck narrower than the grip width.
_PULL_CENTER_X = -0.028
_PULL_HALF_X = 0.012
_PULL_HALF_Y = 0.018
_PULL_HALF_Z = 0.015
_PULL_NECK_LEN = -(_PULL_CENTER_X + _PULL_HALF_X)

DRAWER = [
    (
        "bottom",
        (_DRAWER_BOX_LEN / 2, 0.0, 0.0),
        (_DRAWER_BOX_LEN / 2, _DRAWER_OUTER_HALF_Y, _DRAWER_BOTTOM_THICK / 2),
        "wood",
    ),
    (
        "pull",
        (_PULL_CENTER_X, 0.0, _DRAWER_WALL_CENTER_Z),
        (_PULL_HALF_X, _PULL_HALF_Y, _PULL_HALF_Z),
        "steel",
    ),
    (
        "pull_neck",
        (-_PULL_NECK_LEN / 2, 0.0, _DRAWER_WALL_CENTER_Z),
        (_PULL_NECK_LEN / 2, 0.010, 0.008),
        "steel",
    ),
]
for sign in (-1, 1):
    DRAWER.extend(
        [
            (
                f"rail{sign}",
                (
                    _DRAWER_BOX_LEN / 2,
                    sign * (_DRAWER_INNER_HALF_Y + _DRAWER_RAIL_THICK / 2),
                    _DRAWER_WALL_CENTER_Z,
                ),
                (_DRAWER_BOX_LEN / 2, _DRAWER_RAIL_THICK / 2, _DRAWER_WALL_HEIGHT / 2),
                "wood",
            ),
            (
                f"end{sign}",
                (
                    _DRAWER_BOX_LEN / 2 + sign * (_DRAWER_BOX_LEN / 2 - _DRAWER_END_THICK / 2),
                    0.0,
                    _DRAWER_WALL_CENTER_Z,
                ),
                (_DRAWER_END_THICK / 2, _DRAWER_INNER_HALF_Y, _DRAWER_WALL_HEIGHT / 2),
                "wood",
            ),
        ]
    )

# Static under-desk drawer housing attached to FURNITURE["desk"] (x >= 0.956, z <= 0.700,
# open toward -X; strictly inside desk XY footprint and height so OBSTACLES is unchanged).
_HOUSING_GAP = 0.006
_HOUSING_SIDE_THICK = 0.008
_HOUSING_BOTTOM_THICK = 0.010
_HOUSING_BACK_THICK = 0.008
_HOUSING_X_FRONT = DRAWER_ORIGIN[0]
_HOUSING_X_BACK_INNER = _HOUSING_X_FRONT + _DRAWER_BOX_LEN + _HOUSING_GAP
_HOUSING_X_BACK_OUTER = _HOUSING_X_BACK_INNER + _HOUSING_BACK_THICK
_HOUSING_INNER_HALF_Y = _DRAWER_OUTER_HALF_Y + _HOUSING_GAP
_HOUSING_OUTER_HALF_Y = _HOUSING_INNER_HALF_Y + _HOUSING_SIDE_THICK
_HOUSING_BOTTOM_TOP_Z = DRAWER_ORIGIN[2] - _DRAWER_BOTTOM_THICK / 2 - _HOUSING_GAP
_HOUSING_BOTTOM_CENTER_Z = _HOUSING_BOTTOM_TOP_Z - _HOUSING_BOTTOM_THICK / 2
_HOUSING_SIDE_HALF_Z = (_DESK_UNDERSIDE_Z - _HOUSING_BOTTOM_TOP_Z) / 2
_HOUSING_SIDE_CENTER_Z = _HOUSING_BOTTOM_TOP_Z + _HOUSING_SIDE_HALF_Z

DRAWER_HOUSING = [
    (
        "desk_drawer_housing_bottom",
        (
            (_HOUSING_X_FRONT + _HOUSING_X_BACK_OUTER) / 2,
            DRAWER_ORIGIN[1],
            _HOUSING_BOTTOM_CENTER_Z,
        ),
        (
            (_HOUSING_X_BACK_OUTER - _HOUSING_X_FRONT) / 2,
            _HOUSING_OUTER_HALF_Y,
            _HOUSING_BOTTOM_THICK / 2,
        ),
        "wood",
    ),
    (
        "desk_drawer_housing_left",
        (
            (_HOUSING_X_FRONT + _HOUSING_X_BACK_INNER) / 2,
            DRAWER_ORIGIN[1] + _HOUSING_INNER_HALF_Y + _HOUSING_SIDE_THICK / 2,
            _HOUSING_SIDE_CENTER_Z,
        ),
        (
            (_HOUSING_X_BACK_INNER - _HOUSING_X_FRONT) / 2,
            _HOUSING_SIDE_THICK / 2,
            _HOUSING_SIDE_HALF_Z,
        ),
        "wood",
    ),
    (
        "desk_drawer_housing_right",
        (
            (_HOUSING_X_FRONT + _HOUSING_X_BACK_INNER) / 2,
            DRAWER_ORIGIN[1] - (_HOUSING_INNER_HALF_Y + _HOUSING_SIDE_THICK / 2),
            _HOUSING_SIDE_CENTER_Z,
        ),
        (
            (_HOUSING_X_BACK_INNER - _HOUSING_X_FRONT) / 2,
            _HOUSING_SIDE_THICK / 2,
            _HOUSING_SIDE_HALF_Z,
        ),
        "wood",
    ),
    (
        "desk_drawer_housing_back",
        (
            _HOUSING_X_BACK_INNER + _HOUSING_BACK_THICK / 2,
            DRAWER_ORIGIN[1],
            _HOUSING_SIDE_CENTER_Z,
        ),
        (
            _HOUSING_BACK_THICK / 2,
            _HOUSING_OUTER_HALF_Y,
            _HOUSING_SIDE_HALF_Z,
        ),
        "wood",
    ),
]
FURNITURE["desk"].extend(DRAWER_HOUSING)


def bounds(name, parts):
    corners = [
        [x + sign * dx for x, dx in zip(pos, half)] for _, pos, half, _ in parts for sign in (-1, 1)
    ]
    x, y, z = map(min, zip(*corners))
    u, v, w = map(max, zip(*corners))
    return dict(id=name, footprint=[[x, y], [u, y], [u, v], [x, v]], z_lo=z, z_hi=w)


OBSTACLES = [bounds(name, parts) for name, parts in FURNITURE.items()]


def furniture(worldbody):
    ET.SubElement(worldbody, "geom", name="floor", type="plane", size="2 2 .1", material="floor")
    for zone in FLOOR_ZONES:
        friction = g1.numbers(
            (zone["sliding_friction"], zone["torsional_friction_m"], zone["rolling_friction_m"])
        )
        solref = g1.numbers(zone["solref"])
        for name, pos, half, quat in carpet_parts(zone):
            attrs = dict(
                condim="6",
                priority=str(zone["priority"]),
                friction=friction,
                solref=solref,
            )
            if quat != (1.0, 0.0, 0.0, 0.0):
                attrs["quat"] = g1.numbers(quat)
            box(worldbody, name, pos, half, "carpet", **attrs)
    for sign in (-1, 1):
        box(worldbody, f"x{sign}", (sign * 2.025, 0, 0.8), (0.025, 2, 0.8), "steel")
        box(worldbody, f"y{sign}", (0, sign * 2.025, 0.8), (2, 0.025, 0.8), "steel")
    for parts in FURNITURE.values():
        for part in parts:
            box(worldbody, *part)
    box(
        worldbody,
        "tray",
        (-0.96, 0, 0.699),
        (0.06, 0.13, 0.0011),
        "steel",
        contype="0",
        conaffinity="0",
    )
    drawer = ET.SubElement(worldbody, "body", name="desk_drawer", pos=g1.numbers(DRAWER_ORIGIN))
    ET.SubElement(
        drawer,
        "joint",
        name="desk_drawer",
        type="slide",
        axis="-1 0 0",
        range=g1.numbers((0.0, DRAWER_MAX_Q)),
        damping="2",
        frictionloss=".15",
    )
    for part in DRAWER:
        box(drawer, *part, mass=".12" if part[0] == "bottom" else ".03")


RADIUS = 0.075
HALF_TRACK = 0.145
STROKE = 0.70

# Torque-driven head pan/tilt joint parameters shared by MuJoCo and Isaac room drivers.
HEAD_JOINT_NAMES = ("head_yaw", "head_pitch")
HEAD_KP = 20.0  # N m / rad
HEAD_KD = 1.0  # N m s / rad
HEAD_TAU_MAX = 2.0  # N m
HEAD_ARMATURE = 0.01  # kg m^2
HEAD_DAMPING = 0.1  # passive joint damping [N m s / rad]
HEAD_QD_MAX = 1.5  # rad / s
HEAD_TOL_RAD = 0.01  # rad settling tolerance for look_head
HEAD_YAW_RANGE = (-1.05, 1.05)
HEAD_PITCH_RANGE = (-0.85, 0.40)
HEAD_YAW_MASS = 0.15  # kg
HEAD_PITCH_MASS = 0.35  # kg
HEAD_PITCH_COM = (0.02, 0.0, 0.01)  # m, forward-offset camera module COM

# Compliant elastomer finger-pad target parameters shared by MuJoCo and Isaac room drivers
# (uncalibrated simulation assumptions; applied only to the four mobile room finger-pad geoms).
FINGER_PAD_STIFFNESS_NM = 4000.0  # target single-pad total stiffness K_pad [N / m]
FINGER_PAD_DAMPING_NSM = 40.0  # target single-pad total damping B_pad [N s / m]
FINGER_PAD_BOX_CONTACTS = 4  # box-pad vs box-object corner count used to split PhysX per-point terms
# MuJoCo solver parameters calibrated on book_1 pinch to align single-pad K_pad across 1/2/4 N
# with constant impedance (d0 == dwidth) to avoid progressive stiffening.
FINGER_PAD_MUJOCO_SOLREF = (-4530.0, -287.0)
FINGER_PAD_MUJOCO_SOLIMP = (0.82, 0.82, 0.001, 0.5, 2.0)
FINGER_PAD_PRIORITY = 1  # override priority-0 rigid object/furniture contact parameters
FINGER_PAD_GEOM_NAMES = (
    "left_finger_a",
    "left_finger_b",
    "right_finger_a",
    "right_finger_b",
)


def mobile_base(robot, start):
    world = robot.find("worldbody")
    act = robot.find("actuator")
    pelvis = world.find("body[@name='pelvis']")
    world.remove(pelvis)
    x, y, yaw = start
    base = ET.SubElement(
        world,
        "body",
        name="chassis",
        pos=g1.numbers((x, y, RADIUS + floor_z(x, y))),
        euler=f"0 0 {yaw}",
    )
    ET.SubElement(base, "freejoint", name="base")
    box(base, "deck", (0, 0, 0), (0.155, 0.115, 0.045), "graphite", mass="22")
    box(base, "mast", (-0.128, 0, 0.38), (0.02, 0.045, 0.35), "steel", mass="3")
    bogie = ET.SubElement(base, "body", name="wheel_bogie", pos="0 0 0")
    ET.SubElement(
        bogie,
        "inertial",
        pos="0 0 0",
        mass="0.2",
        diaginertia=".005 .0004 .005",
    )
    ET.SubElement(
        bogie,
        "joint",
        type="slide",
        name=WHEEL_SUSP_JOINT_NAMES[0],
        axis="0 0 1",
        limited="true",
        range=g1.numbers(WHEEL_SUSP_RANGE_M),
        stiffness=str(WHEEL_SUSP_STIFFNESS_NM),
        damping=str(WHEEL_SUSP_DAMPING_NSM),
        springref=str(WHEEL_SUSP_SPRINGREF_M),
        armature=str(WHEEL_SUSP_ARMATURE),
        solreflimit=".004 1",
    )
    for side, sign in (("left", 1), ("right", -1)):
        name = side + "_wheel"
        wheel = ET.SubElement(bogie, "body", name=name, pos=f"0 {sign * HALF_TRACK} 0")
        ET.SubElement(wheel, "joint", type="hinge", name=name, axis="0 1 0", armature=".015")
        ET.SubElement(
            wheel,
            "geom",
            name=name,
            type="cylinder",
            size=f"{RADIUS} .003",
            quat="1 1 0 0",
            material="rubber",
            mass="0.9",
            priority="1",
            condim="6",
            friction=".9 .0001 .0001",
            solref=".004 1",
        )
        ET.SubElement(act, "velocity", name=name, joint=name, kv="25", forcerange="-5 5")
        ET.SubElement(
            base,
            "geom",
            type="sphere",
            name=side + "_caster",
            pos=f"{sign * 0.15} 0 -.045",
            size=".03",
            material="steel",
            mass=".2",
            priority="1",
            friction=".003 .0001 .0001",
            solref=".004 1",
        )

        # Keep the G1 lower servo channels and inertias as internal chassis mass.
        # No legs or feet extend below the deck.
        hip = pelvis.find(f"body[@name='{side}_hip_pitch_link']")
        pelvis.remove(hip)
        base.append(hip)
        for link in hip.iter("body"):
            link.set("pos", "0 0 0")
            link.find("joint").set("armature", ".03")
            inertia = link.find("inertial")
            if inertia is None:  # Primitive fallback without Menagerie link inertias.
                inertia = ET.SubElement(link, "inertial", mass="1", diaginertia=".002 .002 .002")
            inertia.set("pos", "0 0 0")
            for geom in link.findall("geom"):
                link.remove(geom)
        hip.set("pos", f"0 {sign * 0.07} 0")

    base.append(pelvis)
    pelvis.set("pos", f"0 0 {0.792 - RADIUS}")
    for geom in pelvis.findall("geom"):
        pelvis.remove(geom)
    box(pelvis, "carriage", (-0.035, 0, 0), (0.068, 0.07, 0.022), "graphite")
    ET.SubElement(
        pelvis, "joint", name="lift", type="slide", axis="0 0 1", range=f"{-STROKE - 0.002} .002"
    )
    ET.SubElement(
        act, "position", name="lift", joint="lift", kp="120000", kv="3000", forcerange="-600 600"
    )
    for link in base.iter("body"):
        link.attrib.pop("gravcomp", None)


def _body_declared_mass(worldbody, obj):
    """Derive an object's mass from its scene/MJCF declaration without hardcoded density."""
    if "mass_kg" in obj:
        return float(obj["mass_kg"])
    node = worldbody.find(f".//body[@name='{obj['id']}']")
    if node is None:
        raise ValueError(f"missing body for fragile object: {obj['id']}")
    total = 0.0
    for geom in node.findall("geom"):
        if "mass" in geom.attrib:
            total += float(geom.get("mass"))
            continue
        density = float(geom.get("density"))
        size = [float(x) for x in geom.get("size").split()]
        kind = geom.get("type", "box")
        if kind == "cylinder":
            vol = math.pi * size[0] * size[0] * (2.0 * size[1])
        elif kind == "sphere":
            vol = (4.0 / 3.0) * math.pi * (size[0] ** 3)
        else:
            vol = 8.0 * size[0] * size[1] * size[2]
        total += vol * density
    return total


def _add_glass_shards(worldbody, fragile_objs):
    """Preallocate hidden parked glass-shard visual-proxy bodies outside the room walls."""
    # Allow bit-1 shards (contype=2, conaffinity=2) to collide with static room surfaces
    # without altering bit-0 robot/object contacts or colliding with robots/items.
    for geom in worldbody.findall("geom"):
        if geom.get("contype") != "0":
            geom.set("conaffinity", "3")
    hidden_rgba = g1.numbers((*SHARD_RGBA[:3], 0.0))
    for row, obj in enumerate(fragile_objs):
        key = obj["id"]
        radius = obj["size_m"][0] / 2.0
        half_h = obj["size_m"][2] / 2.0
        shard_mass = _body_declared_mass(worldbody, obj) / SHARD_COUNT
        for i in range(SHARD_COUNT):
            sname = f"shard_{key}_{i}"
            shard = ET.SubElement(
                worldbody,
                "body",
                name=sname,
                pos=g1.numbers((i * 0.1 - 0.35, -4.0 - row, 0.04)),
            )
            ET.SubElement(shard, "freejoint", name=f"{sname}_jnt")
            half = (
                0.002,
                radius * 0.32 * (0.85 + 0.12 * (i % 3)),
                half_h * (0.42 + 0.14 * (i % 3)),
            )
            ET.SubElement(
                shard,
                "geom",
                name=sname,
                type="box",
                size=g1.numbers(half),
                mass=f"{shard_mass:.6g}",
                contype="2",
                conaffinity="2",
                friction="0.45 0.005 0.0001",
                solref=".006 1",
                rgba=hidden_rgba,
            )


def mjcf(scene, root=None, *, shatter_glass=False):
    xml = ET.fromstring(g1.WORLD)
    xml.set("model", "g1_room")
    ET.SubElement(
        xml.find("asset"),
        "material",
        name="carpet",
        rgba=g1.numbers((*CARPET["color_rgb"], 1.0)),
        specular="0.04",
        shininess="0.05",
    )
    body = xml.find("worldbody")
    for geom in body.findall("geom"):
        body.remove(geom)
    for light in body.findall("light"):
        light.set("castshadow", "false")
    xml.find("visual/quality").set("offsamples", "2")
    robot = g1.robot_xml(root or g1.assets.default_dir())
    torso = robot.find(".//body[@name='torso_link']")
    head_yaw = ET.SubElement(torso, "body", name="head_yaw_link", pos=".10 0 .41")
    ET.SubElement(
        head_yaw,
        "inertial",
        pos="0 0 0",
        mass=str(HEAD_YAW_MASS),
        diaginertia="0.0005 0.0005 0.0005",
    )
    ET.SubElement(
        head_yaw,
        "joint",
        name="head_yaw",
        type="hinge",
        axis="0 0 1",
        limited="true",
        range=g1.numbers(HEAD_YAW_RANGE),
        armature=str(HEAD_ARMATURE),
        damping=str(HEAD_DAMPING),
        frictionloss="0",
    )
    head = ET.SubElement(head_yaw, "body", name="camera_mount", pos="0 0 0")
    ET.SubElement(
        head,
        "inertial",
        pos=g1.numbers(HEAD_PITCH_COM),
        mass=str(HEAD_PITCH_MASS),
        diaginertia="0.0012 0.0012 0.0012",
    )
    ET.SubElement(
        head,
        "joint",
        name="head_pitch",
        type="hinge",
        axis="0 -1 0",
        limited="true",
        range=g1.numbers(HEAD_PITCH_RANGE),
        armature=str(HEAD_ARMATURE),
        damping=str(HEAD_DAMPING),
        frictionloss="0",
    )
    ET.SubElement(head, "camera", name="head", xyaxes="0 -1 0 .8 0 1", fovy="80")
    act = robot.find("actuator")
    for jname in HEAD_JOINT_NAMES:
        ET.SubElement(
            act,
            "position",
            name=jname,
            joint=jname,
            kp=str(HEAD_KP),
            kv=str(HEAD_KD),
            forcerange=g1.numbers((-HEAD_TAU_MAX, HEAD_TAU_MAX)),
            forcelimited="true",
        )
    # Extend the gripper vertically for top-down reaches and apply compliant finger-pad contact.
    pad_solref = g1.numbers(FINGER_PAD_MUJOCO_SOLREF)
    pad_solimp = g1.numbers(FINGER_PAD_MUJOCO_SOLIMP)
    for side in ("left", "right"):
        wrist = robot.find(f".//body[@name='{side}_wrist_yaw_link']")
        for child in wrist:
            if child.get("name") in {
                f"{side}_{s}" for s in ("palm", "tcp", "finger_a", "finger_b", "wrist")
            }:
                x, y, z = map(float, child.get("pos").split())
                child.set("pos", g1.numbers((x, y, z - 0.085)))
        box(wrist, side + "_adapter", (0.065, 0, -0.057), (0.011, 0.013, 0.045), "graphite", mass=".02")
    for name in FINGER_PAD_GEOM_NAMES:
        pad = robot.find(f".//geom[@name='{name}']")
        if pad is not None:
            pad.set("priority", str(FINGER_PAD_PRIORITY))
            pad.set("solref", pad_solref)
            pad.set("solimp", pad_solimp)
    mobile_base(robot, scene.get("start", STATIONS["center"]))
    g1.franka_scene.merge(xml, robot)
    furniture(body)
    contact = xml.find("contact")
    if contact is None:
        contact = ET.SubElement(xml, "contact")
    for zone in FLOOR_ZONES:
        c_mu = zone["caster_sliding_friction"]
        pair_friction = g1.numbers(
            (c_mu, c_mu, zone["torsional_friction_m"], zone["rolling_friction_m"], zone["rolling_friction_m"])
        )
        pair_solref = g1.numbers(zone["solref"])
        for name, *_ in carpet_parts(zone):
            for caster in ("left_caster", "right_caster"):
                ET.SubElement(
                    contact,
                    "pair",
                    geom1=caster,
                    geom2=name,
                    condim="6",
                    friction=pair_friction,
                    solref=pair_solref,
                )
    for obj in scene["objects"]:
        clutter.add_body(body, obj)
        node = body[-1][0]
        node.set("euler", g1.numbers((0, 0, STATIONS[obj["station"]][2])))
    if shatter_glass:
        fragile_objs = [o for o in scene["objects"] if o.get("fragile")]
        if fragile_objs:
            _add_glass_shards(body, fragile_objs)
    return ET.tostring(xml, encoding="unicode")


def load(mj, scene, *, shatter_glass=False):
    if g1.assets.missing(g1.assets.default_dir()):
        raise FileNotFoundError("run tools/drivers/fetch_g1_assets.py")
    return mj.MjModel.from_xml_string(
        mjcf(scene, shatter_glass=shatter_glass), {"wood.png": g1.franka_scene.wood_png()}
    )
