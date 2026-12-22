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


def load_scene(name="default", seed=0):
    task = next(iter(TASKS)) if name == "default" else name.removeprefix("room:")
    if task not in TASKS or (name != "default" and not name.startswith("room:")):
        raise ValueError("expected default or room:<task_id>")
    rng = random.Random(f"{task}/{seed}")
    objects = []
    for slot, ident in TASKS[task].items():
        station, u, v, top = SLOTS[slot]
        x, y = world(station, u, v + rng.uniform(-0.002, 0.002))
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
            pos=[x, y, top + size[2] / 2000 + 0.0001],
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
        drawer_q=0.16 if task.startswith(("r3_", "r6_")) else 0.0,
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

DRAWER_ORIGIN = (1.065, -0.14, 0.75)
DRAWER = [
    ("bottom", (0.094, 0, 0), (0.094, 0.06, 0.006), "wood"),
    ("pull", (-0.025, 0, 0.045), (0.015, 0.018, 0.026), "steel"),
]
for sign in (-1, 1):
    DRAWER.extend(
        [
            (f"rail{sign}", (0.094, sign * 0.057, 0.028), (0.094, 0.003, 0.022), "wood"),
            (f"end{sign}", (0.094 + sign * 0.09, 0, 0.028), (0.004, 0.054, 0.022), "wood"),
        ]
    )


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
        range="0 .165",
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
        world, "body", name="chassis", pos=g1.numbers((x, y, RADIUS)), euler=f"0 0 {yaw}"
    )
    ET.SubElement(base, "freejoint", name="base")
    box(base, "deck", (0, 0, 0), (0.155, 0.115, 0.045), "graphite", mass="22")
    box(base, "mast", (-0.128, 0, 0.38), (0.02, 0.045, 0.35), "steel", mass="3")
    for side, sign in (("left", 1), ("right", -1)):
        name = side + "_wheel"
        wheel = ET.SubElement(base, "body", name=name, pos=f"0 {sign * HALF_TRACK} 0")
        ET.SubElement(wheel, "joint", type="hinge", name=name, axis="0 1 0", armature=".015")
        ET.SubElement(
            wheel,
            "geom",
            name=name,
            type="cylinder",
            size=f"{RADIUS} .003",
            quat="1 1 0 0",
            material="rubber",
            mass="1",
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


def mjcf(scene, root=None):
    xml = ET.fromstring(g1.WORLD)
    xml.set("model", "g1_room")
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
        for tag in ("a", "b"):
            pad = wrist.find(f".//geom[@name='{side}_finger_{tag}']")
            if pad is not None:
                pad.set("priority", str(FINGER_PAD_PRIORITY))
                pad.set("solref", pad_solref)
                pad.set("solimp", pad_solimp)
        box(wrist, side + "_adapter", (0.065, 0, -0.057), (0.011, 0.013, 0.045), "graphite", mass=".02")
    mobile_base(robot, scene.get("start", STATIONS["center"]))
    g1.franka_scene.merge(xml, robot)
    furniture(body)
    for obj in scene["objects"]:
        clutter.add_body(body, obj)
        node = body[-1][0]
        node.set("euler", g1.numbers((0, 0, STATIONS[obj["station"]][2])))
    return ET.tostring(xml, encoding="unicode")


def load(mj, scene):
    if g1.assets.missing(g1.assets.default_dir()):
        raise FileNotFoundError("run tools/drivers/fetch_g1_assets.py")
    return mj.MjModel.from_xml_string(mjcf(scene), {"wood.png": g1.franka_scene.wood_png()})
