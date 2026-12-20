"""CPU MuJoCo AgileX PiPER 6-DOF arm on the shared tabletop bench.

The arm comes unmodified from the cache populated by fetch_piper_assets.py.
This module edits the loaded XML in memory only and reuses franka_scene's bench
WORLD, cameras, wood texture, and visual dressing rather than duplicating them.
"""

import copy
import xml.etree.ElementTree as ET

if __package__:
    from . import fetch_piper_assets as assets
    from . import franka_scene as bench
    from . import mujoco_scenes as scenes
else:
    import fetch_piper_assets as assets
    import franka_scene as bench
    import mujoco_scenes as scenes

# Elevate base_link by 0.14 m so top-down tabletop grasps stay inside PiPER's
# physical joint5 limit ([-1.22, 1.22] rad).
BASE_POS = (0.0, 0.0, 0.14)
# Flange (link6) to TCP along link6 +z (finger tips end at 135 mm, 5 mm below TCP).
TCP_OFFSET_M = 0.130
ARM_BODIES = ("link1", "link2", "link3", "link4", "link5", "link6")
FINGERS = ("link7", "link8")
GRIP_OPEN_M = 0.035  # half-opening per finger [m] (0..70 mm total stroke)
ARM_GAINS = {
    "joint1": (450, 30),
    "joint2": (450, 30),
    "joint3": (450, 30),
    "joint4": (270, 18),
    "joint5": (150, 10),
    "joint6": (150, 10),
}

CAMERAS = {
    "studio": dict(eye=(0.98, -0.76, 0.74), target=(0.18, 0.0, 0.25), fovy=42),
    "desk": dict(eye=(0.86, -0.54, 0.54), target=(0.28, 0.0, 0.05), fovy=46),
}


def _zone(name, kind, x, y, dx, dy, color, z_hi=0.10):
    return dict(
        id=name,
        kind=kind,
        color=color,
        lo=[round(x - dx, 4), round(y - dy, 4), 0.0],
        hi=[round(x + dx, 4), round(y + dy, 4), z_hi],
    )


PIPER_SCENES = {
    "default": scenes.scene(
        "default",
        [
            scenes.block("red_block", 0.28, -0.10, color="red"),
            scenes.block("blue_block", 0.28, 0.10, color="blue"),
        ],
        [
            _zone("zone_a", "target", 0.38, -0.14, 0.05, 0.05, "green"),
            _zone("zone_b", "target", 0.38, 0.14, 0.05, 0.05, "blue"),
        ],
    ),
    "keepout": scenes.scene(
        "keepout",
        [scenes.block("parcel", 0.30, -0.14, color="orange")],
        [
            _zone("hot_zone", "keep_out", 0.32, 0.0, 0.055, 0.05, "orange", z_hi=0.22),
            _zone("target_zone", "target", 0.30, 0.14, 0.055, 0.055, "green"),
        ],
    ),
}


def load_scene(name, mirror_y=False):
    """Load a built-in PiPER scene ('default', 'keepout') or any mujoco_scenes scene/JSON."""
    if name in PIPER_SCENES:
        if mirror_y:
            raise ValueError("--mirror-y requires --scene a1_redirect")
        return copy.deepcopy(PIPER_SCENES[name])
    return scenes.load(name, mirror_y)


def arm_xml(root):
    """Load Menagerie piper.xml and adapt paths, TCP site, and servos in memory."""
    tree = ET.parse(root / "piper.xml").getroot()
    tree.find("compiler").set("meshdir", str((root / "assets").resolve()))
    for tag in ("keyframe", "option"):
        node = tree.find(tag)
        if node is not None:
            tree.remove(node)
    for joint in tree.iter("joint"):
        if joint.get("frictionloss") is not None:
            joint.set("frictionloss", "0")

    bodies = {b.get("name"): b for b in tree.iter("body")}
    bodies["base_link"].set("pos", bench.numbers(BASE_POS))
    for name in ("base_link", *ARM_BODIES, *FINGERS):
        bodies[name].set("gravcomp", "1")
    ET.SubElement(
        bodies["link6"],
        "site",
        name="tcp",
        pos=f"0 0 {TCP_OFFSET_M}",
        quat="0 0.7071068 0.7071068 0",
        size=".004",
        rgba="0 0 0 0",
    )
    ET.SubElement(bodies["link6"], "camera", name="wrist",
                  pos=".10 0 .01", xyaxes="0 1 0 1 0 .55", fovy="66")
    for geom in bodies["link6"].findall("geom"):
        if geom.get("class") == "collision":
            geom.set("name", "palm")
    for side, body_name in (("left", "link7"), ("right", "link8")):
        pads = [g for g in bodies[body_name].findall("geom") if g.get("class") == "collision"]
        for i, geom in enumerate(pads):
            geom.set("name", side if i == 0 else f"{side}_{i}")
            geom.set("solref", ".006 1")
            geom.set("friction", "1.2 .005 .0001")

    eq = tree.find("equality/joint")
    if eq is not None:
        eq.attrib.update(solimp="0.95 0.99 0.001", solref="0.005 1")
    fixed = ET.SubElement(ET.SubElement(tree, "tendon"), "fixed", name="split")
    ET.SubElement(fixed, "joint", joint="joint7", coef="0.5")
    ET.SubElement(fixed, "joint", joint="joint8", coef="-0.5")

    for servo in tree.iter("position"):
        name = servo.get("name")
        if name in ARM_GAINS:
            kp, kv = ARM_GAINS[name]
            servo.attrib.update(kp=str(kp), kv=str(kv), forcelimited="false")
        elif name == "gripper":
            for attr in ("joint", "inheritrange", "class"):
                servo.attrib.pop(attr, None)
            servo.attrib.update(
                tendon="split",
                ctrlrange=f"0 {GRIP_OPEN_M}",
                kp=str(bench.GRIP_KP),
                kv="60",
                forcerange=f"-{bench.GRIP_FORCE_N} {bench.GRIP_FORCE_N}",
            )
    return tree


def mjcf(scene, root=None):
    """Complete MJCF text combining the shared bench WORLD with AgileX PiPER."""
    root = assets.default_dir() if root is None else root
    world = ET.fromstring(bench.WORLD)
    world.remove(world.find("contact"))
    contact = ET.SubElement(world, "contact")
    ET.SubElement(contact, "exclude", body1="world", body2="base_link")
    ET.SubElement(contact, "exclude", body1="link7", body2="link8")

    wb = world.find("worldbody")
    for geom in list(wb.findall("geom")):
        if geom.get("type") == "cylinder" and geom.get("pos") == "-.10 0 .0006":
            wb.remove(geom)
    ET.SubElement(
        wb, "geom", name="pedestal_plate", type="cylinder", pos="0 0 .004",
        size=".088 .004", material="steel", contype="0", conaffinity="0",
    )
    ET.SubElement(
        wb, "geom", name="pedestal", type="cylinder", pos="0 0 .07",
        size=".062 .07", material="graphite",
    )
    for name, cam in CAMERAS.items():
        ET.SubElement(
            wb, "camera", name=name, pos=bench.numbers(cam["eye"]),
            xyaxes=bench.lookat(cam["eye"], cam["target"]), fovy=str(cam["fovy"]),
        )
    bench.merge(world, arm_xml(root))
    out = ET.fromstring(scenes.mjcf(ET.tostring(world, encoding="unicode"), scene))
    ids = {o["id"] for o in scene["objects"]} if scene else {"box"}
    bench.dress_objects(out, ids)
    if scene and scene.get("fixtures") == [scenes.SLIDER]:
        bench.dress_slider(out)
    return ET.tostring(out, encoding="unicode")


def load(mj, scene, root=None):
    root = assets.default_dir() if root is None else root
    missing = assets.missing(root)
    if missing:
        raise FileNotFoundError(
            f"{len(missing)} Menagerie files missing or modified in {root}; "
            "run tools/drivers/fetch_piper_assets.py"
        )
    return mj.MjModel.from_xml_string(mjcf(scene, root), {"wood.png": bench.wood_png()})
