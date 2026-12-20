"""MJCF builder for the ALOHA 2 bimanual workcell scenes (MuJoCo simulation only).

The two ViperX 300 6DOF arms, their ALOHA 2 grippers, the system-identified joint
position servos, the aluminium frame and the table come unmodified from the cache
populated by fetch_aloha_assets.py. This module edits the parsed XML in memory
only: absolute mesh/texture paths, gravity compensation on the arm links, a TCP
site between the finger pads, named collision geoms, studio lighting and two
tabletop scenes built with mujoco_scenes:

- default: bimanual sorting, each arm moves its own block into its own bin.
- bimanual_handover: left pick -> centre handover zone -> right target zone.

World frame is Menagerie's: the table top is z = 0, the left arm base sits at
x = -0.469 m and the right arm base at x = +0.469 m facing it, y points away
from the teleoperator.
"""

import copy
import math
import xml.etree.ElementTree as ET

if __package__:
    from . import fetch_aloha_assets as assets
    from . import franka_scene
    from . import mujoco_scenes as scenes
else:
    import fetch_aloha_assets as assets
    import franka_scene
    import mujoco_scenes as scenes

ARMS = ("left", "right")
JOINT_SUFFIXES = ("waist", "shoulder", "elbow", "forearm_roll", "wrist_angle", "wrist_rotate")
LINK_SUFFIXES = (
    "base_link",
    "shoulder_link",
    "upper_arm_link",
    "upper_forearm_link",
    "lower_forearm_link",
    "wrist_link",
    "gripper_link",
    "gripper_base",
)
FINGER_SUFFIXES = ("left_finger_link", "right_finger_link")

# TCP between the finger pads, 130 mm along gripper_link x (Menagerie's own
# "gripper" site). The TCP frame has z pointing back out of the gripper and x
# along gripper_link z, so the identity rotation is a top-down grasp with the
# fingers closing along world y.
TCP_POS = (0.13, 0.0, -0.003)
TCP_QUAT = (math.sqrt(0.5), 0.0, -math.sqrt(0.5), 0.0)

# Finger joint: distance of each finger base from the rail centre [m]. The
# official software limits are 0.002..0.037; the pads meet at 0.0084 (Menagerie's
# neutral keyframe), so "close" commands that position and squeezes whatever is
# in between with the servo force limit. Pad gap = 2 q - PAD_INSET.
GRIP_OPEN_Q = 0.037
GRIP_CLOSED_Q = 0.0084
PAD_INSET = 0.0157


def _block(name, x, y, color):
    return scenes.block(name, x, y, 0.025, color, width=0.036, height=0.05)


SCENES = {
    "default": scenes.scene(
        "default",
        [_block("left_block", -0.22, 0.12, "red"), _block("right_block", 0.22, 0.12, "blue")],
        [scenes.target("left_bin", -0.22, -0.08, "green"), scenes.target("right_bin", 0.22, -0.08, "blue")],
    ),
    "bimanual_handover": scenes.scene(
        "bimanual_handover",
        [_block("parcel", -0.22, 0.10, "yellow")],
        [
            scenes.target("left_pick", -0.22, 0.10, "green"),
            scenes.target("handover", 0.0, 0.10, "yellow"),
            scenes.target("right_target", 0.22, 0.10, "blue"),
        ],
    ),
}


def load_scene(name):
    if name not in SCENES:
        known = ", ".join(sorted(SCENES))
        raise ValueError(f"unknown ALOHA scene {name!r}; expected one of: {known}")
    return copy.deepcopy(SCENES[name])


WORLD = """
<mujoco model="aloha_workcell">
  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast"
          cone="elliptic" impratio="10"/>
  <visual>
    <global offwidth="1280" offheight="720" azimuth="90" elevation="-20"/>
    <quality shadowsize="4096" offsamples="8"/>
    <headlight ambient=".20 .20 .21" diffuse=".22 .22 .22" specular="0 0 0"/>
    <map znear=".01" zfar="30" shadowclip="3.0" haze=".06"/>
    <rgba haze=".82 .85 .88 1"/>
  </visual>
  <default>
    <geom type="box"/>
  </default>
  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1=".87 .90 .94" rgb2=".56 .55 .53"
             width="512" height="3072"/>
    <texture name="floor" type="2d" builtin="checker" rgb1=".60 .59 .57" rgb2=".57 .56 .54"
             mark="edge" markrgb=".49 .48 .46" width="512" height="512"/>
    <material name="floor" texture="floor" texuniform="true" texrepeat=".8 .8"
              specular=".1" shininess=".15" reflectance=".05"/>
  </asset>
  <worldbody>
    <light name="key" pos="1.1 -1.4 2.2" dir="-.45 .55 -.75" diffuse=".75 .72 .68"
           specular=".30 .30 .28" castshadow="true" cutoff="60" exponent="2"/>
    <light name="fill" pos="-1.0 1.2 1.6" dir=".45 -.55 -.6" diffuse=".30 .32 .36"
           specular=".06 .06 .08" castshadow="false"/>
    <light name="top" pos="0 0.1 2.5" dir="0 0 -1" diffuse=".35 .35 .35" specular=".1 .1 .1"
           castshadow="false"/>
    <geom name="floor" type="plane" pos="0 0 -.75" size="5 5 .1" material="floor"/>
  </worldbody>
  <contact/>
  <equality/>
  <actuator/>
</mujoco>
"""

CAMERAS = {
    # 3/4 showroom view from the far side, clear of the frame posts: both arms and bench.
    "studio": {"eye": (0.78, 1.05, 0.72), "target": (0.0, -0.02, 0.08), "fovy": 45},
    # Working view of the bench between the arms.
    "desk": {"eye": (0.0, -0.78, 0.55), "target": (0.0, 0.04, 0.03), "fovy": 50},
}
# ALOHA 2 hardware cameras kept from Menagerie (D405 intrinsics): overhead
# "cam_high", worm's-eye "cam_low" and the two wrist cameras.
HARDWARE_CAMERAS = ("overhead_cam", "worms_eye_cam", "wrist_cam_left", "wrist_cam_right")


numbers = franka_scene.numbers


def link_names(side):
    return tuple(f"{side}/{s}" for s in LINK_SUFFIXES)


def finger_names(side):
    return tuple(f"{side}/{s}" for s in FINGER_SUFFIXES)


def joint_names(side):
    return tuple(f"{side}/{s}" for s in JOINT_SUFFIXES)


def robot_xml(root):
    """Menagerie aloha.xml + joint_position_actuators.xml with in-memory edits."""
    tree = ET.parse(root / "aloha.xml").getroot()
    compiler = tree.find("compiler")
    compiler.set("meshdir", str((root / "assets").resolve()))
    compiler.set("texturedir", str((root / "assets").resolve()))
    for inc in tree.findall("include"):
        tree.remove(inc)
    tree.append(ET.parse(root / "joint_position_actuators.xml").getroot().find("actuator"))
    world = tree.find("worldbody")
    for cam in world.findall("camera"):  # teleoperator/collaborator POVs: replaced below
        world.remove(cam)

    # Shorten the dry-friction response after small reversals under load.
    for kind in ("shoulder", "elbow"):
        tree.find(f".//default[@class='{kind}']/joint").set("solreffriction", ".012 1")
    bodies = {b.get("name"): b for b in tree.iter("body")}
    for side in ARMS:
        for name in (*link_names(side), *finger_names(side)):
            bodies[name].set("gravcomp", "1")
        ET.SubElement(
            bodies[f"{side}/gripper_link"],
            "site",
            name=f"{side}/tcp",
            pos=numbers(TCP_POS),
            quat=numbers(TCP_QUAT),
            size="0.004",
            rgba="0 0 0 0",
        )
        ET.SubElement(bodies[f"{side}/gripper_link"], "camera", name=f"{side}_wrist",
                      pos=".02 0 .10", xyaxes="0 1 0 -.6 0 -1", fovy="66")
        # Name every collision geom so contacts and keep-out reports are readable.
        for name in (*link_names(side), *finger_names(side)):
            short = name.split("/", 1)[1]
            i = 0
            for geom in bodies[name].findall("geom"):
                if geom.get("class") in ("collision", "sphere_collision") and not geom.get("name"):
                    geom.set("name", f"{side}/{short}_col{i or ''}")
                    i += 1
    return tree


def workcell(root, world):
    """Copy the ALOHA frame, table and hardware cameras from Menagerie scene.xml."""
    scene = ET.parse(root / "scene.xml").getroot()
    asset = world.find("asset")
    for el in scene.find("asset"):
        if el.tag == "mesh" or el.get("file") or el.get("name") in ("table", "metal"):
            asset.append(el)
    default = world.find("default")
    if default is None:
        default = ET.SubElement(world, "default")
    default.extend(list(scene.find("default")))
    body = world.find("worldbody")
    for el in scene.find("worldbody"):
        if el.tag in ("camera", "geom") and el.get("name") != "floor":
            body.append(el)


def mjcf(scene, root=None):
    """Complete MJCF XML string for one of the ALOHA scenes."""
    root = assets.default_dir() if root is None else root
    world = ET.fromstring(WORLD)
    franka_scene.merge(world, robot_xml(root))
    workcell(root, world)
    body = world.find("worldbody")
    for name, cam in CAMERAS.items():
        ET.SubElement(
            body,
            "camera",
            name=name,
            pos=numbers(cam["eye"]),
            xyaxes=franka_scene.lookat(cam["eye"], cam["target"]),
            fovy=str(cam["fovy"]),
        )
    ET.SubElement(body, "body", name="box")  # mujoco_scenes.mjcf replaces the bench's "box"
    world = ET.fromstring(scenes.mjcf(ET.tostring(world, encoding="unicode"), scene))
    if any(o["shape"] == "cylinder" for o in scene["objects"]):
        # dress_objects draws a glass with the lab bench's glass materials.
        bench = ET.fromstring(franka_scene.WORLD).find("asset")
        world.find("asset").extend(m for m in bench if m.get("name", "").startswith("glass"))
    franka_scene.dress_objects(world, {o["id"] for o in scene["objects"]})
    return ET.tostring(world, encoding="unicode")


def load(mj, scene, root=None):
    root = assets.default_dir() if root is None else root
    missing = assets.missing(root)
    if missing:
        raise FileNotFoundError(
            f"{len(missing)} Menagerie ALOHA files missing or modified in {root}; "
            "run tools/drivers/fetch_aloha_assets.py"
        )
    return mj.MjModel.from_xml_string(mjcf(scene, root))
