"""MJCF for the Kinova Gen3 tabletop: the Menagerie arm with a parallel gripper on the lab bench.

MuJoCo simulation only. The arm comes unmodified from the cache filled by
fetch_kinova_assets.py; this module edits the loaded XML in memory only: absolute mesh
paths, gravity compensation (the Kinova controller compensates gravity), unclamped servos
(the driver applies the torque limits as a reflex) and a two-finger parallel gripper built
here from primitive geoms. Menagerie's kinova_gen3 has no gripper; this one is a generic
parallel jaw with the 85 mm stroke of the Robotiq 2F-85 that Kinova sells with the Gen3,
not a model of that gripper's linkage. The bench, lights and props are the Franka scene's,
so the table top is z = 0 and the reachable box is x 0.08..0.64, y -0.24..0.24.
"""

import copy
import math
import xml.etree.ElementTree as ET

if __package__:
    from . import fetch_kinova_assets as assets
    from . import franka_scene as bench
    from . import mujoco_scenes as scenes
else:
    import fetch_kinova_assets as assets
    import franka_scene as bench
    import mujoco_scenes as scenes

# 40 mm ahead of the Franka base: with its 0.29 m wrist-to-TCP stack pointing down, the Gen3
# then reaches the far corners of the box (x 0.61, |y| 0.2) that the tabletop tasks use.
BASE_POS = (-0.06, 0.0, 0.0)
JOINTS = tuple(f"joint_{i}" for i in range(1, 8))
ARM_BODIES = (
    "shoulder_link", "half_arm_1_link", "half_arm_2_link", "forearm_link",
    "spherical_wrist_1_link", "spherical_wrist_2_link", "bracelet_link", "gripper",
)
FINGERS = ("left_finger", "right_finger")
# The tool interface sits 61.5 mm below the bracelet frame. Kinova's Kortex tool frame for the
# 2F-85 is 120 mm further out; the TCP sits there with z back up the tool axis (out of the palm)
# and x along the fingers' closing axis, as on the gantry and the Franka.
INTERFACE_M = 0.061525
TCP_OFFSET_M = 0.12
# Per finger opening in metres; the full stroke is 85 mm.
FINGER_TRAVEL_M = 0.0425
GRIP_KP = 1000
GRIP_FORCE_N = 40
# Palm housing below the interface and the finger pads. The palm ends 70 mm below the interface,
# 50 mm above the TCP; the pads span 66-126 mm, so the fingertips end 6 mm below the TCP.
PALM_HALF = (0.043, 0.03, 0.035)
PAD_HALF = (0.006, 0.011, 0.03)
PAD_Z = -0.096

GRIPPER = f"""
<body name="gripper" pos="0 0 -{INTERFACE_M}">
  <geom name="coupler" type="cylinder" size=".038 .006" pos="0 0 -.006" material="graphite"
        contype="0" conaffinity="0" group="1" mass="0"/>
  <geom name="palm" type="box" size="{bench.numbers(PALM_HALF)}" pos="0 0 -{PALM_HALF[2]}"
        mass=".6" material="graphite"/>
  <site name="tcp" pos="0 0 -{TCP_OFFSET_M}" size=".004" rgba="0 0 0 0"/>
  <body name="left_finger">
    <joint name="left_slide" type="slide" axis="-1 0 0" range="0 {FINGER_TRAVEL_M}"
           armature=".01" damping="2"/>
    <geom name="left" type="box" size="{bench.numbers(PAD_HALF)}"
          pos="-{PAD_HALF[0]} 0 {PAD_Z}" mass=".05" material="rubber"/>
  </body>
  <body name="right_finger">
    <joint name="right_slide" type="slide" axis="1 0 0" range="0 {FINGER_TRAVEL_M}"
           armature=".01" damping="2"/>
    <geom name="right" type="box" size="{bench.numbers(PAD_HALF)}"
          pos="{PAD_HALF[0]} 0 {PAD_Z}" mass=".05" material="rubber"/>
  </body>
</body>
"""

GRIPPER_DRIVE = f"""
<mujoco>
  <tendon>
    <fixed name="split">
      <joint joint="left_slide" coef=".5"/>
      <joint joint="right_slide" coef=".5"/>
    </fixed>
  </tendon>
  <equality>
    <joint joint1="left_slide" joint2="right_slide" solimp=".95 .99 .001" solref=".005 1"/>
  </equality>
  <actuator>
    <general name="grip" tendon="split" ctrlrange="0 {FINGER_TRAVEL_M}"
             forcerange="-{GRIP_FORCE_N} {GRIP_FORCE_N}" gainprm="{GRIP_KP}"
             biasprm="0 -{GRIP_KP} -60" biastype="affine"/>
  </actuator>
  <contact>
    <exclude body1="world" body2="base_link"/>
    <!-- The base is welded to the world, so MuJoCo does not filter it as the shoulder's parent. -->
    <exclude body1="base_link" body2="shoulder_link"/>
    <!-- Closed on air, the fingers stop at their joint limit (width 0), not on each other. -->
    <exclude body1="left_finger" body2="right_finger"/>
  </contact>
</mujoco>
"""

# A keep-out slab high over the far centre of the bench. Reaching low beyond it (the TCP at
# x 0.64, z 0.03) lowers the forearm and the first wrist link into the slab while the gripper
# and the TCP stay well outside it; the bench below the slab stays free for the hand.
KEEPOUT = scenes.scene(
    "keepout",
    [scenes.block("box", 0.30, -0.14, color="orange")],
    [
        dict(id="overhead", kind="keep_out", color="orange", lo=[0.46, -0.06, 0.24],
             hi=[0.56, 0.06, 0.32]),
        scenes.target("goal", 0.30, 0.14, "green"),
    ],
)


def load_scene(name):
    """default (None), keepout, or any tabletop scene name or .json path."""
    if name == "keepout":
        return scenes.validate(copy.deepcopy(KEEPOUT))
    return scenes.load(name)


def arm_xml(root, base):
    """The Menagerie gen3 with absolute paths, gravity compensation and the gripper."""
    tree = ET.parse(root / "gen3.xml").getroot()
    tree.find("compiler").set("meshdir", str((root / "assets").resolve()))
    tree.remove(tree.find("keyframe"))
    bodies = {b.get("name"): b for b in tree.iter("body")}
    bodies["base_link"].set("pos", bench.numbers(BASE_POS))
    bodies["bracelet_link"].append(ET.fromstring(GRIPPER))
    next(g for g in bodies["base_link"].findall("geom") if g.get("class") == "collision").set(
        "name", base)
    for b in tree.iter("body"):
        if b.get("name") != "base_link":
            b.set("gravcomp", "1")
    # Menagerie sets the arm armature as a global default, which would also weigh down the free
    # joints of the props once merged; give it to the arm joints alone.
    top = tree.find("default")
    top.remove(top.find("joint"))
    for name in JOINTS:
        next(j for j in tree.iter("joint") if j.get("name") == name).set("armature", "0.1")
    # The driver enforces the joint torque limits as a reflex: an implicit integrator still damps
    # a clamped servo as if it were unclamped, which lets a saturated wrist creep.
    for servo in tree.iter("position"):
        if servo.get("joint"):
            servo.set("forcelimited", "false")
    for cls in tree.iter("default"):
        if cls.get("class") == "visual":
            cls.find("geom").attrib.pop("rgba")
            cls.find("geom").set("material", "kinova")
    ET.SubElement(tree.find("asset"), "material", name="kinova", rgba=".78 .79 .80 1",
                  specular=".5", shininess=".6", reflectance=".05")
    for section in ET.fromstring(GRIPPER_DRIVE):
        if tree.find(section.tag) is None:
            tree.append(ET.Element(section.tag))
        tree.find(section.tag).extend(list(section))
    return tree


def mjcf(scene, root=None):
    """Complete MJCF text for a tabletop scene (None is the default single box)."""
    root = assets.default_dir() if root is None else root
    world = ET.fromstring(bench.WORLD)
    world.remove(world.find("contact"))
    for name, cam in bench.CAMERAS.items():
        ET.SubElement(world.find("worldbody"), "camera", name=name, pos=bench.numbers(cam["eye"]),
                      xyaxes=bench.lookat(cam["eye"], cam["target"]), fovy=str(cam["fovy"]))
    ids = {o["id"] for o in scene["objects"]} if scene else {"box"}
    # f2_tower owns "base". A colon keeps the robot geom outside the scene ID namespace.
    bench.merge(world, arm_xml(root, "kinova:base" if "base" in ids else "base"))
    out = ET.fromstring(scenes.mjcf(ET.tostring(world, encoding="unicode"), scene))
    bench.dress_objects(out, ids)
    if scene and scene["fixtures"] == [scenes.SLIDER]:
        bench.dress_slider(out)
    return ET.tostring(out, encoding="unicode")


def load(mj, scene, root=None):
    root = assets.default_dir() if root is None else root
    missing = assets.missing(root)
    if missing:
        raise FileNotFoundError(
            f"{len(missing)} Menagerie files missing or modified in {root}; "
            "run tools/drivers/fetch_kinova_assets.py"
        )
    model = mj.MjModel.from_xml_string(mjcf(scene, root), {"wood.png": bench.wood_png()})
    # Aim the existing bracelet camera toward the pads of the added gripper.
    wrist = model.camera("wrist")
    wrist.pos[1] = -.095
    wrist.quat[:] = [math.cos(.25), math.sin(.25), 0, 0]  # 0.5 rad about local X
    wrist.fovy[:] = 66
    return model
