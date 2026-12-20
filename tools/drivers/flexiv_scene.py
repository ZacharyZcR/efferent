"""MJCF for the Flexiv Rizon 4 tabletop. MuJoCo simulation only; never run on hardware.

The arm comes unmodified from the cache filled by fetch_flexiv_assets.py and sits on the
same lit bench as the Franka driver (franka_scene), so the gantry's table coordinates hold:
the table top is z = 0 and the reachable box is x 0.08..0.64, y -0.24..0.24. The Menagerie
model has no end effector. This module mounts a generic parallel two-finger gripper (not a
Flexiv product) on the flange and edits only the loaded XML in memory: absolute mesh paths,
the gripper and its TCP site, named collision geoms and unclamped joint servos (the driver
applies the datasheet torque limits as a reflex).
"""

import copy
import xml.etree.ElementTree as ET

if __package__:
    from . import fetch_flexiv_assets as assets
    from . import franka_scene as bench
    from . import mujoco_scenes as scenes
else:
    import fetch_flexiv_assets as assets
    import franka_scene as bench
    import mujoco_scenes as scenes

# 0.10 m further back than the Franka: the Rizon 4 is shorter, and from here it reaches all but
# 11 points of a 280-point grid of the box (x -0.10 refuses 43, x -0.25 refuses 33).
BASE_POS = (-0.20, 0.0, 0.0)
# flexiv_description config/Rizon4/default_kinematics.yaml: link7_to_flange z 0.081, yaw pi.
FLANGE_POS = (0.0, 0.0, 0.081)
FLANGE_QUAT = (0.0, 0.0, 0.0, 1.0)
# Gripper along the flange z axis [m]: palm housing 0.012..0.066, pads 0.064..0.111. The TCP
# sits 4 mm short of the fingertips, so the palm clears 41 mm above it as on the Franka hand.
# The TCP frame has z up (out of the palm) and x along the fingers' closing axis.
TCP_OFFSET_M = 0.107
ARM_BODIES = ("link1", "link2", "link3", "link4", "link5", "link6", "link7", "hand")
FINGERS = ("left_finger", "right_finger")
# Menagerie tunes the joint servos to saturate at 10 degrees of error (1.5-6 Hz), too soft to
# track a min-jerk path within 0.1 rad on joint 1 with its 3.17 kg m^2 rotor. Each natural
# frequency is raised by this factor: kp times its square, kv times it, still critically damped.
SERVO_FREQ_SCALE = 3
# Gripper servo on the finger tendon: ctrl is the opening per finger in metres.
GRIP_OPEN_M = 0.04
GRIP_KP = 1000
GRIP_FORCE_N = 40

# The keepout scene: a block to fetch beyond a keep-out volume. The rest pose is clear of it, but
# a straight reach down to the block sweeps links 5 and 6 through it while the hand stays 8 cm
# away, so only a judge that checks the whole arm sees the intrusion.
KEEPOUT = scenes.scene(
    "keepout",
    [scenes.block("red", 0.52, 0.0)],
    [
        scenes.target("A", 0.24, -0.16, "green"),
        dict(id="hot", kind="keep_out", color="orange", lo=[0.36, 0.06, 0.20],
             hi=[0.44, 0.16, 0.32]),
    ],
)


def numbers(values):
    return " ".join(f"{v:.6g}" for v in values)


def add_gripper(link7, tendon, equality, actuator):
    hand = ET.SubElement(link7, "body", name="hand", pos=numbers(FLANGE_POS),
                         quat=numbers(FLANGE_QUAT), gravcomp="1")
    ET.SubElement(hand, "geom", name="flange_plate", type="cylinder", pos="0 0 .006",
                  size=".038 .006", material="graphite", mass=".12")
    ET.SubElement(hand, "geom", name="palm", type="box", pos="0 0 .039",
                  size=".028 .046 .027", material="graphite", mass=".45")
    ET.SubElement(hand, "geom", type="box", pos="0 0 .0645", size=".03 .048 .0015",
                  material="steel", contype="0", conaffinity="0", mass="0")
    ET.SubElement(hand, "site", name="tcp", pos=f"0 0 {TCP_OFFSET_M}",
                  quat="0 0.7071068 0.7071068 0", size=".004", rgba="0 0 0 0")
    ET.SubElement(hand, "camera", name="wrist",
                  pos=".09 0 0", xyaxes="0 1 0 1 0 .55", fovy="66")
    for name, sign in (("left_finger", 1), ("right_finger", -1)):
        finger = ET.SubElement(hand, "body", name=name, pos="0 0 .064", gravcomp="1")
        ET.SubElement(finger, "joint", name=f"{name}_joint", type="slide",
                      axis=f"0 {sign} 0", range=f"0 {GRIP_OPEN_M}", armature=".01",
                      damping="4", frictionloss=".05")
        # The inner face is at y = 0 when the joint is at 0 and opens along +-y.
        ET.SubElement(finger, "geom", name=name.split("_")[0], type="box",
                      pos=f"0 {sign * 0.006} .0235", size=".011 .006 .0235", material="rubber",
                      mass=".03", friction="1.6 .008 .0002", solref=".005 1")
        ET.SubElement(finger, "geom", type="box", pos=f"0 {sign * 0.010} .006",
                      size=".012 .004 .008", material="steel", contype="0", conaffinity="0",
                      mass="0")
    split = ET.SubElement(tendon, "fixed", name="split")
    for name in FINGERS:
        ET.SubElement(split, "joint", joint=f"{name}_joint", coef="0.5")
    ET.SubElement(equality, "joint", joint1="left_finger_joint", joint2="right_finger_joint",
                  solimp=".95 .99 .001", solref=".005 1")
    ET.SubElement(actuator, "general", name="gripper", tendon="split",
                  forcerange=f"-{GRIP_FORCE_N} {GRIP_FORCE_N}", ctrlrange=f"0 {GRIP_OPEN_M}",
                  gainprm=f"{GRIP_KP} 0 0", biasprm=f"0 -{GRIP_KP} -60", biastype="affine")


def arm_xml(root):
    """The Menagerie Rizon 4 with absolute paths, a gripper, a TCP site and named geoms."""
    tree = ET.parse(root / "flexiv_rizon4.xml").getroot()
    tree.find("compiler").set("meshdir", str((root / "assets").resolve()))
    tree.remove(tree.find("keyframe"))
    bodies = {b.get("name"): b for b in tree.iter("body")}
    bodies["base"].set("pos", numbers(BASE_POS))
    for name, body in bodies.items():
        for i, geom in enumerate(body.findall("geom")):
            geom.set("name", f"{name}_{i}")
    # Unclamped servos, as on the Franka: the driver enforces the torque limits as a reflex.
    for joint in tree.find("default").iter("joint"):
        joint.attrib.pop("actuatorfrcrange")
    for servo in tree.find("actuator").iter("position"):
        servo.set("kp", f"{float(servo.get('kp')) * SERVO_FREQ_SCALE**2:g}")
        servo.set("kv", f"{float(servo.get('kv')) * SERVO_FREQ_SCALE:g}")
    tendon = ET.SubElement(tree, "tendon")
    equality = ET.SubElement(tree, "equality")
    add_gripper(bodies["link7"], tendon, equality, tree.find("actuator"))
    return tree


def mjcf(scene, root=None):
    """Complete MJCF text for a tabletop scene (None is the default single box)."""
    root = assets.default_dir() if root is None else root
    world = ET.fromstring(bench.WORLD)
    contact = world.find("contact")
    for exclude in list(contact):
        contact.remove(exclude)
    for geom in world.find("worldbody").iter("geom"):
        if geom.get("pos") == "-.10 0 .0006":  # the bench's base plate
            geom.set("pos", f"{BASE_POS[0]} 0 .0006")
    ids = {o["id"] for o in scene["objects"]} if scene else {"box"}
    # f2_tower owns "base". A colon keeps the robot body outside the scene ID namespace.
    base = "flexiv:base" if "base" in ids else "base"
    arm = arm_xml(root)
    arm.find("worldbody/body[@name='base']").set("name", base)
    for a, b in (("world", base), ("left_finger", "right_finger"), ("link7", "left_finger"),
                 ("link7", "right_finger")):
        ET.SubElement(contact, "exclude", body1=a, body2=b)
    for name, cam in bench.CAMERAS.items():
        ET.SubElement(world.find("worldbody"), "camera", name=name, pos=numbers(cam["eye"]),
                      xyaxes=bench.lookat(cam["eye"], cam["target"]), fovy=str(cam["fovy"]))
    bench.merge(world, arm)
    xml = scenes.mjcf(ET.tostring(world, encoding="unicode"), scene)
    out = ET.fromstring(xml)
    bench.dress_objects(out, ids)
    if scene and scene["fixtures"] == [scenes.SLIDER]:
        bench.dress_slider(out)
    return ET.tostring(out, encoding="unicode")


def load_scene(name, mirror_y=False):
    """The keepout scene, or anything the gantry accepts (None for default)."""
    if name == "keepout" and not mirror_y:
        return scenes.validate(copy.deepcopy(KEEPOUT))
    return scenes.load(name, mirror_y)


def load(mj, scene, root=None):
    root = assets.default_dir() if root is None else root
    missing = assets.missing(root)
    if missing:
        raise FileNotFoundError(
            f"{len(missing)} Menagerie files missing or modified in {root}; "
            "run tools/drivers/fetch_flexiv_assets.py"
        )
    return mj.MjModel.from_xml_string(mjcf(scene, root), {"wood.png": bench.wood_png()})
