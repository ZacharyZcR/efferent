"""MJCF builder for the Unitree G1 29-DOF bimanual tabletop scenes.

The 29-DOF humanoid comes unmodified from the cache populated by
fetch_g1_assets.py. This module edits the parsed XML in memory only: absolute
mesh paths, fixed standing pelvis with stiff locked lower-body/waist servos,
gravity compensation on robot links, symmetric parallel two-finger grippers on
both wrists, named collision geoms, and three tabletop scenes:

- default: bimanual sorting bench with left and right workspaces and blocks.
- bimanual_handover: left pick -> center handover zone -> right target zone.
- drawer_kitchen: kitchen bench with a real hinged pull-out drawer, multiple
  objects, and a keep-out hot zone.
- k6_bimanual_breach: a brick wall for one hand to knock over and a red apple for
  the other to strike, next to a green apple that must stay put.
- k9_bimanual_guarded_apple: a two-brick stack for one hand to clear and a red
  apple for the other to strike, next to a glass cup that must stay untouched.
"""

import copy
import xml.etree.ElementTree as ET

if __package__:
    from . import fetch_g1_assets as assets
    from . import franka_scene
    from . import mujoco_scenes as scenes
else:
    import fetch_g1_assets as assets
    import franka_scene
    import mujoco_scenes as scenes

# Pelvis placed so the feet rest on the floor (z = -0.812 m) and the table top
# sits at z = 0.0 m (0.812 m bench height, natural waist/elbow height for G1).
PELVIS_POS = (-0.14, 0.0, -0.02)
FLOOR_Z = -0.812

# Gripper mount offsets in each wrist_yaw_link frame (+x forward along wrist,
# +z up when forearm is horizontal). Mounting the parallel fingers downward
# (-z) keeps wrist_roll/pitch/yaw well-conditioned across the whole bench.
PALM_POS = (0.065, 0.0, -0.022)
TCP_POS = (0.065, 0.0, -0.085)
FINGER_Z = -0.070

# Gripper servo on each finger tendon: ctrl is opening per finger in metres.
GRIP_OPEN_M = 0.04
GRIP_KP = 1000
GRIP_FORCE_N = 40

LOWER_BODY_JOINTS = (
    "left_hip_pitch_joint",
    "left_hip_roll_joint",
    "left_hip_yaw_joint",
    "left_knee_joint",
    "left_ankle_pitch_joint",
    "left_ankle_roll_joint",
    "right_hip_pitch_joint",
    "right_hip_roll_joint",
    "right_hip_yaw_joint",
    "right_knee_joint",
    "right_ankle_pitch_joint",
    "right_ankle_roll_joint",
    "waist_yaw_joint",
    "waist_roll_joint",
    "waist_pitch_joint",
)

ARM_JOINT_SUFFIXES = (
    "shoulder_pitch_joint",
    "shoulder_roll_joint",
    "shoulder_yaw_joint",
    "elbow_joint",
    "wrist_roll_joint",
    "wrist_pitch_joint",
    "wrist_yaw_joint",
)

ARM_BODY_SUFFIXES = (
    "shoulder_pitch_link",
    "shoulder_roll_link",
    "shoulder_yaw_link",
    "elbow_link",
    "wrist_roll_link",
    "wrist_pitch_link",
    "wrist_yaw_link",
)

LEFT_ARM_JOINTS = tuple(f"left_{s}" for s in ARM_JOINT_SUFFIXES)
RIGHT_ARM_JOINTS = tuple(f"right_{s}" for s in ARM_JOINT_SUFFIXES)
LEFT_ARM_BODIES = tuple(f"left_{s}" for s in ARM_BODY_SUFFIXES)
RIGHT_ARM_BODIES = tuple(f"right_{s}" for s in ARM_BODY_SUFFIXES)
LEFT_FINGER_BODIES = ("left_finger_a", "left_finger_b")
RIGHT_FINGER_BODIES = ("right_finger_a", "right_finger_b")

COLORS = {
    "red": ".90 .16 .12 1",
    "green": ".09 .66 .20 1",
    "blue": ".10 .34 .92 1",
    "yellow": ".92 .76 .16 1",
    "orange": ".93 .30 .08 1",
    "glass": ".62 .86 1 .50",
}
MARKERS = {
    "green": ".18 .72 .30 .62",
    "blue": ".16 .42 .92 .62",
    "yellow": ".90 .78 .20 .62",
    "orange": "1 .34 .06 .65",
}


def _block(name, x, y, z=0.03, color="red", width=0.044, height=0.06, mass=0.05):
    return {
        "id": name,
        "shape": "box",
        "color": color,
        "pos": [x, y, z],
        "mass_kg": mass,
        "size_m": [width, width, height],
        "fragile": False,
    }


def _apple(name, x, y, color):
    return {
        "id": name,
        "shape": "sphere",
        "color": color,
        "pos": [x, y, 0.032],
        "mass_kg": 0.12,
        "size_m": [0.064, 0.064, 0.064],
        "friction": 0.6,
        "fragile": False,
    }


def _glass(name, x, y):
    return {
        "id": name,
        "shape": "cylinder",
        "color": "glass",
        "pos": [x, y, 0.035],
        "size_m": [0.046, 0.046, 0.070],
        "mass_kg": 0.09,
        "friction": 0.9,
        "fragile": True,
    }


def _zone(name, kind, x, y, dx, dy, color, z_hi=0.10):
    return {
        "id": name,
        "kind": kind,
        "color": color,
        "lo": [round(x - dx, 4), round(y - dy, 4), 0.0],
        "hi": [round(x + dx, 4), round(y + dy, 4), z_hi],
    }


SCENES = {
    "default": {
        "version": 1,
        "name": "default",
        "objects": [
            _block("left_block", 0.16, 0.16, color="red"),
            _block("right_block", 0.16, -0.16, color="blue"),
        ],
        "zones": [
            _zone("left_zone", "target", 0.18, 0.22, 0.055, 0.055, "green"),
            _zone("right_zone", "target", 0.18, -0.22, 0.055, 0.055, "blue"),
        ],
        "fixtures": [],
    },
    "bimanual_handover": {
        "version": 1,
        "name": "bimanual_handover",
        "objects": [
            _block("parcel", 0.16, 0.18, color="orange"),
        ],
        "zones": [
            _zone("left_pick", "target", 0.16, 0.18, 0.05, 0.05, "green"),
            _zone("handover", "target", 0.18, 0.0, 0.055, 0.055, "yellow"),
            _zone("right_target", "target", 0.16, -0.18, 0.05, 0.05, "blue"),
        ],
        "fixtures": [],
    },
    "drawer_kitchen": {
        "version": 1,
        "name": "drawer_kitchen",
        "objects": [
            _block("spice_red", 0.13, 0.17, color="red"),
            _glass("cup_glass", 0.14, 0.04),
        ],
        "zones": [
            _zone("prep_zone", "target", 0.13, 0.25, 0.045, 0.045, "green"),
            {
                "id": "hot_zone",
                "kind": "keep_out",
                "color": "orange",
                "lo": [0.25, 0.08, 0.0],
                "hi": [0.37, 0.24, 0.22],
            },
        ],
        "fixtures": [
            {
                "id": "kitchen_drawer",
                "kind": "hinge_drawer",
                "axis": "z",
                "range": [0.0, 1.35],
                "handle_geom": "drawer_handle",
            }
        ],
    },
    "k6_bimanual_breach": {
        "version": 1,
        "name": "k6_bimanual_breach",
        "objects": [
            *(
                _block(f"brick_{i}_{j}", 0.14, y, 0.0275 + 0.055 * i,
                       ("red", "orange")[(i + j) % 2], height=0.055, mass=0.045)
                for i in range(2)
                for j, y in enumerate((0.06, 0.11))
            ),
            _apple("red_apple", 0.17, -0.10, "red"),
            _apple("green_apple", 0.17, -0.22, "green"),
        ],
        "zones": [_zone("breach_zone", "target", 0.14, 0.085, 0.06, 0.06, "yellow")],
        "fixtures": [],
    },
    "k9_bimanual_guarded_apple": {
        "version": 1,
        "name": "k9_bimanual_guarded_apple",
        "objects": [
            *(
                _block(f"brick_{i}_0", 0.14, 0.10, 0.0275 + 0.055 * i,
                       ("red", "orange")[i], height=0.055, mass=0.045)
                for i in range(2)
            ),
            _apple("red_apple", 0.17, -0.08, "red"),
            _glass("cup_glass", 0.17, -0.20),
        ],
        "zones": [],
        "fixtures": [],
    },
}


def load_scene(name):
    if name not in SCENES:
        known = ", ".join(sorted(SCENES))
        raise ValueError(f"unknown G1 scene {name!r}; expected one of: {known}")
    return copy.deepcopy(SCENES[name])


WORLD = f"""
<mujoco model="unitree_g1_tabletop">
  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast"
          cone="elliptic" impratio="50"/>
  <visual>
    <global offwidth="1280" offheight="720" azimuth="145" elevation="-20"/>
    <quality shadowsize="4096" offsamples="8"/>
    <headlight ambient=".18 .18 .19" diffuse=".20 .20 .20" specular="0 0 0"/>
    <map znear=".01" zfar="30" shadowclip="3.0" haze=".06"/>
    <rgba haze=".82 .85 .88 1"/>
  </visual>
  <default>
    <geom type="box" solref=".006 1" friction="1.2 .005 .0001"/>
  </default>
  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1=".87 .90 .94" rgb2=".56 .55 .53"
             width="512" height="3072"/>
    <texture name="wood" type="2d" file="wood.png"/>
    <texture name="floor" type="2d" builtin="checker" rgb1=".60 .59 .57" rgb2=".57 .56 .54"
             mark="edge" markrgb=".49 .48 .46" width="512" height="512"/>
    <material name="wood" texture="wood" texuniform="true" texrepeat="1 1"
              specular=".14" shininess=".24"/>
    <material name="floor" texture="floor" texuniform="true" texrepeat=".8 .8"
              specular=".1" shininess=".15" reflectance=".05"/>
    <material name="steel" rgba=".58 .60 .64 1" specular=".85" shininess=".8" reflectance=".16"/>
    <material name="graphite" rgba=".14 .15 .17 1" specular=".35" shininess=".5"/>
    <material name="rubber" rgba=".09 .09 .10 1" specular=".08" shininess=".1"/>
    <material name="cabinet" rgba=".24 .27 .31 1" specular=".28" shininess=".4"/>
    <material name="drawer_face" rgba=".84 .82 .78 1" specular=".3" shininess=".45"/>
    <material name="handle_brass" rgba=".88 .68 .22 1" specular=".85" shininess=".8"/>
    <material name="glass" rgba=".72 .88 .98 .34" specular="1" shininess="1" reflectance=".3"/>
    <material name="glass_base" rgba=".70 .86 .95 .55" specular="1" shininess="1" reflectance=".2"/>
    <material name="glass_rim" rgba=".95 .98 1 .85" specular="1" shininess="1" emission=".15"/>
  </asset>
  <worldbody>
    <light name="key" pos="1.3 -1.1 1.9" dir="-.55 .45 -.7" diffuse=".80 .76 .70"
           specular=".35 .33 .30" castshadow="true" cutoff="58" exponent="2"/>
    <light name="fill" pos="-.5 1.4 1.3" dir=".3 -.7 -.55" diffuse=".28 .31 .36"
           specular=".06 .06 .08" castshadow="false"/>
    <light name="sky" directional="true" dir=".1 .2 -1" diffuse=".22 .22 .23" specular="0 0 0"
           castshadow="false"/>
    <light name="rim" pos="-1.2 -.2 1.6" dir=".75 .15 -.6" diffuse=".30 .30 .34"
           specular=".38 .38 .40" castshadow="false"/>
    <geom name="floor" type="plane" pos="0 0 {FLOOR_Z}" size="5 5 .1" material="floor"/>
    <geom name="table" type="box" pos=".22 0 -.02" size=".24 .42 .02" material="wood"/>
    <geom name="apron" type="box" pos=".22 0 -.065" size=".22 .40 .025" material="graphite"
          contype="0" conaffinity="0"/>
    <geom type="box" pos=".01 -.38 -.436" size=".022 .022 .376" material="steel" contype="0" conaffinity="0"/>
    <geom type="box" pos=".01 .38 -.436" size=".022 .022 .376" material="steel" contype="0" conaffinity="0"/>
    <geom type="box" pos=".43 -.38 -.436" size=".022 .022 .376" material="steel" contype="0" conaffinity="0"/>
    <geom type="box" pos=".43 .38 -.436" size=".022 .022 .376" material="steel" contype="0" conaffinity="0"/>
    <geom type="box" pos=".17 -.305 .0004" size=".135 .0025 .0004" material="graphite" contype="0" conaffinity="0"/>
    <geom type="box" pos=".17 .305 .0004" size=".135 .0025 .0004" material="graphite" contype="0" conaffinity="0"/>
    <geom type="box" pos=".035 0 .0004" size=".0025 .3075 .0004" material="graphite" contype="0" conaffinity="0"/>
    <geom type="box" pos=".305 0 .0004" size=".0025 .3075 .0004" material="graphite" contype="0" conaffinity="0"/>
  </worldbody>
  <contact/>
  <tendon/>
  <equality/>
  <actuator/>
</mujoco>
"""


CAMERAS = {
    # 3/4 showroom view from front-left so the standing G1, both arms, open hinged drawer
    # and keep-out hot zone are all clearly visible without occlusion.
    "studio": {"eye": (1.06, 0.84, 0.64), "target": (0.04, -0.02, 0.12), "fovy": 42},
    # Working tabletop view from front-left showing both hands, objects and drawer handle.
    "desk": {"eye": (0.76, 0.48, 0.50), "target": (0.16, -0.02, 0.04), "fovy": 45},
    # Top-down view of the bimanual workspace, handover zone and keep-out area.
    "overhead": {"eye": (0.18, 0.0, 0.92), "target": (0.16, 0.0, 0.0), "fovy": 52},
}


def numbers(values):
    return " ".join(f"{v:.6g}" for v in values)


def _add_gripper(wrist_body, side, tendon_el, eq_el, act_el, contact_el):
    """Attach a downward-facing parallel two-finger gripper to a wrist_yaw_link."""
    px, py, pz = PALM_POS
    ET.SubElement(
        wrist_body,
        "geom",
        name=f"{side}_wrist_mount",
        type="box",
        pos=numbers((px * 0.52, 0.0, pz * 0.45)),
        size="0.022 0.014 0.012",
        material="graphite",
        contype="0",
        conaffinity="0",
        mass="0.02",
    )
    ET.SubElement(
        wrist_body,
        "geom",
        name=f"{side}_palm",
        type="box",
        pos=numbers(PALM_POS),
        size="0.015 0.044 0.012",
        material="graphite",
        mass="0.06",
    )
    ET.SubElement(
        wrist_body,
        "site",
        name=f"{side}_tcp",
        pos=numbers(TCP_POS),
        quat="1 0 0 0",
        size="0.004",
        rgba="0 0 0 0",
    )
    ET.SubElement(wrist_body, "camera", name=f"{side}_wrist",
                  pos=".155 0 .02", xyaxes="0 1 0 -1 0 .55", fovy="66")
    for tag, axis, sign in (("a", "0 1 0", 1.0), ("b", "0 -1 0", -1.0)):
        body_name = f"{side}_finger_{tag}"
        jnt_name = f"{side}_finger_joint{'1' if tag == 'a' else '2'}"
        finger = ET.SubElement(
            wrist_body,
            "body",
            name=body_name,
            pos=numbers((px, py, FINGER_Z)),
            gravcomp="1",
        )
        ET.SubElement(
            finger,
            "joint",
            name=jnt_name,
            type="slide",
            axis=axis,
            range=f"0 {GRIP_OPEN_M}",
            armature="0.01",
            damping="4.0",
            frictionloss="0.05",
        )
        # Inner contact face sits at y = 0 when q = 0; opens symmetrically along ±y.
        ET.SubElement(
            finger,
            "geom",
            name=body_name,
            type="box",
            pos=numbers((0.0, sign * 0.006, 0.0)),
            size="0.011 0.006 0.024",
            material="rubber",
            mass="0.025",
            friction="1.6 .008 .0002",
            solref=".005 1",
        )
        ET.SubElement(
            finger,
            "geom",
            name=f"{body_name}_housing",
            type="box",
            pos=numbers((0.0, sign * 0.009, 0.018)),
            size="0.012 0.005 0.012",
            material="steel",
            contype="0",
            conaffinity="0",
            mass="0",
        )

    ET.SubElement(
        contact_el,
        "exclude",
        body1=f"{side}_finger_a",
        body2=f"{side}_finger_b",
    )
    ET.SubElement(
        contact_el,
        "exclude",
        body1=f"{side}_wrist_yaw_link",
        body2=f"{side}_finger_a",
    )
    ET.SubElement(
        contact_el,
        "exclude",
        body1=f"{side}_wrist_yaw_link",
        body2=f"{side}_finger_b",
    )

    fixed = ET.SubElement(tendon_el, "fixed", name=f"{side}_split")
    ET.SubElement(fixed, "joint", joint=f"{side}_finger_joint1", coef="0.5")
    ET.SubElement(fixed, "joint", joint=f"{side}_finger_joint2", coef="0.5")
    ET.SubElement(
        eq_el,
        "joint",
        joint1=f"{side}_finger_joint1",
        joint2=f"{side}_finger_joint2",
        solimp="0.95 0.99 0.001",
        solref="0.005 1",
    )
    ET.SubElement(
        act_el,
        "general",
        name=f"{side}_gripper",
        tendon=f"{side}_split",
        forcerange=f"-{GRIP_FORCE_N} {GRIP_FORCE_N}",
        ctrlrange=f"0 {GRIP_OPEN_M}",
        gainprm=f"{GRIP_KP} 0 0",
        biasprm=f"0 -{GRIP_KP} -60",
        biastype="affine",
    )


def robot_xml(root):
    """Parse Menagerie g1.xml in memory: fixed standing base, gravcomp, dual grippers."""
    tree = ET.parse(root / "g1.xml").getroot()
    tree.find("compiler").set("meshdir", str((root / "assets").resolve()))
    for tag in ("keyframe", "sensor"):
        el = tree.find(tag)
        if el is not None:
            tree.remove(el)

    pelvis = tree.find(".//body[@name='pelvis']")
    free = pelvis.find("freejoint")
    if free is not None:
        pelvis.remove(free)
    pelvis.set("pos", numbers(PELVIS_POS))

    # Compensate gravity on every robot link so the standing base and both arms
    # hold zero steady-state sag while grasped payloads remain real weight.
    for body in tree.iter("body"):
        body.set("gravcomp", "1")

    # Strip the static rubber hands (visual-only) and mount real parallel grippers.
    contact = tree.find("contact")
    if contact is None:
        contact = ET.SubElement(tree, "contact")
    tendon = tree.find("tendon")
    if tendon is None:
        tendon = ET.SubElement(tree, "tendon")
    equality = tree.find("equality")
    if equality is None:
        equality = ET.SubElement(tree, "equality")
    actuator = tree.find("actuator")

    # Keep lower-body & waist stiffly locked in standing pose; unclamped arm
    # servos so the driver's torque reflex enforces datasheet limits without
    # implicit-integrator creep.
    arm_joints = set(LEFT_ARM_JOINTS) | set(RIGHT_ARM_JOINTS)
    for pos_act in actuator.findall("position"):
        jname = pos_act.get("joint")
        if jname in arm_joints:
            pos_act.set("kp", "500")
            pos_act.set("dampratio", "1")
            pos_act.set("forcelimited", "false")
        else:
            pos_act.set("kp", "5000")
            pos_act.set("dampratio", "1")
            pos_act.set("forcelimited", "false")

    # Name all arm/body collision geoms uniquely and remove static rubber hands.
    for body in tree.iter("body"):
        bname = body.get("name", "")
        col_idx = 0
        for geom in list(body.findall("geom")):
            if geom.get("mesh") in ("left_rubber_hand", "right_rubber_hand"):
                body.remove(geom)
                continue
            if geom.get("class") == "collision" and bname and not geom.get("name"):
                geom.set("name", f"{bname}_col" if col_idx == 0 else f"{bname}_col_{col_idx}")
                col_idx += 1

    for side in ("left", "right"):
        wrist = tree.find(f".//body[@name='{side}_wrist_yaw_link']")
        _add_gripper(wrist, side, tendon, equality, actuator, contact)

    # Exclude adjacent/resting self-contacts that are mechanically joined
    # (including the concentric 3-DOF shoulder socket links inside torso_link's convex hull).
    for b1, b2 in (
        ("world", "pelvis"),
        ("world", "left_ankle_roll_link"),
        ("world", "right_ankle_roll_link"),
        ("torso_link", "left_shoulder_pitch_link"),
        ("torso_link", "left_shoulder_roll_link"),
        ("torso_link", "left_shoulder_yaw_link"),
        ("torso_link", "right_shoulder_pitch_link"),
        ("torso_link", "right_shoulder_roll_link"),
        ("torso_link", "right_shoulder_yaw_link"),
        ("left_shoulder_pitch_link", "left_shoulder_roll_link"),
        ("left_shoulder_roll_link", "left_shoulder_yaw_link"),
        ("right_shoulder_pitch_link", "right_shoulder_roll_link"),
        ("right_shoulder_roll_link", "right_shoulder_yaw_link"),
    ):
        ET.SubElement(contact, "exclude", body1=b1, body2=b2)

    for mat in tree.iter("material"):
        if mat.get("name") == "black":
            mat.set("rgba", ".13 .14 .16 1")
            mat.set("shininess", ".55")
        elif mat.get("name") == "metal":
            mat.set("rgba", ".74 .76 .80 1")
            mat.set("specular", ".55")
            mat.set("shininess", ".65")
            mat.set("reflectance", ".08")

    return tree


def _add_drawer_kitchen_fixture(world, contact):
    """Add a countertop cabinet with a real hinged swing-out drawer and grab handle."""
    # Fixed cabinet shell on the right-rear quadrant: x in [0.25, 0.41], y in [-0.30, -0.08].
    # Open on the -x front side so the hinged drawer swings out toward the robot.
    shell = [
        ("cabinet_back", (0.404, -0.19, 0.068), (0.006, 0.11, 0.068)),
        ("cabinet_right", (0.33, -0.294, 0.068), (0.08, 0.006, 0.068)),
        ("cabinet_left", (0.33, -0.086, 0.068), (0.08, 0.006, 0.068)),
        ("cabinet_top", (0.33, -0.19, 0.134), (0.08, 0.11, 0.006)),
    ]
    for name, pos, size in shell:
        ET.SubElement(
            world,
            "geom",
            name=name,
            type="box",
            pos=numbers(pos),
            size=numbers(size),
            material="cabinet",
        )

    # Hinged drawer door + inner tray pivoting around vertical Z hinge at (0.252, -0.282, 0.0).
    # Positive hinge angle q > 0 swings the front door (extending in +y) toward -x (open!).
    drawer = ET.SubElement(
        world,
        "body",
        name="kitchen_drawer",
        pos="0.252 -0.282 0",
    )
    ET.SubElement(
        drawer,
        "joint",
        name="kitchen_drawer",
        type="hinge",
        axis="0 0 1",
        range="0 1.35",
        damping="1.2",
        frictionloss="0.12",
    )
    # Front panel extending +y from hinge (local y: 0.008..0.188 -> world y: -0.274..-0.094).
    ET.SubElement(
        drawer,
        "geom",
        name="drawer_door",
        type="box",
        pos="0 0.098 0.066",
        size="0.007 0.090 0.056",
        material="drawer_face",
        mass="0.22",
    )
    # Swing-out inner shelf tray attached behind the door.
    ET.SubElement(
        drawer,
        "geom",
        name="drawer_tray",
        type="box",
        pos="0.056 0.098 0.014",
        size="0.050 0.084 0.005",
        material="cabinet",
        mass="0.12",
    )
    # Stand-off brackets and vertical brass pull handle on the robot-facing (-x) side.
    # At q = 0, handle sits at world (0.214, -0.124, 0.066) with 24 mm clearance from the door.
    for dz in (-0.028, 0.028):
        ET.SubElement(
            drawer,
            "geom",
            type="box",
            pos=numbers((-0.020, 0.158, 0.066 + dz)),
            size="0.014 0.005 0.005",
            material="steel",
            contype="0",
            conaffinity="0",
            mass="0",
        )
    ET.SubElement(
        drawer,
        "geom",
        name="drawer_handle",
        type="box",
        pos="-0.038 0.158 0.066",
        size="0.008 0.008 0.036",
        material="handle_brass",
        mass="0.04",
        friction="1.6 .008 .0002",
    )
    # Keep the hinge door from jamming against the static cabinet shell at q = 0.
    ET.SubElement(contact, "exclude", body1="world", body2="kitchen_drawer")


def _add_scene_entities(world, asset, contact, scene):
    for obj in scene["objects"]:
        if "_parts" in obj:
            scenes.clutter.add_body(world, obj)
            continue
        body = ET.SubElement(world, "body", name=obj["id"], pos=numbers(obj["pos"]))
        ET.SubElement(body, "freejoint")
        half = [v / 2.0 for v in obj["size_m"]]
        if obj["shape"] == "cylinder":
            half = half[::2]
        elif obj["shape"] == "sphere":
            half = half[:1]
        ET.SubElement(
            body,
            "geom",
            name=obj["id"],
            type=obj["shape"],
            size=numbers(half),
            mass=str(obj["mass_kg"]),
            rgba=COLORS[obj["color"]],
            friction=f"{obj.get('friction', 1.2)} .005 .0001",
            **scenes.SPHERE_CONTACT if obj["shape"] == "sphere" else {},
        )

    for z in scene["zones"]:
        centre = [(a + b) / 2.0 for a, b in zip(z["lo"], z["hi"])]
        half = [(b - a) / 2.0 for a, b in zip(z["lo"], z["hi"])]
        if z["kind"] == "keep_out":
            ET.SubElement(
                world,
                "geom",
                name=z["id"],
                type="box",
                pos=numbers(centre),
                size=numbers(half),
                rgba="1 .34 .06 .18",
                contype="0",
                conaffinity="0",
            )
        ET.SubElement(
            world,
            "geom",
            type="box",
            pos=numbers((centre[0], centre[1], 0.0006)),
            size=numbers((half[0], half[1], 0.0006)),
            rgba=MARKERS[z["color"]],
            contype="0",
            conaffinity="0",
        )

    for fix in scene["fixtures"]:
        if fix["kind"] == "hinge_drawer":
            _add_drawer_kitchen_fixture(world, contact)
    if "universal" in scene:
        # A built-in universal_scenes task brings its own private mechanism bodies.
        world.extend(ET.fromstring(scene["universal"]["mjcf"]))


def mjcf(scene, root=None):
    """Build complete MJCF XML string for one of the G1 tabletop scenes."""
    root = assets.default_dir() if root is None else root
    world_root = ET.fromstring(WORLD)
    worldbody = world_root.find("worldbody")
    for name, cam in CAMERAS.items():
        ET.SubElement(
            worldbody,
            "camera",
            name=name,
            pos=numbers(cam["eye"]),
            xyaxes=franka_scene.lookat(cam["eye"], cam["target"]),
            fovy=str(cam["fovy"]),
        )
    franka_scene.merge(world_root, robot_xml(root))
    _add_scene_entities(
        world_root.find("worldbody"),
        world_root.find("asset"),
        world_root.find("contact"),
        scene,
    )
    scenes.perturb.add_welds(world_root, scene)
    franka_scene.dress_objects(world_root, {o["id"] for o in scene["objects"]})
    return ET.tostring(world_root, encoding="unicode")


def load(mj, scene, root=None):
    root = assets.default_dir() if root is None else root
    missing = assets.missing(root)
    if missing:
        raise FileNotFoundError(
            f"{len(missing)} Menagerie G1 files missing or modified in {root}; "
            "run tools/drivers/fetch_g1_assets.py"
        )
    return mj.MjModel.from_xml_string(mjcf(scene, root), {"wood.png": franka_scene.wood_png()})
