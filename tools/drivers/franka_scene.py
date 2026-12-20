"""MJCF for the Franka Emika Panda tabletop: the Menagerie arm on a lit lab bench.

The arm comes unmodified from the cache filled by fetch_franka_assets.py. This module
only edits the loaded XML in memory: absolute mesh paths, a TCP site, gravity
compensation (the Franka controller compensates gravity), a stiffer gripper servo
and named finger and palm collision geoms. Table coordinates match the gantry: the
table top is z = 0 and the reachable box is x 0.08..0.64, y -0.24..0.24.
"""

import io
import math
import xml.etree.ElementTree as ET

if __package__:
    from . import fetch_franka_assets as assets
    from . import mujoco_scenes as scenes
else:
    import fetch_franka_assets as assets
    import mujoco_scenes as scenes

BASE_POS = (-0.10, 0.0, 0.0)
# Flange to TCP along the hand axis. The pads span 94-111 mm, the palm ends at 66 mm, so the
# palm clears 41 mm above the TCP and the fingertips end 5 mm below it. The TCP frame has z up
# (out of the palm) and x along the fingers' closing axis, as on the gantry.
TCP_OFFSET_M = 0.1074
ARM_BODIES = ("link1", "link2", "link3", "link4", "link5", "link6", "link7", "hand")
FINGERS = ("left_finger", "right_finger")
# Gripper servo on the finger tendon: ctrl is the opening per finger in metres.
GRIP_KP = 1000
GRIP_FORCE_N = 40

WORLD = """
<mujoco>
  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast"
          cone="elliptic" impratio="50"/>
  <visual>
    <global offwidth="1280" offheight="720" azimuth="150" elevation="-22"/>
    <quality shadowsize="4096" offsamples="8"/>
    <headlight ambient=".16 .16 .17" diffuse=".18 .18 .18" specular="0 0 0"/>
    <map znear=".01" zfar="30" shadowclip="2.5" haze=".08"/>
    <rgba haze=".80 .83 .86 1"/>
  </visual>
  <default>
    <geom type="box" solref=".006 1" friction="1.2 .005 .0001"/>
  </default>
  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1=".86 .89 .93" rgb2=".58 .56 .53"
             width="512" height="3072"/>
    <texture name="wood" type="2d" file="wood.png"/>
    <texture name="floor" type="2d" builtin="checker" rgb1=".60 .59 .57" rgb2=".58 .57 .55"
             mark="edge" markrgb=".50 .49 .47" width="512" height="512"/>
    <material name="wood" texture="wood" texuniform="true" texrepeat="1 1"
              specular=".12" shininess=".22"/>
    <material name="floor" texture="floor" texuniform="true" texrepeat=".8 .8"
              specular=".1" shininess=".15" reflectance=".06"/>
    <material name="steel" rgba=".58 .60 .63 1" specular=".9" shininess=".85" reflectance=".18"/>
    <material name="graphite" rgba=".14 .15 .16 1" specular=".35" shininess=".5"/>
    <material name="rubber" rgba=".09 .09 .10 1" specular=".08" shininess=".1"/>
    <material name="glass" rgba=".74 .88 .98 .34" specular="1" shininess="1" reflectance=".3"/>
    <material name="glass_base" rgba=".72 .86 .95 .55" specular="1" shininess="1" reflectance=".2"/>
    <material name="glass_rim" rgba=".95 .98 1 .85" specular="1" shininess="1" emission=".15"/>
    <material name="slider" rgba=".97 .72 .06 1" specular=".7" shininess=".8" reflectance=".08"/>
    <material name="tick" rgba=".15 .15 .16 1" specular="0"/>
    <material name="redline" rgba=".88 .07 .06 1" specular=".2" emission=".25"/>
  </asset>
  <worldbody>
    <light name="key" pos="1.3 -1.1 1.9" dir="-.55 .45 -.7" diffuse=".78 .74 .68"
           specular=".35 .33 .30" castshadow="true" cutoff="55" exponent="2"/>
    <light name="fill" pos="-.4 1.4 1.3" dir=".3 -.7 -.55" diffuse=".26 .29 .34"
           specular=".05 .05 .06" castshadow="false"/>
    <light name="sky" directional="true" dir=".1 .2 -1" diffuse=".22 .22 .23" specular="0 0 0"
           castshadow="false"/>
    <light name="rim" pos="-1.1 -.3 1.6" dir=".75 .15 -.6" diffuse=".32 .32 .34"
           specular=".4 .4 .42" castshadow="false"/>
    <geom name="floor" type="plane" pos="0 0 -.76" size="5 5 .1" material="floor"/>
    <geom name="table" type="box" pos=".23 0 -.02" size=".55 .45 .02" material="wood"/>
    <geom name="apron" type="box" pos=".23 0 -.07" size=".53 .43 .03" material="graphite"
          contype="0" conaffinity="0"/>
    <geom type="box" pos="-.28 -.41 -.43" size=".025 .025 .33" material="steel" contype="0" conaffinity="0"/>
    <geom type="box" pos="-.28 .41 -.43" size=".025 .025 .33" material="steel" contype="0" conaffinity="0"/>
    <geom type="box" pos=".74 -.41 -.43" size=".025 .025 .33" material="steel" contype="0" conaffinity="0"/>
    <geom type="box" pos=".74 .41 -.43" size=".025 .025 .33" material="steel" contype="0" conaffinity="0"/>
    <geom type="cylinder" pos="-.10 0 .0006" size=".12 .0006" material="graphite"
          contype="0" conaffinity="0"/>
    <geom type="box" pos=".36 -.245 .0003" size=".285 .003 .0003" material="graphite" contype="0" conaffinity="0"/>
    <geom type="box" pos=".36 .245 .0003" size=".285 .003 .0003" material="graphite" contype="0" conaffinity="0"/>
    <geom type="box" pos=".075 0 .0003" size=".003 .248 .0003" material="graphite" contype="0" conaffinity="0"/>
    <geom type="box" pos=".645 0 .0003" size=".003 .248 .0003" material="graphite" contype="0" conaffinity="0"/>
    <body name="box" pos=".36 0 .03">
      <freejoint/>
      <geom name="box" type="box" size=".022 .022 .03" mass=".05" rgba=".93 .27 .06 1"/>
    </body>
  </worldbody>
  <contact>
    <exclude body1="world" body2="link0"/>
    <!-- Closed on air, the fingers stop at their joint limit (width 0), not on each other. -->
    <exclude body1="left_finger" body2="right_finger"/>
  </contact>
</mujoco>
"""


def lookat(eye, target, roll_up=(0, 0, 1)):
    """xyaxes for a fixed camera at eye looking at target."""
    f = [t - e for t, e in zip(target, eye)]
    n = math.hypot(*f)
    f = [v / n for v in f]
    x = [f[1] * roll_up[2] - f[2] * roll_up[1], f[2] * roll_up[0] - f[0] * roll_up[2],
         f[0] * roll_up[1] - f[1] * roll_up[0]]
    n = math.hypot(*x)
    x = [v / n for v in x]
    y = [x[1] * f[2] - x[2] * f[1], x[2] * f[0] - x[0] * f[2], x[0] * f[1] - x[1] * f[0]]
    return " ".join(f"{v:.4f}" for v in x + y)


CAMERAS = {
    # 3/4 showroom view of the whole arm, bench and props.
    "studio": dict(eye=(1.22, -0.95, 0.84), target=(0.20, 0.0, 0.27), fovy=42),
    # Working view for the model: the reachable box from the front right, arm behind it.
    "desk": dict(eye=(0.98, -0.62, 0.62), target=(0.34, 0.0, 0.02), fovy=48),
}


def wood_png(size=1024):
    """Procedural oiled-oak bench top (glued planks along x) as PNG bytes."""
    import numpy as np
    from PIL import Image

    rng = np.random.default_rng(7)
    y, x = np.mgrid[0:size, 0:size] / size
    planks = 7
    strip = np.floor(y * planks).astype(int)
    phase = rng.uniform(0, 50, planks + 1)[strip]
    v = y * planks - strip  # across one plank
    bend = 0.06 * np.sin(x * 5.0 + phase) + 0.025 * np.sin(x * 17 + 3 * phase)
    grain = np.sin((v + bend) * 55 + phase)
    lines = 0.5 + 0.5 * np.sign(grain) * np.abs(grain) ** 0.35
    pores = rng.normal(0, 1, (size, size // 8)).repeat(8, 1)
    tone = rng.uniform(-0.045, 0.045, planks + 1)[strip]
    shade = 0.80 + tone - 0.07 * lines + 0.018 * pores
    seam = np.clip(1 - np.abs(v - 0.5 * 0 - np.round(v)) / 0.004, 0, 1) * 0.18
    shade = np.clip(shade - seam, 0, 1)
    rgb = np.stack([shade * 0.86, shade * 0.70, shade * 0.52], -1)
    buf = io.BytesIO()
    Image.fromarray((rgb * 255).astype("uint8")).save(buf, format="PNG")
    return buf.getvalue()


def numbers(values):
    return " ".join(f"{v:.6g}" for v in values)


def arm_xml(root):
    """The Menagerie panda with absolute paths, a TCP site, gravity compensation and named pads."""
    tree = ET.parse(root / "panda.xml").getroot()
    tree.find("compiler").set("meshdir", str((root / "assets").resolve()))
    tree.remove(tree.find("keyframe"))
    bodies = {b.get("name"): b for b in tree.iter("body")}
    bodies["link0"].set("pos", numbers(BASE_POS))
    for name in (*ARM_BODIES, *FINGERS):
        bodies[name].set("gravcomp", "1")
    ET.SubElement(
        bodies["hand"], "site", name="tcp", pos=f"0 0 {TCP_OFFSET_M}",
        quat="0 0.7071068 0.7071068 0", size=".004", rgba="0 0 0 0",
    )
    ET.SubElement(bodies["hand"], "camera", name="wrist",
                  pos=".09 0 0", xyaxes="0 1 0 1 0 .55", fovy="66")
    for geom in bodies["hand"].findall("geom"):
        if geom.get("class") == "collision":
            geom.set("name", "palm")
    for side, name in (("left", "left_finger"), ("right", "right_finger")):
        collision = [g for g in bodies[name].findall("geom") if g.get("class") != "visual"]
        for i, geom in enumerate(collision):
            geom.set("name", side if i == 0 else f"{side}_{i}")
    # The driver enforces the joint torque limits as a reflex: an implicit integrator still damps
    # a clamped servo as if it were unclamped, which lets a saturated wrist creep.
    for servo in tree.iter("general"):
        if servo.get("joint"):
            servo.set("forcelimited", "false")
    grip = next(a for a in tree.iter("general") if a.get("name") == "actuator8")
    grip.attrib.update(
        ctrlrange="0 0.04", forcerange=f"-{GRIP_FORCE_N} {GRIP_FORCE_N}",
        gainprm=str(GRIP_KP), biasprm=f"0 -{GRIP_KP} -60",
    )
    for mat in tree.iter("material"):
        if mat.get("name") == "black":
            mat.set("rgba", ".11 .11 .12 1")
            mat.set("shininess", ".6")
        elif mat.get("name") in ("white", "off_white"):
            mat.set("specular", ".45")
            mat.set("shininess", ".55")
            mat.set("reflectance", ".04")
    return tree


def merge(world, arm):
    for section in ("compiler", "option", "visual", "default", "asset", "worldbody", "contact",
                    "tendon", "equality", "actuator"):
        dst = world.find(section)
        src = arm.find(section)
        if src is None:
            continue
        if dst is None:
            world.append(src)
        else:  # the arm comes first so its joints and actuators lead qpos and ctrl
            dst[:0] = list(src)


def chamfer_vertices(half, c):
    """Corners of a box with every corner cut by c: the convex hull is a chamfered box."""
    out = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            for sz in (-1, 1):
                hx, hy, hz = half
                out += [sx * (hx - c), sy * (hy - c), sz * hz]
                out += [sx * (hx - c), sy * hy, sz * (hz - c)]
                out += [sx * hx, sy * (hy - c), sz * (hz - c)]
    return out


def dress_objects(root, ids):
    """Hide the collision primitives of free objects behind visual-only, massless models."""
    asset = root.find("asset")
    world = root.find("worldbody")
    for body in world.findall("body"):
        if body.get("name") not in ids:
            continue
        geom = body.find(f"geom[@name='{body.get('name')}']")
        geom.set("group", "3")
        rgba = geom.get("rgba")
        visual = dict(contype="0", conaffinity="0", mass="0", group="1")
        half = [float(v) for v in geom.get("size").split()]
        if geom.get("type") == "sphere":
            ET.SubElement(body, "geom", type="sphere", size=geom.get("size"), rgba=rgba, **visual)
            continue
        if geom.get("type") == "cylinder":
            r, h = half
            ET.SubElement(body, "geom", type="cylinder", size=f"{r} {h}", material="glass", **visual)
            ET.SubElement(body, "geom", type="cylinder", size=f"{r * 0.97} 0.004",
                          pos=f"0 0 {-h + 0.004}", material="glass_base", **visual)
            ET.SubElement(body, "geom", type="cylinder", size=f"{r * 1.003} 0.0012",
                          pos=f"0 0 {h - 0.0012}", material="glass_rim", **visual)
            continue
        name = f"chamfer_{body.get('name')}"
        c = min(0.003, min(half) / 4)
        ET.SubElement(asset, "mesh", name=name, vertex=numbers(chamfer_vertices(half, c)))
        ET.SubElement(asset, "material", name=name, rgba=rgba, specular=".45", shininess=".55",
                      reflectance=".04")
        ET.SubElement(body, "geom", type="mesh", mesh=name, material=name, **visual)


def dress_slider(root):
    """Steel rails, tick marks every 20 mm of travel and a glossy carriage for c3_slider."""
    world = root.find("worldbody")
    flat = dict(contype="0", conaffinity="0")
    for y in (0.084, 0.156):
        ET.SubElement(world, "geom", type="box", pos=f".42 {y} .004", size=".24 .004 .004",
                      material="steel", **flat)
    for i in range(13):
        q = 0.02 * i
        ET.SubElement(world, "geom", type="box", pos=f"{0.24 + q:.3f} .173 .0006",
                      size=f".0008 {0.012 if i % 5 == 0 else 0.007} .0006", material="tick", **flat)
    ET.SubElement(world, "geom", type="box", pos=".44 .12 .0025", size=".0015 .05 .0025",
                  material="redline", **flat)
    # The gantry scene makes every joint a slide by default; this world keeps hinges for the arm.
    world.find("body[@name='slider']/joint[@name='slider']").set("type", "slide")
    slider = world.find("body[@name='slider']/geom[@name='slider']")
    slider.attrib.pop("rgba", None)
    slider.set("material", "slider")


def mjcf(scene, root=None):
    """Complete MJCF text for a tabletop scene (None is the default single box)."""
    root = assets.default_dir() if root is None else root
    world = ET.fromstring(WORLD)
    for name, cam in CAMERAS.items():
        ET.SubElement(world.find("worldbody"), "camera", name=name, pos=numbers(cam["eye"]),
                      xyaxes=lookat(cam["eye"], cam["target"]), fovy=str(cam["fovy"]))
    merge(world, arm_xml(root))
    xml = scenes.mjcf(ET.tostring(world, encoding="unicode"), scene)
    out = ET.fromstring(xml)
    ids = {o["id"] for o in scene["objects"]} if scene else {"box"}
    dress_objects(out, ids)
    if scene and scene["fixtures"] == [scenes.SLIDER]:
        dress_slider(out)
    return ET.tostring(out, encoding="unicode")


def load(mj, scene, root=None):
    root = assets.default_dir() if root is None else root
    missing = assets.missing(root)
    if missing:
        raise FileNotFoundError(
            f"{len(missing)} Menagerie files missing or modified in {root}; "
            "run tools/drivers/fetch_franka_assets.py"
        )
    return mj.MjModel.from_xml_string(mjcf(scene, root), {"wood.png": wood_png()})
