"""CPU MuJoCo ARX L5 (6-DOF) on the shared tabletop, with its native Menagerie hand."""

import xml.etree.ElementTree as ET

if __package__:
    from . import fetch_arx_l5_assets as assets
    from . import franka_scene as bench
    from . import mujoco_scenes as scenes
else:
    import fetch_arx_l5_assets as assets
    import franka_scene as bench
    import mujoco_scenes as scenes

BASE_POS = (-0.06, 0.0, 0.0)
TCP_OFFSET_M = 0.140  # Along link6 +x, centred on the 116.6-156.6 mm finger pads.
TCP_QUAT_WXYZ = "0.7071068 0 -0.7071068 0"  # +z up out of palm, joint6=0 centred.
ARM_JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")
ARM_KP = (200, 320, 320, 180, 40, 40)
ARM_KV = (12, 12, 12, 8, 3, 3)
GRIP_OPEN_M = 0.044


def scene(name):
    if name == "default":
        glass = dict(
            id="glass_cup", shape="cylinder", color="glass", pos=[0.16, -0.15, 0.035],
            size_m=[0.046, 0.046, 0.070], mass_kg=0.09, friction=0.9, fragile=True,
        )
        return scenes.scene(
            "sorting",
            [scenes.block("red_block", 0.24, -0.06), scenes.block("blue_block", 0.24, 0.04, color="blue"), glass],
            [scenes.target("sort_red", 0.15, 0.155, "yellow", 0.045),
             scenes.target("sort_blue", 0.30, 0.155, "blue", 0.045)],
        )
    if name != "keepout":
        raise ValueError(f"unknown ARX L5 scene {name!r}; expected 'default' or 'keepout'")
    zone = dict(id="overhead_keepout", kind="keep_out", color="orange",
                lo=[0.16, 0.07, 0.25], hi=[0.26, 0.17, 0.37])
    return scenes.scene(
        "keepout",
        [scenes.block("target_block", 0.32, 0.12, color="orange"),
         scenes.block("side_block", 0.20, -0.15, color="green")],
        [zone, scenes.target("safe_drop", 0.20, -0.15, "green", 0.045)],
    )


def load(mj, spec=None, root=None):
    root = assets.default_dir() if root is None else root
    missing = assets.missing(root)
    if missing:
        raise FileNotFoundError(
            f"{len(missing)} missing or modified ARX L5 files in {root}; "
            "run tools/drivers/fetch_arx_l5_assets.py"
        )
    spec = scene("default") if spec is None else spec
    arm = ET.parse(root / "arx_l5.xml").getroot()
    arm.find("compiler").set("meshdir", str((root / "assets").resolve()))
    arm.remove(arm.find("keyframe"))
    bodies = {b.get("name"): b for b in arm.iter("body")}
    bodies["base_link"].set("pos", bench.numbers(BASE_POS))
    for name, body in bodies.items():
        if name != "base_link":
            body.set("gravcomp", "1")
    ET.SubElement(bodies["link6"], "site", name="tcp", pos=f"{TCP_OFFSET_M} 0 0",
                  quat=TCP_QUAT_WXYZ, size=".004", rgba="0 0 0 0")
    ET.SubElement(bodies["link6"], "camera", name="wrist",
                  pos=".04 0 .095", xyaxes="0 1 0 -.6 0 -1", fovy="66")
    for name in ("base_link", "link1", "link2", "link3", "link4", "link5"):
        for i, g in enumerate(g for g in bodies[name].findall("geom") if g.get("class") == "collision"):
            g.set("name", f"{name}_col" if i == 0 else f"{name}_col_{i}")
    for g in (g for g in bodies["link6"].findall("geom") if g.get("class") == "collision"):
        g.set("name", "wrist_cam_col" if g.get("mesh") == "camera" else "palm")
    for side, name in (("left", "link7"), ("right", "link8")):
        for i, g in enumerate(g for g in bodies[name].findall("geom") if g.get("class") == "collision"):
            g.set("name", side if i == 0 else f"{side}_{i}")
    arm.find("default/default[@class='arx_l5']/joint").set("frictionloss", "0.05")
    # Keep the passive finger centred under load on the driven slide.
    arm.find("equality/joint").attrib.update(solref=".005 1", solimp=".95 .99 .001")
    pos_default = arm.find("default/default[@class='arx_l5']/position")
    pos_default.set("forcelimited", "false")
    pos_default.attrib.pop("forcerange", None)
    for act in arm.iter("position"):
        name = act.get("name")
        if name in ARM_JOINTS:
            idx = ARM_JOINTS.index(name)
            act.attrib.update(kp=str(ARM_KP[idx]), kv=str(ARM_KV[idx]), forcelimited="false")
        elif name == "gripper":
            act.attrib.update(ctrlrange=f"0 {GRIP_OPEN_M}", forcerange="-30 30",
                              forcelimited="true", kp="1000", kv="40")
    mat = arm.find("asset/material[@name='black_mat']")
    mat.attrib.update(rgba=".13 .14 .16 1", specular=".42", shininess=".55")
    contact = arm.find("contact")
    ET.SubElement(contact, "exclude", body1="world", body2="base_link")
    ET.SubElement(contact, "exclude", body1="link7", body2="link8")

    world = ET.fromstring(bench.WORLD)
    world.remove(world.find("contact"))
    world.find("worldbody/geom[@type='cylinder']").set("pos", "-.06 0 .0006")
    cameras = {
        "desk": dict(eye=(0.72, -0.46, 0.46), target=(0.22, 0.0, 0.05), fovy=46),
        "studio": dict(eye=(0.86, -0.68, 0.56), target=(0.14, 0.0, 0.17), fovy=42),
        "overhead": dict(eye=(0.18, -0.01, 0.92), target=(0.18, 0.0, 0.0), fovy=46),
    }
    for name, cam in cameras.items():
        ET.SubElement(world.find("worldbody"), "camera", name=name, pos=bench.numbers(cam["eye"]),
                      xyaxes=bench.lookat(cam["eye"], cam["target"]), fovy=str(cam["fovy"]))
    bench.merge(world, arm)
    out = ET.fromstring(scenes.mjcf(ET.tostring(world, encoding="unicode"), spec))
    bench.dress_objects(out, {o["id"] for o in spec["objects"]})
    return mj.MjModel.from_xml_string(ET.tostring(out, encoding="unicode"),
                                      {"wood.png": bench.wood_png()})
