"""CPU MuJoCo xArm 7 on the shared tabletop, with its native Menagerie hand."""

import xml.etree.ElementTree as ET

if __package__:
    from . import fetch_xarm7_assets as assets
    from . import franka_scene as bench
    from . import mujoco_scenes as scenes
else:
    import fetch_xarm7_assets as assets
    import franka_scene as bench
    import mujoco_scenes as scenes

PALM = "xarm_gripper_base_link"


def scene(name):
    if name == "default":
        return None
    if name != "keepout":
        raise ValueError("unknown scene")
    zone = dict(id="guard", kind="keep_out", color="orange",
                lo=[0.08, -0.21, 0.47], hi=[0.19, -0.15, 0.62])
    return scenes.scene(name, [scenes.block("part", 0.36, 0)], [zone])


def load(mj, scene, root=None):
    root = assets.default_dir() if root is None else root
    missing = assets.missing(root)
    if missing:
        raise FileNotFoundError(
            f"{len(missing)} missing or modified xArm files. Run tools/drivers/fetch_xarm7_assets.py"
        )
    arm = ET.parse(root / "xarm7.xml").getroot()
    arm.find("compiler").set("meshdir", str((root / "assets").resolve()))
    arm.remove(arm.find("keyframe"))
    arm.find("worldbody/body").set("pos", bench.numbers(bench.BASE_POS))
    for body in arm.iter("body"):
        body.set("gravcomp", "1")
    # Keep the native TCP origin, with z up for a top-down grasp.
    arm.find(".//site[@name='link_tcp']").attrib.update(name="tcp", quat="0 0 1 0")
    arm.find(f".//body[@name='{PALM}']/geom").set("name", "palm")
    ET.SubElement(arm.find(f".//body[@name='{PALM}']"), "camera", name="wrist",
                  pos=".11 0 .035", xyaxes="0 1 0 1 0 .55", fovy="66")
    # Avoid static servo error from dry friction and the gripper return springs.
    arm.find("default/default/joint").set("frictionloss", "0")
    # Limit the impact as the four-bar pads swing down and inward.
    for kind in ("driver", "follower", "spring_link"):
        arm.find(f".//default[@class='{kind}']/joint").set("armature", "0.0005")
    for kind in ("pad_box1", "pad_box2"):
        arm.find(f".//default[@class='{kind}']/geom").set("solref", ".010 1")
    arm.find(".//default[@class='spring_link']/joint").set("stiffness", "0")
    arm.find("actuator/general[@name='gripper']").attrib.update(
        ctrlrange="0 .85", gainprm="100", biasprm="0 -100 -3", forcerange="-1 1"
    )

    world = ET.fromstring(bench.WORLD)
    world.remove(world.find("contact"))
    cameras = dict(bench.CAMERAS, studio=dict(eye=(0.79, -1.22, 0.80),
                                              target=(0.16, 0, 0.31), fovy=36))
    for name, cam in cameras.items():
        ET.SubElement(world.find("worldbody"), "camera", name=name,
                      pos=bench.numbers(cam["eye"]), fovy=str(cam["fovy"]),
                      xyaxes=bench.lookat(cam["eye"], cam["target"]))
    bench.merge(world, arm)
    out = ET.fromstring(scenes.mjcf(ET.tostring(world, encoding="unicode"), scene))
    bench.dress_objects(out, {"part"} if scene else {"box"})
    return mj.MjModel.from_xml_string(ET.tostring(out, encoding="unicode"),
                                      {"wood.png": bench.wood_png()})
