"""Runtime USD geometry and visuals. All coordinates are in metres unless parented to a scaled shape."""

import hashlib
import math
from pathlib import Path
import random
import re
import struct
import sys
import xml.etree.ElementTree as ET

if __package__:
    from . import fetch_franka_assets as cache
else:
    import fetch_franka_assets as cache


def _obj(data):
    import numpy as np

    def rows(prefix, dtype):
        lines = re.findall(b"^" + prefix + rb" (.*)$", data, re.M)
        return np.fromstring(b" ".join(lines), dtype=dtype, sep=" ").reshape(-1, 3)

    data = re.sub(rb"//\d+", b"", data)
    return rows(b"v", np.float32), rows(b"f", np.int32) - 1, rows(b"vn", np.float32)


def _read(name):
    expected = cache.FILES[name]
    data = (cache.default_dir() / name).read_bytes()
    if hashlib.sha256(data).hexdigest() != expected:
        raise ValueError(name)
    return data


def _stl(data):
    """Pinned binary STL records contain a normal, three vertices and an attribute."""
    (count,) = struct.unpack_from("<I", data, 80)
    if not count or len(data) != 84 + 50 * count:
        raise ValueError("invalid triangle count")
    points = []
    for row in struct.iter_unpack("<12x9f2x", memoryview(data)[84:]):
        points.extend((row[:3], row[3:6], row[6:]))
    return points, [(i, i + 1, i + 2) for i in range(0, len(points), 3)]


def panda_parts():
    """Read only the pinned visual subset (triangles with matching v/vn indices)."""
    files = {}
    try:
        bodies = ET.fromstring(_read("panda.xml")).findall(".//body")
        parts = []
        for body in bodies:
            for geom in body.findall("geom[@class='visual']"):
                name = geom.get("mesh")
                if name not in files:
                    files[name] = _obj(_read(f"assets/{name}.obj"))
                parts.append((body.get("name"), name, geom.get("material"), files[name]))
        return parts
    except (OSError, ValueError, KeyError, ET.ParseError):
        print("Panda mesh cache missing or incomplete. Using primitive links.", file=sys.stderr)
        return []


def collision_parts():
    """Validate the whole set before authoring any colliders."""
    try:
        xml = ET.fromstring(_read("panda.xml"))
        files = {
            m.get("name", Path(m.get("file")).stem): m.get("file")
            for m in xml.findall("asset/mesh")
        }
        pads = {
            d.get("class"): d.find("geom")
            for d in xml.findall(".//default[@class='collision']/default")
        }
        parts = []
        for body in xml.findall(".//body"):
            link = body.get("name")
            for geom in body.findall("geom"):
                kind = geom.get("class")
                if kind == "collision":
                    name = geom.get("mesh")
                    file = files[name]
                    data = _read("assets/" + file)
                    geometry = _stl(data) if file.endswith(".stl") else _obj(data)[:2]
                    parts.append((link, name, geometry))
                elif kind in pads:
                    pad = pads[kind]
                    x, y, z = map(float, pad.get("pos").split())
                    dx, dy, dz = map(float, pad.get("size").split())
                    box = (y, x, FINGER_Z - z), (2 * dy, 2 * dx, 2 * dz)
                    parts.append((link, kind, box))
        return parts
    except (OSError, ValueError, KeyError, ET.ParseError, struct.error):
        return []


def mesh(b, path, points, faces, normals=None, uv=None):
    from pxr import Vt

    m = b.G.Mesh.Define(b.stage, path)
    m.CreateSubdivisionSchemeAttr("none")
    m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(b.np.asarray(points, dtype="f")))
    m.CreateFaceVertexCountsAttr([len(faces[0])] * len(faces))
    m.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(b.np.asarray(faces, dtype="i").ravel()))
    if normals is not None:
        m.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(normals))
        m.SetNormalsInterpolation("vertex")
    if uv is not None:
        b.G.PrimvarsAPI(m).CreatePrimvar(
            "st", b.Sdf.ValueTypeNames.TexCoord2fArray, "faceVarying"
        ).Set(uv)
    return m


PARENTS = {"link0": "base", "hand": "link6", "left_finger": "left", "right_finger": "right"}
PARENTS.update({f"link{i + 1}": f"link{i}" for i in range(7)})
# Both finger frames start at the TCP with local +X outward. XML uses +Y outward.
FINGER_Z = 0.2144 - 0.107 - 0.0584


def panda_mesh(b, body, name, geometry):
    part = mesh(b, f"/Panda/{PARENTS[body]}/{name}", *geometry)
    if body == "hand":
        part.AddTranslateOp().Set((0, 0, 0.107))
        part.AddRotateZOp().Set(-45)
    if body.endswith("_finger"):
        part.AddTranslateOp().Set((0, 0, FINGER_Z))
        part.AddOrientOp().Set(b.quat([[0, 1, 0], [1, 0, 0], [0, 0, -1]]))
    return part.GetPrim()


def panda(b, parts):
    if not parts:
        return
    for link in b.stage.GetPrimAtPath("/Panda").GetChildren():
        for prim in link.GetChildren():
            if prim.HasAPI(b.P.CollisionAPI):
                b.G.Imageable(prim).MakeInvisible()
    colors = {"black": "dark", "off_white": "white", "light_blue": "blue"}
    for body, name, color, geometry in parts:
        prim = panda_mesh(b, body, name, geometry)
        b.paint(prim, colors.get(color, color), 1.0)


def panda_collisions(b, parts):
    for body, name, geometry in parts:
        if name.startswith("fingertip_pad_"):
            path = f"/Panda/{PARENTS[body]}/{name}"
            b.shape(path, *geometry, "dark", friction=1.5)
            continue
        prim = panda_mesh(b, body, "collision_" + name, geometry)
        b.paint(prim, "dark", 1.5 if body.endswith("_finger") else 1.0)
        b.collider(prim)
        b.P.MeshCollisionAPI.Apply(prim).CreateApproximationAttr("convexHull")


LIGHTS = (
    ("Key", 1650, 38, -34, 5100),
    ("Fill", 580, 45, 52, 6800),
    ("Rim", 1300, -60, 15, 6400),
)


def appearance(randomize, seed):
    if not randomize:
        return (160, None), LIGHTS, None, (), 1.0, 0.47
    sample = random.Random(seed % 2**64).uniform
    dome = sample(90, 240), sample(4300, 7900)
    lights = [
        (name, power * sample(0.72, 1.28), x + sample(-14, 14), y + sample(-14, 14),
         temp + sample(-1100, 1100))
        for name, power, x, y, temp in LIGHTS
    ]
    floor = tuple(sample(38, 115) for _ in range(3)), sample(0.35, 0.88)
    props = [sample(-0.25, 0.7) for _ in range(4)]
    tint = tuple(sample(0.75, 1.22) for _ in range(3))
    return dome, lights, floor, props, tint, sample(0.3, 0.7)


def lighting(b, randomize, seed, *, tabletop=True):
    from pxr import UsdLux

    (power, temp), lights, floor, props, tint, roughness = appearance(randomize, seed)
    sky = UsdLux.DomeLight.Define(b.stage, "/Sky")
    sky.CreateIntensityAttr(power)
    if temp is not None:
        sky.CreateEnableColorTemperatureAttr(True)
        sky.CreateColorTemperatureAttr(temp)
    for name, power, x, y, temp in lights:
        light = UsdLux.DistantLight.Define(b.stage, "/" + name)
        light.CreateIntensityAttr(power * 0.46)
        light.CreateAngleAttr(8)
        light.CreateEnableColorTemperatureAttr(True)
        light.CreateColorTemperatureAttr(temp)
        light.AddRotateXYZOp().Set((x, y, 0))
    if not tabletop:
        return tint, roughness
    ground = b.shape("/floor", [0, 0, -0.73], [20, 20, 0.1], "dark", collision=False)
    if floor:
        box(b, ground, "floor", *floor)
    for i, x in enumerate((-0.27, 0.73)):
        for j, y in enumerate((-0.4, 0.4)):
            b.shape(f"/leg{i}{j}", [x, y, -0.36], [0.05, 0.05, 0.64], "dark", collision=False)
    for i, (x, color) in enumerate(zip(props, ("blue", "white", "orange", "dark"))):
        pos = [x, 0.34 + 0.025 * i, 0.01]
        b.shape(f"/prop{i}", pos, [0.08, 0.022, 0.02], color, collision=False)
    return tint, roughness


def texture(b, name, color, roughness):
    from PIL import Image

    np = b.np
    rng = np.random.default_rng(13)
    y, x = np.mgrid[:512, :512] / 512
    grain = rng.normal(size=x.shape)
    if name == "wood":
        v = y + 0.005 * np.sin(11 * x + 35 * y) + 0.002 * np.sin(24 * x + 7 * y)
        rings = np.sin(810 * v + 3 * np.sin(120 * v)) + 0.45 * np.sin(1380 * v)
        grain = 0.55 * grain + rings + 0.6 * np.sin(94 * v) - 4 * (y * 8 % 1 < 0.016)
        color = np.array([184, 137, 94]) * b.tint
    elif name.startswith("peel"):
        grain = 0.45 * grain + np.sin(94 * x + 3 * np.sin(y * 4)) + 6 * (grain > 2.35)
    else:
        grain += np.sin(63 * y + np.sin(26 * x)) * 0.35
    base = np.asarray(color) * (1 + 0.075 * grain[..., None])
    for suffix, pixels in [("rgb", base), ("rough", 255 * (roughness - 0.04 * grain))]:
        path = Path(b.textures.name) / f"{name}_{suffix}.png"
        Image.fromarray(np.clip(pixels, 0, 255).astype("uint8")).save(path)


def surface(b, prim, name, color, roughness):
    S, T = b.Shade, b.Sdf.ValueTypeNames
    path = "/Looks/" + name
    mat = S.Material.Get(b.stage, path)
    if not mat:
        mat = S.Material.Define(b.stage, path)
        shader = S.Shader.Define(b.stage, path + "/Surface")
        shader.CreateIdAttr("UsdPreviewSurface")
        mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        texture(b, name, color, roughness)
        st = S.Shader.Define(b.stage, path + "/UV")
        st.CreateIdAttr("UsdPrimvarReader_float2")
        st.CreateInput("varname", T.Token).Set("st")
        for suffix, target, dtype, channel, space in [
            ("rgb", "diffuseColor", T.Color3f, "rgb", "sRGB"),
            ("rough", "roughness", T.Float, "r", "raw"),
        ]:
            node = S.Shader.Define(b.stage, path + "/" + suffix)
            node.CreateIdAttr("UsdUVTexture")
            node.CreateInput("file", T.Asset).Set(
                str(Path(b.textures.name) / f"{name}_{suffix}.png")
            )
            node.CreateInput("sourceColorSpace", T.Token).Set(space)
            node.CreateInput("st", T.Float2).ConnectToSource(st.ConnectableAPI(), "result")
            shader.CreateInput(target, dtype).ConnectToSource(node.ConnectableAPI(), channel)
    S.MaterialBindingAPI.Apply(prim).Bind(mat)


def glass(b, prim):
    S, T = b.Shade, b.Sdf.ValueTypeNames
    mat = S.Material.Get(b.stage, "/Looks/Glass")
    if not mat:
        mat = S.Material.Define(b.stage, "/Looks/Glass")
        shader = S.Shader.Define(b.stage, "/Looks/Glass/Surface")
        shader.SetSourceAsset("OmniGlass.mdl", "mdl")
        shader.SetSourceAssetSubIdentifier("OmniGlass", "mdl")
        shader.CreateInput("glass_color", T.Color3f).Set((0.88, 0.98, 1.0))
        shader.CreateInput("glass_ior", T.Float).Set(1.5)
        shader.CreateInput("frosting_roughness", T.Float).Set(0.035)
        shader.CreateInput("depth", T.Float).Set(0.008)
        mat.CreateSurfaceOutput("mdl").ConnectToSource(shader.ConnectableAPI(), "out")
    S.MaterialBindingAPI.Apply(prim).Bind(mat)


def cup(b, key, size):
    r, h = size[0] / 2, size[2] / 2
    profile = [
        (0, -h),
        (r - 0.002, -h),
        (r, -h + 0.002),
        (r, h - 0.001),
        (r - 0.001, h),
        (r - 0.002, h - 0.001),
        (r - 0.002, -h + 0.005),
        (0, -h + 0.005),
    ]
    n = 64
    points = [
        (a * math.cos(i * math.tau / n), a * math.sin(i * math.tau / n), z)
        for a, z in profile
        for i in range(n)
    ]
    faces = [
        (j * n + i, j * n + (i + 1) % n, (j + 1) * n + (i + 1) % n, (j + 1) * n + i)
        for j in range(len(profile) - 1)
        for i in range(n)
    ]
    obj = mesh(b, "/cup_" + key, points, faces)
    glass(b, obj.GetPrim())
    return obj


BOX_FACES = [(4, 5, 7, 6), (2, 3, 1, 0), (0, 1, 5, 4), (3, 2, 6, 7), (1, 3, 7, 5), (2, 0, 4, 6)]


def box(b, prim, name, color, roughness):
    # Keep the original material for PhysX and apply texture coordinates to a visual shell.
    b.G.Imageable(prim).CreatePurposeAttr("guide")
    points = [(x, y, z) for z in (-0.5, 0.5) for y in (-0.5, 0.5) for x in (-0.5, 0.5)]

    obj = mesh(
        b,
        str(prim.GetPath()) + "/finish",
        points,
        BOX_FACES,
        uv=[(0, 0), (1, 0), (1, 1), (0, 1)] * 6,
    )
    obj.CreatePurposeAttr("render")
    surface(b, obj.GetPrim(), name, color, roughness)


def skin_normals(np, points, faces):
    # Area-weighted normals follow the changing tetrahedral surface.
    a, b, c = points[faces].transpose(1, 0, 2)
    normals = np.zeros_like(points, dtype="f")
    np.add.at(normals, faces, np.cross(b - a, c - a)[:, None, :])
    normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-12)
    return normals


def apple(b, o, points=None, faces=None):
    np = b.np
    key = o["id"]
    parent = b.G.Xform.Define(b.stage, "/fruit_" + key)
    if points is None:
        from scipy.spatial import ConvexHull

        t, p = np.mgrid[0 : math.tau : 41j, 0 : math.pi : 25j].reshape(2, -1)
        points = np.c_[np.sin(p) * np.cos(t), np.sin(p) * np.sin(t), np.cos(p)] * o["size_m"][0] / 2
        faces = ConvexHull(points).simplices.copy()
        a, c, d = points[faces].transpose(1, 0, 2)
        reverse = (np.cross(c - a, d - a) * a).sum(axis=1) < 0
        faces[reverse] = faces[reverse, ::-1]
        points[:, 2] *= 1 - 0.11 * np.cos(p) ** 14
    u = np.arctan2(points[:, 1], points[:, 0]) / math.tau + 0.5
    uv = np.c_[u, 0.5 + points[:, 2] / o["size_m"][2]]
    skin = mesh(
        b, str(parent.GetPath()) + "/skin", points, faces, skin_normals(np, points, faces),
        uv=uv[faces].reshape(-1, 2).tolist()
    )
    red = o["color"] == "red"
    surface(b, skin.GetPrim(), "peel_" + o["color"], (196, 33, 22) if red else (113, 161, 33), 0.3)
    stem = b.shape(
        str(parent.GetPath()) + "/stem",
        [0, 0, 0.036],
        [0.004, 0.004, 0.015],
        "wood",
        "cylinder",
        collision=False,
        rot=b.arm.R.from_euler("y", 0.2).as_matrix(),
    )
    return parent, skin, stem
