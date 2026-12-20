"""Runtime USD visuals. All coordinates are in metres unless parented to a scaled shape."""

import math
from pathlib import Path
import re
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


def panda_parts():
    """Read only the pinned visual subset (triangles with matching v/vn indices)."""
    root = cache.default_dir()
    files = {}

    def read(name):
        path = root / name
        if cache.digest(path) != cache.FILES[name]:
            raise ValueError(name)
        return path.read_bytes()

    try:
        bodies = ET.fromstring(read("panda.xml")).findall(".//body")
        parts = []
        for body in bodies:
            for geom in body.findall("geom[@class='visual']"):
                name = geom.get("mesh")
                if name not in files:
                    files[name] = _obj(read(f"assets/{name}.obj"))
                parts.append((body.get("name"), name, geom.get("material"), files[name]))
        return parts
    except (OSError, ValueError, KeyError, ET.ParseError):
        print("Panda mesh cache missing or incomplete. Using primitive links.", file=sys.stderr)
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


def panda(b):
    parts = panda_parts()
    if not parts:
        return
    for link in b.stage.GetPrimAtPath("/Panda").GetChildren():
        for prim in link.GetChildren():
            if prim.HasAPI(b.P.CollisionAPI):
                b.G.Imageable(prim).MakeInvisible()
    parents = {"link0": "base", "hand": "link6", "left_finger": "left", "right_finger": "right"}
    parents.update({f"link{i + 1}": f"link{i}" for i in range(7)})
    colors = {"black": "dark", "off_white": "white", "light_blue": "blue"}
    for body, name, color, geometry in parts:
        part = mesh(b, f"/Panda/{parents[body]}/{name}", *geometry)
        if body == "hand":
            part.AddTranslateOp().Set((0, 0, 0.107))
            part.AddRotateZOp().Set(-45)
        if body.endswith("_finger"):
            # The pad frames start at the TCP, +X outward. OBJ fingers extend along +Z.
            part.AddTranslateOp().Set((0, 0, 0.2144 - 0.107 - 0.0584))
            part.AddOrientOp().Set(b.quat([[0, 1, 0], [1, 0, 0], [0, 0, -1]]))
        b.paint(part.GetPrim(), colors.get(color, color), 1.0)


def lighting(b, randomize, seed):
    from pxr import UsdLux

    rng = b.np.random.default_rng(seed % 2**64)
    UsdLux.DomeLight.Define(b.stage, "/Sky").CreateIntensityAttr(160)
    for name, power, x, y, temp in (
        ("Key", 1650, 38, -34, 5100),
        ("Fill", 580, 45, 52, 6800),
        ("Rim", 1300, -60, 15, 6400),
    ):
        light = UsdLux.DistantLight.Define(b.stage, "/" + name)
        if randomize:
            x, y = rng.uniform(-14, 14, 2) + [x, y]
            temp += rng.uniform(-1100, 1100)
        light.CreateIntensityAttr(power * 0.46)
        light.CreateAngleAttr(8)
        light.CreateEnableColorTemperatureAttr(True)
        light.CreateColorTemperatureAttr(temp)
        light.AddRotateXYZOp().Set((x, y, 0))
    b.shape("/floor", [0, 0, -0.73], [20, 20, 0.1], "dark", collision=False)
    for i, x in enumerate((-0.27, 0.73)):
        for j, y in enumerate((-0.4, 0.4)):
            b.shape(f"/leg{i}{j}", [x, y, -0.36], [0.05, 0.05, 0.64], "dark", collision=False)
    if randomize:
        for i, color in enumerate(("blue", "white", "orange", "dark")):
            pos = [rng.uniform(-0.25, 0.7), 0.34 + 0.025 * i, 0.01]
            b.shape(f"/prop{i}", pos, [0.08, 0.022, 0.02], color, collision=False)
    return rng.uniform(0.75, 1.22, 3) if randomize else 1.0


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
