#!/usr/bin/env python3
"""Open-source CC0 3D item meshes, PBR textures, and indoor HDRI cache for Isaac Room Tidy.

All external assets are CC0-1.0 (Public Domain), unbranded, and fetched only on
explicit --warmup or CLI invocation. Runtime loading verifies SHA-256 digests
against local cache files and falls back cleanly to primitive geometry whenever
any asset is absent or corrupted.
"""

import argparse
from dataclasses import dataclass
import hashlib
import json
import os
from pathlib import Path
import random
import struct
import sys
import tempfile
import urllib.request

ALLOWED_LICENSES = frozenset({"CC0-1.0", "CC-BY-4.0", "MIT", "BSD-3-Clause", "Apache-2.0"})

_POLYHAVEN = "https://dl.polyhaven.org/file/ph-assets"
_KHRONOS_COMMIT = "6927e3f720516e33929f0361d564a2c075f4b3d2"
_KHRONOS = f"https://raw.githubusercontent.com/KhronosGroup/glTF-Sample-Assets/{_KHRONOS_COMMIT}"
_KENNEY_COMMIT = "3694c6879e487c108f55677be7dd2ca75b07cc3b"
_KENNEY = f"https://raw.githubusercontent.com/shorepine/kenney/{_KENNEY_COMMIT}"


@dataclass(frozen=True)
class AssetEntry:
    path: str
    url: str
    license: str
    sha256: str
    source: str


MANIFEST: tuple[AssetEntry, ...] = (
    # Indoor lighting HDRI (Poly Haven, CC0-1.0)
    AssetEntry(
        path="hdri/lythwood_room_1k.hdr",
        url=f"{_POLYHAVEN}/HDRIs/hdr/1k/lythwood_room_1k.hdr",
        license="CC0-1.0",
        sha256="c21b044a04e93a1828abcf3a8f03ad849cc5f15abfd8540d17f2a262578c5936",
        source="Poly Haven (lythwood_room)",
    ),
    # Wood floor PBR set (Poly Haven, CC0-1.0)
    AssetEntry(
        path="textures/wood_floor_diff_1k.jpg",
        url=f"{_POLYHAVEN}/Textures/jpg/1k/wood_floor/wood_floor_diff_1k.jpg",
        license="CC0-1.0",
        sha256="2a1c07687b6dbb214c4b9213739c6d92d425f1f0fc8ab3ac157f105d78240789",
        source="Poly Haven (wood_floor)",
    ),
    AssetEntry(
        path="textures/wood_floor_rough_1k.jpg",
        url=f"{_POLYHAVEN}/Textures/jpg/1k/wood_floor/wood_floor_rough_1k.jpg",
        license="CC0-1.0",
        sha256="061f1e1293251b2d28c76e3fac1ea9452b0e8648bb8f9b3728e09db386166e5c",
        source="Poly Haven (wood_floor)",
    ),
    AssetEntry(
        path="textures/wood_floor_nor_gl_1k.jpg",
        url=f"{_POLYHAVEN}/Textures/jpg/1k/wood_floor/wood_floor_nor_gl_1k.jpg",
        license="CC0-1.0",
        sha256="452247f0d0d1b7fc7f8324ff3b6ed60bcc6de1405f4284eeb8d9bce90d4939c2",
        source="Poly Haven (wood_floor)",
    ),
    # Furniture oak veneer PBR set (Poly Haven, CC0-1.0)
    AssetEntry(
        path="textures/oak_veneer_01_diff_1k.jpg",
        url=f"{_POLYHAVEN}/Textures/jpg/1k/oak_veneer_01/oak_veneer_01_diff_1k.jpg",
        license="CC0-1.0",
        sha256="c14681f72f59f17bff568cae7a837641443b607b899f0c279cd64a5638f877a7",
        source="Poly Haven (oak_veneer_01)",
    ),
    AssetEntry(
        path="textures/oak_veneer_01_rough_1k.jpg",
        url=f"{_POLYHAVEN}/Textures/jpg/1k/oak_veneer_01/oak_veneer_01_rough_1k.jpg",
        license="CC0-1.0",
        sha256="ca2af5649b628ef05f196793d68cdca874c12ceb6e9ae566976546d9dd5a2604",
        source="Poly Haven (oak_veneer_01)",
    ),
    AssetEntry(
        path="textures/oak_veneer_01_nor_gl_1k.jpg",
        url=f"{_POLYHAVEN}/Textures/jpg/1k/oak_veneer_01/oak_veneer_01_nor_gl_1k.jpg",
        license="CC0-1.0",
        sha256="1297acf7b4476d5ccd83cc8b27be96aa6110f7a9c3a40be0bd767bf81b17db01",
        source="Poly Haven (oak_veneer_01)",
    ),
    # Matte painted plaster wall PBR set (Poly Haven, CC0-1.0)
    AssetEntry(
        path="textures/beige_wall_001_diff_1k.jpg",
        url=f"{_POLYHAVEN}/Textures/jpg/1k/beige_wall_001/beige_wall_001_diff_1k.jpg",
        license="CC0-1.0",
        sha256="72104704d0b9bd3713c5f6238971252b63eccf6e61263059c674caa8f3d0fa6d",
        source="Poly Haven (beige_wall_001)",
    ),
    AssetEntry(
        path="textures/beige_wall_001_rough_1k.jpg",
        url=f"{_POLYHAVEN}/Textures/jpg/1k/beige_wall_001/beige_wall_001_rough_1k.jpg",
        license="CC0-1.0",
        sha256="fc8328f47f4d2d82d5311a75bcb5c8cd8979d171a0ee097ad9e44ca9c5a00d60",
        source="Poly Haven (beige_wall_001)",
    ),
    AssetEntry(
        path="textures/beige_wall_001_nor_gl_1k.jpg",
        url=f"{_POLYHAVEN}/Textures/jpg/1k/beige_wall_001/beige_wall_001_nor_gl_1k.jpg",
        license="CC0-1.0",
        sha256="cec747be50f91da0693986080b6f59ef868d53cb2ab7d577982165ece63ed75e",
        source="Poly Haven (beige_wall_001)",
    ),
    # 3D everyday item meshes (all CC0-1.0, unbranded)
    AssetEntry(
        path="models/binder_notebook_1k.gltf",
        url=f"{_POLYHAVEN}/Models/gltf/1k/binder_notebook/binder_notebook_1k.gltf",
        license="CC0-1.0",
        sha256="714596552fad383ae3ca76d42038b03a20b6864d6ef5bc6d12620ac21fef1b1e",
        source="Poly Haven (binder_notebook)",
    ),
    AssetEntry(
        path="models/binder_notebook.bin",
        url=f"{_POLYHAVEN}/Models/gltf/1k/binder_notebook/binder_notebook.bin",
        license="CC0-1.0",
        sha256="68e28e6fac708a6e172230c42debd990e48819566fa07f222415467b1034b9c0",
        source="Poly Haven (binder_notebook)",
    ),
    AssetEntry(
        path="models/book_encyclopedia_set_01_1k.gltf",
        url=f"{_POLYHAVEN}/Models/gltf/1k/book_encyclopedia_set_01/book_encyclopedia_set_01_1k.gltf",
        license="CC0-1.0",
        sha256="89eb80fffd619ebbe5043d632bd8cf25b2d68a3614aee2f356e850c69ae498ba",
        source="Poly Haven (book_encyclopedia_set_01)",
    ),
    AssetEntry(
        path="models/book_encyclopedia_set_01.bin",
        url=f"{_POLYHAVEN}/Models/gltf/1k/book_encyclopedia_set_01/book_encyclopedia_set_01.bin",
        license="CC0-1.0",
        sha256="bbc726698b6e40ab5537b73e082f7bb4db97b9e6f978f52cdaf763dddc85d9ba",
        source="Poly Haven (book_encyclopedia_set_01)",
    ),
    AssetEntry(
        path="models/office_notepads_1k.gltf",
        url=f"{_POLYHAVEN}/Models/gltf/1k/office_notepads/office_notepads_1k.gltf",
        license="CC0-1.0",
        sha256="dec1bd1f656e21bbda8957bcd19a715b1d1fbc5f9f153ada7ccdaf8407d97411",
        source="Poly Haven (office_notepads)",
    ),
    AssetEntry(
        path="models/office_notepads.bin",
        url=f"{_POLYHAVEN}/Models/gltf/1k/office_notepads/office_notepads.bin",
        license="CC0-1.0",
        sha256="4095356347a19a2e64ee2f5cee46d50d9bdf7c52f617573bca94cfe6e494842c",
        source="Poly Haven (office_notepads)",
    ),
    AssetEntry(
        path="models/tea_set_01_1k.gltf",
        url=f"{_POLYHAVEN}/Models/gltf/1k/tea_set_01/tea_set_01_1k.gltf",
        license="CC0-1.0",
        sha256="479b93c5e5f121994a5582b329132c70c2076b2990673f9169721541e5c389a2",
        source="Poly Haven (tea_set_01)",
    ),
    AssetEntry(
        path="models/tea_set_01.bin",
        url=f"{_POLYHAVEN}/Models/gltf/1k/tea_set_01/tea_set_01.bin",
        license="CC0-1.0",
        sha256="5ddd90f031a71832842f9030c2f7f0aa07b2c96f3d3cc4aa5cfaa5dbb14aa7b0",
        source="Poly Haven (tea_set_01)",
    ),
    AssetEntry(
        path="models/WaterBottle.gltf",
        url=f"{_KHRONOS}/Models/WaterBottle/glTF/WaterBottle.gltf",
        license="CC0-1.0",
        sha256="0596f4e61dc781439d254fdfb5e3462daf1762c18715e3e3ac13001aa8f3f547",
        source="Khronos glTF-Sample-Assets (WaterBottle)",
    ),
    AssetEntry(
        path="models/WaterBottle.bin",
        url=f"{_KHRONOS}/Models/WaterBottle/glTF/WaterBottle.bin",
        license="CC0-1.0",
        sha256="e4921f2d0c0a03cf65286bd195f3688d4f99d7b6a58f25935e70d516d744156e",
        source="Khronos glTF-Sample-Assets (WaterBottle)",
    ),
    AssetEntry(
        path="models/soda-can.glb",
        url=f"{_KENNEY}/3d/food/soda-can.glb",
        license="CC0-1.0",
        sha256="4ae68cbd532e69353ae1392e95bb57afa7cb2acc98f3bb46dc5a017c765c89fe",
        source="Kenney Food Kit (soda-can)",
    ),
    AssetEntry(
        path="models/candy-bar-wrapper.glb",
        url=f"{_KENNEY}/3d/food/candy-bar-wrapper.glb",
        license="CC0-1.0",
        sha256="e3ab321ae95ee32f51f2997283fab26cb4d20d85bed346762d8d7bcfdb7eda4b",
        source="Kenney Food Kit (candy-bar-wrapper)",
    ),
    AssetEntry(
        path="models/key.glb",
        url=f"{_KENNEY}/3d/platformer/key.glb",
        license="CC0-1.0",
        sha256="2e9309616c56536495d96fee85e75def26b63354139d19533773f23900984986",
        source="Kenney Platformer Kit (key)",
    ),
)

ASSETS_BY_PATH: dict[str, AssetEntry] = {entry.path: entry for entry in MANIFEST}

# Item shape -> (primary asset path, optional bin path, optional glTF node name,
#                axis permutation/sign matrix from glTF Y-up to item local Z-up,
#                material style tuple (roughness, metallic))
# Row i of the 3x3 matrix picks the glTF axis mapped to item local axis i (x, y, z).
ITEM_MESHES: dict[str, tuple[str, str | None, str | None, tuple[tuple[int, int, int], ...], tuple[float, float]]] = {
    "book": (
        "models/book_encyclopedia_set_01_1k.gltf",
        "models/book_encyclopedia_set_01.bin",
        "book_encyclopedia_set_01_book01",
        # Standing book (x=thickness, y=height, z=depth) -> flat book (x=length, y=width, z=thickness)
        ((0, 1, 0), (0, 0, 1), (1, 0, 0)),
        (0.76, 0.0),
    ),
    "open_notebook": (
        "models/binder_notebook_1k.gltf",
        "models/binder_notebook.bin",
        "binder_notebook",
        # Flat in glTF XZ plane (y=thickness) -> flat in Z-up XY plane
        ((1, 0, 0), (0, 0, -1), (0, 1, 0)),
        (0.84, 0.0),
    ),
    "paper": (
        "models/office_notepads_1k.gltf",
        "models/office_notepads.bin",
        "office_notepads_note_stack",
        ((1, 0, 0), (0, 0, -1), (0, 1, 0)),
        (0.92, 0.0),
    ),
    "mug": (
        "models/tea_set_01_1k.gltf",
        "models/tea_set_01.bin",
        "tea_set_01_cup_small_01",
        # Upright cup in glTF Y-up -> Z-up with handle along +X
        ((0, 0, 1), (-1, 0, 0), (0, 1, 0)),
        (0.20, 0.0),
    ),
    "bottle": (
        "models/WaterBottle.gltf",
        "models/WaterBottle.bin",
        None,
        ((1, 0, 0), (0, 0, -1), (0, 1, 0)),
        (0.28, 0.15),
    ),
    "can": (
        "models/soda-can.glb",
        None,
        None,
        ((1, 0, 0), (0, 0, -1), (0, 1, 0)),
        (0.26, 0.85),
    ),
    "wrapper": (
        "models/candy-bar-wrapper.glb",
        None,
        None,
        ((1, 0, 0), (0, 0, -1), (0, 1, 0)),
        (0.38, 0.25),
    ),
    "keys": (
        "models/key.glb",
        None,
        None,
        # Lay flat with key length along +X
        ((1, 0, 0), (0, 1, 0), (0, 0, 1)),
        (0.24, 0.90),
    ),
}

PBR_SETS: dict[str, tuple[str, str, str]] = {
    "wood_floor": (
        "textures/wood_floor_diff_1k.jpg",
        "textures/wood_floor_rough_1k.jpg",
        "textures/wood_floor_nor_gl_1k.jpg",
    ),
    "oak_veneer": (
        "textures/oak_veneer_01_diff_1k.jpg",
        "textures/oak_veneer_01_rough_1k.jpg",
        "textures/oak_veneer_01_nor_gl_1k.jpg",
    ),
    "matte_wall": (
        "textures/beige_wall_001_diff_1k.jpg",
        "textures/beige_wall_001_rough_1k.jpg",
        "textures/beige_wall_001_nor_gl_1k.jpg",
    ),
}

HDRI_PATH = "hdri/lythwood_room_1k.hdr"

_COMPONENT_DTYPES = {
    5120: "i1",
    5121: "u1",
    5122: "i2",
    5123: "u2",
    5125: "u4",
    5126: "f4",
}
_TYPE_COUNTS = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}


def default_dir() -> Path:
    override = os.environ.get("EFFERENT_ISAAC_ROOM_ASSETS")
    if override:
        return Path(override)
    return Path.home() / ".local/share/efferent-isaac/room-assets"


def digest(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def verify_file(root: Path | None, rel_path: str) -> Path | None:
    """Return absolute path if the cached file exists and matches its pinned SHA-256."""
    if root is None or rel_path not in ASSETS_BY_PATH:
        return None
    target = Path(root) / rel_path
    try:
        if not target.is_file():
            return None
        if digest(target) != ASSETS_BY_PATH[rel_path].sha256:
            return None
    except OSError:
        return None
    return target


def missing(root: Path) -> list[AssetEntry]:
    root = Path(root)
    return [entry for entry in MANIFEST if verify_file(root, entry.path) is None]


def visual_assets_mode(root: Path | None) -> str:
    """Summarize verified local cache state without performing any network I/O."""
    if root is None:
        return "primitive_fallback"
    verified = sum(1 for entry in MANIFEST if verify_file(root, entry.path) is not None)
    if verified == len(MANIFEST):
        return "pbr_mesh_cache"
    if verified > 0:
        return "partial_fallback"
    return "primitive_fallback"


def download(root: Path, entry: AssetEntry, timeout: float = 60.0) -> None:
    if entry.license not in ALLOWED_LICENSES:
        raise ValueError(f"{entry.path}: disallowed license {entry.license}")
    target = Path(root) / entry.path
    target.parent.mkdir(parents=True, exist_ok=True)
    req = urllib.request.Request(entry.url, headers={"User-Agent": "efferent-isaac-room/1.0"})
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        data = resp.read()
    got = hashlib.sha256(data).hexdigest()
    if got != entry.sha256:
        raise ValueError(f"{entry.path}: SHA-256 mismatch (got {got}, expected {entry.sha256})")
    fd, tmp = tempfile.mkstemp(dir=target.parent, prefix=".fetch-")
    try:
        with os.fdopen(fd, "wb") as f:
            f.write(data)
        os.replace(tmp, target)
    except Exception:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def warmup(root: Path | None = None, *, timeout: float = 60.0) -> int:
    """Fetch any missing or mismatched assets into the out-of-repo cache."""
    dest = default_dir() if root is None else Path(root)
    todo = missing(dest)
    for i, entry in enumerate(todo, 1):
        print(f"[room-assets {i}/{len(todo)}] {entry.path} ({entry.license})", file=sys.stderr)
        download(dest, entry, timeout=timeout)
    lines = ["Isaac Room Tidy open-source CC0-1.0 asset cache", ""]
    for entry in MANIFEST:
        lines.append(f"{entry.path} | {entry.license} | {entry.source} | {entry.url} | {entry.sha256}")
    dest.mkdir(parents=True, exist_ok=True)
    (dest / "MANIFEST.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
    return len(todo)


def _read_accessor(np, gltf: dict, buf: bytes, index: int):
    acc = gltf["accessors"][index]
    bv = gltf["bufferViews"][acc["bufferView"]]
    comp = _COMPONENT_DTYPES[acc["componentType"]]
    num = _TYPE_COUNTS[acc["type"]]
    count = acc["count"]
    offset = bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
    stride = bv.get("byteStride")
    item_bytes = np.dtype("<" + comp).itemsize * num
    if stride and stride != item_bytes:
        raw = memoryview(buf)[offset : offset + stride * count]
        arr = np.ndarray(
            shape=(count, num),
            dtype="<" + comp,
            buffer=raw,
            strides=(stride, np.dtype("<" + comp).itemsize),
        ).copy()
    else:
        arr = np.frombuffer(buf, dtype="<" + comp, count=count * num, offset=offset)
        arr = arr.reshape(count, num).copy() if num > 1 else arr.copy()
    return arr


def _parse_gltf_or_glb(path: Path, bin_path: Path | None):
    data = path.read_bytes()
    if data[:4] == b"glTF":
        _, version, _ = struct.unpack_from("<III", data, 0)
        if version != 2:
            raise ValueError(f"unsupported GLB version {version}")
        jlen, jtype = struct.unpack_from("<II", data, 12)
        if jtype != 0x4E4F534A:
            raise ValueError("missing JSON chunk in GLB")
        gltf = json.loads(data[20 : 20 + jlen].decode("utf-8"))
        off = 20 + jlen
        blen, btype = struct.unpack_from("<II", data, off)
        if btype != 0x004E4942:
            raise ValueError("missing BIN chunk in GLB")
        buf = data[off + 8 : off + 8 + blen]
        return gltf, buf
    gltf = json.loads(data.decode("utf-8"))
    if bin_path is None:
        raise ValueError("separate glTF requires bin_path")
    return gltf, bin_path.read_bytes()


def load_item_mesh(np, root: Path | None, shape: str, size_m: list[float] | tuple[float, ...]):
    """Load, verify, orient, center, and fit a cached 3D mesh to size_m.

    Returns (points_f32, faces_i32, normals_f32, style) or None on fallback.
    """
    if root is None or shape not in ITEM_MESHES:
        return None
    primary, bin_rel, node_name, rot_rows, style = ITEM_MESHES[shape]
    p_path = verify_file(root, primary)
    if p_path is None:
        return None
    b_path = None
    if bin_rel is not None:
        b_path = verify_file(root, bin_rel)
        if b_path is None:
            return None
    try:
        gltf, buf = _parse_gltf_or_glb(p_path, b_path)
        if node_name is not None:
            node = next((n for n in gltf.get("nodes", []) if n.get("name") == node_name), None)
            if node is None or "mesh" not in node:
                return None
            mesh_indices = [node["mesh"]]
        else:
            mesh_indices = list(range(len(gltf.get("meshes", []))))
        all_pts = []
        all_nrm = []
        all_faces = []
        base_vert = 0
        for mid in mesh_indices:
            for prim in gltf["meshes"][mid].get("primitives", []):
                mode = prim.get("mode", 4)
                if mode != 4:
                    continue
                attrs = prim.get("attributes", {})
                if "POSITION" not in attrs:
                    continue
                pts = _read_accessor(np, gltf, buf, attrs["POSITION"]).astype(np.float32)
                if "NORMAL" in attrs:
                    nrm = _read_accessor(np, gltf, buf, attrs["NORMAL"]).astype(np.float32)
                else:
                    nrm = None
                if "indices" in prim:
                    idx = _read_accessor(np, gltf, buf, prim["indices"]).astype(np.int32).reshape(-1, 3)
                else:
                    idx = np.arange(len(pts), dtype=np.int32).reshape(-1, 3)
                all_pts.append(pts)
                if nrm is not None:
                    all_nrm.append(nrm)
                all_faces.append(idx + base_vert)
                base_vert += len(pts)
        if not all_pts or not all_faces:
            return None
        pts = np.vstack(all_pts)
        faces = np.vstack(all_faces)
        rot = np.asarray(rot_rows, dtype=np.float32)
        pts = pts @ rot.T
        if len(all_nrm) == len(all_pts):
            nrm = np.vstack(all_nrm) @ rot.T
        else:
            nrm = None
        if np.linalg.det(rot) < 0:
            faces = faces[:, ::-1].copy()
        lo, hi = pts.min(axis=0), pts.max(axis=0)
        span = np.maximum(hi - lo, 1e-6)
        center = (lo + hi) * 0.5
        target = np.asarray(size_m, dtype=np.float32)
        scale = target / span
        pts = (pts - center) * scale
        if nrm is not None:
            # Transform normals by inverse-transpose of non-uniform scale.
            nrm = nrm / np.maximum(scale, 1e-6)
            norms = np.linalg.norm(nrm, axis=1, keepdims=True)
            nrm = (nrm / np.maximum(norms, 1e-8)).astype(np.float32)
        return pts.astype(np.float32), faces.astype(np.int32), nrm, style
    except (OSError, ValueError, KeyError, struct.error, json.JSONDecodeError):
        return None


def _pbr_texture_paths(root: Path | None, key: str) -> tuple[Path, Path, Path] | None:
    if root is None or key not in PBR_SETS:
        return None
    paths = [verify_file(root, rel) for rel in PBR_SETS[key]]
    if any(p is None for p in paths):
        return None
    return paths[0], paths[1], paths[2]


def bind_pbr_material(
    b,
    prim,
    name: str,
    *,
    root: Path | None = None,
    tex_key: str | None = None,
    color: tuple[float, float, float] = (0.75, 0.73, 0.70),
    roughness: float = 0.55,
    metallic: float = 0.0,
    uv_scale: tuple[float, float] = (1.0, 1.0),
    tint: tuple[float, float, float] = (1.0, 1.0, 1.0),
):
    """Bind a UsdPreviewSurface material backed by verified CC0 PBR textures or clean fallback."""
    S, T = b.Shade, b.Sdf.ValueTypeNames
    path = "/Looks/" + name
    mat = S.Material.Get(b.stage, path)
    if not mat:
        mat = S.Material.Define(b.stage, path)
        shader = S.Shader.Define(b.stage, path + "/Surface")
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("metallic", T.Float).Set(float(metallic))
        shader.CreateInput("roughness", T.Float).Set(float(roughness))
        shader.CreateInput("diffuseColor", T.Color3f).Set(
            tuple(float(max(0.0, min(1.0, c * t))) for c, t in zip(color, tint))
        )
        mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        tex_paths = _pbr_texture_paths(root, tex_key) if tex_key else None
        if tex_paths is not None:
            diff_p, rough_p, nor_p = tex_paths
            st = S.Shader.Define(b.stage, path + "/UV")
            st.CreateIdAttr("UsdPrimvarReader_float2")
            st.CreateInput("varname", T.Token).Set("st")
            xform = S.Shader.Define(b.stage, path + "/UVScale")
            xform.CreateIdAttr("UsdTransform2d")
            xform.CreateInput("in", T.Float2).ConnectToSource(st.ConnectableAPI(), "result")
            xform.CreateInput("scale", T.Float2).Set((float(uv_scale[0]), float(uv_scale[1])))

            def tex_node(tag, file_path, space, scale_vec=None, bias_vec=None):
                node = S.Shader.Define(b.stage, f"{path}/{tag}")
                node.CreateIdAttr("UsdUVTexture")
                node.CreateInput("file", T.Asset).Set(str(file_path))
                node.CreateInput("sourceColorSpace", T.Token).Set(space)
                node.CreateInput("wrapS", T.Token).Set("repeat")
                node.CreateInput("wrapT", T.Token).Set("repeat")
                node.CreateInput("st", T.Float2).ConnectToSource(xform.ConnectableAPI(), "result")
                if scale_vec is not None:
                    node.CreateInput("scale", T.Float4).Set(scale_vec)
                if bias_vec is not None:
                    node.CreateInput("bias", T.Float4).Set(bias_vec)
                return node

            diff_n = tex_node("diff", diff_p, "sRGB", (*tint, 1.0))
            shader.CreateInput("diffuseColor", T.Color3f).ConnectToSource(diff_n.ConnectableAPI(), "rgb")
            rough_n = tex_node("rough", rough_p, "raw", (roughness / 0.55, 1.0, 1.0, 1.0))
            shader.CreateInput("roughness", T.Float).ConnectToSource(rough_n.ConnectableAPI(), "r")
            nor_n = tex_node("nor", nor_p, "raw", (2.0, 2.0, 2.0, 1.0), (-1.0, -1.0, -1.0, 0.0))
            shader.CreateInput("normal", T.Normal3f).ConnectToSource(nor_n.ConnectableAPI(), "rgb")
    S.MaterialBindingAPI.Apply(prim).Bind(mat)
    return mat


def textured_box_shell(b, prim, mat_name: str, *, root: Path | None, tex_key: str | None,
                       color, roughness, metallic=0.0, uv_scale=(1.0, 1.0), tint=(1.0, 1.0, 1.0)):
    """Attach a UV-mapped render shell to a box prim while keeping its PhysX collider untouched."""
    if __package__:
        from . import isaac_assets as base_assets
    else:
        import isaac_assets as base_assets

    b.G.Imageable(prim).CreatePurposeAttr("guide")
    points = [(x, y, z) for z in (-0.5, 0.5) for y in (-0.5, 0.5) for x in (-0.5, 0.5)]
    obj = base_assets.mesh(
        b,
        str(prim.GetPath()) + "/finish",
        points,
        base_assets.BOX_FACES,
        uv=[(0, 0), (1, 0), (1, 1), (0, 1)] * 6,
    )
    obj.CreatePurposeAttr("render")
    bind_pbr_material(
        b,
        obj.GetPrim(),
        mat_name,
        root=root,
        tex_key=tex_key,
        color=color,
        roughness=roughness,
        metallic=metallic,
        uv_scale=uv_scale,
        tint=tint,
    )
    return obj


def apply_room_lighting(b, root: Path | None, visual_dr: bool, seed: int):
    """Author soft indoor HDRI/dome lighting and warm ceiling fill lights."""
    from pxr import UsdLux

    rng = random.Random(seed % 2**64) if visual_dr else None
    dome_intensity = rng.uniform(1100.0, 1650.0) if rng else 1350.0
    ceil_intensity = rng.uniform(2200.0, 3400.0) if rng else 2800.0
    ceil_temp = rng.uniform(3700.0, 4600.0) if rng else 4200.0
    win_intensity = rng.uniform(1400.0, 2200.0) if rng else 1800.0
    win_temp = rng.uniform(5200.0, 6500.0) if rng else 5800.0
    tint = tuple(rng.uniform(0.86, 1.12) for _ in range(3)) if rng else (1.0, 1.0, 1.0)
    wood_roughness = rng.uniform(0.38, 0.62) if rng else 0.48

    sky = UsdLux.DomeLight.Define(b.stage, "/Sky")
    hdri = verify_file(root, HDRI_PATH)
    if hdri is not None:
        sky.CreateTextureFileAttr(str(hdri))
        sky.CreateTextureFormatAttr(UsdLux.Tokens.latlong)
        sky.CreateIntensityAttr(dome_intensity)
    else:
        sky.CreateIntensityAttr(240.0 * (dome_intensity / 1350.0))
        sky.CreateEnableColorTemperatureAttr(True)
        sky.CreateColorTemperatureAttr(4800.0)

    # Soft overhead ceiling panel light
    ceil = UsdLux.RectLight.Define(b.stage, "/RoomLights/CeilingPanel")
    ceil.CreateWidthAttr(1.6)
    ceil.CreateHeightAttr(1.6)
    ceil.CreateIntensityAttr(ceil_intensity)
    ceil.CreateEnableColorTemperatureAttr(True)
    ceil.CreateColorTemperatureAttr(ceil_temp)
    ceil.AddTranslateOp().Set(b.F.Vec3d(0.0, 0.0, 2.35))

    # Gentle indirect window-side fill light angled toward the work area
    win = UsdLux.RectLight.Define(b.stage, "/RoomLights/WindowFill")
    win.CreateWidthAttr(1.4)
    win.CreateHeightAttr(1.1)
    win.CreateIntensityAttr(win_intensity)
    win.CreateEnableColorTemperatureAttr(True)
    win.CreateColorTemperatureAttr(win_temp)
    win.AddTranslateOp().Set(b.F.Vec3d(-1.45, 1.15, 1.85))
    win.AddRotateXYZOp().Set((-38.0, -42.0, 0.0))

    return tint, wood_roughness


def build_apartment_trim(b, root: Path | None, tint: tuple[float, float, float]):
    """Add visual-only architectural trim (baseboards and upper wall molding)."""
    # Baseboards around all four perimeter walls (z in [0, 0.08], visual-only)
    trim_specs = [
        ("baseboard_xp", (1.992, 0.0, 0.04), (0.016, 3.98, 0.08)),
        ("baseboard_xm", (-1.992, 0.0, 0.04), (0.016, 3.98, 0.08)),
        ("baseboard_yp", (0.0, 1.992, 0.04), (3.98, 0.016, 0.08)),
        ("baseboard_ym", (0.0, -1.992, 0.04), (3.98, 0.016, 0.08)),
        ("crown_xp", (1.990, 0.0, 1.585), (0.020, 3.98, 0.03)),
        ("crown_xm", (-1.990, 0.0, 1.585), (0.020, 3.98, 0.03)),
        ("crown_yp", (0.0, 1.990, 1.585), (3.98, 0.020, 0.03)),
        ("crown_ym", (0.0, -1.990, 1.585), (3.98, 0.020, 0.03)),
    ]
    for tag, pos, size in trim_specs:
        prim = b.shape("/RoomTrim/" + tag, pos, size, "white", collision=False)
        bind_pbr_material(
            b,
            prim,
            "trim_white",
            color=(0.91, 0.89, 0.85),
            roughness=0.42,
            metallic=0.0,
            tint=tint,
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--dest", type=Path, default=default_dir(), help="out-of-repo cache directory")
    parser.add_argument("--check", action="store_true", help="verify cache without downloading")
    args = parser.parse_args()
    if args.check:
        miss = missing(args.dest)
        mode = visual_assets_mode(args.dest)
        print(f"visual_assets={mode} ({len(MANIFEST) - len(miss)}/{len(MANIFEST)} verified in {args.dest})")
        sys.exit(0 if not miss else 1)
    try:
        fetched = warmup(args.dest)
    except (OSError, ValueError) as exc:
        sys.exit(f"warmup failed: {exc}")
    print(f"{len(MANIFEST)} files verified in {args.dest} ({fetched} downloaded)")


if __name__ == "__main__":
    main()
