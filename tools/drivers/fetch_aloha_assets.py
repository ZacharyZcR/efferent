#!/usr/bin/env python3
"""Fetch the ALOHA 2 bimanual workcell from MuJoCo Menagerie into a local cache.

The files come from google-deepmind/mujoco_menagerie at a pinned commit under the
BSD 3-Clause License of Trossen Robotics (kept next to them as LICENSE): the two
ViperX 300 6DOF arms with ALOHA 2 grippers (aloha.xml), their actuators, and the
aluminium frame and table (scene.xml). Every file is checked against its SHA-256
below; verified files are not downloaded again. urllib honours the usual
https_proxy / no_proxy environment variables. See docs/aloha-sim.md.
"""

import argparse
import hashlib
import os
import sys
import tempfile
import urllib.request
from pathlib import Path

REPO = "google-deepmind/mujoco_menagerie"
COMMIT = "c78175e250ba36b0c131b8886bdce64eb77bb22a"
SUBDIR = "aloha"
URL = f"https://raw.githubusercontent.com/{REPO}/{COMMIT}/{SUBDIR}/"
FILES = {
    "LICENSE": "21868447315ac2b10e592d08958c1035b19a32cf39e9165b23033f68390098cb",
    "aloha.xml": "e4810a8ada3aeb7c245d524327e803657e9c8c980386041a6fef2c2ed99fe5bf",
    "scene.xml": "acf6138195034149e2939308e20b16052eb506f749aa2d84368e6e555a0af412",
    "joint_position_actuators.xml": "ce843cf0cfecea5ec1f117eb4257d4249dc2296e92e5f2ffb40f2e0178109bc6",
    "assets/angled_extrusion.stl": "10e6e10a1a5c1efcf743884f7f0dad14c6cc3e15790695bfe5b7038c43f8a4c4",
    "assets/corner_bracket.stl": "75e40b0b807f51d238638cd44e787413d8590c1fcd28dff7beaa549c126f1fd0",
    "assets/d405_solid.stl": "8a9a84dd9c9a67687e5ad0b37a7ed334dbfea6b0f995fef28524cc8da5f21ed2",
    "assets/extrusion_1000.stl": "7a8b99ef84ffd7e91382af9aa733f815a7747c207f64e0499c5889a58d58c8de",
    "assets/extrusion_1220.stl": "5b5203c92dfe03b94ed5a679c6cec1f61e48d6d202b5fa03abb032d63313676e",
    "assets/extrusion_150.stl": "39029c2f95faef3dab1340e4beec221d6866e694e4df0b22795eed6f00b5f893",
    "assets/extrusion_2040_1000.stl": "acaff3be15f686064b6ec8b985758866b2bf51aed0a9b793d8c8242dde43ee0a",
    "assets/extrusion_2040_880.stl": "3bb04a77ca20a14178aa59f8ef1ef50d26695e748639677b24f0be11efc016d8",
    "assets/extrusion_600.stl": "25c87bd6a975f1a561e547e8c490ffe4b59d8a962634548242b1f4a5c6607268",
    "assets/overhead_mount.stl": "54d031aae8599f7ae69adaa834bd5435928484e5815ce4acce964522a115c2db",
    "assets/small_meta_table_diffuse.png": "25b1b7e25fb1066686a15538d6f01caba168a888e5be29679533f789e3da745d",
    "assets/tablelegs.obj": "2514d9d8cd8974e29d95116d9f5b50c1beba5e746e3955f6ccb5ccb594ac6796",
    "assets/tabletop.obj": "3d88abdc152ebe3dabec44100fcbcbb179c132b1b903c97220225a8ba0232687",
    "assets/vx300s_1_base.stl": "d100cafe656671ca8fde98fb6a4cf2d1b746995c51c61c25ad9ea2715635d146",
    "assets/vx300s_2_shoulder.stl": "139745a74055cb0b23430bb5bc032bf68cf7bea5e4975c8f4c04107ae005f7f0",
    "assets/vx300s_3_upper_arm.stl": "900f236320dd3d500870c5fde763b2d47502d51e043a5c377875e70237108729",
    "assets/vx300s_4_upper_forearm.stl": "4104fc54bbfb8a9b533029f1e7e3ade3d54d638372b3195daa0c98f57e0295b5",
    "assets/vx300s_5_lower_forearm.stl": "66814e27fa728056416e25e02e89eb7d34c51d51c51e7c3df873829037ddc6b8",
    "assets/vx300s_6_wrist.stl": "90eb145c85627968c3776ae6de23ccff7e112c9dd713c46bc9acdfdaa859a048",
    "assets/vx300s_7_gripper_bar.stl": "b76420544e84102b1cd30745f3c6c2675f9bf08a656808101f32b6466a33f2ee",
    "assets/vx300s_7_gripper_prop.stl": "4536e8975278953841f25391dccef10907859e69c71b9f06f794fef6dfc5959c",
    "assets/vx300s_7_gripper_wrist_mount.stl": "50c54e0486d3e349785163dbce209313f7b4b3feadc252ab2e2c9e55a5d0e7ef",
    "assets/vx300s_8_custom_finger_left.stl": "5853af5b66dd9fc954b6705a883d8569c96536d86775d094f3670befaff67a93",
    "assets/vx300s_8_custom_finger_right.stl": "9a1bbd942b887f27e2680b4c99dd3b3d2f73578fa9a87cc0f4dd1da3cf88b2e2",
    "assets/wormseye_mount.stl": "0c939865a1adfc8a148817d6e12d8a04541a192ab9b6af37c94e3cae8330aa64",
}
SOURCE = f"""ALOHA 2 bimanual workcell (two ViperX 300 6DOF arms) from MuJoCo Menagerie
https://github.com/{REPO}/tree/{COMMIT}/{SUBDIR}
Copyright (c) 2023, Trossen Robotics (BSD 3-Clause License, see LICENSE).
Packaged in MuJoCo Menagerie by Google DeepMind, whose top-level LICENSE lists
the aloha/ directory under this same BSD 3-Clause text.
Fetched unmodified by efferent tools/drivers/fetch_aloha_assets.py.
"""


def default_dir():
    override = os.environ.get("EFFERENT_ALOHA_ASSETS")
    if override:
        return Path(override)
    return Path.home() / ".local/share/efferent-mujoco/menagerie" / SUBDIR


def digest(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def missing(root):
    """Files that are absent or do not match the pinned hash."""
    root = Path(root)
    return [n for n, h in FILES.items() if not (root / n).is_file() or digest(root / n) != h]


def download(root, name):
    target = root / name
    target.parent.mkdir(parents=True, exist_ok=True)
    with urllib.request.urlopen(URL + name, timeout=60) as resp:
        data = resp.read()
    if hashlib.sha256(data).hexdigest() != FILES[name]:
        raise ValueError(f"{name}: SHA-256 mismatch")
    fd, tmp = tempfile.mkstemp(dir=target.parent, prefix=".fetch-")
    with os.fdopen(fd, "wb") as f:
        f.write(data)
    os.replace(tmp, target)


def fetch(root):
    root = Path(root)
    todo = missing(root)
    for i, name in enumerate(todo, 1):
        print(f"[{i}/{len(todo)}] {name}", file=sys.stderr)
        download(root, name)
    (root / "SOURCE.txt").write_text(SOURCE, encoding="utf-8")
    return len(todo)


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--dest", type=Path, default=default_dir(), help="cache directory")
    args = parser.parse_args()
    try:
        fetched = fetch(args.dest)
    except (OSError, ValueError) as exc:
        sys.exit(f"fetch failed: {exc}")
    print(f"{len(FILES)} files verified in {args.dest} ({fetched} downloaded)")


if __name__ == "__main__":
    main()
