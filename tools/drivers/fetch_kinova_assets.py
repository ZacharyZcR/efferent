#!/usr/bin/env python3
"""Fetch the Kinova Gen3 model from MuJoCo Menagerie into a local cache.

MuJoCo simulation only. Nothing here talks to a Kinova arm.

The files come from google-deepmind/mujoco_menagerie at a pinned commit. The
kinova_gen3 directory carries its own LICENSE (BSD-3-Clause, Copyright (c) 2018
Kinova inc.), fetched and kept next to the meshes. Every file is checked against
its SHA-256 below; verified files are not downloaded again. urllib honours the
usual https_proxy / no_proxy environment variables. See docs/kinova-sim.md.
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
SUBDIR = "kinova_gen3"
URL = f"https://raw.githubusercontent.com/{REPO}/{COMMIT}/{SUBDIR}/"
# gen3.xml and the eight meshes it references. bracelet_no_vision_link.stl is unused.
FILES = {
    "LICENSE": "50ee431dbfbfcc53d976d3a5a2918e2fff4236f7f3c492d405e98a3f72106736",
    "gen3.xml": "7eb65b8238a649ee3d39d5826f27a091d2e6a6cbb53e179a006b2201dae64438",
    "assets/base_link.stl": "3e38517e653d58f4160cfdcee34c9dea983d8b3ecb8f2c147444f58235335260",
    "assets/bracelet_with_vision_link.stl": "8bb05e420a88532b4eee3948a0047fb8e7f341c3e5cc971d54e97e2aaffcf878",
    "assets/forearm_link.stl": "a00d96d2c7ec37e9fe4c5fb6d3fa2b4386dfd48fea5ac25632f4cb83b3505105",
    "assets/half_arm_1_link.stl": "8df461a71780d8e2d09104a507584424279d85173adf14867e359f7e58b3bba7",
    "assets/half_arm_2_link.stl": "8a9f38de21648804b3ab7076ec73726031f2ade7c95eb2541d070553e025407b",
    "assets/shoulder_link.stl": "a98e232e5197f09e9cd520e7a450c21bcec74bc49e2a19ce7cf86c5dc25f2e18",
    "assets/spherical_wrist_1_link.stl": "0b97a5e3b2de535344f8e8d4176d77f0cdb3455b235f35430fa0413208856e66",
    "assets/spherical_wrist_2_link.stl": "12271fb7d0ee78fb5642424cf5078be20f0476061e74203db964b674031ce879",
}
SOURCE = f"""Kinova Gen3 model from MuJoCo Menagerie
https://github.com/{REPO}/tree/{COMMIT}/{SUBDIR}
Copyright (c) 2018, Kinova inc. Licensed under the BSD-3-Clause License (see LICENSE).
MJCF contributed to MuJoCo Menagerie by Jimmy Wu, derived from Kinova's ros_kortex URDF.
Fetched unmodified by efferent tools/drivers/fetch_kinova_assets.py.
"""


def default_dir():
    override = os.environ.get("EFFERENT_KINOVA_ASSETS")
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
