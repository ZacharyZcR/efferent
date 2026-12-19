#!/usr/bin/env python3
"""Fetch the ARX L5 6-DOF arm model from MuJoCo Menagerie into a local cache.

The files come from google-deepmind/mujoco_menagerie at a pinned commit under the
BSD 3-Clause License (kept next to them as LICENSE). Every file is checked against
its SHA-256 below; verified files are not downloaded again. urllib honours the
usual https_proxy / no_proxy environment variables. See docs/arx_l5-sim.md.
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
SUBDIR = "arx_l5"
URL = f"https://raw.githubusercontent.com/{REPO}/{COMMIT}/{SUBDIR}/"
FILES = {
    "LICENSE": "11b6d7cd3c80b5eda4974f4fde6c08ec4c142bd9cb66f1b854974c25dab9cf22",
    "arx_l5.xml": "ca66d9d1f3b8730fde44e60d33cfe77c29f52aca505bd16b4bb6eb17e62148f9",
    "assets/base_link.obj": "04c95ecfcf001d3bcd43190cca1c5443e98f986a1e57c2ddee7bd28da9d67e09",
    "assets/camera.obj": "1add87c2a03f996ed5304f97ed24a56294d5d32720fda6783a02041c5c03c8f7",
    "assets/link1.obj": "01243ee80f060fe6858e559bcdc5bd2f9b015c018531779b7fb1cd8246a17bd0",
    "assets/link2.obj": "ade60370ac720c1489ecc1806faf265cc49fd5be4a6057e0b93b7da4c5c398ba",
    "assets/link3.obj": "43d475ae678a232921da37c893bdfbf2524383622f89808ec356595b134c5525",
    "assets/link4.obj": "d616632897d7d17fa499423e87f36b9401ec54f117a99685b131989f1b2ce670",
    "assets/link5.obj": "ebcc9e83c49d40900f1e5be332db697e47d4f3c9c45555817f6d74abf5b9dd2f",
    "assets/link6.obj": "57957e2a042277526ad29d84c608993431a1bdd9b19f71a24d2d161215f27587",
    "assets/link7.obj": "e74face53b21d37e21a1301707b13b866c58e8edc4212309a22a3350e48dcb56",
    "assets/link8.obj": "370731b0450addefe6c6d494dc2ac0246259c8a286d532ea5c225750ecd66740",
}
SOURCE = f"""ARX L5 6-DOF robot arm model from MuJoCo Menagerie
https://github.com/{REPO}/tree/{COMMIT}/{SUBDIR}
Copyright (c) 2023-2025, ARXrobotics (BSD 3-Clause License, see LICENSE);
derived from ARXroboticsX/ARX_Model (X5/X5A) and packaged in MuJoCo Menagerie
by Google DeepMind (Apache License 2.0).
Fetched unmodified by efferent tools/drivers/fetch_arx_l5_assets.py.
"""


def default_dir():
    override = os.environ.get("EFFERENT_ARX_L5_ASSETS")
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
