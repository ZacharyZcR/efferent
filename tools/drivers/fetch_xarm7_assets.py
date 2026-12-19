#!/usr/bin/env python3
"""Fetch the UFACTORY xArm 7 model from MuJoCo Menagerie into a local cache.

The files come from google-deepmind/mujoco_menagerie at a pinned commit under the
BSD-3-Clause license (kept next to them as LICENSE). Every file is checked against
its SHA-256 below; verified files are not downloaded again. urllib honours the
usual https_proxy / no_proxy environment variables. See docs/xarm7-sim.md.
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
SUBDIR = "ufactory_xarm7"
URL = f"https://raw.githubusercontent.com/{REPO}/{COMMIT}/{SUBDIR}/"
FILES = {
    "CHANGELOG.md": "1ffbf4c8599f2cf371a488ee878d4025f6500b999640de12546b631f37f8896e",
    "LICENSE": "4fe659325706d0fc41592c8743d085a0bdf778056249f2a108943d22be916fb2",
    "README.md": "42f9df53f08a54251e832a6454107fe9eec52581d250212856e345f06b53ca76",
    "assets/base_link.stl": "cdaa4cff22f7c9cff05c6a8ed32f94fd2b11a69d37dd97a159ccee2d8dd32f13",
    "assets/end_tool.stl": "e06112781cdd615b7df536569f50addb445a6f4b4acced6d53b0742018b6c768",
    "assets/left_finger.stl": "a44756eb72f9c214cb37e61dc209cd7073fdff3e4271a7423476ef6fd090d2d4",
    "assets/left_inner_knuckle.stl": "e8e48692ad26837bb3d6a97582c89784d09948fc09bfe4e5a59017859ff04dac",
    "assets/left_outer_knuckle.stl": "501665812b08d67e764390db781e839adc6896a9540301d60adf606f57648921",
    "assets/link1.stl": "34b541122df84d2ef5fcb91b715eb19659dc15ad8d44a191dde481f780265636",
    "assets/link2.stl": "61e641cd47c169ecef779683332e00e4914db729bf02dfb61bfbe69351827455",
    "assets/link3.stl": "9e2798e7946dd70046c95455d5ba96392d0b54a6069caba91dc4ca66e1379b42",
    "assets/link4.stl": "c757fee95f873191a0633c355c07a360032960771cabbd7593a6cdb0f1ffb089",
    "assets/link5.stl": "715ad5787c5dab57589937fd47289882707b5e1eb997e340d567785b02f4ec90",
    "assets/link6.stl": "85b320aa420497827223d16d492bba8de091173374e361396fc7a5dad7bdb0cb",
    "assets/link7.stl": "97115d848fbf802cb770cd9be639ae2af993103b9d9bbb0c50c943c738a36f18",
    "assets/link_base.stl": "cf52275a913a0977595f5d12373f06583513e26fe18b8cf2827c74da94a4f0be",
    "assets/right_finger.stl": "c5dee87c7f37baf554b8456ebfe0b3e8ed0b22b8938bd1add6505c2ad6d32c7d",
    "assets/right_inner_knuckle.stl": "b41dd2c2c550281bf78d7cc6fa117b14786700e5c453560a0cb5fd6dfa0ffb3e",
    "assets/right_outer_knuckle.stl": "75ca1107d0a42a0f03802a9a49cab48419b31851ee8935f8f1ca06be1c1c91e8",
    "hand.xml": "2b404c4470c7998003f573cfc90c4fb513ef1b4d34b2fddccecbd3ef4a0e91a2",
    "scene.xml": "cb444850dc498bdfc143c1b2cb7a9752b5df999c0138d35bf19db4136b8a6ce9",
    "xarm7.png": "636e9e7a4396b54580231399dd64bb35d817814599eb160cede5886c63516228",
    "xarm7.xml": "ac6b369e0b9c5abdaca55d2c6c048102f2e1133bf550b059a8622afa4b9da433",
    "xarm7_nohand.xml": "90bcc0e2fbbe5fa95dbbafb74e56bd0106ecc6f5767a4dc3e7c511016efc023c",
}
SOURCE = f"""UFACTORY xArm 7 model from MuJoCo Menagerie
https://github.com/{REPO}/tree/{COMMIT}/{SUBDIR}
Copyright (c) 2018, UFACTORY Inc. Licensed under the BSD-3-Clause license (see LICENSE).
Fetched unmodified by efferent tools/drivers/fetch_xarm7_assets.py.
"""


def default_dir():
    override = os.environ.get("EFFERENT_XARM7_ASSETS")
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
