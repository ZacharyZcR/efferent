#!/usr/bin/env python3
"""Fetch the Flexiv Rizon 4 model from MuJoCo Menagerie into a local cache.

MuJoCo simulation only: these are description files for the CPU MuJoCo driver, never
used to talk to a physical robot. The files come from google-deepmind/mujoco_menagerie
at a pinned commit. Their README states an Apache-2.0 license; the LICENSE file kept
next to them holds the Apache License 2.0 text followed by a BSD license notice. Every
file is checked against its SHA-256 below; verified files are not downloaded again.
urllib honours the usual https_proxy / no_proxy environment variables. The OBJ files
name material libraries that MuJoCo does not read, so those are not fetched.
See docs/flexiv-sim.md.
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
SUBDIR = "flexiv_rizon4"
URL = f"https://raw.githubusercontent.com/{REPO}/{COMMIT}/{SUBDIR}/"
FILES = {
    "LICENSE": "5e15554a918bf661583d7df7a1014177be4fed561532aaaee852dca06c71821a",
    "README.md": "06f368eb3df4272766398dfbde98e30d3069fa1ec3c0e40e4f215d5a37b02c84",
    "flexiv_rizon4.xml": "5f04148a798ce823155fbf005cc633e95b5e5f9bdc91f5c2ca1cad56ffe6d13e",
    "assets/link0/link0.obj": "cb7968064f5477ce25401f5dd6d69e2ec70c1ecf54e88dfc21f0397f42f38fd5",
    "assets/link1/link1_0.obj": "6161eacd9d517b6d54aed979de6cc104c0751d43e4ffa81278b032f62186f66a",
    "assets/link1/link1_1.obj": "575c5cb39c8c8fa5263c61f16f2343ad014296095280e31475ed473cc512df02",
    "assets/link2/link2_0.obj": "289c9764904962e43a194553c8219c8271224d8203baa8940aadf25a041465f9",
    "assets/link2/link2_1.obj": "eea00b040b02ec014761c288403380d8a3ec43dd0054f7adaef6e0c8e6e1eaf8",
    "assets/link3/link3_0.obj": "1f4f9b6b752aa1968608bf39a0487cbb4abefdc443fae3b03ffd0673a59e1cc3",
    "assets/link3/link3_1.obj": "b7e68e21687db1c4e97f156da19e30984ed7ddae2bfacd0dc5339f66cd0627a3",
    "assets/link4/link4_0.obj": "8dca849d28a663ab5264d56cb6c43d0ca8b914861ff23be8b7a799e6d31b6c26",
    "assets/link4/link4_1.obj": "74a065eb55caa9afa87d3c6768d9ac845a0ce60c707a97d6aaf44987780c9f40",
    "assets/link5/link5_0.obj": "8beadd0185a3f96f744043b94ef18007aa4d5a1e673f1201dabe409c28386f3c",
    "assets/link5/link5_1.obj": "c6275b0615a348ef1a2e8d6114f1010d4529ddf2da9bfab4d6747ab2b5cd6eda",
    "assets/link6/link6_0.obj": "e253d08ce01ce4a850a215d24ae1777c5cd340a61f1193afe747307ae3dc9d43",
    "assets/link6/link6_1.obj": "665d54f75bd42206c421640d3ac2c6ecd5e4943bd9b215355fd74e1ab0a6e93f",
    "assets/link7/link7.obj": "36662d7e88efdd315e3fe75444b5eb962b12eb43c097efaf7b73986ed7cdccc5",
}
SOURCE = f"""Flexiv Rizon 4 model from MuJoCo Menagerie
https://github.com/{REPO}/tree/{COMMIT}/{SUBDIR}
The model README states: "This model is released under an Apache-2.0 License."
LICENSE holds the Apache License 2.0 text followed by a BSD license notice
(Willow Garage, Inc.); both are kept unmodified.
Fetched unmodified by efferent tools/drivers/fetch_flexiv_assets.py.
MuJoCo simulation only; never used with physical hardware.
"""


def default_dir():
    override = os.environ.get("EFFERENT_FLEXIV_ASSETS")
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
