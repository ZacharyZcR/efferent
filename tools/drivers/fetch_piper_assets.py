#!/usr/bin/env python3
"""Fetch the AgileX PiPER model from MuJoCo Menagerie into a local cache.

The files come from google-deepmind/mujoco_menagerie at a pinned commit.
The agilex_piper model itself is licensed under the MIT License (Copyright (c)
2024 RosenYin, kept unmodified next to the assets as LICENSE) and packaged in
MuJoCo Menagerie under the Apache License 2.0. Every file is checked against
its SHA-256 below; verified files are not downloaded again. urllib honours the
usual https_proxy / no_proxy environment variables. See docs/piper-sim.md.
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
SUBDIR = "agilex_piper"
URL = f"https://raw.githubusercontent.com/{REPO}/{COMMIT}/{SUBDIR}/"
FILES = {
    "LICENSE": "e32d78fd3761052ab0b2bb42fef8a7a9ad3f298d315d305333c349d2aff1f134",
    "piper.xml": "acda99733d0fc09ec8f750cf14dd8e1548414d4e51ec670c8ed88def3b410a97",
    "assets/base_link.stl": "fd9c5c5816513cae313b6bee70f95474faadd136eb3ea19c68ffa451dfcd962a",
    "assets/link1.stl": "2288b210ac2a4a0a6150cbe024870e6d1eee21dea320d5d6d19d17eb3099b8ea",
    "assets/link2.stl": "02e1d9f50eafe7ed69f2352317871e24f758c6181c2c2b192d43999122bc48aa",
    "assets/link2_0.obj": "2f44a3bfb67e36f2fb148ef4021ec18a644365b0bb7f43b2f5fdcaef8c42970d",
    "assets/link2_1.obj": "5b65b00f6046695a4911f14cc95e5022fc68aa5a456932f2d91d1d80dabd05f4",
    "assets/link2_10.obj": "c4b0ac50cdf34d6774c9dd248ac79450d2077497c1696443a02e36d25f1b724c",
    "assets/link2_11.obj": "525a33293c587749f6cfa6f4e0341a0e791be887e7e72b5493feb53dca74e4d5",
    "assets/link2_12.obj": "f2736682eb7d11e96cbded267e617f0512c17d3b85fd047575c265d3780c4728",
    "assets/link2_13.obj": "d3ec5463a6a9c5ccef97475514d4a536739eba3701c5a8a1a196813e27ec2a46",
    "assets/link2_14.obj": "9faa61dbe96d976271574458ad9aa5883d6b663770a191fb62f8b8dd78d389d4",
    "assets/link2_15.obj": "a39acb181508ebb84b9269438f275fe57c26dcdeb4b64856fb4251975ce78cbd",
    "assets/link2_16.obj": "273b405e484c5ae97c442732590ea0e9dfa7af99cf5c2680515f091b6591f526",
    "assets/link2_17.obj": "c62f2c6de9f94def5f46c79c57e605464888804660599790ae0c3cf1b996ed92",
    "assets/link2_18.obj": "3ce81fde3f5605af76340686dd82e67372dfcd2fe15c08bb5a0dbe275b400b70",
    "assets/link2_19.obj": "39691e367fff1b6dd176c7e27cf8496e6166e41e3f26d98ba4f562834aa3aa57",
    "assets/link2_2.obj": "9b0c2ca0300bc1366a29bd0e71d8275c6f81f311349f783845cf6d1bec59de46",
    "assets/link2_20.obj": "f7123aa41c3b043788097b8660728eed3cbce327d0f54f23959d31e302b28557",
    "assets/link2_21.obj": "6ffff4a218cd218de6041cc3425189fa737c74ed3cbf17de79401f9673d1a524",
    "assets/link2_22.obj": "9b0be27413ffdba150f63c456aa7ccb5ed9cd2cc907adf8e09824263c6edf63b",
    "assets/link2_23.obj": "e0a34cd191bfedfc0a71c1bf478222c9d694dc305bf59efb37b357260cc90335",
    "assets/link2_24.obj": "2012cbea054ddefb6f7308e86be07e4a382a5f516673f4f95fb77250bc2dc1cc",
    "assets/link2_25.obj": "a44629754983f45de28d7a9ad827ea30d2e6ee9565a7741f86f505636808ddfb",
    "assets/link2_26.obj": "f2c2140893951632fc4f0f4c5428cdac234c131d0e3dbcddf4e90c3446663f11",
    "assets/link2_27.obj": "a8078b9214cf7c8980dc567bd6ab6367b98ff0f568e907867554458fa1b1ab93",
    "assets/link2_28.obj": "b72a71a458fc99d2429991fb3d0e86b717d93af2c489dafdcdff6629ac7ee0ac",
    "assets/link2_29.obj": "56c22bba80c0b62036148b9b0e7844a342d6dd485fc0570d98b84a7cdb63cbec",
    "assets/link2_3.obj": "b77b1bb82f0884edfce81287d63af47f9182975dfebd4f6698f52610e085481b",
    "assets/link2_30.obj": "525d7dfae5bcbb7d60c86ca52103a6def0b47fa0ae18dadda7f5e2282d1fd894",
    "assets/link2_31.obj": "db4ebec6fdcdd5f7a9cfe0986b3d7680bad4d71708f3dacb5c0ff7c9842d8632",
    "assets/link2_4.obj": "30e76263f4b8c94b7df6b62f846ac8cb46d32d11fbc1b84e4a417993e09b0e06",
    "assets/link2_5.obj": "43b61bb3fdc6ad91b973b860b11f59094bb400497e19de76725698dde2c87cff",
    "assets/link2_6.obj": "1d8c48045ea3da9d40bc5dad27d589f44ea705867f53e8546c13af88c32238d6",
    "assets/link2_7.obj": "7036e70d8e869de5d52f2a0cb6661430e9a0a3dfbcf9c08f3cf6344a8893fcbc",
    "assets/link2_8.obj": "5201670ce6c0f34de7770f4079b83d5fb2f815c60e6af69b545e055b74e99092",
    "assets/link2_9.obj": "af4a6540278f1694def7f09a355bd967e7840dc67ea02b5e75cf9a5cec348315",
    "assets/link2_gray.stl": "891335b5109fb65d3dddb4888dc0c318bca33b7fb6809ab31a6998dbf848a4a6",
    "assets/link3.stl": "3ed8aa63ae21403d85d0f818d4d6a098eff435b2eb7d2372306857c9c5538f50",
    "assets/link3_0.obj": "eb211f9bce1811834760b1387aab0e8c1ff11ebd3bb5aa89fa3fe2cc537e51c1",
    "assets/link3_1.obj": "2e880f0454de98559bae42e8b7d323e5226692e4af9f8a50ed4b7f8e6dc906e9",
    "assets/link3_10.obj": "d314f8101be5ba36289c4c7475a5c45504e09c9a9fd453d3167ec410833e3823",
    "assets/link3_11.obj": "4c8ab2f5fb630127d954cf6be38da416b8627204643f1d4abd4b055d270bd346",
    "assets/link3_12.obj": "bb3b1f3200ac8c6fb3807db2f032819e9cba9a942b48d0ee8dc5777c7507e4f5",
    "assets/link3_13.obj": "69b34c59953286bc059a88a38d7fb818881a419ee2b03d801a3f6407c23cc525",
    "assets/link3_14.obj": "9fc1bacbb5c7c4fc1006aca33bc6ca94717edc9e2415f94773d7d645c14b47e7",
    "assets/link3_15.obj": "c21278046e13ef3875e6703ed55b5b50837c78072d1b30218e61873f88896553",
    "assets/link3_16.obj": "a9d63ea9f2a334e2f68c657ad3493c294caedaab3bf1fe3efd89063c62a6d04b",
    "assets/link3_17.obj": "a540b4325a096b17575f853165ba9c57b3743255f88c2d1076c916de397e24bd",
    "assets/link3_18.obj": "3315ddfb4fb0cc496411284f01575205bb665810e47e2a03e3d96a570490ef57",
    "assets/link3_19.obj": "b945dc6e756c049bf6734dab4a485374ce6cefca00478f2e06520664003911e0",
    "assets/link3_2.obj": "61f9aa738ed625e189d401ed380ae4198e7317854ea352ab1494aa760de6d522",
    "assets/link3_20.obj": "c622a302f1beb5d536178c6d2d4ed040d3813418c70e624bdbaa3e518392ab8e",
    "assets/link3_21.obj": "d4cddc3ab6e624953f617dd0bde38a4ba16c896cde08fe145a3c5de4374e41d8",
    "assets/link3_22.obj": "cebfa57377d59979668eaf5138ae67cfb4e4174f35dd399cb8bcb3ba579b5f30",
    "assets/link3_23.obj": "0c4baba793261715bf3d0b08402306f4fcc7c0b677d61ae92ae14abbf6eac92d",
    "assets/link3_24.obj": "ef5b5780161af47cda0651416b43c377a95adffb1d095e270cf4722e81811da9",
    "assets/link3_25.obj": "99e9de5b421cec36ba4755737832e80615a478a2bfde7dff21ce46f0843c3dd5",
    "assets/link3_26.obj": "d95e4318b185e58def277c7365efb3bbeff929f8400e266f686361bf7876ccc6",
    "assets/link3_27.obj": "5d38cceb70f130efe6a2d77dc4dc58d2bed7f1679fbbae6c48e58d5a0c58a5ab",
    "assets/link3_28.obj": "62c52edf1d67808f7f6739b0ba2fc387b0465f362f50eba415d459f2b6241148",
    "assets/link3_3.obj": "82430d358437e045d74d0f829acc27fbd30900dd59bc113ed5bbc146524e5afa",
    "assets/link3_4.obj": "bd40cb87fff5c678b571b1abbb3435618b07c7fab5875f71c894a434a7203254",
    "assets/link3_5.obj": "ed69d967cb2c1b4533042727ba3a1d56148afdc13bdea019b05c51ddd6bd42a3",
    "assets/link3_7.obj": "334b08b12313bffcc34af5cc9af8a08073d25ce9fd1db9d518087f1ee080476b",
    "assets/link3_8.obj": "58893e8ea1f2a1a732689747513b4d4855863c7f65f3c21594d0c8dceeebe002",
    "assets/link3_9.obj": "b5805f1cca9993e06f34d20e703d3ccee6dddedb25cb6c4f14d53dab856b95d3",
    "assets/link4.stl": "e58f7bfa284c7a6a23faf3945ffba5735d5d7c168953d8947c8ff09428f8881a",
    "assets/link4_2.obj": "8ff1075944a0ac7f54295b44cf6d1474daf81e968f19c03ac892b921aaa6cb85",
    "assets/link4_3.obj": "1f76a433db58d61e71364d08223341de0d900cc048aa02f481568d919f06ec05",
    "assets/link4_4.obj": "49d3390041498df885e647ff9e00af72c18feb16d421a074771c87662e34d3f6",
    "assets/link4_5.obj": "a180f6d5aa83e7153d8b32257f35ca08c8520ddffad0344959a7ff40117a63d2",
    "assets/link4_6.obj": "755bed6a3ea29a45ce000fa42db84e6eb5d4f719c04f6f7e52705df933027c1c",
    "assets/link5.stl": "76d638a20581ce52befc3adc360bf7cf769937befc03803a485e6c689ce316fd",
    "assets/link5_2.obj": "b12395b1f63009f3b716a0a18519693e1114205f2c90c61fca75c00faa00252e",
    "assets/link5_3.obj": "05feb3afbc6d4a0114561237bdafc10d28a6743c9c1912503be3b9567551d99a",
    "assets/link5_4.obj": "76a6db8f453e627871a6000f50cdfb8ea6603c30ff2c985f3a2ef72c4e20273d",
    "assets/link5_5.obj": "7e5e43c40857ac14b5b2a60456a55cd0bc60162f8151348c7b2c47bfa5d4513a",
    "assets/link5_6.obj": "bedac642badd06af0d9a5834eda868f1577a926fad59e6d15a5d5252a3d950f5",
    "assets/link5_7.obj": "52b6bff4dfd2f3fe18b2fb676d05f2da30ab4053300c11ef0e1dbfab46058028",
    "assets/link5_8.obj": "ee698e03a1ed3828abca997290ca93aef140476616ab81d7baacd9c45fc6698a",
    "assets/link6.stl": "e0b2050ba81a45c79c045b9f13e3d1dd11f84bca1beb12eebc3102651c8476cf",
    "assets/link7.stl": "907dcdd10498a9d2e9317e42f550570a4ca522d1c4ff7b7c8721fd5cb951e481",
    "assets/link8.stl": "5552c0fda737f3abfa1e324ee8a4284dc473a17a0ca5fcbf35d61ca3e6701a18",
}
SOURCE = f"""AgileX PiPER model from MuJoCo Menagerie
https://github.com/{REPO}/tree/{COMMIT}/{SUBDIR}
Derived from https://github.com/agilexrobotics/Piper_ros (piper_description URDF).
Model Copyright (c) 2024 RosenYin, licensed under the MIT License (see LICENSE).
Packaged in MuJoCo Menagerie (Google DeepMind) under the Apache License 2.0.
Fetched unmodified by efferent tools/drivers/fetch_piper_assets.py.
"""


def default_dir():
    override = os.environ.get("EFFERENT_PIPER_ASSETS")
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
