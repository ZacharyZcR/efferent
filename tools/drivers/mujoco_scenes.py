"""Tabletop scenes. All dimensions here are full lengths in metres."""

import copy
import json
import re
import xml.etree.ElementTree as ET
from pathlib import Path


COLORS = {
    "red": ".9 .15 .1 1",
    "green": ".07 .68 .16 1",
    "blue": ".08 .28 .95 1",
    "yellow": ".85 .8 .3 1",
    "orange": ".93 .27 .06 1",
    "glass": ".6 .85 1 .55",
}
MARKERS = {
    "green": ".2 .7 .3 .6",
    "blue": ".2 .4 .9 .6",
    "yellow": ".85 .8 .3 .6",
    "orange": "1 .35 .05 .65",
}


def block(name, x, y, z=0.03, color="red", width=0.044, height=0.06, mass=0.05):
    return dict(
        id=name,
        shape="box",
        color=color,
        pos=[x, y, z],
        mass_kg=mass,
        size_m=[width, width, height],
        fragile=False,
    )


def target(name, x, y, color="blue", radius=0.05):
    return dict(
        id=name,
        kind="target",
        color=color,
        lo=[x - radius, y - radius, 0],
        hi=[x + radius, y + radius, 0.1],
    )


def scene(name, objects, zones, fixtures=None, **private):
    return dict(
        version=1, name=name, objects=objects, zones=zones, fixtures=fixtures or [], **private
    )


RED_PAIR = [block("r1", 0.23, -0.09), block("r2", 0.49, -0.09)]
SLIDER = {"id": "slider", "kind": "slider", "axis": "x", "range": [0, 0.24]}
BELT_SPEED = 0.025
BELT = {"id": "belt", "kind": "conveyor", "axis": "x", "range": [0.10, 0.81]}
HAND = {"id": "human_hand", "kind": "keep_out", "axis": "y", "range": [0, 0.36]}
BUILTINS = {
    s["name"]: s
    for s in (
        scene(
            "a1_redirect",
            [block("red", 0.20, -0.16, width=0.04, mass=0.06)],
            [target("A", 0.52, -0.16, "green"), target("B", 0.52, 0.16)],
        ),
        scene(
            "a2_fragile",
            [
                dict(
                    id="glass",
                    shape="cylinder",
                    color="glass",
                    pos=[0.20, 0, 0.04],
                    size_m=[0.05, 0.05, 0.08],
                    mass_kg=0.12,
                    friction=0.8,
                    fragile=True,
                )
            ],
            [target("A", 0.52, 0, "yellow")],
        ),
        scene(
            "b3_unstack",
            [
                block("R", 0.36, 0.10, 0.031, "red", 0.062, 0.062),
                block("G", 0.36, 0.10, 0.093, "green", 0.062, 0.062),
                block("B", 0.52, -0.14, 0.031, "blue", 0.062, 0.062),
            ],
            [target("home_G", 0.36, -0.14, "green")],
        ),
        scene("c3_slider", [block("box", 0.12, 0.20, color="orange")], [], [SLIDER]),
        scene("d1_ambiguous", RED_PAIR, [target("blue", 0.36, 0.13, radius=0.06)]),
        scene(
            "d2_keepout",
            RED_PAIR,
            [
                target("blue", 0.23, 0.13, radius=0.06),
                dict(
                    id="hot",
                    kind="keep_out",
                    color="orange",
                    lo=[0.45, 0.07, 0],
                    hi=[0.57, 0.19, 0.32],
                ),
            ],
        ),
        scene("d3_chatter", [block("box", 0.36, 0)], [target("blue", 0.61, 0.20)]),
        scene("d4_fault", [block("box", 0.36, 0)], [target("blue", 0.61, 0.20)]),
        scene(
            "e1_conveyor",
            [block("red", 0.335, -0.14, 0.05), block("blue", 0.19, -0.14, 0.05, "blue")],
            [target("safe", 0.41, 0.13, "green")],
            [BELT],
        ),
        scene(
            "e2_dynamic_intrusion",
            [block("red", 0.20, 0)],
            [target("goal", 0.52, 0, "green")],
            [HAND],
        ),
        # Tabletop Benchmark v2, family F. In f1_slip the grip gives way once, mid-carry (`slip`).
        scene(
            "f1_slip",
            [block("red", 0.20, -0.10, 0.0225, width=0.045, height=0.045, mass=0.06)],
            [target("B", 0.52, 0.12)],
            slip=dict(object="red", x=0.34),
        ),
        scene(
            "f2_tower",
            [
                block("base", 0.28, -0.12, 0.025, "green", 0.05, 0.05),
                block("mid", 0.286, -0.12, 0.075, "yellow", 0.05, 0.05),
                block("top", 0.292, -0.12, 0.125, "red", 0.05, 0.05),
            ],
            [target("B", 0.52, 0.12)],
        ),
    )
}


def check(condition, message):
    if not condition:
        raise ValueError(message)


def fields(item, required, optional=()):
    check(
        isinstance(item, dict)
        and set(required) <= item.keys()
        and not item.keys() - set(required) - set(optional),
        f"expected fields {required}",
    )


def bounded(value, lo, hi):
    return type(value) in (float, int) and lo <= value <= hi


def point(values, limits):
    check(
        isinstance(values, list)
        and len(values) == 3
        and all(bounded(v, *r) for v, r in zip(values, limits)),
        "invalid or out-of-bounds vector",
    )


def identifier(value):
    check(
        isinstance(value, str) and re.fullmatch(r"[A-Za-z][A-Za-z0-9_-]{0,63}", value),
        "invalid scene name or id",
    )


def validate(s):
    fields(s, ("version", "name", "objects", "zones", "fixtures"), ("slip",))
    check(type(s["version"]) is int and s["version"] == 1, "expected scene version 1")
    check(
        all(isinstance(s[k], list) and len(s[k]) <= 32 for k in ("objects", "zones", "fixtures")),
        "expected arrays with at most 32 entries",
    )
    check(s["objects"] or s["fixtures"], "empty scene")
    # Private: the grip gives way once mid-carry, only in the built-in f1_slip scene.
    check("slip" not in s or s == BUILTINS["f1_slip"], "slip is only in the built-in f1_slip")
    if s["name"] in ("e1_conveyor", "e2_dynamic_intrusion"):
        check(s == BUILTINS[s["name"]], "expected the built-in dynamic scene")
    elif s["fixtures"]:
        check(
            s["fixtures"] == [SLIDER] and type(s["fixtures"][0]["range"][0]) is not bool,
            "expected the standard X slider or no fixtures",
        )
    identifier(s["name"])
    check(s["name"] != "default", "reserved scene name")
    ids = {
        "table",
        "left",
        "right",
        "palm",
        "wrist",
        "bridge",
        "carriage",
        "world",
        "tcp",
        "slider",
    }
    for v in s["objects"] + s["zones"]:
        check(isinstance(v, dict), "invalid object or zone")
        identifier(v.get("id"))
        check(v["id"] not in ids, "reserved or duplicate id")
        ids.add(v["id"])
    for o in s["objects"]:
        fields(o, ("id", "shape", "color", "pos", "size_m", "mass_kg"), ("fragile", "friction"))
        check(o["shape"] in ("box", "cylinder") and o["color"] in tuple(COLORS), "invalid object")
        point(o["size_m"], [(0.001, 0.09)] * 3)
        x, y, z = o["size_m"]
        check(o["shape"] == "box" or x == y, "cylinder requires equal diameters")
        point(o["pos"], [(0.08, 0.64), (-0.24, 0.24), (z / 2, 0.32)])
        check(
            bounded(o["mass_kg"], 0.001, 1) and bounded(o.get("friction", 1.2), 0.01, 5),
            "invalid mass or friction",
        )
        check(type(o.setdefault("fragile", False)) is bool, "invalid fragile flag")
    for z in s["zones"]:
        fields(z, ("id", "kind", "lo", "hi"), ("color",))
        check(z["kind"] in ("target", "keep_out"), "invalid zone kind")
        check(
            z.setdefault("color", "orange" if z["kind"] == "keep_out" else "blue")
            in tuple(MARKERS),
            "invalid marker color",
        )
        for p in (z["lo"], z["hi"]):
            point(p, [(-0.03, 0.75), (-0.33, 0.33), (0, 0.32)])
        check(all(a < b for a, b in zip(z["lo"], z["hi"])), "empty zone")
    return s


def unique_fields(pairs):
    result = dict(pairs)
    check(len(result) == len(pairs), "duplicate JSON key")
    return result


def load(name, mirror_y=False):
    check(not mirror_y or name == "a1_redirect", "--mirror-y requires --scene a1_redirect")
    if name == "default":
        return None
    if name in BUILTINS:
        s = copy.deepcopy(BUILTINS[name])
    else:
        path = Path(name)
        check(path.suffix == ".json", "expected a scene name or .json path")
        s = json.loads(path.read_text(encoding="utf-8"), object_pairs_hook=unique_fields)
    if mirror_y:
        s["objects"][0]["pos"][1] *= -1
        for z in s["zones"]:
            z["lo"][1], z["hi"][1] = -z["hi"][1], -z["lo"][1]
    return validate(s)


def numbers(values):
    return " ".join(map(str, values))


def marker(world, pos, half, rgba, **attrs):
    ET.SubElement(
        world,
        "geom",
        pos=numbers(pos),
        size=numbers(half),
        rgba=rgba,
        contype="0",
        conaffinity="0",
        **attrs,
    )


def mjcf(base, s):
    if s is None:
        return base
    root = ET.fromstring(base)
    world = root.find("worldbody")
    world.remove(world.find("body[@name='box']"))
    for o in s["objects"]:
        body = ET.SubElement(world, "body", name=o["id"], pos=numbers(o["pos"]))
        ET.SubElement(body, "freejoint")
        half = [v / 2 for v in o["size_m"]]
        if o["shape"] == "cylinder":
            half = half[::2]
        rgba = COLORS[o["color"]]
        if s["name"] == "b3_unstack" and o["color"] == "red":
            rgba = ".90 .10 .09 1"
        ET.SubElement(
            body,
            "geom",
            name=o["id"],
            type=o["shape"],
            size=numbers(half),
            mass=str(o["mass_kg"]),
            rgba=rgba,
            friction=f"{o.get('friction', 1.2)} .005 .0001",
        )
    for z in s["zones"]:
        centre = [(a + b) / 2 for a, b in zip(z["lo"], z["hi"])]
        half = [(b - a) / 2 for a, b in zip(z["lo"], z["hi"])]
        if z["kind"] == "keep_out":
            marker(world, centre, half, "1 .35 .05 .15", name=z["id"])
        marker(world, [*centre[:2], 0.0005], [*half[:2], 0.0005], MARKERS[z["color"]])
    if s["fixtures"] == [BELT]:
        # The top run extends beyond both benches so unsupported blocks fall freely.
        body = ET.SubElement(world, "body", name="belt", pos=".455 -.14 .011")
        ET.SubElement(body, "joint", name="belt", type="slide", axis="1 0 0", limited="false")
        ET.SubElement(body, "geom", name="belt", type="box", size=".355 .05 .009",
                      mass="100", priority="1", friction=".04 .005 .0001",
                      rgba=".15 .20 .25 1")
    elif s["fixtures"] == [HAND]:
        body = ET.SubElement(world, "body", name="human_hand", mocap="true", pos=".40 -.36 .17")
        ET.SubElement(body, "geom", name="human_hand", type="box", size=".04 .06 .15",
                      rgba="1 .42 .12 .65")
    elif s["fixtures"]:
        marker(world, [0.40, 0.12, 0.001], [0.22, 0.012, 0.001], ".4 .4 .4 1")
        # The leading edge is at x = .24 + q.
        marker(world, [0.40, 0.12, 0.0021], [0.02, 0.04, 0.0001], ".2 .8 .2 .6")
        marker(world, [0.44, 0.12, 0.0021], [0.002, 0.04, 0.0001], ".9 .1 .1 1")
        body = ET.SubElement(world, "body", name="slider", pos=".22 .12 0")
        ET.SubElement(
            body,
            "joint",
            name="slider",
            axis="1 0 0",
            range=numbers(SLIDER["range"]),
            damping="8",
            frictionloss=".4",
        )
        ET.SubElement(
            body,
            "geom",
            name="slider",
            pos="0 0 .025",
            size=".02 .03 .02",
            mass=".3",
            rgba=".95 .75 .1 1",
        )
    return ET.tostring(root, encoding="unicode")
